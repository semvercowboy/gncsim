#include "sim.h"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "constants.h"
#include "dynamics.h"
#include "guidance.h"
#include "loads.h"
#include "nav.h"
#include "scenario.h"
#include "telemetry.h"

namespace sim {
namespace {

Options default_options() {
    return {Mode::ThreeDof, false, "", "", 0.0, 0.0, 0.0, false, 0, 42u, true};
}

bool parse_vector3(const std::string& value, double& x, double& y, double& z) {
    char c1 = '\0';
    char c2 = '\0';
    std::istringstream in(value);
    in >> x >> c1 >> y >> c2 >> z;
    return in && c1 == ',' && c2 == ',' && in.eof();
}

bool parse_int(const std::string& value, int& out) {
    std::istringstream in(value);
    in >> out;
    return in && in.eof();
}

bool parse_uint(const std::string& value, unsigned int& out) {
    std::istringstream in(value);
    in >> out;
    return in && in.eof();
}

guidance::Target propagate_target(const guidance::Target& target, double dt) {
    return {target.x + target.vx * dt,
            target.y + target.vy * dt,
            target.z + target.vz * dt,
            target.vx,
            target.vy,
            target.vz};
}

Scenario scenario_from_options(const Options& options, bool& ok) {
    Scenario scenario = default_scenario();
    ok = true;

    if (!options.scenario_path.empty()) {
        std::string error;
        if (!load_scenario(options.scenario_path, scenario, error)) {
            std::cerr << error << "\n";
            ok = false;
            return scenario;
        }
    }

    if (options.mode_set) scenario.mode = options.mode;
    if (options.target_velocity_set) {
        scenario.target.vx = options.target_vx;
        scenario.target.vy = options.target_vy;
        scenario.target.vz = options.target_vz;
    }
    return scenario;
}

void apply_monte_carlo_variation(Scenario& scenario, std::mt19937& rng) {
    std::normal_distribution<double> vel_noise(0.0, 8.0);
    std::normal_distribution<double> target_noise(0.0, 12.0);
    std::normal_distribution<double> scalar_noise(1.0, 0.03);

    scenario.initial_state.vx += vel_noise(rng);
    scenario.initial_state.vy += vel_noise(rng);
    scenario.initial_state.vz += vel_noise(rng);
    scenario.target.vx += target_noise(rng);
    scenario.target.vy += target_noise(rng);
    scenario.target.vz += 0.25 * target_noise(rng);
    scenario.vehicle.mass = std::max(1.0, scenario.vehicle.mass * scalar_noise(rng));
    scenario.vehicle.thrust = std::max(1.0, scenario.vehicle.thrust * scalar_noise(rng));
}

SimResult make_result(bool intercepted,
                      bool impacted,
                      double final_time,
                      double miss_distance,
                      double min_range,
                      const std::vector<TelemetryFrame>& history,
                      const dynamics::State& truth3,
                      const dynamics::SixDofState& truth6,
                      const guidance::Target& target) {
    return {intercepted,
            impacted,
            final_time,
            miss_distance,
            min_range,
            history.size(),
            truth3,
            truth6,
            target};
}

SimResult run_scenario(const Scenario& scenario,
                       const std::string& csv_path,
                       bool verbose) {
    reset_telemetry_count();

    const Mode mode = scenario.mode;
    dynamics::State truth3 = scenario.initial_state;
    guidance::Target target = scenario.target;
    dynamics::SixDofState truth6 = as_6dof(
        truth3, scenario.initial_roll, scenario.initial_pitch, scenario.initial_yaw);

    nav::NavState nav_state = nav::init(truth3);

    std::vector<TelemetryFrame> history;
    history.reserve(static_cast<size_t>(scenario.end_time / scenario.dt) + 1);

    bool intercepted = false;
    bool impacted = false;
    double final_time = 0.0;
    double miss_distance = nav::range_to(nav_state, target.x, target.y, target.z);
    double min_range = miss_distance;

    double t = 0.0;
    while (t < scenario.end_time) {
        const bool engine_on = (t < scenario.burn_time);

        const guidance::AccelCmd cmd = engine_on
            ? guidance::pursuit(nav_state, target, scenario.vehicle.thrust / scenario.vehicle.mass)
            : guidance::proportional_nav(nav_state, target, scenario.nav_constant);

        if (mode == Mode::SixDof) {
            const SixDofLoads loads = total_loads_6dof(truth6, cmd, engine_on, scenario.vehicle);
            truth6 = dynamics::propagate6dof(
                truth6, loads.forces, loads.moments, scenario.vehicle.mass, scenario.vehicle.inertia, scenario.dt);
            truth3 = as_3dof(truth6);
        } else {
            const dynamics::Forces forces = total_forces(truth3, cmd, engine_on, scenario.vehicle);
            truth3 = dynamics::propagate(truth3, forces, scenario.vehicle.mass, scenario.dt);
        }
        nav_state = nav::propagate(nav_state, truth3, scenario.dt);

        const double alt = dynamics::altitude(truth3);
        final_time = t;
        if (alt < 0.0 && t > 1.0) {
            impacted = true;
            if (verbose) std::cout << "Vehicle impacted ground at t=" << t << " s\n";
            break;
        }

        miss_distance = nav::range_to(nav_state, target.x, target.y, target.z);
        min_range = std::min(min_range, miss_distance);
        if (miss_distance < 200.0) {
            intercepted = true;
            if (verbose) {
                std::cout << "Intercept at t=" << t << " s, miss distance="
                          << std::fixed << std::setprecision(1) << miss_distance << " m\n";
            }
            break;
        }

        history.push_back({t, truth3.x, truth3.y, truth3.z,
                           truth3.vx, truth3.vy, truth3.vz,
                           mode == Mode::SixDof ? truth6.roll : 0.0,
                           mode == Mode::SixDof ? truth6.pitch : 0.0,
                           mode == Mode::SixDof ? truth6.yaw : 0.0,
                           target.x, target.y, target.z,
                           target.vx, target.vy, target.vz,
                           miss_distance});

        if (verbose && static_cast<int>(t * 10 + 0.5) % 30 == 0)
            print_progress(t, truth3, miss_distance, engine_on, mode, truth6);

        target = propagate_target(target, scenario.dt);
        t += scenario.dt;
    }

    if (verbose) {
        print_summary(mode, history, truth3, truth6, nav_state, target);
        print_last_frames(history);
        print_range_stats(history);
        if (!csv_path.empty()) {
            if (!write_csv(csv_path, history)) {
                std::cerr << "Failed to write CSV telemetry to " << csv_path << "\n";
            } else {
                std::cout << "CSV telemetry written : " << csv_path << "\n";
            }
        }
    } else if (!csv_path.empty()) {
        write_csv(csv_path, history);
    }

    return make_result(intercepted, impacted, final_time, miss_distance, min_range,
                       history, truth3, truth6, target);
}

void print_monte_carlo_summary(const std::vector<SimResult>& results) {
    if (results.empty()) return;

    int intercepts = 0;
    int impacts = 0;
    std::vector<double> miss_distances;
    miss_distances.reserve(results.size());
    for (const auto& result : results) {
        if (result.intercepted) ++intercepts;
        if (result.impacted) ++impacts;
        miss_distances.push_back(result.min_range);
    }

    std::sort(miss_distances.begin(), miss_distances.end());
    double sum = 0.0;
    for (double miss : miss_distances) sum += miss;
    const double mean = sum / static_cast<double>(miss_distances.size());
    const size_t p95_index = static_cast<size_t>(0.95 * static_cast<double>(miss_distances.size() - 1));

    std::cout << "\n--- Monte Carlo Summary ---\n";
    std::cout << "Runs              : " << results.size() << "\n";
    std::cout << "Intercepts        : " << intercepts << "\n";
    std::cout << "Impacts           : " << impacts << "\n";
    std::cout << std::fixed << std::setprecision(1)
              << "Miss min/mean/p95/max : "
              << miss_distances.front() << " / "
              << mean << " / "
              << miss_distances[p95_index] << " / "
              << miss_distances.back() << " m\n";
}

}  // namespace

Options parse_args(int argc, char** argv) {
    Options options = default_options();
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--3dof") {
            options.mode = Mode::ThreeDof;
            options.mode_set = true;
        } else if (arg == "--6dof") {
            options.mode = Mode::SixDof;
            options.mode_set = true;
        } else if (arg == "--csv" && i + 1 < argc) {
            options.csv_path = argv[++i];
        } else if (arg == "--scenario" && i + 1 < argc) {
            options.scenario_path = argv[++i];
        } else if (arg == "--monte-carlo" && i + 1 < argc) {
            if (!parse_int(argv[++i], options.monte_carlo_runs) || options.monte_carlo_runs < 1)
                options.valid = false;
        } else if (arg == "--seed" && i + 1 < argc) {
            if (!parse_uint(argv[++i], options.seed)) options.valid = false;
        } else if (arg == "--target-vel" && i + 1 < argc) {
            if (!parse_vector3(argv[++i], options.target_vx, options.target_vy, options.target_vz)) {
                options.valid = false;
            } else {
                options.target_velocity_set = true;
            }
        } else {
            options.valid = false;
        }
    }
    return options;
}

std::string usage(const char* program) {
    std::ostringstream out;
    out << "Usage: " << program
        << " [--3dof|--6dof] [--scenario path] [--target-vel vx,vy,vz]"
        << " [--csv path] [--monte-carlo runs] [--seed n]";
    return out.str();
}

SimResult simulate(const Options& options, bool verbose) {
    bool ok = true;
    Scenario scenario = scenario_from_options(options, ok);
    if (!ok) {
        return {false, false, 0.0, 0.0, 0.0, 0, {}, {}, {}};
    }
    return run_scenario(scenario, options.csv_path, verbose);
}

int run(const Options& options) {
    bool ok = true;
    const Scenario base = scenario_from_options(options, ok);
    if (!ok) return 1;

    if (options.monte_carlo_runs > 0) {
        std::mt19937 rng(options.seed);
        std::vector<SimResult> results;
        results.reserve(static_cast<size_t>(options.monte_carlo_runs));
        for (int i = 0; i < options.monte_carlo_runs; ++i) {
            Scenario trial = base;
            apply_monte_carlo_variation(trial, rng);
            results.push_back(run_scenario(trial, "", false));
        }
        print_monte_carlo_summary(results);
        return 0;
    }

    const SimResult result = run_scenario(base, options.csv_path, true);
    if (!options.csv_path.empty() && result.frame_count == 0) return 1;
    return 0;
}

}
