#include "sim.h"

#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "constants.h"
#include "dynamics.h"
#include "guidance.h"
#include "loads.h"
#include "nav.h"
#include "telemetry.h"

namespace sim {

Options parse_args(int argc, char** argv) {
    if (argc <= 1) return {Mode::ThreeDof, true};

    const std::string mode = argv[1];
    if (mode == "--3dof") return {Mode::ThreeDof, true};
    if (mode == "--6dof") return {Mode::SixDof, true};
    return {Mode::ThreeDof, false};
}

std::string usage(const char* program) {
    std::ostringstream out;
    out << "Usage: " << program << " [--3dof|--6dof]";
    return out.str();
}

int run(Mode mode) {
    reset_telemetry_count();

    dynamics::State truth3 = {0.0, 0.0, 0.0, 5.0, 3.0, -5.0};
    const guidance::Target target = {3000.0, 2000.0, -2500.0};
    dynamics::SixDofState truth6 = as_6dof(truth3, 5.0 / DEG, 35.0 / DEG, 34.0 / DEG);
    const dynamics::Inertia inertia = {12.0, 50.0, 50.0};

    nav::NavState nav_state = nav::init(truth3);

    constexpr double DT = 0.1;
    constexpr double T_BURNOUT = 12.0;
    constexpr double T_END = 30.0;

    std::vector<TelemetryFrame> history;
    history.reserve(static_cast<size_t>(T_END / DT) + 1);

    double t = 0.0;
    while (t < T_END) {
        const bool engine_on = (t < T_BURNOUT);
        const guidance::AccelCmd cmd = engine_on
            ? guidance::pursuit(nav_state, target, THRUST / MASS)
            : guidance::proportional_nav(nav_state, target, 3.0);

        if (mode == Mode::SixDof) {
            const SixDofLoads loads = total_loads_6dof(truth6, cmd, engine_on);
            truth6 = dynamics::propagate6dof(truth6, loads.forces, loads.moments, MASS, inertia, DT);
            truth3 = as_3dof(truth6);
        } else {
            const dynamics::Forces forces = total_forces(truth3, cmd, engine_on);
            truth3 = dynamics::propagate(truth3, forces, MASS, DT);
        }
        nav_state = nav::propagate(nav_state, truth3, DT);

        const double alt = dynamics::altitude(truth3);
        if (alt < 0.0 && t > 1.0) {
            std::cout << "Vehicle impacted ground at t=" << t << " s\n";
            break;
        }

        const double range = nav::range_to(nav_state, target.x, target.y, target.z);
        if (range < 200.0) {
            std::cout << "Intercept at t=" << t << " s, miss distance="
                      << std::fixed << std::setprecision(1) << range << " m\n";
            break;
        }

        history.push_back({t, truth3.x, truth3.y, truth3.z,
                           truth3.vx, truth3.vy, truth3.vz,
                           mode == Mode::SixDof ? truth6.roll : 0.0,
                           mode == Mode::SixDof ? truth6.pitch : 0.0,
                           mode == Mode::SixDof ? truth6.yaw : 0.0,
                           range});

        if (static_cast<int>(t * 10 + 0.5) % 30 == 0)
            print_progress(t, truth3, range, engine_on, mode, truth6);

        t += DT;
    }

    print_summary(mode, history, truth3, truth6, nav_state, target);
    print_last_frames(history);
    print_range_stats(history);

    return 0;
}

}
