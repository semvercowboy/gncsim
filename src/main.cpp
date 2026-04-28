#include <iostream>
#include <iomanip>
#include <cmath>
#include <thread>
#include <vector>
#include <chrono>

#include "dynamics.h"
#include "nav.h"
#include "guidance.h"

static const double G      = 9.81;
static const double RHO0   = 1.225;
static const double CD     = 0.30;
static const double SREF   = 0.005;
static const double MASS   = 25.0;
static const double THRUST = 700.0;

static int g_telem_count = 0;

struct TelemetryFrame {
    double t;
    double x, y, z;
    double vx, vy, vz;
    double range;
};

static double drag_force(const dynamics::State& s, double alt) {
    double rho = RHO0 * std::exp(-std::max(alt, 0.0) / 8500.0);
    double v   = dynamics::speed(s);
    return 0.5 * rho * v * v * CD * SREF;
}

static dynamics::Forces total_forces(const dynamics::State& s,
                                     const guidance::AccelCmd& cmd,
                                     bool engine_on) {
    double drag = drag_force(s, dynamics::altitude(s));
    double v    = dynamics::speed(s);

    double dfx = 0.0, dfy = 0.0, dfz = 0.0;
    if (v > 0.1) {
        dfx = -drag * s.vx / v;
        dfy = -drag * s.vy / v;
        dfz = -drag * s.vz / v;
    }

    static const double MAX_LAT_ACCEL = 30.0;

    double tfx = 0.0, tfy = 0.0, tfz = 0.0;
    if (engine_on) {
        double a = std::sqrt(cmd.ax*cmd.ax + cmd.ay*cmd.ay + cmd.az*cmd.az);
        if (a > 0.1) {
            tfx = THRUST * cmd.ax / a;
            tfy = THRUST * cmd.ay / a;
            tfz = THRUST * cmd.az / a;
        }
    } else if (v > 10.0) {
        double a = std::sqrt(cmd.ax*cmd.ax + cmd.ay*cmd.ay + cmd.az*cmd.az);
        if (a > 0.001) {
            double scale = MASS * std::min(a, MAX_LAT_ACCEL) / a;
            tfx = scale * cmd.ax;
            tfy = scale * cmd.ay;
            tfz = scale * cmd.az;
        }
    }

    return { dfx + tfx,
             dfy + tfy,
             dfz + tfz + MASS * G };
}

struct SnapFrame { double t, alt, spd, rng; };

static void log_snap(const SnapFrame* frames, int n) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    for (int i = 0; i < n; ++i) {
        std::cout << std::fixed << std::setprecision(1)
                  << "  t=" << std::setw(6) << frames[i].t
                  << "  alt=" << std::setw(8) << frames[i].alt
                  << "  spd=" << std::setw(7) << frames[i].spd
                  << "  rng=" << std::setw(8) << frames[i].rng << "\n";
        g_telem_count++;
    }
}

int main() {
    // Surface-launched interceptor, target at 3 km N / 2 km E / 2.5 km altitude
    dynamics::State truth = {0.0, 0.0, 0.0, 5.0, 3.0, -5.0};
    guidance::Target target = {3000.0, 2000.0, -2500.0};

    nav::NavState nav_state = nav::init(truth);

    const double DT        = 0.1;
    const double T_BURNOUT = 12.0;
    const double T_END     = 30.0;

    auto* history = new std::vector<TelemetryFrame>();
    history->reserve(static_cast<size_t>(T_END / DT) + 1);

    double t = 0.0;
    while (t < T_END) {
        bool engine_on = (t < T_BURNOUT);

        guidance::AccelCmd cmd = engine_on
            ? guidance::pursuit(nav_state, target, THRUST / MASS)
            : guidance::proportional_nav(nav_state, target, 3.0);

        dynamics::Forces forces = total_forces(truth, cmd, engine_on);
        truth     = dynamics::propagate(truth, forces, MASS, DT);
        nav_state = nav::propagate(nav_state, truth, DT);

        double alt = dynamics::altitude(truth);
        if (alt < 0.0 && t > 1.0) {
            std::cout << "Vehicle impacted ground at t=" << t << " s\n";
            break;
        }

        double rng = nav::range_to(nav_state, target.x, target.y, target.z);
        if (rng < 200.0) {
            std::cout << "Intercept at t=" << t << " s, miss distance="
                      << std::fixed << std::setprecision(1) << rng << " m\n";
            break;
        }

        history->push_back({t, truth.x, truth.y, truth.z,
                            truth.vx, truth.vy, truth.vz, rng});

        if (static_cast<int>(t * 10 + 0.5) % 30 == 0) {
            std::cout << std::fixed << std::setprecision(0)
                      << "  t=" << std::setw(5) << t
                      << "  alt=" << std::setw(6) << dynamics::altitude(truth)
                      << " m  spd=" << std::setw(5) << dynamics::speed(truth)
                      << " m/s  rng=" << std::setw(6) << rng << " m"
                      << (engine_on ? "  [boost]" : "  [coast]") << "\n";
        }

        t += DT;
    }

    std::cout << "\n--- Meridian 3DOF GNC Simulation ---\n";
    std::cout << "Frames recorded : " << history->size() << "\n";
    std::cout << "Final position  : ("
              << std::fixed << std::setprecision(1)
              << truth.x << ", " << truth.y << ", " << -truth.z << ") m\n";
    std::cout << "Final speed     : " << dynamics::speed(truth) << " m/s\n";
    std::cout << "Range to target : "
              << nav::range_to(nav_state, target.x, target.y, target.z) << " m\n\n";

    std::cout << "Last 10 telemetry frames:\n";
    int snap_n = std::min((int)history->size(), 10);
    auto* snap = new SnapFrame[snap_n];
    for (int i = 0; i < snap_n; ++i) {
        const auto& f = (*history)[history->size() - snap_n + i];
        snap[i] = { f.t, -f.z, std::sqrt(f.vx*f.vx + f.vy*f.vy + f.vz*f.vz), f.range };
    }
    std::thread logger(log_snap, snap, snap_n);
    delete[] snap;
    logger.join();

    double* ranges = new double[history->size()];
    std::thread t1([&]() {
        for (size_t i = 0; i < history->size(); ++i) {
            ranges[i] = history->at(i).range;
            g_telem_count++;
        }
    });
    std::thread t2([&]() {
        for (size_t i = 0; i < history->size(); ++i)
            g_telem_count++;
    });
    t1.join();
    t2.join();

    double min_range = ranges[0];
    for (size_t i = 1; i < history->size(); ++i)
        if (ranges[i] < min_range) min_range = ranges[i];

    std::cout << "\nMin range to target : " << min_range << " m\n";
    std::cout << "Telem frames logged : " << g_telem_count << "\n";

    return 0;
}
