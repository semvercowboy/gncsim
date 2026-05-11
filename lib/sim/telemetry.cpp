#include "telemetry.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <thread>

#include "constants.h"

namespace sim {
namespace {

int g_telem_count = 0;

struct SnapFrame {
    double t, alt, spd, rng, roll, pitch, yaw;
};

void log_snap(const SnapFrame* frames, int n) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    for (int i = 0; i < n; ++i) {
        std::cout << std::fixed << std::setprecision(1)
                  << "  t=" << std::setw(6) << frames[i].t
                  << "  alt=" << std::setw(8) << frames[i].alt
                  << "  spd=" << std::setw(7) << frames[i].spd
                  << "  rng=" << std::setw(8) << frames[i].rng
                  << "  rpy=(" << std::setw(6) << frames[i].roll
                  << "," << std::setw(6) << frames[i].pitch
                  << "," << std::setw(6) << frames[i].yaw << ")\n";
        g_telem_count++;
    }
}

}  // namespace

void reset_telemetry_count() {
    g_telem_count = 0;
}

void print_progress(double t,
                    const dynamics::State& truth,
                    double range,
                    bool engine_on,
                    Mode mode,
                    const dynamics::SixDofState& truth6) {
    std::cout << std::fixed << std::setprecision(0)
              << "  t=" << std::setw(5) << t
              << "  alt=" << std::setw(6) << dynamics::altitude(truth)
              << " m  spd=" << std::setw(5) << dynamics::speed(truth)
              << " m/s  rng=" << std::setw(6) << range << " m"
              << (engine_on ? "  [boost]" : "  [coast]");
    if (mode == Mode::SixDof) {
        std::cout << "  rpy=(" << truth6.roll*DEG
                  << "," << truth6.pitch*DEG
                  << "," << truth6.yaw*DEG << ") deg";
    }
    std::cout << "\n";
}

void print_summary(Mode mode,
                   const std::vector<TelemetryFrame>& history,
                   const dynamics::State& truth,
                   const dynamics::SixDofState& truth6,
                   const nav::NavState& nav_state,
                   const guidance::Target& target) {
    std::cout << "\n--- Meridian " << (mode == Mode::SixDof ? "6DOF" : "3DOF")
              << " GNC Simulation ---\n";
    std::cout << "Frames recorded : " << history.size() << "\n";
    std::cout << "Final position  : ("
              << std::fixed << std::setprecision(1)
              << truth.x << ", " << truth.y << ", " << -truth.z << ") m\n";
    std::cout << "Final speed     : " << dynamics::speed(truth) << " m/s\n";
    if (mode == Mode::SixDof) {
        std::cout << "Final attitude  : roll=" << truth6.roll*DEG
                  << " pitch=" << truth6.pitch*DEG
                  << " yaw=" << truth6.yaw*DEG << " deg\n";
        std::cout << "Final body rates: p=" << truth6.p*DEG
                  << " q=" << truth6.q*DEG
                  << " r=" << truth6.r*DEG << " deg/s\n";
    }
    std::cout << "Range to target : "
              << nav::range_to(nav_state, target.x, target.y, target.z)
              << " m\n\n";
}

void print_last_frames(const std::vector<TelemetryFrame>& history) {
    std::cout << "Last 10 telemetry frames:\n";
    const int snap_n = std::min(static_cast<int>(history.size()), 10);
    std::vector<SnapFrame> snap(static_cast<size_t>(snap_n));
    for (int i = 0; i < snap_n; ++i) {
        const auto& f = history[history.size() - snap_n + i];
        snap[i] = {f.t,
                   -f.z,
                   std::sqrt(f.vx*f.vx + f.vy*f.vy + f.vz*f.vz),
                   f.range,
                   f.roll*DEG,
                   f.pitch*DEG,
                   f.yaw*DEG};
    }

    std::thread logger(log_snap, snap.data(), snap_n);
    logger.join();
}

void print_range_stats(const std::vector<TelemetryFrame>& history) {
    if (history.empty()) return;

    std::vector<double> ranges(history.size());
    std::thread t1([&]() {
        for (size_t i = 0; i < history.size(); ++i) {
            ranges[i] = history.at(i).range;
            g_telem_count++;
        }
    });
    std::thread t2([&]() {
        for (size_t i = 0; i < history.size(); ++i)
            g_telem_count++;
    });
    t1.join();
    t2.join();

    double min_range = ranges[0];
    for (size_t i = 1; i < history.size(); ++i)
        if (ranges[i] < min_range) min_range = ranges[i];

    std::cout << "\nMin range to target : " << min_range << " m\n";
    std::cout << "Telem frames logged : " << g_telem_count << "\n";
}

bool write_csv(const std::string& path, const std::vector<TelemetryFrame>& history) {
    std::ofstream out(path);
    if (!out) return false;

    out << "t,x,y,z,vx,vy,vz,roll,pitch,yaw,"
        << "target_x,target_y,target_z,target_vx,target_vy,target_vz,range\n";
    out << std::fixed << std::setprecision(6);
    for (const auto& f : history) {
        out << f.t << ','
            << f.x << ',' << f.y << ',' << f.z << ','
            << f.vx << ',' << f.vy << ',' << f.vz << ','
            << f.roll << ',' << f.pitch << ',' << f.yaw << ','
            << f.target_x << ',' << f.target_y << ',' << f.target_z << ','
            << f.target_vx << ',' << f.target_vy << ',' << f.target_vz << ','
            << f.range << '\n';
    }

    return static_cast<bool>(out);
}

}
