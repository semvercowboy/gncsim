#pragma once

#include <string>
#include <vector>

#include "dynamics.h"
#include "guidance.h"
#include "nav.h"
#include "sim.h"

namespace sim {

struct TelemetryFrame {
    double t;
    double x, y, z;
    double vx, vy, vz;
    double roll, pitch, yaw;
    double target_x, target_y, target_z;
    double target_vx, target_vy, target_vz;
    double range;
};

void reset_telemetry_count();
void print_progress(double t,
                    const dynamics::State& truth,
                    double range,
                    bool engine_on,
                    Mode mode,
                    const dynamics::SixDofState& truth6);
void print_summary(Mode mode,
                   const std::vector<TelemetryFrame>& history,
                   const dynamics::State& truth,
                   const dynamics::SixDofState& truth6,
                   const nav::NavState& nav_state,
                   const guidance::Target& target);
void print_last_frames(const std::vector<TelemetryFrame>& history);
void print_range_stats(const std::vector<TelemetryFrame>& history);
bool write_csv(const std::string& path, const std::vector<TelemetryFrame>& history);

}
