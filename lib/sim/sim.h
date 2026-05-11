#pragma once

#include <string>
#include <vector>
#include <cstddef>

#include "dynamics.h"
#include "guidance.h"

namespace sim {

enum class Mode {
    ThreeDof,
    SixDof
};

struct Options {
    Mode mode;
    bool mode_set;
    std::string csv_path;
    std::string scenario_path;
    double target_vx;
    double target_vy;
    double target_vz;
    bool target_velocity_set;
    int monte_carlo_runs;
    unsigned int seed;
    bool valid;
};

struct SimResult {
    bool intercepted;
    bool impacted;
    double final_time;
    double miss_distance;
    double min_range;
    size_t frame_count;
    dynamics::State final_state;
    dynamics::SixDofState final_sixdof_state;
    guidance::Target final_target;
};

Options parse_args(int argc, char** argv);
std::string usage(const char* program);
SimResult simulate(const Options& options, bool verbose);
int run(const Options& options);

}
