#pragma once

#include <string>

#include "dynamics.h"
#include "guidance.h"
#include "sim.h"

namespace sim {

struct VehicleConfig {
    double mass;
    double thrust;
    dynamics::Inertia inertia;
};

struct Scenario {
    Mode mode;
    double dt;
    double burn_time;
    double end_time;
    double nav_constant;
    dynamics::State initial_state;
    double initial_roll;
    double initial_pitch;
    double initial_yaw;
    guidance::Target target;
    VehicleConfig vehicle;
};

Scenario default_scenario();
bool load_scenario(const std::string& path, Scenario& scenario, std::string& error);

}
