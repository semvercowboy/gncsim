#pragma once
#include "nav.h"

namespace guidance {

struct Target {
    double x, y, z;     // NED position (m)
    double vx, vy, vz;  // NED velocity (m/s)
};

struct AccelCmd {
    double ax, ay, az;  // NED commanded acceleration (m/s^2)
};

AccelCmd proportional_nav(const nav::NavState& nav, const Target& tgt, double N);
AccelCmd pursuit(const nav::NavState& nav, const Target& tgt, double thrust_accel);
AccelCmd gravity_turn(const nav::NavState& nav, double thrust_accel);

}
