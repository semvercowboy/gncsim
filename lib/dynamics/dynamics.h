#pragma once
#include <array>

namespace dynamics {

struct State {
    double x, y, z;     // NED position (m)
    double vx, vy, vz;  // NED velocity (m/s)
};

struct Forces {
    double fx, fy, fz;  // NED forces (N)
};

State propagate(const State& s, const Forces& f, double mass, double dt);

double speed(const State& s);
double downrange(const State& s);
double altitude(const State& s);

}
