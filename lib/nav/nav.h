#pragma once
#include "dynamics.h"

namespace nav {

struct NavState {
    double pos[3];  // NED position estimate (m)
    double vel[3];  // NED velocity estimate (m/s)
    double t;       // elapsed time (s)
};

NavState init(const dynamics::State& truth);
NavState propagate(const NavState& prev, const dynamics::State& truth, double dt);
double range_to(const NavState& nav, double tx, double ty, double tz);

}
