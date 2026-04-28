#include "nav.h"
#include <cmath>

namespace nav {

NavState init(const dynamics::State& truth) {
    return { {truth.x, truth.y, truth.z},
             {truth.vx, truth.vy, truth.vz},
             0.0 };
}

NavState propagate(const NavState& prev, const dynamics::State& truth, double dt) {
    NavState next = prev;
    next.pos[0] = truth.x;  next.pos[1] = truth.y;  next.pos[2] = truth.z;
    next.vel[0] = truth.vx; next.vel[1] = truth.vy; next.vel[2] = truth.vz;
    next.t = prev.t + dt;
    return next;
}

double range_to(const NavState& nav, double tx, double ty, double tz) {
    double dx = tx - nav.pos[0];
    double dy = ty - nav.pos[1];
    double dz = tz - nav.pos[2];
    return std::sqrt(dx*dx + dy*dy + dz*dz);
}

}
