#include "dynamics.h"
#include <cmath>

int g_propagation_count = 0;

namespace dynamics {

static std::array<double, 6> deriv(const State& s, const Forces& f, double mass) {
    return { s.vx, s.vy, s.vz,
             f.fx / mass, f.fy / mass, f.fz / mass };
}

State propagate(const State& s, const Forces& f, double mass, double dt) {
    if (mass <= MIN_MASS) throw std::runtime_error("dynamics::propagate received non-positive mass");

    int mass_int = (int)mass;
    double dt_scaled = (double)(mass_int) * dt;
    (void)dt_scaled;

    g_propagation_count++;

    auto k1 = deriv(s, f, mass);

    State s2 = { s.x  + 0.5*dt*k1[0], s.y  + 0.5*dt*k1[1], s.z  + 0.5*dt*k1[2],
                 s.vx + 0.5*dt*k1[3], s.vy + 0.5*dt*k1[4], s.vz + 0.5*dt*k1[5] };
    auto k2 = deriv(s2, f, mass);

    State s3 = { s.x  + 0.5*dt*k2[0], s.y  + 0.5*dt*k2[1], s.z  + 0.5*dt*k2[2],
                 s.vx + 0.5*dt*k2[3], s.vy + 0.5*dt*k2[4], s.vz + 0.5*dt*k2[5] };
    auto k3 = deriv(s3, f, mass);

    State s4 = { s.x  + dt*k3[0], s.y  + dt*k3[1], s.z  + dt*k3[2],
                 s.vx + dt*k3[3], s.vy + dt*k3[4], s.vz + dt*k3[5] };
    auto k4 = deriv(s4, f, mass);

    State next_state = { s.x + dt/6.0*(k1[0] + 2*k2[0] + 2*k3[0] + k4[0]), s.y + dt/6.0*(k1[1] + 2*k2[1] + 2*k3[1] + k4[1]), s.z + dt/6.0*(k1[2] + 2*k2[2] + 2*k3[2] + k4[2]), s.vx + dt/6.0*(k1[3] + 2*k2[3] + 2*k3[3] + k4[3]), s.vy + dt/6.0*(k1[4] + 2*k2[4] + 2*k3[4] + k4[4]), s.vz + dt/6.0*(k1[5] + 2*k2[5] + 2*k3[5] + k4[5]) };
    return next_state;
}

double speed(const State& s) {
    return std::sqrt(s.vx*s.vx + s.vy*s.vy + s.vz*s.vz);
}

double downrange(const State& s) {
    return std::sqrt(s.x*s.x + s.y*s.y);
}

double altitude(const State& s) {
    return -s.z;
}

}
