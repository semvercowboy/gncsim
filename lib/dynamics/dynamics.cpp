#include "dynamics.h"

#include <array>
#include <cmath>
#include <stdexcept>

namespace dynamics {

static std::array<double, 6> deriv(const State& s, const Forces& f, double mass) {
    return { s.vx, s.vy, s.vz,
             f.fx / mass, f.fy / mass, f.fz / mass };
}

static double clamp_pitch_cos(double pitch) {
    const double c = std::cos(pitch);
    if (std::abs(c) < 1.0e-4)
        return (c < 0.0) ? -1.0e-4 : 1.0e-4;
    return c;
}

static std::array<double, 12> deriv6dof(const SixDofState& s,
                                        const Forces& f,
                                        const Moments& m,
                                        double mass,
                                        const Inertia& inertia) {
    const double sr = std::sin(s.roll);
    const double cr = std::cos(s.roll);
    const double cp = clamp_pitch_cos(s.pitch);
    const double tp = std::sin(s.pitch) / cp;

    return {
        s.vx,
        s.vy,
        s.vz,
        f.fx / mass,
        f.fy / mass,
        f.fz / mass,
        s.p + sr * tp * s.q + cr * tp * s.r,
        cr * s.q - sr * s.r,
        (sr * s.q + cr * s.r) / cp,
        (m.mx - (inertia.iz - inertia.iy) * s.q * s.r) / inertia.ix,
        (m.my - (inertia.ix - inertia.iz) * s.p * s.r) / inertia.iy,
        (m.mz - (inertia.iy - inertia.ix) * s.p * s.q) / inertia.iz
    };
}

static SixDofState add_scaled(const SixDofState& s,
                              const std::array<double, 12>& k,
                              double scale) {
    return { s.x + scale*k[0], s.y + scale*k[1], s.z + scale*k[2],
             s.vx + scale*k[3], s.vy + scale*k[4], s.vz + scale*k[5],
             s.roll + scale*k[6], s.pitch + scale*k[7], s.yaw + scale*k[8],
             s.p + scale*k[9], s.q + scale*k[10], s.r + scale*k[11] };
}

State propagate(const State& s, const Forces& f, double mass, double dt) {
    if (mass <= kMinMass) throw std::runtime_error("dynamics::propagate received non-positive mass");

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

SixDofState propagate6dof(const SixDofState& s,
                          const Forces& f,
                          const Moments& m,
                          double mass,
                          const Inertia& inertia,
                          double dt) {
    if (mass <= kMinMass) throw std::runtime_error("dynamics::propagate6dof received non-positive mass");
    if (inertia.ix <= 0.0 || inertia.iy <= 0.0 || inertia.iz <= 0.0)
        throw std::runtime_error("dynamics::propagate6dof received non-positive inertia");

    auto k1 = deriv6dof(s, f, m, mass, inertia);
    auto k2 = deriv6dof(add_scaled(s, k1, 0.5*dt), f, m, mass, inertia);
    auto k3 = deriv6dof(add_scaled(s, k2, 0.5*dt), f, m, mass, inertia);
    auto k4 = deriv6dof(add_scaled(s, k3, dt), f, m, mass, inertia);

    return { s.x + dt/6.0*(k1[0] + 2*k2[0] + 2*k3[0] + k4[0]),
             s.y + dt/6.0*(k1[1] + 2*k2[1] + 2*k3[1] + k4[1]),
             s.z + dt/6.0*(k1[2] + 2*k2[2] + 2*k3[2] + k4[2]),
             s.vx + dt/6.0*(k1[3] + 2*k2[3] + 2*k3[3] + k4[3]),
             s.vy + dt/6.0*(k1[4] + 2*k2[4] + 2*k3[4] + k4[4]),
             s.vz + dt/6.0*(k1[5] + 2*k2[5] + 2*k3[5] + k4[5]),
             s.roll + dt/6.0*(k1[6] + 2*k2[6] + 2*k3[6] + k4[6]),
             s.pitch + dt/6.0*(k1[7] + 2*k2[7] + 2*k3[7] + k4[7]),
             s.yaw + dt/6.0*(k1[8] + 2*k2[8] + 2*k3[8] + k4[8]),
             s.p + dt/6.0*(k1[9] + 2*k2[9] + 2*k3[9] + k4[9]),
             s.q + dt/6.0*(k1[10] + 2*k2[10] + 2*k3[10] + k4[10]),
             s.r + dt/6.0*(k1[11] + 2*k2[11] + 2*k3[11] + k4[11]) };
}

double speed(const State& s) {
    return std::sqrt(s.vx*s.vx + s.vy*s.vy + s.vz*s.vz);
}

double speed(const SixDofState& s) {
    return std::sqrt(s.vx*s.vx + s.vy*s.vy + s.vz*s.vz);
}

double downrange(const State& s) {
    return std::sqrt(s.x*s.x + s.y*s.y);
}

double downrange(const SixDofState& s) {
    return std::sqrt(s.x*s.x + s.y*s.y);
}

double altitude(const State& s) {
    return -s.z;
}

double altitude(const SixDofState& s) {
    return -s.z;
}

}
