#pragma once

namespace dynamics {

constexpr double kMinMass = 0.001;

struct State {
    double x, y, z;     // NED position (m)
    double vx, vy, vz;  // NED velocity (m/s)
};

struct Forces {
    double fx, fy, fz;  // NED forces (N)
};

struct Moments {
    double mx, my, mz;  // Body moments (N*m)
};

struct Inertia {
    double ix, iy, iz;  // Principal body inertias (kg*m^2)
};

struct SixDofState {
    double x, y, z;             // NED position (m)
    double vx, vy, vz;          // NED velocity (m/s)
    double roll, pitch, yaw;    // 3-2-1 Euler attitude (rad)
    double p, q, r;             // Body angular rates (rad/s)
};

State propagate(const State& s, const Forces& f, double mass, double dt);
SixDofState propagate6dof(const SixDofState& s,
                          const Forces& f,
                          const Moments& m,
                          double mass,
                          const Inertia& inertia,
                          double dt);

double speed(const State& s);
double speed(const SixDofState& s);
double downrange(const State& s);
double downrange(const SixDofState& s);
double altitude(const State& s);
double altitude(const SixDofState& s);

}
