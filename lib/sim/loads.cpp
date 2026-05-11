#include "loads.h"

#include <algorithm>
#include <cmath>

#include "constants.h"

namespace sim {
namespace {

double drag_force(const dynamics::State& s, double alt) {
    const double rho = RHO0 * std::exp(-std::max(alt, 0.0) / 8500.0);
    const double v = dynamics::speed(s);
    return 0.5 * rho * v * v * CD * SREF;
}

void normalize(double& x, double& y, double& z) {
    const double mag = std::sqrt(x*x + y*y + z*z);
    if (mag < 1.0e-9) return;
    x /= mag;
    y /= mag;
    z /= mag;
}

double clamp_value(double value, double limit) {
    return std::max(-limit, std::min(value, limit));
}

void body_x_axis_ned(const dynamics::SixDofState& s,
                     double& bx,
                     double& by,
                     double& bz) {
    const double cy = std::cos(s.yaw);
    const double sy = std::sin(s.yaw);
    const double cp = std::cos(s.pitch);
    const double sp = std::sin(s.pitch);
    bx = cy * cp;
    by = sy * cp;
    bz = -sp;
}

}  // namespace

dynamics::State as_3dof(const dynamics::SixDofState& s) {
    return {s.x, s.y, s.z, s.vx, s.vy, s.vz};
}

dynamics::SixDofState as_6dof(const dynamics::State& s,
                              double roll,
                              double pitch,
                              double yaw) {
    return {s.x, s.y, s.z, s.vx, s.vy, s.vz, roll, pitch, yaw, 0.0, 0.0, 0.0};
}

dynamics::Forces total_forces(const dynamics::State& s,
                              const guidance::AccelCmd& cmd,
                              bool engine_on,
                              const VehicleConfig& vehicle) {
    const double drag = drag_force(s, dynamics::altitude(s));
    const double v = dynamics::speed(s);

    double dfx = 0.0;
    double dfy = 0.0;
    double dfz = 0.0;
    if (v > 0.1) {
        dfx = -drag * s.vx / v;
        dfy = -drag * s.vy / v;
        dfz = -drag * s.vz / v;
    }

    constexpr double MAX_LAT_ACCEL = 30.0;

    double tfx = 0.0;
    double tfy = 0.0;
    double tfz = 0.0;
    const double a = std::sqrt(cmd.ax*cmd.ax + cmd.ay*cmd.ay + cmd.az*cmd.az);
    if (engine_on && a > 0.1) {
        tfx = vehicle.thrust * cmd.ax / a;
        tfy = vehicle.thrust * cmd.ay / a;
        tfz = vehicle.thrust * cmd.az / a;
    } else if (!engine_on && v > 10.0 && a > 0.001) {
        const double scale = vehicle.mass * std::min(a, MAX_LAT_ACCEL) / a;
        tfx = scale * cmd.ax;
        tfy = scale * cmd.ay;
        tfz = scale * cmd.az;
    }

    return {dfx + tfx, dfy + tfy, dfz + tfz + vehicle.mass * G};
}

SixDofLoads total_loads_6dof(const dynamics::SixDofState& s,
                             const guidance::AccelCmd& cmd,
                             bool engine_on,
                             const VehicleConfig& vehicle) {
    const dynamics::State translational = as_3dof(s);
    const double drag = drag_force(translational, dynamics::altitude(translational));
    const double v = dynamics::speed(translational);

    double dfx = 0.0;
    double dfy = 0.0;
    double dfz = 0.0;
    if (v > 0.1) {
        dfx = -drag * s.vx / v;
        dfy = -drag * s.vy / v;
        dfz = -drag * s.vz / v;
    }

    double bx = 0.0;
    double by = 0.0;
    double bz = 0.0;
    body_x_axis_ned(s, bx, by, bz);

    double tfx = 0.0;
    double tfy = 0.0;
    double tfz = 0.0;
    const double a = std::sqrt(cmd.ax*cmd.ax + cmd.ay*cmd.ay + cmd.az*cmd.az);
    if (engine_on) {
        tfx = vehicle.thrust * bx;
        tfy = vehicle.thrust * by;
        tfz = vehicle.thrust * bz;
    } else if (v > 10.0 && a > 0.001) {
        constexpr double MAX_LAT_ACCEL = 30.0;
        const double scale = vehicle.mass * std::min(a, MAX_LAT_ACCEL) / a;
        tfx = scale * cmd.ax;
        tfy = scale * cmd.ay;
        tfz = scale * cmd.az;
    }

    double dx = engine_on ? cmd.ax : s.vx;
    double dy = engine_on ? cmd.ay : s.vy;
    double dz = engine_on ? cmd.az : s.vz;
    if (std::sqrt(dx*dx + dy*dy + dz*dz) < 1.0e-6) {
        dx = s.vx;
        dy = s.vy;
        dz = s.vz;
    }
    normalize(dx, dy, dz);

    constexpr double ATT_KP = 80.0;
    constexpr double ATT_KD = 20.0;
    constexpr double ROLL_KP = 20.0;
    constexpr double MAX_MOMENT = 250.0;

    const double ey = bz*dx - bx*dz;
    const double ez = bx*dy - by*dx;
    const dynamics::Moments moments = {
        clamp_value(-ROLL_KP * s.roll - ATT_KD * s.p, MAX_MOMENT),
        clamp_value(ATT_KP * ey - ATT_KD * s.q, MAX_MOMENT),
        clamp_value(ATT_KP * ez - ATT_KD * s.r, MAX_MOMENT)
    };

    return {{dfx + tfx, dfy + tfy, dfz + tfz + vehicle.mass * G}, moments};
}

}
