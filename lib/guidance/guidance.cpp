#include "guidance.h"
#include <cmath>

namespace guidance {

AccelCmd proportional_nav(const nav::NavState& nav, const Target& tgt, double N) {
    double rx = tgt.x - nav.pos[0];
    double ry = tgt.y - nav.pos[1];
    double rz = tgt.z - nav.pos[2];
    double r  = std::sqrt(rx*rx + ry*ry + rz*rz);

    if (r < 1.0) return {0.0, 0.0, 0.0};

    double lx = rx/r, ly = ry/r, lz = rz/r;

    double vx = nav.vel[0] - tgt.vx;
    double vy = nav.vel[1] - tgt.vy;
    double vz = nav.vel[2] - tgt.vz;
    double v_mag = std::sqrt(vx*vx + vy*vy + vz*vz);
    if (v_mag < 0.1) return {0.0, 0.0, 0.0};

    double vhx = vx/v_mag, vhy = vy/v_mag, vhz = vz/v_mag;

    double Vc = lx*vx + ly*vy + lz*vz;

    // LOS angular rate: omega = (v x l_hat) / r
    double ox = (vy*lz - vz*ly) / r;
    double oy = (vz*lx - vx*lz) / r;
    double oz = (vx*ly - vy*lx) / r;

    // Commanded lateral acceleration: N * Vc * (omega x v_hat)
    return {
        N * Vc * (oy*vhz - oz*vhy),
        N * Vc * (oz*vhx - ox*vhz),
        N * Vc * (ox*vhy - oy*vhx)
    };
}

AccelCmd pursuit(const nav::NavState& nav, const Target& tgt, double thrust_accel) {
    double dx = tgt.x - nav.pos[0];
    double dy = tgt.y - nav.pos[1];
    double dz = tgt.z - nav.pos[2];
    double r  = std::sqrt(dx*dx + dy*dy + dz*dz);
    if (r < 1.0) return {0.0, 0.0, 0.0};
    return { thrust_accel*dx/r,
             thrust_accel*dy/r,
             thrust_accel*dz/r };
}

AccelCmd gravity_turn(const nav::NavState& nav, double thrust_accel) {
    double vx = nav.vel[0], vy = nav.vel[1], vz = nav.vel[2];
    double v  = std::sqrt(vx*vx + vy*vy + vz*vz);
    if (v < 0.1)
        return {0.0, 0.0, -thrust_accel};
    return { thrust_accel * vx/v,
             thrust_accel * vy/v,
             thrust_accel * vz/v };
}

}
