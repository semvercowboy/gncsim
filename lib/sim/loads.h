#pragma once

#include "dynamics.h"
#include "guidance.h"
#include "scenario.h"

namespace sim {

struct SixDofLoads {
    dynamics::Forces forces;
    dynamics::Moments moments;
};

dynamics::State as_3dof(const dynamics::SixDofState& s);
dynamics::SixDofState as_6dof(const dynamics::State& s,
                              double roll,
                              double pitch,
                              double yaw);
dynamics::Forces total_forces(const dynamics::State& s,
                              const guidance::AccelCmd& cmd,
                              bool engine_on,
                              const VehicleConfig& vehicle);
SixDofLoads total_loads_6dof(const dynamics::SixDofState& s,
                             const guidance::AccelCmd& cmd,
                             bool engine_on,
                             const VehicleConfig& vehicle);

}
