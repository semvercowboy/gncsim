#pragma once
#include "dynamics.h"

namespace dynamics {

class DynamicsPropagationChecks {
 public:
  DynamicsPropagationChecks() : pass_count_(0), fail_count_(0) {}

  bool check_zero_dt_is_identity();
  bool check_constant_velocity_under_zero_force();

  int passes() const { return pass_count_; }
  int failures() const { return fail_count_; }

 private:
  int pass_count_;
  int fail_count_;
};

class GuidanceLawSmokeChecks {
 public:
  GuidanceLawSmokeChecks() = default;
  bool check_pursuit_command_points_at_target();
};

}
