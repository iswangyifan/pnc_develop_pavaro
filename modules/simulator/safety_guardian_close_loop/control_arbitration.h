/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_CONTROL_ARBITRATION_H_
#define SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_CONTROL_ARBITRATION_H_

#include <algorithm>
#include <cmath>

#include "control_msgs/proto/Control.pb.h"

namespace deepway {
namespace simulator {

// Acceleration/deceleration requests are signed: the smaller value brakes
// harder. An active Guardian request must never weaken primary PNC braking.
inline bool ApplyStrongerLongitudinalBrake(
    const control_msgs::msg::Control& base, double guardian_decelerate,
    control_msgs::msg::Control* output) {
  if (output == nullptr || !std::isfinite(guardian_decelerate) ||
      guardian_decelerate > 0.0) {
    return false;
  }
  double selected = guardian_decelerate;
  if (base.has_acceleration() && std::isfinite(base.acceleration())) {
    selected = std::min(selected, base.acceleration());
  }
  if (base.decelerate_isvalid() && std::isfinite(base.decelerate())) {
    selected = std::min(selected, base.decelerate());
  }
  output->set_acceleration(selected);
  output->set_decelerate(selected);
  output->set_decelerate_isvalid(true);
  output->set_wheel_torque(0.0);
  output->set_wheel_torque_isvalid(false);
  output->set_emergency_brake_flag(true);
  return true;
}

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_CONTROL_ARBITRATION_H_
