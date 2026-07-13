/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"

namespace deepway {
namespace pnc {

void SafetyOutputConversion(
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg,
    SafetyOutput* const proto) {
  if (msg == nullptr || proto == nullptr) {
    return;
  }

  HeaderConversion(msg->common_header(), proto->mutable_header());
  proto->set_emergency_steering_required(
      msg->emergency_steering_required());
}

}  // namespace pnc
}  // namespace deepway