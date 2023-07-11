/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_LOCALIZATION_H_
#define COMMON_INTERFACE_ROS_LOCALIZATION_H_

#include "common/interface/ros/common.hpp"
#include "localization.pb.h"
#include "localization_msgs/msg/localize_output.hpp"

namespace deepway {
namespace pnc {

void QuaternionConversion(const common_msgs::msg::Quaternion& msg,
                          pnc::Quaternion* const proto) {
  proto->set_qx(static_cast<double>(msg.qx));
  proto->set_qy(static_cast<double>(msg.qy));
  proto->set_qz(static_cast<double>(msg.qz));
  proto->set_qw(static_cast<double>(msg.qw));
}

void LocalizationConversion(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg_ptr,
    deepway::pnc::Localization* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  Point3DConversion(msg_ptr->local_localize_result.position,
                    proto_ptr->mutable_position());
  Point3DConversion(msg_ptr->local_localize_result.velocity_in_vehicle,
                    proto_ptr->mutable_linear_velocity());
  Point3DConversion(
      msg_ptr->local_localize_result.linear_acceleration_in_vehicle,
      proto_ptr->mutable_linear_acceleration());
  Point3DConversion(msg_ptr->local_localize_result.angular_velocity_in_vehicle,
                    proto_ptr->mutable_angular_velocity());
  QuaternionConversion(msg_ptr->local_localize_result.rotation,
                       proto_ptr->mutable_orientation());
  Point3DConversion(msg_ptr->local_localize_result.euler_ypr,
                    proto_ptr->mutable_eular_angles());
  proto_ptr->set_state(
      static_cast<LocalizeState>(msg_ptr->local_localize_state));
}



}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_INTERFACE_ROS_LOCALIZATION_H_