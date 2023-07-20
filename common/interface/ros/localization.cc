/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"

namespace deepway {
namespace pnc {

void QuaternionConversion(const common_msgs::msg::Quaternion& msg,
                          Quaternion* const proto) {
  proto->set_qx(msg.qx);
  proto->set_qy(msg.qy);
  proto->set_qz(msg.qz);
  proto->set_qw(msg.qw);
}

void LocalizationConversion(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg_ptr,
    Localization* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  Vector3DConversion(msg_ptr->local_localize_result.position,
                     proto_ptr->mutable_position());
  Vector3DConversion(msg_ptr->local_localize_result.velocity_in_vehicle,
                     proto_ptr->mutable_linear_velocity());
  Vector3DConversion(
      msg_ptr->local_localize_result.linear_acceleration_in_vehicle,
      proto_ptr->mutable_linear_acceleration());
  Vector3DConversion(msg_ptr->local_localize_result.angular_velocity_in_vehicle,
                     proto_ptr->mutable_angular_velocity());
  QuaternionConversion(msg_ptr->local_localize_result.rotation,
                       proto_ptr->mutable_orientation());
  Vector3DConversion(msg_ptr->local_localize_result.euler_ypr,
                     proto_ptr->mutable_eular_angles());
  proto_ptr->set_state(
      static_cast<LocalizeState>(msg_ptr->local_localize_state));
}

}  // namespace pnc
}  // namespace deepway