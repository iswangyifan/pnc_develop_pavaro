/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "math.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace pnc {

void QuaternionConversion(const common_msgs::msg::Quaternion& msg,
                          Quaternion* const proto) {
  proto->set_qx(msg.qx());
  proto->set_qy(msg.qy());
  proto->set_qz(msg.qz());
  proto->set_qw(msg.qw());
}

void LocalizationConversion(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg_ptr,
    Localization* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  Vector3DConversion(msg_ptr->local_localize_result().position(),
                     proto_ptr->mutable_position());
  Vector3DConversion(msg_ptr->local_localize_result().velocity_in_vehicle(),
                     proto_ptr->mutable_linear_velocity());
  Vector3DConversion(
      msg_ptr->local_localize_result().linear_acceleration_in_vehicle(),
      proto_ptr->mutable_linear_acceleration());
  Vector3DConversion(msg_ptr->local_localize_result().angular_velocity_in_vehicle(),
                     proto_ptr->mutable_angular_velocity());
  QuaternionConversion(msg_ptr->local_localize_result().rotation(),
                       proto_ptr->mutable_orientation());
  Vector3DConversion(msg_ptr->local_localize_result().euler_ypr(),
                     proto_ptr->mutable_eular_angles());
  switch (msg_ptr->local_localize_state()) {
    case localization_msgs::msg::LocalizeOutput::UNKNOWN_L:
      proto_ptr->set_local_state(LocalLocalizeState::UNKNOWN_L);
      break;
    case localization_msgs::msg::LocalizeOutput::WAIT_L:
      proto_ptr->set_local_state(LocalLocalizeState::WAIT_L);
      break;
    case localization_msgs::msg::LocalizeOutput::INITIALIZING_L:
      proto_ptr->set_local_state(LocalLocalizeState::INITIALIZING_L);
      break;
    case localization_msgs::msg::LocalizeOutput::TRACKING_L:
      proto_ptr->set_local_state(LocalLocalizeState::TRACKING_L);
      break;
    case localization_msgs::msg::LocalizeOutput::ERROR_L:
      proto_ptr->set_local_state(LocalLocalizeState::ERROR_L);
      break;
    default:
      proto_ptr->set_local_state(LocalLocalizeState::UNKNOWN_L);
  }

  // switch (msg_ptr->global_localize_state) {
  //   case localization_msgs::msg::LocalizeOutput::AHRS_NOT_READY_FOR_INIT:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_NOT_READY_FOR_INIT);
  //     break;
  //   case localization_msgs::msg::LocalizeOutput::AHRS_INITIALIZING:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_INITIALIZING);
  //     break;
  //   case localization_msgs::msg::LocalizeOutput::AHRS_WAIT_IMU:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_WAIT_IMU);
  //     break;
  //   case localization_msgs::msg::LocalizeOutput::AHRS_WAIT_VEHICLE_SPEED:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_WAIT_VEHICLE_SPEED);
  //     break;
  //   case localization_msgs::msg::LocalizeOutput::AHRS_WAIT_GPS:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_WAIT_GPS);
  //     break;

  //   case localization_msgs::msg::LocalizeOutput::AHRS_WAIT_GPS_FIX:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_WAIT_GPS_FIX);
  //     break;

  //   case localization_msgs::msg::LocalizeOutput::AHRS_SENSOR_READY:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_SENSOR_READY);
  //     break;

  //   case localization_msgs::msg::LocalizeOutput::AHRS_FUSE_GPS_POS_CONVERGED:
  //     proto_ptr->set_global_state(
  //         GlobalLocalizeState::AHRS_FUSE_GPS_POS_CONVERGED);
  //     break;

  //   case localization_msgs::msg::LocalizeOutput::AHRS_FUSE_MATCH_POS_CONVERGED:
  //     proto_ptr->set_global_state(
  //         GlobalLocalizeState::AHRS_FUSE_MATCH_POS_CONVERGED);
  //     break;
  //   case localization_msgs::msg::LocalizeOutput::
  //       AHRS_FUSE_MATCH_HEADING_CONVERGED:
  //     proto_ptr->set_global_state(
  //         GlobalLocalizeState::AHRS_FUSE_MATCH_HEADING_CONVERGED);
  //     break;
  //   case localization_msgs::msg::LocalizeOutput::AHRS_FUSE_ALL_GOOD:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_FUSE_ALL_GOOD);
  //     break;
  //   default:
  //     proto_ptr->set_global_state(GlobalLocalizeState::AHRS_NOT_READY_FOR_INIT);
  // }

  int global_loc_state = static_cast<int>(msg_ptr->global_localize_state());
  proto_ptr->set_raw_global_localize_state(global_loc_state);
  if (global_loc_state >= 1 && global_loc_state <= 8) {
    proto_ptr->set_global_state(GlobalLocalizeState::AHRS_INITIALIZING);
  } else if (global_loc_state == 9 || (global_loc_state >= 20 && global_loc_state <= 29)) {
    proto_ptr->set_global_state(GlobalLocalizeState::AHRS_WAIT_GPS);
  } else if (global_loc_state >= 10 && global_loc_state <= 19) {
    proto_ptr->set_global_state(GlobalLocalizeState::AHRS_FUSE_ALL_GOOD);
  } else {
    proto_ptr->set_global_state(GlobalLocalizeState::AHRS_NOT_READY_FOR_INIT);
  }

  proto_ptr->set_heading(msg_ptr->local_localize_result().euler_ypr().x());
  proto_ptr->mutable_gloal_localize()->set_x(msg_ptr->global_localize_result().global_level().mercator_x());
  proto_ptr->mutable_gloal_localize()->set_y(msg_ptr->global_localize_result().global_level().mercator_y());
  proto_ptr->mutable_gloal_localize()->set_z(msg_ptr->global_localize_result().global_level().mercator_z());
  proto_ptr->mutable_gloal_localize()->set_theta(NormalizeAngle(msg_ptr->global_localize_result().global_level().yaw() + M_PI_2));
  proto_ptr->set_latitude(msg_ptr->global_localize_result().global_level().latitude());
  proto_ptr->set_longitude(msg_ptr->global_localize_result().global_level().longitude());
  proto_ptr->set_link_id(std::to_string(msg_ptr->global_localize_result().road_level().link_id()));
  proto_ptr->set_lane_id(std::to_string(msg_ptr->global_localize_result().lane_level().lane_id()));
}

}  // namespace pnc
}  // namespace deepway
