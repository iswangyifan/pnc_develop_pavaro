/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"

namespace deepway {
namespace pnc {

void BrakeInfoConversion(
    const chassis_msgs::msg::BrakeInfo::SharedPtr msg_ptr,
    BrakeInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  proto_ptr->set_deceleration_command(
      static_cast<double>(msg_ptr->deceleration_command));
  proto_ptr->set_deceleration_actual(
      static_cast<double>(msg_ptr->deceleration_actual));
  proto_ptr->set_pedal_command(static_cast<double>(msg_ptr->pedal_command));
  proto_ptr->set_pedal_actual(static_cast<double>(msg_ptr->pedal_actual));
  proto_ptr->set_ebs_override(static_cast<bool>(msg_ptr->ebs_override));
  proto_ptr->set_epb_override(static_cast<bool>(msg_ptr->epb_override));
  proto_ptr->set_ebs_fault(static_cast<bool>(msg_ptr->ebs_fault));
  proto_ptr->set_epb_fault(static_cast<bool>(msg_ptr->epb_fault));
  proto_ptr->set_epb_status(
      static_cast<BrakeInfo_EpbStatus>(msg_ptr->epb_status));
}

void ThrottleInfoConversion(
    const chassis_msgs::msg::ThrottleInfo::SharedPtr msg_ptr,
    ThrottleInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  proto_ptr->set_pedal_output(static_cast<double>(msg_ptr->pedal_output));
  proto_ptr->set_pedal_command(static_cast<double>(msg_ptr->pedal_command));
  proto_ptr->set_motor_torque_vaild(
      static_cast<bool>(msg_ptr->motor_torque_vaild));
  proto_ptr->set_motor_torque_command(
      static_cast<double>(msg_ptr->motor_torque_command));
  proto_ptr->set_motor_torque_actual(
      static_cast<double>(msg_ptr->motor_torque_actual));
  proto_ptr->set_throttle_override(
      static_cast<bool>(msg_ptr->throttle_override));
  proto_ptr->set_throttle_fault(static_cast<bool>(msg_ptr->throttle_fault));
  proto_ptr->set_motor_speed(static_cast<double>(msg_ptr->motor_speed));
  proto_ptr->set_veh_max_drv_tq(static_cast<double>(msg_ptr->veh_max_drv_tq));
}

void SteerInfoConversion(
    const chassis_msgs::msg::SteerInfo::SharedPtr msg_ptr,
    SteerInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  proto_ptr->set_steer_angle_isvalid(
      static_cast<bool>(msg_ptr->steer_angle_isvalid));
  proto_ptr->set_steer_angle_command(
      static_cast<double>(msg_ptr->steer_angle_command));
  proto_ptr->set_steer_angle_actual(
      static_cast<double>(msg_ptr->steer_angle_actual));
  proto_ptr->set_steer_angle_speed_isvalid(
      static_cast<bool>(msg_ptr->steer_angle_speed_isvalid));
  proto_ptr->set_steer_angle_speed(
      static_cast<double>(msg_ptr->steer_angle_speed));
  proto_ptr->set_steer_torque(static_cast<double>(msg_ptr->steer_torque));
  proto_ptr->set_steer_override(static_cast<bool>(msg_ptr->steer_override));
  proto_ptr->set_steer_fault(static_cast<bool>(msg_ptr->steer_fault));
}

void VehicleSpeedInfoConversion(
    const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg_ptr,
    VehicleSpeedInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  proto_ptr->set_isvalid(static_cast<bool>(msg_ptr->isvalid));
  proto_ptr->set_speed(static_cast<double>(msg_ptr->speed));
  proto_ptr->set_acceleration(static_cast<double>(msg_ptr->acceleration));
  proto_ptr->set_direction(static_cast<Direction>(msg_ptr->direction));
}

void VehicleBodyInfoConversion(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg_ptr,
    VehicleBodyInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  proto_ptr->set_vehicle_mass(static_cast<double>(msg_ptr->vehicle_mass));
  proto_ptr->set_is_trailer_jointed(
      static_cast<bool>(msg_ptr->is_trailer_jointed));
}

void GearBoxInfoConversion(
    const chassis_msgs::msg::GearBoxInfo::SharedPtr msg_ptr,
    GearBoxInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->header, proto_ptr->mutable_header());
  proto_ptr->set_gearbox_command(
      static_cast<GearPosition>(msg_ptr->gearbox_command));
  proto_ptr->set_gearbox_actual(
      static_cast<GearPosition>(msg_ptr->gearbox_actual));
  proto_ptr->set_gearbox_fault(static_cast<bool>(msg_ptr->gearbox_fault));
}

}  // namespace pnc
}  // namespace deepway