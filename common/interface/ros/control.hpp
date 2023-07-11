/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/common.hpp"
#include "control.pb.h"
#include "control_msgs/msg/control.hpp"

namespace deepway {
namespace pnc {

// msg 2 proto
void ControlConversion(const control_msgs::msg::Control::SharedPtr msg,
                       deepway::control::ControlCommand* const proto) {
  HeaderConversion(msg->header, proto->mutable_header());
  proto->set_wheel_torque(msg->wheel_torque);
  proto->set_decelerate(msg->decelerate);
  proto->set_steering(msg->steering);
  proto->set_acceleration(msg->acceleration);
  proto->set_speed(msg->speed);
  proto->set_steering_rate(msg->steering_rate);
  proto->set_parking_brake(msg->parking_brak);
  proto->set_emergency_light(msg->emergency_light);
  proto->set_vehicle_mass(msg->vehicle_mass);

  // gear
  switch (msg->gear_position) {
    case 0:
      proto->set_gear(deepway::pnc::GearPosition::NEUTRAL);
      break;
    case 1:
      proto->set_gear(deepway::pnc::GearPosition::DRIVE);
      break;
    case 2:
      proto->set_gear(deepway::pnc::GearPosition::REVERSE);
      break;
    case 3:
      proto->set_gear(deepway::pnc::GearPosition::PARKING);
      break;
    case 4:
      proto->set_gear(deepway::pnc::GearPosition::LOW);
      break;
    case 5:
      proto->set_gear(deepway::pnc::GearPosition::INVALID);
      break;
    default:
      proto->set_gear(deepway::pnc::GearPosition::NONE);
      break;
  }

  switch (msg->turn_signal) {
    case 1:
      proto->set_turn_signal(deepway::pnc::TurnSignal::TURN_LEFT);
      break;
    case 2:
      proto->set_turn_signal(deepway::pnc::TurnSignal::TURN_RIGHT);
      break;
    default:
      proto->set_turn_signal(deepway::pnc::TurnSignal::TURN_NONE);
      break;
  }

  // debug info, error code
  switch (msg->error_code) {
    case 1000:
      proto->set_error_code(deepway::pnc::ErrorCode::CONTROL_ERROR);
      break;
    case 1001:
      proto->set_error_code(deepway::pnc::ErrorCode::CONTROL_INIT_ERROR);
      break;
    case 1002:
      proto->set_error_code(deepway::pnc::ErrorCode::CONTROL_COMPUTE_ERROR);
      break;
    default:
      proto->set_error_code(deepway::pnc::ErrorCode::OK);
      break;
  }
}

// proto 2 msg
void ControlConversion(const deepway::control::ControlCommand& proto,
                       control_msgs::msg::Control* const msg) {
  HeaderConversion(proto.header(), &(msg->header));
  msg->wheel_torque = proto.wheel_torque();
  msg->decelerate = proto.decelerate();
  msg->steering = proto.steering();
  msg->acceleration = proto.acceleration();
  msg->speed = proto.speed();
  msg->steering_rate = proto.steering_rate();
  msg->parking_brak = proto.parking_brake();
  msg->emergency_light = proto.emergency_light();
  msg->vehicle_mass = proto.vehicle_mass();

  // gear
  switch (proto.gear()) {
    case deepway::pnc::GearPosition::NEUTRAL:
      msg->gear_position = 0;
      break;
    case deepway::pnc::GearPosition::DRIVE:
      msg->gear_position = 1;
      break;
    case deepway::pnc::GearPosition::REVERSE:
      msg->gear_position = 2;
      break;
    case deepway::pnc::GearPosition::PARKING:
      msg->gear_position = 3;
      break;
    case deepway::pnc::GearPosition::LOW:
      msg->gear_position = 4;
      break;
    case deepway::pnc::GearPosition::INVALID:
      msg->gear_position = 5;
      break;
    default:
      msg->gear_position = 6;
      break;
  }

  switch (proto.turn_signal()) {
    case deepway::pnc::TurnSignal::TURN_LEFT:
      msg->turn_signal = 1;
      break;
    case deepway::pnc::TurnSignal::TURN_RIGHT:
      msg->turn_signal = 2;
      break;
    default:
      msg->turn_signal = 0;
      break;
  }

  // debug info
  for (size_t i = 0; i < proto.debug().mpc_debug().resample_trajectory_size();
       i++) {
    common_msgs::msg::TrajectoryPoint point;
    TrajectoryPointConversion(
        proto.debug().mpc_debug().resample_trajectory()[i], &point);
    msg->debug.mpc_debug.mpc_resample_trajectory[i] = point;
  }

  for (size_t i = 0; i < proto.debug().mpc_debug().predicted_trajectory_size();
       i++) {
    common_msgs::msg::TrajectoryPoint point;
    TrajectoryPointConversion(
        proto.debug().mpc_debug().predicted_trajectory()[i], &point);
    msg->debug.mpc_debug.mpc_predicted_trajectory[i] = point;
  }

  TrajectoryPointConversion(proto.debug().mpc_debug().matched_point(),
                            &(msg->debug.mpc_debug.matched_point));

  for (size_t i = 0; i < proto.debug().mpc_debug().matrix_q_updated_size();
       i++) {
    msg->debug.mpc_debug.matrix_q_updated[i] =
        proto.debug().mpc_debug().matrix_q_updated()[i];
  }

  for (size_t i = 0; i < proto.debug().mpc_debug().matrix_r_updated_size();
       i++) {
    msg->debug.mpc_debug.matrix_r_updated[i] =
        proto.debug().mpc_debug().matrix_r_updated()[i];
  }

  for (size_t i = 0; i < proto.debug().mpc_debug().matrix_state_size(); i++) {
    msg->debug.mpc_debug.matrix_state[i] =
        proto.debug().mpc_debug().matrix_state()[i];
  }

  msg->debug.mpc_debug.calculated_cost_time =
      proto.debug().mpc_debug().calculated_cost_time();
  msg->debug.mpc_debug.acceleration = proto.debug().mpc_debug().acceleration();
  msg->debug.mpc_debug.steering = proto.debug().mpc_debug().steering();
  msg->debug.mpc_debug.jerk = proto.debug().mpc_debug().jerk();
  msg->debug.mpc_debug.steer_angle_rate =
      proto.debug().mpc_debug().steer_angle_rate();

  msg->debug.longitudinal_debug.is_full_stop =
      proto.debug().longitudinal_debug().is_full_stop();
  msg->debug.longitudinal_debug.path_remain =
      proto.debug().longitudinal_debug().path_remain();
  msg->debug.longitudinal_debug.vehicle_mass =
      proto.debug().longitudinal_debug().vehicle_mass();

  msg->debug.lateral_debug.real_steer_wheel_angle =
      proto.debug().lateral_debug().real_steer_wheel_angle();

  msg->debug.pre_debug.test = proto.debug().pre_debug().test();

  msg->debug.post_debug.test = proto.debug().post_debug().test();

  // error code
  switch (proto.error_code()) {
    case deepway::pnc::ErrorCode::CONTROL_ERROR:
      msg->error_code = 1000;
      break;
    case deepway::pnc::ErrorCode::CONTROL_INIT_ERROR:
      msg->error_code = 1001;
      break;
    case deepway::pnc::ErrorCode::CONTROL_COMPUTE_ERROR:
      msg->error_code = 1002;
      break;
    default:
      msg->error_code = 0;
      break;
  }
}

}  // namespace pnc
}  // namespace deepway