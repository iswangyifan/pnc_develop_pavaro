/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

// msg 2 proto
void ControlConversion(const control_msgs::msg::Control::SharedPtr msg,
                       control::ControlCommand* const proto) {
  HeaderConversion(msg->common_header, proto->mutable_header());
  proto->set_wheel_torque(msg->wheel_torque);
  proto->set_decelerate(msg->decelerate);
  proto->set_steering(msg->steering);
  proto->set_acceleration(msg->acceleration);
  proto->set_speed(msg->speed);
  proto->set_steering_rate(msg->steering_rate);
  proto->set_vehicle_mass(msg->vehicle_mass);

  proto->set_wheel_torque_isvalid(msg->wheel_torque_isvalid);
  proto->set_decelerate_isvalid(msg->decelerate_isvalid);
  proto->set_steering_isvalid(msg->steering_isvalid);

  switch (msg->parking_brake) {
    case 1:
      proto->set_parking_brake(pnc::EpbRequest::APPLY);
      break;
    case 2:
      proto->set_parking_brake(pnc::EpbRequest::RELEASE);
      break;
    default:
      proto->set_parking_brake(pnc::EpbRequest::INVALID);
      break;
  }

  // gear
  switch (msg->gear_position) {
    case chassis_msgs::msg::ChassisInfo::GEAR_UNKNOWN:
      proto->set_gear(GearPosition::GEAR_UNKNOWN);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_P:
      proto->set_gear(GearPosition::GEAR_P);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_R:
      proto->set_gear(GearPosition::GEAR_R);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_N:
      proto->set_gear(GearPosition::GEAR_N);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_D:
      proto->set_gear(GearPosition::GEAR_D);
      break;
    default:
      proto->set_gear(GearPosition::GEAR_UNKNOWN);
      break;
  }

  // debug info, error code
  switch (msg->error_code) {
    case 1000:
      proto->set_error_code(ErrorCode::CONTROL_ERROR);
      break;
    case 1001:
      proto->set_error_code(ErrorCode::CONTROL_INIT_ERROR);
      break;
    case 1002:
      proto->set_error_code(ErrorCode::CONTROL_COMPUTE_ERROR);
      break;
    default:
      proto->set_error_code(ErrorCode::OK);
      break;
  }
}

// proto 2 msg
void ControlConversion(const control::ControlCommand& proto,
                       control_msgs::msg::Control* const msg) {
  HeaderConversion(proto.header(), &(msg->common_header));
  msg->wheel_torque = proto.wheel_torque();
  msg->decelerate = proto.decelerate();
  msg->steering = proto.steering();
  msg->acceleration = proto.acceleration();
  msg->speed = proto.speed();
  msg->steering_rate = proto.steering_rate();
  msg->vehicle_mass = proto.vehicle_mass();

  msg->wheel_torque_isvalid = proto.wheel_torque_isvalid();
  msg->decelerate_isvalid = proto.decelerate_isvalid();
  msg->steering_isvalid = proto.steering_isvalid();

  msg->turn_signal =
      static_cast<uint8_t>(proto.vehicle_body_control().turn_signal());

  switch (proto.vehicle_body_control().beam_lamp()) {
    case pnc::BeamLampType::BEAM_LOW:
      msg->low_light = true;
      break;
    case pnc::BeamLampType::BEAM_HIGH:
      msg->high_light = true;
      break;
    case pnc::BeamLampType::BEAM_FLASH:
      msg->overtake_light = true;
      break;
    default:
      break;
  }

  msg->horn_request = proto.vehicle_body_control().horn();
  msg->emergency_light = proto.vehicle_body_control().emergency_light();
  msg->standstill_brake = proto.vehicle_body_control().temporary_stop_request();

  msg->emergency_brake_flag = proto.emergency_brake_flag();

  switch (proto.vehicle_body_control().epb_request()) {
    case pnc::EpbRequest::APPLY:
      msg->parking_brake = 1;
      break;
    case pnc::EpbRequest::RELEASE:
      msg->parking_brake = 2;
      break;
    default:
      msg->parking_brake = 0;
      break;
  }

  // gear
  switch (proto.gear()) {
    case GearPosition::GEAR_UNKNOWN:
      msg->gear_position = chassis_msgs::msg::ChassisInfo::GEAR_UNKNOWN;
      break;
    case GearPosition::GEAR_P:
      msg->gear_position = chassis_msgs::msg::ChassisInfo::GEAR_P;
      break;
    case GearPosition::GEAR_R:
      msg->gear_position = chassis_msgs::msg::ChassisInfo::GEAR_R;
      break;
    case GearPosition::GEAR_N:
      msg->gear_position = chassis_msgs::msg::ChassisInfo::GEAR_N;
      break;
    case GearPosition::GEAR_D:
      msg->gear_position = chassis_msgs::msg::ChassisInfo::GEAR_D;
      break;
    default:
      msg->gear_position = chassis_msgs::msg::ChassisInfo::GEAR_UNKNOWN;
      break;
  }

  if (proto.has_visualization_debug()) {
    DebugConversion(proto.visualization_debug(), &(msg->visualization_debug));
  }

  // debug info
  msg->debug.relative_record_time = proto.debug().relative_record_time();
  msg->debug.control_cycle_time = proto.debug().control_cycle_time();
  msg->debug.control_node_cost_time = proto.debug().control_node_cost_time();
  // mpc debug
  //   for (const auto trajectory :
  //        proto.debug().mpc_debug().resample_trajectory()) {
  //     common_msgs::msg::TrajectoryPoint point;
  //     TrajectoryPointConversion(trajectory, &point);
  //     msg->debug.mpc_debug.mpc_resample_trajectory.emplace_back(point);
  //   }

  //   for (const auto trajectory :
  //        proto.debug().mpc_debug().predicted_trajectory()) {
  //     common_msgs::msg::TrajectoryPoint point;
  //     TrajectoryPointConversion(trajectory, &point);
  //     msg->debug.mpc_debug.mpc_predicted_trajectory.emplace_back(point);
  //   }

  //   TrajectoryPointConversion(proto.debug().mpc_debug().matched_point(),
  //                             &(msg->debug.mpc_debug.matched_point));

  //   TrajectoryPointConversion(proto.debug().longitudinal_debug().preview_point(),
  //                             &(msg->debug.longitudinal_debug.preview_point));

  //   msg->debug.mpc_debug.mpc_cost_time =
  //       proto.debug().mpc_debug().mpc_cost_time();
  //   msg->debug.mpc_debug.acceleration =
  //   proto.debug().mpc_debug().acceleration(); msg->debug.mpc_debug.steering =
  //   proto.debug().mpc_debug().steering();
  //   msg->debug.mpc_debug.iteration_number =
  //       proto.debug().mpc_debug().iteration_number();
  //   msg->debug.mpc_debug.solve_status =
  //   proto.debug().mpc_debug().solve_status(); msg->debug.mpc_debug.cost_time
  //   = proto.debug().mpc_debug().cost_time();
  //   msg->debug.mpc_debug.state_cost_precept =
  //       proto.debug().mpc_debug().state_cost_precept();
  //   msg->debug.mpc_debug.control_cost_precept =
  //       proto.debug().mpc_debug().control_cost_precept();
  //   msg->debug.mpc_debug.control_rate_cost_precept =
  //       proto.debug().mpc_debug().control_rate_cost_precept();
  //   msg->debug.mpc_debug.cost_of_state_x =
  //       proto.debug().mpc_debug().cost_of_state_x();
  //   msg->debug.mpc_debug.cost_of_state_y =
  //       proto.debug().mpc_debug().cost_of_state_y();
  //   msg->debug.mpc_debug.cost_of_state_v =
  //       proto.debug().mpc_debug().cost_of_state_v();
  //   msg->debug.mpc_debug.cost_of_state_phi =
  //       proto.debug().mpc_debug().cost_of_state_phi();

  //   msg->debug.mpc_debug.mpc_s_error =
  //   proto.debug().mpc_debug().mpc_s_error(); msg->debug.mpc_debug.mpc_l_error
  //   = proto.debug().mpc_debug().mpc_l_error();
  // longitudinal debug
  msg->debug.longitudinal_debug.is_full_stop =
      proto.debug().longitudinal_debug().is_full_stop();
  msg->debug.longitudinal_debug.path_remain =
      proto.debug().longitudinal_debug().path_remain();
  msg->debug.longitudinal_debug.acc_after_path_remain =
      proto.debug().longitudinal_debug().acc_after_path_remain();
  msg->debug.longitudinal_debug.acc_after_clamp =
      proto.debug().longitudinal_debug().acc_after_clamp();
  msg->debug.longitudinal_debug.acc_kinematic =
      proto.debug().longitudinal_debug().acc_kinematic();
  msg->debug.longitudinal_debug.acc_kinematic_after_clamp =
      proto.debug().longitudinal_debug().acc_kinematic_after_clamp();
  msg->debug.longitudinal_debug.acc_after_phase_one =
      proto.debug().longitudinal_debug().acc_after_phase_one();
  msg->debug.longitudinal_debug.acc_after_phase_two =
      proto.debug().longitudinal_debug().acc_after_phase_two();
  msg->debug.longitudinal_debug.acc_after_phase_three =
      proto.debug().longitudinal_debug().acc_after_phase_three();
  msg->debug.longitudinal_debug.acc_after_min_fixed_value =
      proto.debug().longitudinal_debug().acc_after_min_fixed_value();
  msg->debug.longitudinal_debug.acc_after_limited_rate =
      proto.debug().longitudinal_debug().acc_after_limited_rate();
  msg->debug.longitudinal_debug.acc_after_low_pass_filter =
      proto.debug().longitudinal_debug().acc_after_low_pass_filter();
  msg->debug.longitudinal_debug.acc_after_mean_filter =
      proto.debug().longitudinal_debug().acc_after_mean_filter();
  msg->debug.longitudinal_debug.vehicle_mass =
      proto.debug().longitudinal_debug().vehicle_mass();
  msg->debug.longitudinal_debug.vehicle_pitch_angle =
      proto.debug().longitudinal_debug().vehicle_pitch_angle();
  msg->debug.longitudinal_debug.force_grade_resistance =
      proto.debug().longitudinal_debug().force_grade_resistance();
  msg->debug.longitudinal_debug.acc_after_slope_compensation =
      proto.debug().longitudinal_debug().acc_after_slope_compensation();
  msg->debug.longitudinal_debug.cost_time =
      proto.debug().longitudinal_debug().cost_time();
  // lateral debug
  msg->debug.lateral_debug.real_steer_wheel_angle =
      proto.debug().lateral_debug().real_steer_wheel_angle();
  msg->debug.lateral_debug.cost_time =
      proto.debug().lateral_debug().cost_time();
  msg->debug.lateral_debug.steering_offset =
      proto.debug().lateral_debug().steering_offset();
  msg->debug.lateral_debug.steer_angle_after_offset =
      proto.debug().lateral_debug().steer_angle_after_offset();
  msg->debug.lateral_debug.real_steer_wheel_angle_after_offset =
      proto.debug().lateral_debug().real_steer_wheel_angle_after_offset();
  msg->debug.lateral_debug.reserve_1 =
      proto.debug().lateral_debug().steering_offset_two();
  // pre debug
  msg->debug.pre_debug.localization_x =
      proto.debug().pre_debug().localization_x();
  msg->debug.pre_debug.localization_y =
      proto.debug().pre_debug().localization_y();
  msg->debug.pre_debug.localization_heading =
      proto.debug().pre_debug().localization_heading();
  msg->debug.pre_debug.cost_time = proto.debug().pre_debug().cost_time();
  // post debug
  msg->debug.post_debug.is_estop = proto.debug().post_debug().is_estop();
  msg->debug.post_debug.cost_time = proto.debug().post_debug().cost_time();
  // mass debug
  msg->debug.mass_identification_debug.weight_mean_divide_raw =
      proto.debug().mass_identification_debug().weight_mean_divide_raw();
  msg->debug.mass_identification_debug.cost_time =
      proto.debug().mass_identification_debug().cost_time();
  msg->debug.mass_identification_debug.weight_mean_divide_fast =
      proto.debug().mass_identification_debug().weight_mean_divide_fast();
  msg->debug.mass_identification_debug.weight_mean_divide =
      proto.debug().mass_identification_debug().weight_mean_divide();
  msg->debug.mass_identification_debug.deque_size =
      proto.debug().mass_identification_debug().deque_size();
  msg->debug.mass_identification_debug.whole_force_mean_filter =
      proto.debug().mass_identification_debug().whole_force_mean_filter();
  msg->debug.mass_identification_debug.acceleration_x_mean_filter =
      proto.debug().mass_identification_debug().acceleration_x_mean_filter();

  // mpc sl debug
  TrajectoryPointConversion(proto.debug().mpc_sl_debug().matched_point(),
                            &(msg->debug.mpc_sl_debug.matched_point));
  TrajectoryPointConversion(
      proto.debug().mpc_sl_debug().matched_position_point(),
      &(msg->debug.mpc_sl_debug.matched_position_point));

  for (const auto trajectory :
       proto.debug().mpc_sl_debug().resample_trajectory()) {
    common_msgs::msg::TrajectoryPoint point;
    TrajectoryPointConversion(trajectory, &point);
    msg->debug.mpc_sl_debug.resample_trajectory.emplace_back(point);
  }

  for (const auto trajectory :
       proto.debug().mpc_sl_debug().predicted_trajectory()) {
    common_msgs::msg::TrajectoryPoint point;
    TrajectoryPointConversion(trajectory, &point);
    msg->debug.mpc_sl_debug.predicted_trajectory.emplace_back(point);
  }

  msg->debug.mpc_sl_debug.matched_point_acc_after_low_pass =
      proto.debug().mpc_sl_debug().matched_point_acc_after_low_pass();
  msg->debug.mpc_sl_debug.matched_point_acc_after_mean =
      proto.debug().mpc_sl_debug().matched_point_acc_after_mean();
  msg->debug.mpc_sl_debug.matched_point_acc_after_limit =
      proto.debug().mpc_sl_debug().matched_point_acc_after_limit();

  msg->debug.mpc_sl_debug.mpc_s_error =
      proto.debug().mpc_sl_debug().mpc_s_error();
  msg->debug.mpc_sl_debug.mpc_l_error =
      proto.debug().mpc_sl_debug().mpc_l_error();
  msg->debug.mpc_sl_debug.s_matched = proto.debug().mpc_sl_debug().s_matched();
  msg->debug.mpc_sl_debug.s_dot_matched =
      proto.debug().mpc_sl_debug().s_dot_matched();
  msg->debug.mpc_sl_debug.speed_error =
      proto.debug().mpc_sl_debug().speed_error();
  msg->debug.mpc_sl_debug.heading_error =
      proto.debug().mpc_sl_debug().heading_error();

  msg->debug.mpc_sl_debug.jerk_reference =
      proto.debug().mpc_sl_debug().jerk_reference();
  msg->debug.mpc_sl_debug.lon_jerk = proto.debug().mpc_sl_debug().lon_jerk();
  msg->debug.mpc_sl_debug.jerk_error =
      proto.debug().mpc_sl_debug().jerk_error();
  msg->debug.mpc_sl_debug.lateral_error_rate =
      proto.debug().mpc_sl_debug().lateral_error_rate();
  msg->debug.mpc_sl_debug.lateral_acceleration =
      proto.debug().mpc_sl_debug().lateral_acceleration();
  msg->debug.mpc_sl_debug.lateral_jerk =
      proto.debug().mpc_sl_debug().lateral_jerk();

  msg->debug.mpc_sl_debug.cost_time = proto.debug().mpc_sl_debug().cost_time();

  msg->debug.mpc_sl_debug.acceleration =
      proto.debug().mpc_sl_debug().acceleration();
  msg->debug.mpc_sl_debug.steering = proto.debug().mpc_sl_debug().steering();

  msg->debug.mpc_sl_debug.lateral_error_average =
      proto.debug().mpc_sl_debug().lateral_error_average();
  msg->debug.mpc_sl_debug.heading_error_average =
      proto.debug().mpc_sl_debug().heading_error_average();
  msg->debug.mpc_sl_debug.station_error_average =
      proto.debug().mpc_sl_debug().station_error_average();
  msg->debug.mpc_sl_debug.speed_error_average =
      proto.debug().mpc_sl_debug().speed_error_average();

  msg->debug.mpc_sl_debug.slmpc_cost_time =
      proto.debug().mpc_sl_debug().slmpc_cost_time();
  msg->debug.mpc_sl_debug.cost_time = proto.debug().mpc_sl_debug().cost_time();
  msg->debug.mpc_sl_debug.iteration_number =
      proto.debug().mpc_sl_debug().iteration_number();
  msg->debug.mpc_sl_debug.solve_status =
      proto.debug().mpc_sl_debug().solve_status();

  msg->debug.mpc_sl_debug.state_cost_precept =
      proto.debug().mpc_sl_debug().state_cost_precept();
  msg->debug.mpc_sl_debug.control_cost_precept =
      proto.debug().mpc_sl_debug().control_cost_precept();
  msg->debug.mpc_sl_debug.control_rate_cost_precept =
      proto.debug().mpc_sl_debug().control_rate_cost_precept();
  msg->debug.mpc_sl_debug.cost_of_lateral =
      proto.debug().mpc_sl_debug().cost_of_lateral();
  msg->debug.mpc_sl_debug.cost_of_heading =
      proto.debug().mpc_sl_debug().cost_of_heading();
  msg->debug.mpc_sl_debug.cost_of_station =
      proto.debug().mpc_sl_debug().cost_of_station();
  msg->debug.mpc_sl_debug.cost_of_speed =
      proto.debug().mpc_sl_debug().cost_of_speed();

  msg->debug.mpc_sl_debug.reserve_1 =
      proto.debug().mpc_sl_debug().steer_cost_precept();
  msg->debug.mpc_sl_debug.reserve_2 =
      proto.debug().mpc_sl_debug().acceleration_cost_precept();
  // msg->debug.mpc_sl_debug.yawrate_real =
  //     proto.debug().mpc_sl_debug().yawrate_real();
  msg->debug.mpc_sl_debug.reserve_3 =
      proto.debug().mpc_sl_debug().yawrate_desired();

  // error code
  switch (proto.error_code()) {
    case ErrorCode::CONTROL_ERROR:
      msg->error_code = 1000;
      break;
    case ErrorCode::CONTROL_INIT_ERROR:
      msg->error_code = 1001;
      break;
    case ErrorCode::CONTROL_COMPUTE_ERROR:
      msg->error_code = 1002;
      break;
    default:
      msg->error_code = 0;
      break;
  }
}

void ControlConversion(const control_msgs::msg::Control& msg,
                       control::ControlCommand* const proto) {
  HeaderConversion(msg.common_header, proto->mutable_header());
  proto->set_wheel_torque(msg.wheel_torque);
  proto->set_decelerate(msg.decelerate);
  proto->set_steering(msg.steering);
  proto->set_acceleration(msg.acceleration);
  proto->set_speed(msg.speed);
  proto->set_steering_rate(msg.steering_rate);
  proto->set_vehicle_mass(msg.vehicle_mass);

  proto->set_wheel_torque_isvalid(msg.wheel_torque_isvalid);
  proto->set_decelerate_isvalid(msg.decelerate_isvalid);
  proto->set_steering_isvalid(msg.steering_isvalid);

  switch (msg.parking_brake) {
    case 1:
      proto->set_parking_brake(pnc::EpbRequest::APPLY);
      break;
    case 2:
      proto->set_parking_brake(pnc::EpbRequest::RELEASE);
      break;
    default:
      proto->set_parking_brake(pnc::EpbRequest::INVALID);
      break;
  }

  // gear
  switch (msg.gear_position) {
    case chassis_msgs::msg::ChassisInfo::GEAR_UNKNOWN:
      proto->set_gear(GearPosition::GEAR_UNKNOWN);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_P:
      proto->set_gear(GearPosition::GEAR_P);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_R:
      proto->set_gear(GearPosition::GEAR_R);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_N:
      proto->set_gear(GearPosition::GEAR_N);
      break;
    case chassis_msgs::msg::ChassisInfo::GEAR_D:
      proto->set_gear(GearPosition::GEAR_D);
      break;
    default:
      proto->set_gear(GearPosition::GEAR_UNKNOWN);
      break;
  }

  // debug info, error code
  switch (msg.error_code) {
    case 1000:
      proto->set_error_code(ErrorCode::CONTROL_ERROR);
      break;
    case 1001:
      proto->set_error_code(ErrorCode::CONTROL_INIT_ERROR);
      break;
    case 1002:
      proto->set_error_code(ErrorCode::CONTROL_COMPUTE_ERROR);
      break;
    default:
      proto->set_error_code(ErrorCode::OK);
      break;
  }
}

}  // namespace pnc
}  // namespace deepway