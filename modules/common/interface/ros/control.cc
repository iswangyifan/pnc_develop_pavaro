/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

// msg 2 proto
void ControlConversion(const control_msgs::msg::Control& msg,
                       control::ControlCommand* const proto) {
  HeaderConversion(msg.common_header(), proto->mutable_header());
  proto->set_wheel_torque(msg.wheel_torque());
  proto->set_decelerate(msg.decelerate());
  proto->set_steering(msg.steering());
  proto->set_acceleration(msg.acceleration());
  proto->set_speed(msg.speed());
  proto->set_steering_rate(msg.steering_rate());
  proto->set_parking_brake(msg.parking_brake());
  proto->set_vehicle_mass(msg.vehicle_mass());

  proto->set_wheel_torque_isvalid(msg.wheel_torque_isvalid());
  proto->set_decelerate_isvalid(msg.decelerate_isvalid());
  proto->set_steering_isvalid(msg.steering_isvalid());
  proto->set_ebs_tmp_stop_req(msg.ebs_tmp_stop_req());
  proto->set_brake_prefill_req(msg.brake_prefill_req());

  switch (msg.parking_brake()) {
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
  switch (msg.gear_position()) {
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
  switch (msg.error_code()) {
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

  // 重量学习状态
  switch (msg.weight_learn_status()) {
    case control_msgs::msg::Control::LEARNING:
      proto->set_weight_learn_status(control::ControlCommand::LEARNING);
      break;
    case control_msgs::msg::Control::COMPLETE_LEARN:
      proto->set_weight_learn_status(control::ControlCommand::COMPLETE_LEARN);
      break;
    case control_msgs::msg::Control::FAILED:
      proto->set_weight_learn_status(control::ControlCommand::FAILED);
      break;
    default:
      proto->set_weight_learn_status(control::ControlCommand::WEIGHT_LEARN_NULL);
      break;
  }
}

// proto 2 msg
void ControlConversion(const control::ControlCommand& proto,
                       std::shared_ptr<control_msgs::msg::Control>& msg) {
  HeaderConversion(proto.header(), (msg->mutable_common_header()));
  msg->set_wheel_torque(proto.wheel_torque());
  msg->set_decelerate(proto.decelerate());
  msg->set_steering(proto.steering());
  msg->set_acceleration(proto.acceleration());
  msg->set_speed(proto.speed());
  msg->set_steering_rate(proto.steering_rate());
  msg->set_vehicle_mass(proto.vehicle_mass());

  msg->set_wheel_torque_isvalid(proto.wheel_torque_isvalid());
  msg->set_decelerate_isvalid(proto.decelerate_isvalid());
  msg->set_steering_isvalid(proto.steering_isvalid());
  msg->set_ebs_tmp_stop_req(proto.ebs_tmp_stop_req());
  msg->set_brake_prefill_req(proto.brake_prefill_req());

  msg->set_turn_signal(
      static_cast<uint8_t>(proto.vehicle_body_control().turn_signal()));

  msg->set_low_light(proto.vehicle_body_control().low_beam());
  msg->set_high_light(proto.vehicle_body_control().high_beam());
  msg->set_overtake_light(proto.vehicle_body_control().overtake_light());
  msg->set_front_fog_light(proto.vehicle_body_control().front_fog_light());
  msg->set_emergency_light(proto.vehicle_body_control().emergency_light());
  msg->set_horn_request(static_cast<uint8_t>(proto.vehicle_body_control().horn()));
  msg->set_wiper(static_cast<uint8_t>(proto.vehicle_body_control().wiper()));

  msg->set_standstill_brake(proto.vehicle_body_control().temporary_stop_request());
  msg->set_emergency_brake_flag(proto.emergency_brake_flag());

  switch (proto.vehicle_body_control().epb_request()) {
    case pnc::EpbRequest::APPLY:
      msg->set_parking_brake(1);
      break;
    case pnc::EpbRequest::RELEASE:
      msg->set_parking_brake(2);
      break;
    default:
      msg->set_parking_brake(0);
      break;
  }

  // gear
  switch (proto.gear()) {
    case GearPosition::GEAR_UNKNOWN:
      msg->set_gear_position(chassis_msgs::msg::ChassisInfo::GEAR_UNKNOWN);
      break;
    case GearPosition::GEAR_P:
      msg->set_gear_position(chassis_msgs::msg::ChassisInfo::GEAR_P);
      break;
    case GearPosition::GEAR_R:
      msg->set_gear_position(chassis_msgs::msg::ChassisInfo::GEAR_R);
      break;
    case GearPosition::GEAR_N:
      msg->set_gear_position(chassis_msgs::msg::ChassisInfo::GEAR_N);
      break;
    case GearPosition::GEAR_D:
      msg->set_gear_position(chassis_msgs::msg::ChassisInfo::GEAR_D);
      break;
    default:
      msg->set_gear_position(chassis_msgs::msg::ChassisInfo::GEAR_UNKNOWN);
      break;
  }

  if (proto.has_visualization_debug()) {
    DebugConversion(proto.visualization_debug(), msg->mutable_visualization_debug());
  }

  // debug info
  auto* debug = msg->mutable_debug();
  debug->set_relative_record_time(proto.debug().relative_record_time());
  debug->set_control_cycle_time(proto.debug().control_cycle_time());
  debug->set_control_node_cost_time(proto.debug().control_node_cost_time());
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
  auto* longitudinal_debug = debug->mutable_longitudinal_debug();
  longitudinal_debug->set_is_full_stop(
      proto.debug().longitudinal_debug().is_full_stop());
  longitudinal_debug->set_path_remain(
      proto.debug().longitudinal_debug().path_remain());
  longitudinal_debug->set_acc_after_path_remain(
      proto.debug().longitudinal_debug().acc_after_path_remain());
  longitudinal_debug->set_acc_after_clamp(
      proto.debug().longitudinal_debug().acc_after_clamp());
  longitudinal_debug->set_acc_kinematic(
      proto.debug().longitudinal_debug().acc_kinematic());
  longitudinal_debug->set_acc_kinematic_after_clamp(
      proto.debug().longitudinal_debug().acc_kinematic_after_clamp());
  longitudinal_debug->set_acc_after_phase_one(
      proto.debug().longitudinal_debug().acc_after_phase_one());
  longitudinal_debug->set_acc_after_phase_two(
      proto.debug().longitudinal_debug().acc_after_phase_two());
  longitudinal_debug->set_acc_after_phase_three(
      proto.debug().longitudinal_debug().acc_after_phase_three());
  longitudinal_debug->set_acc_after_min_fixed_value(
      proto.debug().longitudinal_debug().acc_after_min_fixed_value());
  longitudinal_debug->set_acc_after_limited_rate(
      proto.debug().longitudinal_debug().acc_after_limited_rate());
  longitudinal_debug->set_acc_after_low_pass_filter(
      proto.debug().longitudinal_debug().acc_after_low_pass_filter());
  longitudinal_debug->set_acc_after_mean_filter(
      proto.debug().longitudinal_debug().acc_after_mean_filter());
  longitudinal_debug->set_vehicle_mass(
      proto.debug().longitudinal_debug().vehicle_mass());
  longitudinal_debug->set_vehicle_pitch_angle(
      proto.debug().longitudinal_debug().vehicle_pitch_angle());
  longitudinal_debug->set_force_grade_resistance(
      proto.debug().longitudinal_debug().force_grade_resistance());
  longitudinal_debug->set_acc_after_slope_compensation(
      proto.debug().longitudinal_debug().acc_after_slope_compensation());
  longitudinal_debug->set_cost_time(
      proto.debug().longitudinal_debug().cost_time());
  // lateral debug
  auto* lateral_debug = debug->mutable_lateral_debug();
  lateral_debug->set_real_steer_wheel_angle(
      proto.debug().lateral_debug().real_steer_wheel_angle());
  lateral_debug->set_cost_time(
      proto.debug().lateral_debug().cost_time());
  lateral_debug->set_steering_offset(
      proto.debug().lateral_debug().steering_offset());
  lateral_debug->set_steer_angle_after_offset(
      proto.debug().lateral_debug().steer_angle_after_offset());
  lateral_debug->set_real_steer_wheel_angle_after_offset(
      proto.debug().lateral_debug().real_steer_wheel_angle_after_offset());
  lateral_debug->set_reserve_1(
      proto.debug().lateral_debug().steering_offset_two());
  // pre debug
  auto* pre_debug = debug->mutable_pre_debug();
  pre_debug->set_localization_x(
      proto.debug().pre_debug().localization_x());
  pre_debug->set_localization_y(
      proto.debug().pre_debug().localization_y());
  pre_debug->set_localization_heading(
      proto.debug().pre_debug().localization_heading());
  pre_debug->set_cost_time(proto.debug().pre_debug().cost_time());
  // post debug
  debug->mutable_post_debug()->set_is_estop(proto.debug().post_debug().is_estop());
  debug->mutable_post_debug()->set_cost_time(proto.debug().post_debug().cost_time());
  // mass debug
  auto* mass_identification_debug = debug->mutable_mass_identification_debug();
  mass_identification_debug->set_weight_mean_divide_raw(
      proto.debug().mass_identification_debug().weight_mean_divide_raw());
  mass_identification_debug->set_cost_time(
      proto.debug().mass_identification_debug().cost_time());
  mass_identification_debug->set_weight_mean_divide_fast(
      proto.debug().mass_identification_debug().weight_mean_divide_fast());
  mass_identification_debug->set_weight_mean_divide(
      proto.debug().mass_identification_debug().weight_mean_divide());
  mass_identification_debug->set_deque_size(
      proto.debug().mass_identification_debug().deque_size());
  mass_identification_debug->set_whole_force_mean_filter(
      proto.debug().mass_identification_debug().whole_force_mean_filter());
  mass_identification_debug->set_acceleration_x_mean_filter(
      proto.debug().mass_identification_debug().acceleration_x_mean_filter());

  // mpc sl debug
  TrajectoryPointConversion(proto.debug().mpc_sl_debug().matched_point(),
                            (debug->mutable_mpc_sl_debug()->mutable_matched_point()));
  TrajectoryPointConversion(
      proto.debug().mpc_sl_debug().matched_position_point(),
      (debug->mutable_mpc_sl_debug()->mutable_matched_position_point()));

  for (const auto trajectory :
       proto.debug().mpc_sl_debug().resample_trajectory()) {
    
    common_msgs::msg::TrajectoryPoint* point = debug->mutable_mpc_sl_debug()->add_resample_trajectory();
    TrajectoryPointConversion(trajectory, point);
    //msg->debug.mpc_sl_debug.resample_trajectory.emplace_back(point);
  }

  for (const auto trajectory :
       proto.debug().mpc_sl_debug().predicted_trajectory()) {
    common_msgs::msg::TrajectoryPoint* point = debug->mutable_mpc_sl_debug()->add_predicted_trajectory();
    TrajectoryPointConversion(trajectory, point);
    //msg->debug.mpc_sl_debug.predicted_trajectory.emplace_back(point);
  }
  auto* mpc_sl_debug = debug->mutable_mpc_sl_debug();
  mpc_sl_debug->set_matched_point_acc_after_low_pass(
      proto.debug().mpc_sl_debug().matched_point_acc_after_low_pass());
  mpc_sl_debug->set_matched_point_acc_after_mean(
      proto.debug().mpc_sl_debug().matched_point_acc_after_mean());
  mpc_sl_debug->set_matched_point_acc_after_limit(
      proto.debug().mpc_sl_debug().matched_point_acc_after_limit());

  mpc_sl_debug->set_mpc_s_error(
      proto.debug().mpc_sl_debug().mpc_s_error());
  mpc_sl_debug->set_mpc_l_error(
      proto.debug().mpc_sl_debug().mpc_l_error());
  mpc_sl_debug->set_s_matched( proto.debug().mpc_sl_debug().s_matched());
  mpc_sl_debug->set_s_dot_matched(
      proto.debug().mpc_sl_debug().s_dot_matched());
  mpc_sl_debug->set_speed_error(
      proto.debug().mpc_sl_debug().speed_error());
  mpc_sl_debug->set_heading_error(
      proto.debug().mpc_sl_debug().heading_error());

  mpc_sl_debug->set_jerk_reference(
      proto.debug().mpc_sl_debug().jerk_reference());
  mpc_sl_debug->set_lon_jerk( proto.debug().mpc_sl_debug().lon_jerk());
  mpc_sl_debug->set_jerk_error(
      proto.debug().mpc_sl_debug().jerk_error());
  mpc_sl_debug->set_lateral_error_rate(
      proto.debug().mpc_sl_debug().lateral_error_rate());
  mpc_sl_debug->set_lateral_acceleration(
      proto.debug().mpc_sl_debug().lateral_acceleration());
  mpc_sl_debug->set_lateral_jerk(
      proto.debug().mpc_sl_debug().lateral_jerk());

  mpc_sl_debug->set_cost_time( proto.debug().mpc_sl_debug().cost_time());

  mpc_sl_debug->set_acceleration(
      proto.debug().mpc_sl_debug().acceleration());
  mpc_sl_debug->set_steering( proto.debug().mpc_sl_debug().steering());

  mpc_sl_debug->set_lateral_error_average(
      proto.debug().mpc_sl_debug().lateral_error_average());
  mpc_sl_debug->set_heading_error_average(
      proto.debug().mpc_sl_debug().heading_error_average());
  mpc_sl_debug->set_station_error_average(
      proto.debug().mpc_sl_debug().station_error_average());
  mpc_sl_debug->set_speed_error_average(
      proto.debug().mpc_sl_debug().speed_error_average());

  mpc_sl_debug->set_slmpc_cost_time(
      proto.debug().mpc_sl_debug().slmpc_cost_time());
  mpc_sl_debug->set_cost_time( proto.debug().mpc_sl_debug().cost_time());
  mpc_sl_debug->set_iteration_number(
      proto.debug().mpc_sl_debug().iteration_number());
  mpc_sl_debug->set_solve_status(
      proto.debug().mpc_sl_debug().solve_status());

  mpc_sl_debug->set_state_cost_precept(
      proto.debug().mpc_sl_debug().state_cost_precept());
  mpc_sl_debug->set_control_cost_precept(
      proto.debug().mpc_sl_debug().control_cost_precept());
  mpc_sl_debug->set_control_rate_cost_precept(
      proto.debug().mpc_sl_debug().control_rate_cost_precept());
  mpc_sl_debug->set_cost_of_lateral(
      proto.debug().mpc_sl_debug().cost_of_lateral());
  mpc_sl_debug->set_cost_of_heading(
      proto.debug().mpc_sl_debug().cost_of_heading());
  mpc_sl_debug->set_cost_of_station(
      proto.debug().mpc_sl_debug().cost_of_station());
  mpc_sl_debug->set_cost_of_speed(
      proto.debug().mpc_sl_debug().cost_of_speed());

  mpc_sl_debug->set_reserve_1(
      proto.debug().mpc_sl_debug().steer_cost_precept());
  mpc_sl_debug->set_reserve_2(
      proto.debug().mpc_sl_debug().acceleration_cost_precept());
  mpc_sl_debug->set_reserve_3(
      proto.debug().mpc_sl_debug().yawrate_desired());

  // error code
  switch (proto.error_code()) {
    case ErrorCode::CONTROL_ERROR:
      msg->set_error_code(1000);
      break;
    case ErrorCode::CONTROL_INIT_ERROR:
      msg->set_error_code(1001);
      break;
    case ErrorCode::CONTROL_COMPUTE_ERROR:
      msg->set_error_code(1002);
      break;
    default:
      msg->set_error_code(0);
      break;
  }

  // 重量学习状态
  switch (proto.weight_learn_status()) {
    case control::ControlCommand::LEARNING:
      msg->set_weight_learn_status(control_msgs::msg::Control::LEARNING);
      break;
    case control::ControlCommand::COMPLETE_LEARN:
      msg->set_weight_learn_status(control_msgs::msg::Control::COMPLETE_LEARN);
      break;
    case control::ControlCommand::FAILED:
      msg->set_weight_learn_status(control_msgs::msg::Control::FAILED);
      break;
    default:
      msg->set_weight_learn_status(control_msgs::msg::Control::WEIGHT_LEARN_NULL);
      break;
  }
}

void ControlConversion(const std::shared_ptr<control_msgs::msg::Control>& msg_ptr,
                       control::ControlCommand* const proto) {
  HeaderConversion(msg_ptr->common_header(), proto->mutable_header());
  proto->set_wheel_torque(msg_ptr->wheel_torque());
  proto->set_decelerate(msg_ptr->decelerate());
  proto->set_steering(msg_ptr->steering());
  proto->set_acceleration(msg_ptr->acceleration());
  proto->set_speed(msg_ptr->speed());
  proto->set_steering_rate(msg_ptr->steering_rate());
  proto->set_parking_brake(msg_ptr->parking_brake());
  proto->set_vehicle_mass(msg_ptr->vehicle_mass());

  proto->set_wheel_torque_isvalid(msg_ptr->wheel_torque_isvalid());
  proto->set_decelerate_isvalid(msg_ptr->decelerate_isvalid());
  proto->set_steering_isvalid(msg_ptr->steering_isvalid());

  switch (msg_ptr->parking_brake()) {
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
  switch (msg_ptr->gear_position()) {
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
  switch (msg_ptr->error_code()) {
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

  // 重量学习状态
  switch (msg_ptr->weight_learn_status()) {
    case control_msgs::msg::Control::LEARNING:
      proto->set_weight_learn_status(control::ControlCommand::LEARNING);
      break;
    case control_msgs::msg::Control::COMPLETE_LEARN:
      proto->set_weight_learn_status(control::ControlCommand::COMPLETE_LEARN);
      break;
    case control_msgs::msg::Control::FAILED:
      proto->set_weight_learn_status(control::ControlCommand::FAILED);
      break;
    default:
      proto->set_weight_learn_status(control::ControlCommand::WEIGHT_LEARN_NULL);
      break;
  }

  // AES: 从 control debug 取方向盘零偏
  proto->mutable_debug()->mutable_lateral_debug()->set_steering_offset(
      msg_ptr->debug().lateral_debug().steering_offset());
}

}  // namespace pnc
}  // namespace deepway