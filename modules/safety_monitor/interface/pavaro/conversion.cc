/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/pavaro/conversion.h"

namespace deepway {
namespace pnc {

void ReferenceLinesConversion(
    const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg,
    safety::ReferenceLines* const reference_lines_ptr) {
  reference_lines_ptr->timestamp = msg->common_header().timestamp_sec();
  reference_lines_ptr->reference_lines.clear();
  for (const auto& line : msg->reference_lines()) {
    deepway::safety::ReferenceLine reference_line;
    reference_line.id = line.id();
    for (const auto& point : line.reference_points()) {
      Point2D pt;
      pt.set_x(point.x());
      pt.set_y(point.y());
      reference_line.reference_points.push_back(pt);
    }
    reference_line.length = line.length();
    for (const auto& point : line.overlape_points()) {
      Point2D pt;
      pt.set_x(point.x());
      pt.set_y(point.y());
      reference_line.overlape_points.push_back(pt);
    }
    reference_line.type = line.type();
    reference_line.turn_signal = line.turn_signal();
    reference_line.turn_point.set_x(line.turn_point().x());
    reference_line.turn_point.set_y(line.turn_point().y());
    reference_line.turn_theta = line.turn_theta();
    reference_lines_ptr->reference_lines.push_back(reference_line);
  }
}

void SafetyOutputConversion(
    const SafetyOutput& proto,
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg) {
  HeaderConversion(proto.header(), msg->mutable_common_header());

  // AINFO << "****************proto.risk_level: "  << proto.risk_level();
  // AINFO << "****************msg11111->risk_level: "  << msg->risk_level;
  switch (proto.risk_level()) {
    case SafetyOutput::NO_RISK:
      msg->set_risk_level(safety_msgs::msg::SafetyOutput::NO_RISK);
      break;
    case SafetyOutput::WARNING:
      msg->set_risk_level(safety_msgs::msg::SafetyOutput::WARNING);
      break;
    case SafetyOutput::IMMINENT_BRAKE:
      msg->set_risk_level(safety_msgs::msg::SafetyOutput::IMMINENT_BRAKE);
      break;
    case SafetyOutput::CRITICAL:
      msg->set_risk_level(safety_msgs::msg::SafetyOutput::CRITICAL);
      break;
    default:
      break;
  }

  // AINFO << "****************msg->risk_level: "  << msg->risk_level;

  switch (proto.risk_type()) {
    case SafetyOutput::NO_RISK_TYPE:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::NO_RISK_TYPE);
      break;
    case SafetyOutput::LON_LEAD_VEHICLE_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::LON_LEAD_VEHICLE_RISK);
      break;
    case SafetyOutput::LON_SOCIAL_VEHICLE_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::LON_SOCIAL_VEHICLE_RISK);
    case SafetyOutput::LON_NOT_VEHICLE_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::LON_NOT_VEHICLE_RISK);
      break;
    case SafetyOutput::LAT_VEHICLE_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::LAT_VEHICLE_RISK);
      break;
    case SafetyOutput::LAT_NOT_VEHICLE_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::LAT_NOT_VEHICLE_RISK);
      break;
    case SafetyOutput::TRAJECTORY_OVERLAP_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::TRAJECTORY_OVERLAP_RISK);
      break;
    case SafetyOutput::LON_OCC_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::LON_OCC_RISK);
      break;
    case SafetyOutput::INSUFFICIENT_BRAKING_CAPACITY:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::INSUFFICIENT_BRAKING_CAPACITY);
      break;
    case SafetyOutput::SLIPPERY_ROAD_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::SLIPPERY_ROAD_RISK);
      break;

    case SafetyOutput::VEHICLE_ROLLOVER_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::VEHICLE_ROLLOVER_RISK);
      break;
    case SafetyOutput::LON_LAT_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::LON_LAT_RISK);
      break;
    case SafetyOutput::OCC_TRAJECTORY_OVERLAP_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::OCC_TRAJECTORY_OVERLAP_RISK);
      break;
    case SafetyOutput::VEHICLE_DRIFTING_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::VEHICLE_DRIFTING_RISK);
      break;
    case SafetyOutput::PLANNING_PLANNER_SWAY_ERROR:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR);
      break;
    case SafetyOutput::PLANNING_PLANNER_CROSSLANE_ERROR:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::PLANNING_PLANNER_CROSSLANE_ERROR);
      break;
    case SafetyOutput::TRAJECTORY_DEVIATE_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::TRAJECTORY_DEVIATE_RISK);
      break;
    case SafetyOutput::AES_LON_RISK:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::AES_LON_RISK);
      break;
    case SafetyOutput::VEHICLE_HARD_STEERING_RISK:
      msg->set_risk_type(
          safety_msgs::msg::SafetyOutput::VEHICLE_HARD_STEERING_RISK);
      break;
    case SafetyOutput::RESERVE_1:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::RESERVE_1);
      break;
    case SafetyOutput::RESERVE_2:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::RESERVE_2);
      break;
    case SafetyOutput::RESERVE_3:
      msg->set_risk_type(safety_msgs::msg::SafetyOutput::RESERVE_3);
      break;
    default:
      break;
  }

  switch (proto.error_code()) {
    case SafetyOutput::NO_ERROR_CODE:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NO_ERROR_CODE);
      break;
    case SafetyOutput::CHECK_INPUT_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_INPUT_ERROR);
      break;
    case SafetyOutput::UPDATE_VEHICLE_STATE_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::UPDATE_VEHICLE_STATE_ERROR);
    case SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR);
      break;
    case SafetyOutput::CAL_SAFETY_MONITOR_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CAL_SAFETY_MONITOR_ERROR);
      break;
    case SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
      break;
    case SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR);
      break;

      // case SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR:
      //   msg->set_error_code(safety_msgs::msg::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR);
      //   break;

    case SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR);
      break;

    case SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
      break;

    case SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR);
      break;

    case SafetyOutput::CHECK_INSUFFICIENT_BRAKING_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_INSUFFICIENT_BRAKING_ERROR);
      break;

    case SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR);
      break;

    case SafetyOutput::CHECK_PLANNING_PLANNER_SWAY_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_PLANNING_PLANNER_SWAY_ERROR);
      break;
      
    case SafetyOutput::CHECK_PLANNING_PLANNER_CROSSLANE_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_PLANNING_PLANNER_CROSSLANE_ERROR);
      break;
      
    case SafetyOutput::CHECK_PLANNING_DEVIATE_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_PLANNING_DEVIATE_ERROR);
      break;

      //     case SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR:
      // msg->set_error_code(safety_msgs::msg::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR); break;

      //     case SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR:
      // msg->set_error_code(safety_msgs::msg::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR); break;

    default:
      break;
  }

  msg->set_decelerate(proto.decelerate());
  msg->set_steering(proto.steering());
  msg->set_steering_rate(proto.steering_rate());

  msg->set_decelerate_isvalid(proto.decelerate_isvalid());
  msg->set_steering_isvalid(proto.steering_isvalid());

  msg->set_reserved_1(proto.reserved_1());
  msg->set_reserved_2(proto.reserved_2());
  msg->set_reserved_3(proto.reserved_3());
  msg->set_reserved_4(proto.reserved_4());
  msg->set_reserved_5(proto.reserved_5());

  // safety control debug
  // msg->safety_control_debug.target_obstacle_id =
  //     proto.safety_control_debug().target_obstacle_id();
  // msg->safety_control_debug.current_distance =
  //     proto.safety_control_debug().current_distance();
  // msg->safety_control_debug.warning_distance =
  //     proto.safety_control_debug().warning_distance();
  // msg->safety_control_debug.d_min = proto.safety_control_debug().d_min();
  // msg->safety_control_debug.ttc = proto.safety_control_debug().ttc();

  // safety monitor debug
  msg->mutable_safety_monitor_debug()->set_vehicle_mass_estimated_timer(
      proto.safety_monitor_debug().vehicle_mass_estimated_timer());
  msg->mutable_safety_monitor_debug()->set_insufficient_braking_timer(
      proto.safety_monitor_debug().insufficient_braking_timer());
  msg->mutable_safety_monitor_debug()->set_high_speed_wiper_timer(
      proto.safety_monitor_debug().high_speed_wiper_timer());
  msg->mutable_safety_monitor_debug()->set_vehicle_slip_rate(
      proto.safety_monitor_debug().vehicle_slip_rate());
  msg->mutable_safety_monitor_debug()->set_cal_vehicle_lat_acceleration(
      proto.safety_monitor_debug().cal_vehicle_lat_acceleration());
  msg->mutable_safety_monitor_debug()->set_ltr( proto.safety_monitor_debug().ltr());
  msg->mutable_safety_monitor_debug()->set_vehicle_rollover_timer(
      proto.safety_monitor_debug().vehicle_rollover_timer());

  msg->mutable_safety_monitor_debug()->set_is_overlap(
      proto.safety_monitor_debug().is_overlap());
  msg->mutable_safety_monitor_debug()->set_is_overlap_occ(
      proto.safety_monitor_debug().is_overlap_occ());

  msg->mutable_safety_monitor_debug()->set_is_overlap_occ_timer(
      proto.safety_monitor_debug().is_overlap_occ_timer());

  msg->mutable_safety_monitor_debug()->set_is_sway(
      proto.safety_monitor_debug().is_sway());
  msg->mutable_safety_monitor_debug()->set_is_sway_warn(
      proto.safety_monitor_debug().is_sway_warn());
  msg->mutable_safety_monitor_debug()->set_is_sway_brake(
      proto.safety_monitor_debug().is_sway_brake());
  msg->mutable_safety_monitor_debug()->set_sway_count(
      proto.safety_monitor_debug().sway_count());
  msg->mutable_safety_monitor_debug()->set_sway_state(
      proto.safety_monitor_debug().sway_state());
  msg->mutable_safety_monitor_debug()->set_sway_steer_angle_deg(
      proto.safety_monitor_debug().sway_steer_angle_deg());

  msg->mutable_safety_monitor_debug()->set_front_left_slip_rate(
      proto.safety_monitor_debug().front_left_slip_rate());
  msg->mutable_safety_monitor_debug()->set_front_right_slip_rate(
      proto.safety_monitor_debug().front_right_slip_rate());
  msg->mutable_safety_monitor_debug()->set_rear_left_slip_rate(
      proto.safety_monitor_debug().rear_left_slip_rate());
  msg->mutable_safety_monitor_debug()->set_rear_right_slip_rate(
      proto.safety_monitor_debug().rear_right_slip_rate());
  msg->mutable_safety_monitor_debug()->set_front_left_slip_rate_timer(
      proto.safety_monitor_debug().front_left_slip_rate_timer());
  msg->mutable_safety_monitor_debug()->set_front_right_slip_rate_timer(
      proto.safety_monitor_debug().front_right_slip_rate_timer());
  msg->mutable_safety_monitor_debug()->set_rear_left_slip_rate_timer(
      proto.safety_monitor_debug().rear_left_slip_rate_timer());
  msg->mutable_safety_monitor_debug()->set_rear_right_slip_rate_timer(
      proto.safety_monitor_debug().rear_right_slip_rate_timer());

  msg->mutable_safety_monitor_debug()->set_reserved_1(
      proto.safety_monitor_debug().reserved_1());
  msg->mutable_safety_monitor_debug()->set_reserved_2(
      proto.safety_monitor_debug().reserved_2());
  msg->mutable_safety_monitor_debug()->set_reserved_3(
      proto.safety_monitor_debug().reserved_3());
  msg->mutable_safety_monitor_debug()->set_reserved_4(
      proto.safety_monitor_debug().reserved_4());
  msg->mutable_safety_monitor_debug()->set_reserved_5(
      proto.safety_monitor_debug().reserved_5());

  //
  msg->set_emergency_brake_required(proto.emergency_brake_required());

  msg->set_turn_signal(
      static_cast<uint8_t>(proto.vehicle_body_control().turn_signal()));

  // switch (proto.vehicle_body_control().beam_lamp()) {
  //   case BeamLampType::BEAM_LOW:
  //     msg->low_light = true;
  //     break;
  //   case BeamLampType::BEAM_HIGH:
  //     msg->high_light = true;
  //     break;
  //   case BeamLampType::BEAM_FLASH:
  //     msg->overtake_light = true;
  //     break;
  //   default:
  //     break;
  // }

  msg->set_horn_request(proto.vehicle_body_control().horn());
  msg->set_emergency_light(proto.vehicle_body_control().emergency_light());

  switch (proto.vehicle_body_control().epb_request()) {
    case EpbRequest::APPLY:
      msg->set_parking_brake(1);
      break;
    case EpbRequest::RELEASE:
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
}

}  // namespace pnc
}  // namespace deepway
