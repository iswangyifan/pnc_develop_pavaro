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

void SafetyRelatedObstaclesConversion(
    const std::shared_ptr<perception_em_msgs::msg::EmObstacles>& msg_ptr,
    EmpncObstacles* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());

  proto_ptr->clear_perception_obstacle();
  for (const auto& msg_obj : msg_ptr->em_obstacle()) {
    auto proto_obj = proto_ptr->add_perception_obstacle();
    // PerceptionObstacleConversion(msg_obj,
    // proto_obj->mutable_perception_obstacle());
    PerceptionObstacleConversion(msg_obj, proto_obj);
  }

  if (msg_ptr->error_code() == 5001) {
    proto_ptr->set_error_code(pnc::ErrorCode::PREDICTION_HINT_VEHICLE_FOLLOW);
  } else {
    proto_ptr->set_error_code(pnc::ErrorCode::OK);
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
      break;
    case SafetyOutput::CAL_SAFETY_CONTROL_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CAL_SAFETY_CONTROL_ERROR);
      break;
    case SafetyOutput::CAL_SAFETY_MONITOR_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CAL_SAFETY_MONITOR_ERROR);
      break;
    case SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR);
      break;
    case SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR);
      break;
    case SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR);
      break;
    case SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
      break;
    case SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR);
      break;
    case SafetyOutput::CHECK_PLANNING_TRAJECTORY_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_PLANNING_TRAJECTORY_ERROR);
      break;
    case SafetyOutput::CHECK_OCC_PLANNING_TRAJECTORY_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_OCC_PLANNING_TRAJECTORY_ERROR);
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
    case SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED);
      break;
    case SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED);
      break;
    case SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR:
      msg->set_error_code(safety_msgs::msg::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
      break;

    default:
      break;
  }

  msg->set_decelerate(proto.decelerate());
  AERROR << proto.decelerate();
  msg->set_steering(proto.steering());
  msg->set_steering_rate(proto.steering_rate());
  msg->set_emergency_steering_required(proto.emergency_steering_required());

  msg->set_decelerate_isvalid(proto.decelerate_isvalid());
  msg->set_steering_isvalid(proto.steering_isvalid());

  msg->set_reserved_1(proto.reserved_1());
  msg->set_reserved_2(proto.reserved_2());
  msg->set_reserved_3(proto.reserved_3());
  msg->set_reserved_4(proto.reserved_4());
  msg->set_reserved_5(proto.reserved_5());

  // safety control debug
  msg->mutable_safety_control_debug()->set_target_obstacle_id(
      proto.safety_control_debug().target_obstacle_id());
  msg->mutable_safety_control_debug()->set_current_distance(
      proto.safety_control_debug().current_distance());
  msg->mutable_safety_control_debug()->set_warning_distance(
      proto.safety_control_debug().warning_distance());
  msg->mutable_safety_control_debug()->set_d_min(proto.safety_control_debug().d_min());
  msg->mutable_safety_control_debug()->set_ttc(proto.safety_control_debug().ttc());

  msg->mutable_safety_control_debug()->set_occ_x(proto.safety_control_debug().occ_x());
  msg->mutable_safety_control_debug()->set_occ_y(proto.safety_control_debug().occ_y());
  msg->mutable_safety_control_debug()->set_occ_warning_distance(
      proto.safety_control_debug().occ_warning_distance());
  msg->mutable_safety_control_debug()->set_occ_d_min(
      proto.safety_control_debug().occ_d_min());
  msg->mutable_safety_control_debug()->set_ttc(proto.safety_control_debug().ttc());

  msg->mutable_safety_control_debug()->set_reserved_1(
      proto.safety_control_debug().reserved_1());
  msg->mutable_safety_control_debug()->set_reserved_2(
      proto.safety_control_debug().reserved_2());
  msg->mutable_safety_control_debug()->set_reserved_3(
      proto.safety_control_debug().reserved_3());
  msg->mutable_safety_control_debug()->set_reserved_4(
      proto.safety_control_debug().reserved_4());
  msg->mutable_safety_control_debug()->set_reserved_5(
      proto.safety_control_debug().reserved_5());
  msg->mutable_safety_control_debug()->set_reserved_6(
      proto.safety_control_debug().reserved_6());
  msg->mutable_safety_control_debug()->set_reserved_7(
      proto.safety_control_debug().reserved_7());
  msg->mutable_safety_control_debug()->set_reserved_8(
      proto.safety_control_debug().reserved_8());
  msg->mutable_safety_control_debug()->set_reserved_9(
      proto.safety_control_debug().reserved_9());
  msg->mutable_safety_control_debug()->set_reserved_10(
      proto.safety_control_debug().reserved_10());

  msg->mutable_safety_control_debug()->set_aes_lon_distance_buffer(
      proto.safety_control_debug().aes_lon_distance_buffer());
  msg->mutable_safety_control_debug()->set_aes_lat_distance_buffer(
      proto.safety_control_debug().aes_lat_distance_buffer());
  msg->mutable_safety_control_debug()->set_aeb_lon_distance_buffer(
      proto.safety_control_debug().aeb_lon_distance_buffer());

  // AEB
  msg->mutable_safety_control_debug()->set_fcw_inhibit_mask(
      proto.safety_control_debug().fcw_inhibit_mask());
  msg->mutable_safety_control_debug()->set_aeb_inhibit_mask(
      proto.safety_control_debug().aeb_inhibit_mask());
  msg->mutable_safety_control_debug()->set_aeb_target_obstacle_id(
      proto.safety_control_debug().aeb_target_obstacle_id());
  msg->mutable_safety_control_debug()->set_aeb_current_distance(
      proto.safety_control_debug().aeb_current_distance());
  msg->mutable_safety_control_debug()->set_aeb_warning_distance(
      proto.safety_control_debug().aeb_warning_distance());
  msg->mutable_safety_control_debug()->set_fcw_cip(
      proto.safety_control_debug().fcw_cip());
  msg->mutable_safety_control_debug()->set_aeb_cip(
      proto.safety_control_debug().aeb_cip());

  // ltcp
  msg->mutable_safety_control_debug()->set_lat_risk_side(
      proto.safety_control_debug().lat_risk_side());

  // eAES
  msg->mutable_safety_control_debug()->set_aes_main_tar_id(
      proto.safety_control_debug().aes_main_tar_id());
  msg->mutable_safety_control_debug()->set_aes_main_tar_type(
      proto.safety_control_debug().aes_main_tar_type());
  msg->mutable_safety_control_debug()->set_aes_main_tar_scenetype(
      proto.safety_control_debug().aes_main_tar_scenetype());
  msg->mutable_safety_control_debug()->set_aes_main_tar_ttc(
      proto.safety_control_debug().aes_main_tar_ttc());
  msg->mutable_safety_control_debug()->set_aes_main_tar_posnx(
      proto.safety_control_debug().aes_main_tar_posnx());
  msg->mutable_safety_control_debug()->set_aes_main_tar_posny(
      proto.safety_control_debug().aes_main_tar_posny());
  msg->mutable_safety_control_debug()->set_aes_left_cond_bits(
      proto.safety_control_debug().aes_left_cond_bits());
  msg->mutable_safety_control_debug()->set_aes_right_cond_bits(
      proto.safety_control_debug().aes_right_cond_bits());
  msg->mutable_safety_control_debug()->set_aes_main_tar_overlap(
      proto.safety_control_debug().aes_main_tar_overlap());
  msg->mutable_safety_control_debug()->set_aes_latdistlimit_left(
      proto.safety_control_debug().aes_latdistlimit_left());
  msg->mutable_safety_control_debug()->set_aes_latdistlimit_right(
      proto.safety_control_debug().aes_latdistlimit_right());
  msg->mutable_safety_control_debug()->set_aes_plan_transtime(
      proto.safety_control_debug().aes_plan_transtime());
  msg->mutable_safety_control_debug()->set_aes_plan_latoffset(
      proto.safety_control_debug().aes_plan_latoffset());
  msg->mutable_safety_control_debug()->set_aes_plan_ttc(
      proto.safety_control_debug().aes_plan_ttc());
  msg->mutable_safety_control_debug()->set_aes_plan_leftavoid(
      proto.safety_control_debug().aes_plan_leftavoid());
  msg->mutable_safety_control_debug()->set_aes_plan_rightavoid(
      proto.safety_control_debug().aes_plan_rightavoid());
  msg->mutable_safety_control_debug()->set_aes_plan_direction(
      proto.safety_control_debug().aes_plan_direction());
  msg->mutable_safety_control_debug()->set_aes_plan_hostcurvrad(
      proto.safety_control_debug().aes_plan_hostcurvrad());
  msg->mutable_safety_control_debug()->set_aes_mm_featureactive(
      proto.safety_control_debug().aes_mm_featureactive());
  msg->mutable_safety_control_debug()->set_aes_innerstate(
      proto.safety_control_debug().aes_innerstate());
  msg->mutable_safety_control_debug()->set_aes_lat_dist_preview(
      proto.safety_control_debug().aes_lat_dist_preview());
  msg->mutable_safety_control_debug()->set_aes_hdg_preview(
      proto.safety_control_debug().aes_hdg_preview());
  msg->mutable_safety_control_debug()->set_aes_steer_complete(
      proto.safety_control_debug().aes_steer_complete());
  msg->mutable_safety_control_debug()->set_aes_control_active(
      proto.safety_control_debug().aes_control_active());
  msg->mutable_safety_control_debug()->set_aes_control_angle(
      proto.safety_control_debug().aes_control_angle());
  msg->mutable_safety_control_debug()->set_aes_arbi_state(
      proto.safety_control_debug().aes_arbi_state());
  // safety monitor debug
  // msg->safety_monitor_debug.vehicle_mass_estimated_timer =
  //     proto.safety_monitor_debug().vehicle_mass_estimated_timer();
  // msg->safety_monitor_debug.insufficient_braking_timer =
  //     proto.safety_monitor_debug().insufficient_braking_timer();
  // msg->safety_monitor_debug.high_speed_wiper_timer =
  //     proto.safety_monitor_debug().high_speed_wiper_timer();
  // msg->safety_monitor_debug.vehicle_slip_rate =
  //     proto.safety_monitor_debug().vehicle_slip_rate();
  // msg->safety_monitor_debug.cal_vehicle_lat_acceleration =
  //     proto.safety_monitor_debug().cal_vehicle_lat_acceleration();
  // msg->safety_monitor_debug.ltr = proto.safety_monitor_debug().ltr();
  // msg->safety_monitor_debug.vehicle_rollover_timer =
  //     proto.safety_monitor_debug().vehicle_rollover_timer();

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
void NnLanesConversion(
    const std::shared_ptr<perception_nn_msgs::msg::LaneLines>& msg_ptr,
    safety::NnLanes* const lanes_ptr) {
  if (!msg_ptr || !lanes_ptr) {
    AWARN << "NnLanesConversion: null pointer input";
    return;
  }

  lanes_ptr->timestamp_sec = msg_ptr->common_header().timestamp_sec();
  lanes_ptr->lanelines.clear();

  // Convert each NN lane line
  for (const auto& ros_laneline : msg_ptr->lanelines()) {
    safety::NnLaneLine lane_line;

    lane_line.id = ros_laneline.id();
    lane_line.laneline_type = 0;
    lane_line.confidence = 0.0;

    // Convert 3D points from the laneline
    // The ROS message structure has line3d[0].points
    if (!ros_laneline.line3d().empty()) {
      const auto& ros_line3d = ros_laneline.line3d(0);
      lane_line.laneline_type =
          static_cast<int>(ros_line3d.type().laneline_type());
      for (const auto& ros_pt : ros_line3d.points()) {
        safety::NnLanePoint point;
        point.x = ros_pt.x();
        point.y = ros_pt.y();
        point.z = ros_pt.z();
        lane_line.points.push_back(point);
      }
    }

    lane_line.valid = !lane_line.points.empty();
    if (lane_line.valid) {
      lane_line.confidence = 1.0;
    }
    lanes_ptr->lanelines.push_back(lane_line);
  }

  AINFO << "NnLanesConversion: converted " << lanes_ptr->lanelines.size()
        << " NN lanes";
}
}  // namespace pnc
}  // namespace deepway
