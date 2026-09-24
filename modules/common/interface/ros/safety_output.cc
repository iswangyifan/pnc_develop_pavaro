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

  // zjc@20260817: Add steering angle step limit when safety control exit
  // risk_level: uint32 → proto enum RiskLevel
  proto->set_risk_level(SafetyOutput::NO_RISK);
  switch (msg->risk_level()) {
    case safety_msgs::msg::SafetyOutput::NO_RISK:
      proto->set_risk_level(SafetyOutput::NO_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::WARNING:
      proto->set_risk_level(SafetyOutput::WARNING);
      break;
    case safety_msgs::msg::SafetyOutput::IMMINENT_BRAKE:
      proto->set_risk_level(SafetyOutput::IMMINENT_BRAKE);
      break;
    case safety_msgs::msg::SafetyOutput::CRITICAL:
      proto->set_risk_level(SafetyOutput::CRITICAL);
      break;
    default:
      break;
  }

  // risk_type: uint32 → proto enum RiskType
  proto->set_risk_type(SafetyOutput::NO_RISK_TYPE);
  switch (msg->risk_type()) {
    case safety_msgs::msg::SafetyOutput::NO_RISK_TYPE:
      proto->set_risk_type(SafetyOutput::NO_RISK_TYPE);
      break;
    case safety_msgs::msg::SafetyOutput::LON_LEAD_VEHICLE_RISK:
      proto->set_risk_type(SafetyOutput::LON_LEAD_VEHICLE_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::LON_SOCIAL_VEHICLE_RISK:
      proto->set_risk_type(SafetyOutput::LON_SOCIAL_VEHICLE_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::LON_NOT_VEHICLE_RISK:
      proto->set_risk_type(SafetyOutput::LON_NOT_VEHICLE_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::LAT_VEHICLE_RISK:
      proto->set_risk_type(SafetyOutput::LAT_VEHICLE_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::LAT_NOT_VEHICLE_RISK:
      proto->set_risk_type(SafetyOutput::LAT_NOT_VEHICLE_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::TRAJECTORY_OVERLAP_RISK:
      proto->set_risk_type(SafetyOutput::TRAJECTORY_OVERLAP_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::LON_OCC_RISK:
      proto->set_risk_type(SafetyOutput::LON_OCC_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::INSUFFICIENT_BRAKING_CAPACITY:
      proto->set_risk_type(SafetyOutput::INSUFFICIENT_BRAKING_CAPACITY);
      break;
    case safety_msgs::msg::SafetyOutput::SLIPPERY_ROAD_RISK:
      proto->set_risk_type(SafetyOutput::SLIPPERY_ROAD_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::VEHICLE_ROLLOVER_RISK:
      proto->set_risk_type(SafetyOutput::VEHICLE_ROLLOVER_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::LON_LAT_RISK:
      proto->set_risk_type(SafetyOutput::LON_LAT_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::OCC_TRAJECTORY_OVERLAP_RISK:
      proto->set_risk_type(SafetyOutput::OCC_TRAJECTORY_OVERLAP_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::VEHICLE_DRIFTING_RISK:
      proto->set_risk_type(SafetyOutput::VEHICLE_DRIFTING_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::PLANNING_PLANNER_SWAY_ERROR:
      proto->set_risk_type(SafetyOutput::PLANNING_PLANNER_SWAY_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::PLANNING_PLANNER_CROSSLANE_ERROR:
      proto->set_risk_type(SafetyOutput::PLANNING_PLANNER_CROSSLANE_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::TRAJECTORY_DEVIATE_RISK:
      proto->set_risk_type(SafetyOutput::TRAJECTORY_DEVIATE_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::AES_LON_RISK:
      proto->set_risk_type(SafetyOutput::AES_LON_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::VEHICLE_HARD_STEERING_RISK:
      proto->set_risk_type(SafetyOutput::VEHICLE_HARD_STEERING_RISK);
      break;
    case safety_msgs::msg::SafetyOutput::RESERVE_1:
      proto->set_risk_type(SafetyOutput::RESERVE_1);
      break;
    case safety_msgs::msg::SafetyOutput::RESERVE_2:
      proto->set_risk_type(SafetyOutput::RESERVE_2);
      break;
    case safety_msgs::msg::SafetyOutput::RESERVE_3:
      proto->set_risk_type(SafetyOutput::RESERVE_3);
      break;
    default:
      break;
  }

  // error_code: uint32 → proto enum ErrorCodeType
  proto->set_error_code(SafetyOutput::NO_ERROR_CODE);
  switch (msg->error_code()) {
    case safety_msgs::msg::SafetyOutput::NO_ERROR_CODE:
      proto->set_error_code(SafetyOutput::NO_ERROR_CODE);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_INPUT_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_INPUT_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::UPDATE_VEHICLE_STATE_ERROR:
      proto->set_error_code(SafetyOutput::UPDATE_VEHICLE_STATE_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CAL_SAFETY_CONTROL_ERROR:
      proto->set_error_code(SafetyOutput::CAL_SAFETY_CONTROL_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CAL_SAFETY_MONITOR_ERROR:
      proto->set_error_code(SafetyOutput::CAL_SAFETY_MONITOR_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR:
      proto->set_error_code(SafetyOutput::NOT_RECEIVE_CONTROL_CMD_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR:
      proto->set_error_code(SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR:
      proto->set_error_code(SafetyOutput::PLANNED_TRAJECTORY_EMPTY_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR:
      proto->set_error_code(SafetyOutput::NOT_RECEIVE_VEHICLE_BODY_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR:
      proto->set_error_code(SafetyOutput::NOT_RECEIVE_LOCALIZATION_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR:
      proto->set_error_code(SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_PLANNING_TRAJECTORY_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_PLANNING_TRAJECTORY_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_OCC_PLANNING_TRAJECTORY_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_OCC_PLANNING_TRAJECTORY_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_VEHICLE_ROLLOVER_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_INSUFFICIENT_BRAKING_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_INSUFFICIENT_BRAKING_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED:
      proto->set_error_code(SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED:
      proto->set_error_code(SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_PLANNING_PLANNER_SWAY_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_PLANNING_PLANNER_SWAY_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_PLANNING_PLANNER_CROSSLANE_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_PLANNING_PLANNER_CROSSLANE_ERROR);
      break;
    case safety_msgs::msg::SafetyOutput::CHECK_PLANNING_DEVIATE_ERROR:
      proto->set_error_code(SafetyOutput::CHECK_PLANNING_DEVIATE_ERROR);
      break;
    default:
      break;
  }

  // 基础标量字段
  proto->set_emergency_brake_required(msg->emergency_brake_required());
  proto->set_emergency_steering_required(msg->emergency_steering_required());
  proto->set_decelerate(msg->decelerate());
  proto->set_decelerate_isvalid(msg->decelerate_isvalid());
  proto->set_steering(msg->steering());
  proto->set_steering_rate(msg->steering_rate());
  proto->set_steering_isvalid(msg->steering_isvalid());

  // TODO: 其他字段尚未转换

}

}  // namespace pnc
}  // namespace deepway