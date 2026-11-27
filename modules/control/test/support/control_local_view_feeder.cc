/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "support/control_local_view_feeder.h"

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "common/interface/ros/conversion.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"

namespace deepway {
namespace control {
namespace test {

ControlLocalViewFeeder::ControlLocalViewFeeder() {
  local_view_.chassis_info = std::make_shared<pnc::ChassisInfo>();
  local_view_.localization = std::make_shared<pnc::Localization>();
  local_view_.trajectory = std::make_shared<planning::ADCTrajectory>();
  local_view_.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  local_view_.hnp_status = std::make_shared<pnc::HNPStatus>();
  local_view_.safety_control = std::make_shared<pnc::SafetyOutput>();
  local_view_.safety_guardian =
      std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
}

bool ControlLocalViewFeeder::Feed(const std::string& topic,
                                  const std::string& payload) {
  if (topic == "/localization/output") {
    auto msg = Parse<localization_msgs::msg::LocalizeOutput>(payload);
    if (!msg) return false;
    pnc::LocalizationConversion(msg, local_view_.localization.get());
  } else if (topic == "/data_interface/chassis/chassis_info") {
    auto msg = Parse<chassis_msgs::msg::ChassisInfo>(payload);
    if (!msg) return false;
    pnc::BrakeInfoConversion(
        msg, local_view_.chassis_info->mutable_brake_info());
    pnc::GearBoxInfoConversion(
        msg, local_view_.chassis_info->mutable_gear_info());
    pnc::SteerInfoConversion(
        msg, local_view_.chassis_info->mutable_steer_info());
    pnc::ThrottleInfoConversion(
        msg, local_view_.chassis_info->mutable_throttle_info());
    pnc::VehicleSpeedInfoConversion(
        msg, local_view_.chassis_info->mutable_vehicle_speed_info());
  } else if (topic == "/data_interface/chassis/vehicle_body") {
    auto msg = Parse<chassis_msgs::msg::VehicleBodyInfo>(payload);
    if (!msg) return false;
    pnc::VehicleBodyInfoConversion(
        msg, local_view_.chassis_info->mutable_vehicle_body_info());
    pnc::HNPStatusConversion(msg, local_view_.hnp_status.get());
  } else if (topic == "/pnc/planning") {
    auto msg = Parse<planning_msgs::msg::Planning>(payload);
    if (!msg) return false;
    pnc::PlanningConversion(msg, local_view_.trajectory.get());
  } else if (topic == "/pnc/safety_control") {
    auto msg = Parse<safety_msgs::msg::SafetyOutput>(payload);
    if (!msg) return false;
    pnc::SafetyOutputConversion(msg, local_view_.safety_control.get());
  } else if (topic == "/pnc/safety_guardian") {
    auto msg =
        Parse<safety_guardian_msgs::msg::SafetyGuardian>(payload);
    if (!msg) return false;
    *local_view_.safety_guardian = *msg;
  } else {
    return false;
  }
  return true;
}

}  // namespace test
}  // namespace control
}  // namespace deepway
