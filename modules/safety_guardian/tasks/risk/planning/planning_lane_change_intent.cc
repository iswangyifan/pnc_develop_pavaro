/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_lane_change_intent.h"

namespace deepway {
namespace safety_guardian {
namespace {

// LaneChangeStatus.status
constexpr uint32_t kLaneChangePrepare = 2;
constexpr uint32_t kLaneChangeActive = 3;
// StageType::EMERGENCY_PULL_OVER_LANE_CHANGE
constexpr uint32_t kEmergencyPullOverLaneChangeStage = 20;
constexpr uint32_t kTurnSignalLeft = 1;
constexpr uint32_t kTurnSignalRight = 2;

}  // namespace

bool IsLaneChangeIntent(const PrimaryPlanningBehavior& planning) {
  if (planning.lane_change_status == kLaneChangePrepare ||
      planning.lane_change_status == kLaneChangeActive) {
    return true;
  }
  return planning.stage_type == kEmergencyPullOverLaneChangeStage;
}

bool IsExclusiveTurnSignalActive(const Frame& frame) {
  const auto& chassis = frame.input_snapshot().chassis_snapshot;
  if (chassis.has_vehicle_body_info()) {
    const auto& body = chassis.vehicle_body_info();
    const bool left = body.left_turn_signal();
    const bool right = body.right_turn_signal();
    if (left != right) {
      return true;
    }
  }
  if (!frame.primary_driver_model().HasPlanningBehavior()) {
    return false;
  }
  const uint32_t signal = frame.primary_driver_model().Planning().turn_signal;
  return signal == kTurnSignalLeft || signal == kTurnSignalRight;
}

bool ResolveLaneChangeIntentActive(const Frame& frame,
                                   bool suppress_on_lane_change,
                                   bool suppress_on_turn_signal) {
  if (suppress_on_lane_change &&
      frame.primary_driver_model().HasPlanningBehavior() &&
      IsLaneChangeIntent(frame.primary_driver_model().Planning())) {
    return true;
  }
  if (suppress_on_turn_signal && IsExclusiveTurnSignalActive(frame)) {
    return true;
  }
  return false;
}

}  // namespace safety_guardian
}  // namespace deepway
