/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_LANE_CHANGE_INTENT_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_LANE_CHANGE_INTENT_H_

#include "common/frame/frame.h"
#include "common/primary_driver/primary_driver_model.h"

namespace deepway {
namespace safety_guardian {

// Shared ego lane-change / turn-signal intent for sway Type B/C and hard
// steering suppress. Lead-vehicle LC is not included here.

// LaneChangeStatus PREPARE(2)/ACTIVE(3), or emergency pull-over LC stage.
bool IsLaneChangeIntent(const PrimaryPlanningBehavior& planning);

// Chassis exclusive turn light, or planning turn_signal left/right.
bool IsExclusiveTurnSignalActive(const Frame& frame);

// OR of the enabled sources. Config knobs:
//   sway_suppress_on_lane_change / sway_suppress_on_turn_signal
// (shared by planner sway B/C and hard steering).
bool ResolveLaneChangeIntentActive(const Frame& frame,
                                   bool suppress_on_lane_change,
                                   bool suppress_on_turn_signal);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_LANE_CHANGE_INTENT_H_
