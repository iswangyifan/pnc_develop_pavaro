/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_LANE_DEVIATION_SIDE_H_
#define SAFETY_GUARDIAN_TASKS_RISK_LANE_DEVIATION_SIDE_H_

#include <cstdint>
#include <string>
#include <vector>

#include "common/frame/frame.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/world/world_model.h"
#include "lead_vehicle.pb.h"

namespace deepway {
namespace safety_guardian {
namespace lane_intent {

enum class LaneChangeSide { kNone = 0, kLeft = 1, kRight = 2 };

constexpr uint32_t kTurnSignalLeft = 1;
constexpr uint32_t kTurnSignalRight = 2;
constexpr uint32_t kManeuverLeftChange = 3;
constexpr uint32_t kManeuverRightChange = 5;

// RearFastApproachingAlarmConfig.deviation_source_mask bits.
// Priority order in ResolveDeviationSide: signal, lead, path, lane.
constexpr uint32_t kDeviationSourceSignal = 1u;
constexpr uint32_t kDeviationSourceLead = 2u;
constexpr uint32_t kDeviationSourcePath = 4u;
constexpr uint32_t kDeviationSourceLane = 8u;

LaneChangeSide SideFromExclusiveTurnLights(bool left_on, bool right_on);

// 2. Ego turn: chassis exclusive blinker, else planning turn_signal 1/2.
LaneChangeSide InferTurnSignalSide(const Frame& frame);

// Prefer Planning().follow_vehicle_id match; else sole lead when size==1.
const pnc::LeadVehicle* SelectLeadVehicle(const Frame& frame);

// 3. Lead turn signal only (body exclusive blinker).
LaneChangeSide InferLeadTurnSignalSide(const Frame& frame);

// 4. Lead LC intent: maneuver_type 3=left / 5=right.
LaneChangeSide InferLeadLaneChangeManeuverSide(const Frame& frame);

// Lead body turn exclusive, else maneuver LC. Matches rear-fast mask bit 2.
LaneChangeSide InferLeadLaneChangeSide(const Frame& frame);

// Ego signal first, else lead turn/LC. Matches rear-fast mask bits 1|2.
LaneChangeSide ResolveSignalOrLeadSide(const Frame& frame);

// 1. Path [s_min,s_max] kappa residual vs eps (+y = left at path start).
LaneChangeSide SideFromPathRelativeLateral(
    const std::vector<WorldModelTrajectoryPoint>& traj,
    double path_lateral_eps_m, double path_sample_s_min_m,
    double path_sample_s_max_m);

LaneChangeSide InferPathLaneChangeSide(const Frame& frame,
                                       double path_lateral_eps_m,
                                       double path_sample_s_min_m,
                                       double path_sample_s_max_m);

// 5. Lane press: ego half-width vs nearest LANE_MARK at x≈0.
LaneChangeSide InferLanePressSide(const WorldModel& world_model,
                                  double ego_half_width_m);

// Enabled cues OR; first non-none cue wins (signal, lead, path, lane).
LaneChangeSide ResolveDeviationSide(const Frame& frame, double ego_half_width_m,
                                    double path_lateral_eps_m,
                                    double path_sample_s_min_m,
                                    double path_sample_s_max_m,
                                    uint32_t source_mask,
                                    const char** source_out);

// Planning LC status: PREPARE(2)/ACTIVE(3) or emergency pull-over LC stage.
bool IsPlanningLaneChangeIntent(const PrimaryPlanningBehavior& planning);

bool ResolveLaneChangeIntentActive(const Frame& frame,
                                   double path_lateral_eps_m,
                                   double path_sample_s_min_m,
                                   double path_sample_s_max_m);

}  // namespace lane_intent
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_LANE_DEVIATION_SIDE_H_
