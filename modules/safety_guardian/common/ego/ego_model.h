/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_MODEL_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_MODEL_H_

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_capability_limits.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/model/model_issue.h"
#include "common/types/trajectory_point.h"
#include "common/types/ego_state.h"

namespace deepway {
namespace safety_guardian {

enum class YawRatePredictionInput {
  FILTERED_YAW_RATE,
  STEERING_ANGLE,
  ZERO_YAW_RATE,
};

struct EgoModel {
  bool HasState() const { return has_state && state.valid; }
  bool HasChassis() const { return has_chassis && chassis.valid; }
  bool HasCapabilityLimits() const {
    return has_capability_limits && capability_limits.valid;
  }
  bool HasPathGeometry() const {
    return ego_predicted_trajectory.HasPathGeometry();
  }
  bool HasTimeTrajectory() const {
    return ego_predicted_trajectory.HasTimeTrajectory();
  }
  bool HasYawRatePredictedTrajectory() const {
    return yaw_rate_predicted_trajectory.HasTimeTrajectory();
  }
  // Unadjusted planning.trajectory baked at its own timed poses. Used by the
  // road-departure cross-check as an independent verdict on the trajectory the
  // main function is actually about to drive.
  bool HasPlanningTrajectory() const {
    return planning_ego_predicted_trajectory.HasTimeTrajectory();
  }
  bool HasEgoLaneCenterlineTrajectory() const {
    return ego_lane_centerline_trajectory_valid &&
           !ego_lane_centerline_trajectory.empty();
  }
  bool HasTrailerHeading() const { return has_trailer_heading; }
  bool HasTrailerArticulation() const { return has_trailer_articulation; }
  bool HasTrailerGeometry() const { return has_trailer_geometry; }
  const TrailerCollisionConfig& TrailerGeometry() const {
    return trailer_geometry;
  }

  const EgoState& State() const { return state; }
  const ChassisState& Chassis() const { return chassis; }
  const EgoCapabilityLimits& CapabilityLimits() const {
    return capability_limits;
  }
  const EgoPredictedTrajectory& PredictedTrajectory() const {
    return ego_predicted_trajectory;
  }
  const EgoPredictedTrajectory& YawRatePredictedTrajectory() const {
    return yaw_rate_predicted_trajectory;
  }
  const EgoPredictedTrajectory& PlanningEgoPredictedTrajectory() const {
    return planning_ego_predicted_trajectory;
  }
  const std::vector<WorldModelTrajectoryPoint>&
  EgoLaneCenterlineTrajectory() const {
    return ego_lane_centerline_trajectory;
  }
  bool HasEgoLaneId() const { return has_ego_lane_id; }
  int32_t EgoLaneId() const { return ego_lane_id; }
  double TrailerHeading() const { return trailer_heading; }
  double TrailerArticulationRad() const { return trailer_articulation_rad; }
  double SpeedMpsOr(double fallback) const {
    if (HasChassis()) {
      return chassis.speed_mps;
    }
    if (HasState()) {
      return state.speed_mps;
    }
    return fallback;
  }
  const EgoCapabilityLimits& CapabilityLimitsOr(
      const EgoCapabilityLimits& fallback) const {
    return HasCapabilityLimits() ? capability_limits : fallback;
  }

  bool has_state = false;
  bool has_chassis = false;
  bool has_capability_limits = false;
  // TrailerDetection.angle is body-frame articulation; trailer_heading is
  // loc-frame (loc_heading + articulation).
  bool has_trailer_heading = false;
  bool has_trailer_articulation = false;
  bool has_trailer_geometry = false;
  std::vector<ModelIssue> issues;

  EgoState state;
  ChassisState chassis;
  EgoCapabilityLimits capability_limits;
  double trailer_heading = 0.0;
  double trailer_articulation_rad = 0.0;
  // Frame-local trailer box (HMI length mapping). Downstream should prefer
  // EffectiveTrailerConfig(ego_model, conf.trailer).
  TrailerCollisionConfig trailer_geometry;
  double trailer_effective_total_length_m = 0.0;
  // Debug: "hmi" | "detection_fallback" | "off"
  std::string trailer_present_source = "off";
  // Debug: "detection" | "sticky" | "history" | "detection_fallback" | "none"
  std::string trailer_angle_source = "none";
  double trailer_detection_angle_rad =
      std::numeric_limits<double>::quiet_NaN();
  bool trailer_detection_valid = false;
  // Trailer history diagnostics for this frame (NaN when not measured).
  bool trailer_history_rejected = false;
  double trailer_history_end_age_sec =
      std::numeric_limits<double>::quiet_NaN();
  double trailer_history_end_gap_m =
      std::numeric_limits<double>::quiet_NaN();
  // Planning supplies geometry only; time samples use ego localization motion.
  EgoPredictedTrajectory ego_predicted_trajectory;
  // Always built from the unadjusted planning path. Collision along this
  // trajectory is the LTCP-style gate for starting/keeping lateral avoidance,
  // even while ego_predicted_trajectory follows a stored escape path.
  EgoPredictedTrajectory planning_ego_predicted_trajectory;
  // Diagnostic yaw-rate prediction remains independent of the active safety
  // trajectory, which may use planning geometry while autonomous.
  EgoPredictedTrajectory yaw_rate_predicted_trajectory;
  EgoPredictedTrajectory yaw_rate_const_predicted_trajectory;
  YawRatePredictionInput yaw_rate_prediction_input =
      YawRatePredictionInput::FILTERED_YAW_RATE;
  // Debug: localization raw → sanitize (result) → EMA (rad/s).
  bool yaw_rate_sanitize_valid = false;
  bool yaw_rate_sanitize_clamped = false;
  double yaw_rate_sanitize_raw_radps =
      std::numeric_limits<double>::quiet_NaN();
  double yaw_rate_sanitize_result_radps =
      std::numeric_limits<double>::quiet_NaN();
  double yaw_rate_sanitize_ema_radps =
      std::numeric_limits<double>::quiet_NaN();
  // Effective yaw-rate rollout: 0=const ω0, 1=ω0→v·κ smoothstep.
  int yaw_rate_rollout_mode_effective = 0;
  // When mode==1: "lead_history" | "ego_lane_centerline"; else "none".
  std::string yaw_rate_kappa_blend_source = "none";
  // κ-blend schedule debug (curve_u and effective hold/blend/w_max).
  double yaw_rate_curve_u = 0.0;
  double yaw_rate_kappa_blend_hold_sec_effective = 0.0;
  double yaw_rate_blend_time_sec_effective = 0.0;
  double yaw_rate_kappa_blend_max_weight_effective = 0.0;
  // Current ego-lane centerline in the EM vehicle frame. Longitudinal motion
  // fields are associated with yaw_rate_predicted_trajectory by path distance.
  bool ego_lane_centerline_trajectory_valid = false;
  bool has_ego_lane_id = false;
  int32_t ego_lane_id = 0;
  std::vector<WorldModelTrajectoryPoint> ego_lane_centerline_trajectory;
};

// pnc::GearPosition::GEAR_R / pnc::Direction::BACKWARD
constexpr uint32_t kGearReverse = 2;
constexpr uint32_t kDirectionBackward = 1;

// Shared reverse detection for ego-only consumers (rear region, history).
inline bool IsEgoReversing(const EgoModel& ego_model) {
  if (!ego_model.has_chassis) {
    return false;
  }
  const auto& chassis = ego_model.chassis;
  if (chassis.gear == kGearReverse) {
    return true;
  }
  // Direction can chatter at standstill; only treat BACKWARD as reverse when
  // the vehicle is actually moving.
  return chassis.direction == kDirectionBackward &&
         std::isfinite(chassis.speed_mps) && chassis.speed_mps > 0.2;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_MODEL_H_
