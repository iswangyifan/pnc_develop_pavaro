/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_BUILDER_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_BUILDER_H_

#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {

struct EgoLongitudinalMotionEstimate {
  bool valid = false;
  double speed_mps = 0.0;
  double acceleration_mps2 = 0.0;
};

class EgoLongitudinalMotionEstimator {
 public:
  void Reset();
  EgoLongitudinalMotionEstimate Update(
      double timestamp_sec, double localization_speed_mps,
      const EgoPredictedTrajectoryConfig& config);

 private:
  bool initialized_ = false;
  double last_timestamp_sec_ = 0.0;
  double filtered_speed_mps_ = 0.0;
  double filtered_acceleration_mps2_ = 0.0;
};

class EgoYawRateEstimator {
 public:
  void Reset();
  double Update(double timestamp_sec, double raw_yaw_rate_radps,
                const EgoPredictedTrajectoryConfig& config);

 private:
  bool initialized_ = false;
  double last_timestamp_sec_ = 0.0;
  double filtered_yaw_rate_radps_ = 0.0;
};

// Optional Δω table and/or bicycle band clamp on raw yaw-rate (before EMA).
// Steer is never written as the cleaned yaw-rate output.
class EgoYawRateSanitizer {
 public:
  void Reset();
  // Returns sanitized yaw-rate, or NaN when input yaw-rate is invalid.
  // wheel_base_m / steering_ratio used only when bicycle band is enabled.
  // When clamped is non-null, sets whether this frame changed the raw value.
  double Update(double timestamp_sec, double yaw_rate_radps, double speed_mps,
                bool steer_valid, double steer_angle_rad, double wheel_base_m,
                double steering_ratio,
                const EgoPredictedTrajectoryConfig& config,
                bool* clamped = nullptr);

 private:
  bool has_last_timestamp_ = false;
  double last_timestamp_sec_ = 0.0;
  bool has_last_out_ = false;
  double last_out_yaw_rate_radps_ = 0.0;
  bool has_last_steer_ = false;
  double last_steer_angle_rad_ = 0.0;
};

// Build projected path geometry and time samples. Path-point geometry only;
// longitudinal motion comes from the ego estimator. Used for live occupancy
// (tracking-adjusted planning path or vehicle-motion fallback).
void BuildEgoPredictedTrajectory(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_path,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    EgoPredictedTrajectory* predicted_path);

// LTCP Mode A analog: occupancy boxes at planning.trajectory poses
// (x/y/theta + relative_time), not ego-speed resampled along path geometry.
// Points with 0 <= relative_time <= max_horizon_sec are kept in given order.
// A bracketing pair around zero supplies the t=0 pose by interpolation.
void BuildEgoPredictedFromTimedTrajectory(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& timed_trajectory,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    EgoPredictedTrajectory* predicted_path);

// Build an ego trajectory from the currently measured vehicle motion. This
// path is used when manual driving is active or when the planning path is not
// available. Yaw rate is preferred; steering angle is used as a fallback.
void BuildEgoPredictedTrajectoryFromVehicleMotion(
    const EgoModel& ego_model,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    double wheel_base_m,
    double steering_ratio,
    EgoPredictedTrajectory* predicted_path);

void BuildEgoPredictedTrajectoryFromVehicleMotion(
    const EgoModel& ego_model,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    double wheel_base_m,
    double steering_ratio,
    double filtered_yaw_rate_radps,
    EgoPredictedTrajectory* predicted_path);

// Diagnostic callers can keep sample polygons while skipping swept
// envelopes, or skip collision geometry entirely.
void BuildEgoPredictedTrajectoryFromVehicleMotion(
    const EgoModel& ego_model,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    double wheel_base_m,
    double steering_ratio,
    double filtered_yaw_rate_radps,
    bool build_collision_geometry,
    EgoPredictedTrajectory* predicted_path);

void BuildEgoPredictedTrajectoryFromVehicleMotion(
    const EgoModel& ego_model,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    double wheel_base_m,
    double steering_ratio,
    double filtered_yaw_rate_radps,
    bool build_collision_geometry,
    bool build_coarse_envelopes,
    EgoPredictedTrajectory* predicted_path);

// When kappa_blend_enable: caller supplies blend_kappa_path (lead history or
// EM ego-lane centerline). Effective: 0 = const ω0, 1 = ω0→v·κ (hold then
// smoothstep to w_max).
struct VehicleMotionYawRateOptions {
  bool kappa_blend_enable = false;
  const std::vector<WorldModelTrajectoryPoint>* blend_kappa_path = nullptr;
  int* effective_rollout_mode = nullptr;
};

void BuildEgoPredictedTrajectoryFromVehicleMotion(
    const EgoModel& ego_model,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    double wheel_base_m,
    double steering_ratio,
    double filtered_yaw_rate_radps,
    bool build_collision_geometry,
    bool build_coarse_envelopes,
    const VehicleMotionYawRateOptions& yaw_rate_options,
    EgoPredictedTrajectory* predicted_path);

// Cumulative-s + finite-diff kappa from x/y/(optional theta). Empty if <2 pts.
std::vector<WorldModelTrajectoryPoint> BuildKappaPathFromXyPoints(
    const std::vector<WorldModelTrajectoryPoint>& points);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_BUILDER_H_
