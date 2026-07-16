/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_LOCP_COMPONENTS_H_
#define SAFETY_COMMON_LOCP_COMPONENTS_H_

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/math/vec2d.h"

namespace deepway {
namespace safety {

struct EgoCurvatureEstimatorInput {
  double steering_angle_deg{0.0};
  double yaw_rate_rad_per_s{0.0};
  double speed_mps{0.0};
};

enum class EgoCurvatureEstimatorStatus {
  kOk,
  kNonFiniteInput,
  kReverseSpeed,
};

struct EgoCurvatureEstimatorOutput {
  double curvature_1pm{0.0};
  double steering_curvature_1pm{0.0};
  double yaw_rate_curvature_1pm{0.0};
  double filtered_yaw_rate_curvature_1pm{0.0};
  double curvature_rate_1pmps{0.0};
  double curvature_disagreement_1pm{0.0};
  double confidence{0.0};
  EgoCurvatureEstimatorStatus status{EgoCurvatureEstimatorStatus::kOk};

  bool Valid() const noexcept {
    return status == EgoCurvatureEstimatorStatus::kOk;
  }
};

struct EgoCurvatureEstimatorConfig {
  double steering_ratio{24.85};
  double wheelbase_m{5.9};
  double degrees_to_radians{0.017453292519943295};
  double minimum_speed_mps{1.0};
  double curvature_saturation_1pm{0.1};
  double steering_offset_deg{0.0};
  double backlash_deg{3.0};
  double steering_scale{0.9906443552};
  double understeer_coefficient_s2_per_m{0.0064868316};
  double sample_time_sec{0.1};
  double steering_filter_cutoff_hz{1.0};
  uint32_t steering_filter_prefill_samples{50};
  double curvature_rate_filter_cutoff_hz{1.0};
  double maximum_curvature_rate_1pmps{0.02};
  double curvature_disagreement_full_scale_1pm{0.01};
};

class SymmetricBacklashFilter final {
 public:
  double Update(double input, double full_width);
  void Reset() noexcept;

 private:
  bool initialized_{false};
  double output_{0.0};
};

class EgoCurvatureEstimator final {
 public:
  EgoCurvatureEstimator() = default;
  EgoCurvatureEstimatorOutput Update(
      const EgoCurvatureEstimatorInput& input);
  void Reset() noexcept;
  bool SetConfig(const EgoCurvatureEstimatorConfig& config);
  const EgoCurvatureEstimatorConfig& Config() const noexcept;
  static std::vector<std::string> ValidateConfig(
      const EgoCurvatureEstimatorConfig& config);

 private:
  struct FirstOrderFilterState {
    bool initialized{false};
    double previous_input{0.0};
    double previous_output{0.0};
  };

  double UpdateFirstOrderFilter(double input, double cutoff_hz,
                                uint32_t prefill_samples,
                                FirstOrderFilterState* state);

  EgoCurvatureEstimatorConfig config_;
  SymmetricBacklashFilter backlash_filter_;
  bool curvature_initialized_{false};
  FirstOrderFilterState steering_filter_state_;
  FirstOrderFilterState curvature_rate_filter_state_;
  double filtered_yaw_rate_curvature_1pm_{0.0};
  double last_curvature_1pm_{0.0};
};

struct EgoMotionPredictionInput {
  double speed_mps{0.0};
  double yaw_rate_rad_per_s{0.0};
  double curvature_1pm{0.0};
  double curvature_rate_1pmps{0.0};
};

struct EgoMotionPredictionConfig {
  double horizon_sec{2.0};
  double time_step_sec{0.05};
  double yaw_rate_time_constant_sec{0.3};
  double curvature_rate_decay_time_sec{0.4};
};

struct EgoPredictedState {
  double relative_time_sec{0.0};
  double rear_axle_x{0.0};
  double rear_axle_y{0.0};
  double heading_rad{0.0};
  double yaw_rate_rad_per_s{0.0};
  double curvature_1pm{0.0};
};

class EgoMotionPredictor final {
 public:
  bool SetConfig(const EgoMotionPredictionConfig& config);
  const EgoMotionPredictionConfig& Config() const noexcept;
  std::vector<EgoPredictedState> Predict(
      const EgoMotionPredictionInput& input) const;
  static std::vector<std::string> ValidateConfig(
      const EgoMotionPredictionConfig& config);

 private:
  EgoMotionPredictionConfig config_;
};

enum class CollisionSide {
  kNone,
  kLeft,
  kRight,
};

struct EgoEnvelopeConfig {
  double vehicle_length_m{7.975};
  double vehicle_width_m{2.55};
  double rear_axle_to_center_m{2.5335};
  double longitudinal_margin_m{0.3};
  double lateral_margin_m{0.2};
};

struct EgoEnvelopeOccPolygon {
  int original_index{-1};
  std::vector<pnc::Vec2d> points;
};

struct EgoEnvelopeCollisionResult {
  bool collision{false};
  double ttc_sec{std::numeric_limits<double>::infinity()};
  CollisionSide side{CollisionSide::kNone};
  int collision_polygon_index{-1};
  double collision_x{0.0};
  double collision_y{0.0};
  double collision_lateral_distance_to_trajectory_m{0.0};
  double minimum_clearance_m{std::numeric_limits<double>::infinity()};
};

class EgoEnvelopeCollisionChecker final {
 public:
  bool SetConfig(const EgoEnvelopeConfig& config);
  const EgoEnvelopeConfig& Config() const noexcept;
  EgoEnvelopeCollisionResult Check(
      const std::vector<EgoPredictedState>& states,
      const std::vector<EgoEnvelopeOccPolygon>& polygons) const;
  static std::vector<std::string> ValidateConfig(
      const EgoEnvelopeConfig& config);

 private:
  EgoEnvelopeConfig config_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LOCP_COMPONENTS_H_
