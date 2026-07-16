/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/locp_components.h"

#include <algorithm>
#include <cmath>

#include "common/math/box2d.h"
#include "common/math/math_utils.h"
#include "common/math/polygon2d.h"

namespace deepway {
namespace safety {

namespace {

template <typename T>
bool IsFinite(T value) {
  return std::isfinite(static_cast<double>(value));
}

double NormalizeAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

double SymmetricBacklashFilter::Update(double input, double full_width) {
  if (!initialized_) {
    initialized_ = true;
    output_ = input;
    return output_;
  }
  const double half_width = 0.5 * std::max(0.0, full_width);
  if (input > output_ + half_width) {
    output_ = input - half_width;
  } else if (input < output_ - half_width) {
    output_ = input + half_width;
  }
  return output_;
}

void SymmetricBacklashFilter::Reset() noexcept {
  initialized_ = false;
  output_ = 0.0;
}

double EgoCurvatureEstimator::UpdateFirstOrderFilter(
    double input, double cutoff_hz, uint32_t prefill_samples,
    FirstOrderFilterState* state) {
  const double wn_dt =
      2.0 * M_PI * cutoff_hz * config_.sample_time_sec;
  const double denominator = wn_dt + 2.0;
  const double numerator_coefficient = wn_dt / denominator;
  const double feedback_coefficient = (wn_dt - 2.0) / denominator;
  const auto update = [&](double value) {
    const double output =
        numerator_coefficient *
            (value + state->previous_input) -
        feedback_coefficient * state->previous_output;
    state->previous_input = value;
    state->previous_output = output;
    return output;
  };
  if (!state->initialized) {
    state->initialized = true;
    for (uint32_t index = 0; index < prefill_samples; ++index) {
      update(input);
    }
  }
  return update(input);
}

EgoCurvatureEstimatorOutput EgoCurvatureEstimator::Update(
    const EgoCurvatureEstimatorInput& input) {
  EgoCurvatureEstimatorOutput output;
  output.curvature_1pm = last_curvature_1pm_;
  if (!IsFinite(input.steering_angle_deg) ||
      !IsFinite(input.yaw_rate_rad_per_s) ||
      !IsFinite(input.speed_mps)) {
    output.status = EgoCurvatureEstimatorStatus::kNonFiniteInput;
    return output;
  }
  if (input.speed_mps < 0.0) {
    output.status = EgoCurvatureEstimatorStatus::kReverseSpeed;
    return output;
  }

  const double filtered_steering_deg = UpdateFirstOrderFilter(
      input.steering_angle_deg, config_.steering_filter_cutoff_hz,
      config_.steering_filter_prefill_samples,
      &steering_filter_state_);
  const double effective_steering_deg = backlash_filter_.Update(
      filtered_steering_deg - config_.steering_offset_deg,
      config_.backlash_deg);
  const double front_wheel_angle_rad =
      effective_steering_deg * config_.degrees_to_radians *
      config_.steering_scale / config_.steering_ratio;
  const double effective_wheelbase_m =
      config_.wheelbase_m +
      config_.understeer_coefficient_s2_per_m *
          input.speed_mps * input.speed_mps;
  output.steering_curvature_1pm = pnc::Clamp(
      std::tan(front_wheel_angle_rad) / effective_wheelbase_m,
      -config_.curvature_saturation_1pm,
      config_.curvature_saturation_1pm);
  output.yaw_rate_curvature_1pm =
      input.yaw_rate_rad_per_s /
      std::max(config_.minimum_speed_mps, input.speed_mps);
  const double saturated_yaw_rate_curvature_1pm = pnc::Clamp(
      output.yaw_rate_curvature_1pm, -config_.curvature_saturation_1pm,
      config_.curvature_saturation_1pm);
  filtered_yaw_rate_curvature_1pm_ +=
      0.125 * (saturated_yaw_rate_curvature_1pm -
               filtered_yaw_rate_curvature_1pm_);
  output.filtered_yaw_rate_curvature_1pm =
      filtered_yaw_rate_curvature_1pm_;
  output.curvature_1pm = output.steering_curvature_1pm;

  double raw_curvature_rate_1pmps = 0.0;
  if (curvature_initialized_) {
    raw_curvature_rate_1pmps =
        (output.curvature_1pm - last_curvature_1pm_) /
        config_.sample_time_sec;
  }
  output.curvature_rate_1pmps = pnc::Clamp(
      UpdateFirstOrderFilter(
          raw_curvature_rate_1pmps,
          config_.curvature_rate_filter_cutoff_hz,
          0,
          &curvature_rate_filter_state_),
      -config_.maximum_curvature_rate_1pmps,
      config_.maximum_curvature_rate_1pmps);
  output.curvature_disagreement_1pm =
      std::fabs(output.steering_curvature_1pm -
                output.yaw_rate_curvature_1pm);
  output.confidence = pnc::Clamp(
      1.0 - output.curvature_disagreement_1pm /
                config_.curvature_disagreement_full_scale_1pm,
      0.0, 1.0);
  output.status = EgoCurvatureEstimatorStatus::kOk;
  curvature_initialized_ = true;
  last_curvature_1pm_ = output.curvature_1pm;
  return output;
}

void EgoCurvatureEstimator::Reset() noexcept {
  backlash_filter_.Reset();
  curvature_initialized_ = false;
  steering_filter_state_ = FirstOrderFilterState{};
  curvature_rate_filter_state_ = FirstOrderFilterState{};
  filtered_yaw_rate_curvature_1pm_ = 0.0;
  last_curvature_1pm_ = 0.0;
}

bool EgoCurvatureEstimator::SetConfig(
    const EgoCurvatureEstimatorConfig& config) {
  if (!ValidateConfig(config).empty()) {
    return false;
  }
  config_ = config;
  Reset();
  return true;
}

const EgoCurvatureEstimatorConfig& EgoCurvatureEstimator::Config()
    const noexcept {
  return config_;
}

std::vector<std::string> EgoCurvatureEstimator::ValidateConfig(
    const EgoCurvatureEstimatorConfig& config) {
  std::vector<std::string> errors;
  const auto positive = [&errors](double value, const char* name) {
    if (!IsFinite(value) || value <= 0.0) {
      errors.emplace_back(std::string(name) + " must be finite and > 0.");
    }
  };
  positive(config.steering_ratio, "steering_ratio");
  positive(config.wheelbase_m, "wheelbase_m");
  positive(config.degrees_to_radians, "degrees_to_radians");
  positive(config.minimum_speed_mps, "minimum_speed_mps");
  positive(config.curvature_saturation_1pm, "curvature_saturation_1pm");
  positive(config.steering_scale, "steering_scale");
  positive(config.sample_time_sec, "sample_time_sec");
  positive(config.steering_filter_cutoff_hz, "steering_filter_cutoff_hz");
  positive(config.curvature_rate_filter_cutoff_hz,
           "curvature_rate_filter_cutoff_hz");
  positive(config.maximum_curvature_rate_1pmps,
           "maximum_curvature_rate_1pmps");
  positive(config.curvature_disagreement_full_scale_1pm,
           "curvature_disagreement_full_scale_1pm");
  if (!IsFinite(config.steering_offset_deg)) {
    errors.emplace_back("steering_offset_deg must be finite.");
  }
  if (!IsFinite(config.backlash_deg) || config.backlash_deg < 0.0) {
    errors.emplace_back("backlash_deg must be finite and >= 0.");
  }
  if (!IsFinite(config.understeer_coefficient_s2_per_m) ||
      config.understeer_coefficient_s2_per_m < 0.0) {
    errors.emplace_back(
        "understeer coefficient must be finite and >= 0.");
  }
  return errors;
}

bool EgoMotionPredictor::SetConfig(
    const EgoMotionPredictionConfig& config) {
  if (!ValidateConfig(config).empty()) {
    return false;
  }
  config_ = config;
  return true;
}

const EgoMotionPredictionConfig& EgoMotionPredictor::Config() const noexcept {
  return config_;
}

std::vector<std::string> EgoMotionPredictor::ValidateConfig(
    const EgoMotionPredictionConfig& config) {
  std::vector<std::string> errors;
  if (!IsFinite(config.horizon_sec) || config.horizon_sec <= 0.0) {
    errors.emplace_back("prediction horizon must be finite and > 0.");
  }
  if (!IsFinite(config.time_step_sec) || config.time_step_sec <= 0.0 ||
      config.time_step_sec > config.horizon_sec) {
    errors.emplace_back(
        "prediction time step must be finite, > 0 and <= horizon.");
  }
  if (!IsFinite(config.yaw_rate_time_constant_sec) ||
      config.yaw_rate_time_constant_sec <= 0.0) {
    errors.emplace_back("yaw rate time constant must be finite and > 0.");
  }
  if (!IsFinite(config.curvature_rate_decay_time_sec) ||
      config.curvature_rate_decay_time_sec <= 0.0) {
    errors.emplace_back(
        "curvature rate decay time must be finite and > 0.");
  }
  return errors;
}

std::vector<EgoPredictedState> EgoMotionPredictor::Predict(
    const EgoMotionPredictionInput& input) const {
  std::vector<EgoPredictedState> states;
  if (!IsFinite(input.speed_mps) ||
      !IsFinite(input.yaw_rate_rad_per_s) ||
      !IsFinite(input.curvature_1pm) ||
      !IsFinite(input.curvature_rate_1pmps) ||
      input.speed_mps < 0.0) {
    return states;
  }
  const int step_count = static_cast<int>(
      std::ceil(config_.horizon_sec / config_.time_step_sec));
  states.reserve(static_cast<size_t>(step_count + 1));
  EgoPredictedState state;
  state.yaw_rate_rad_per_s = input.yaw_rate_rad_per_s;
  state.curvature_1pm = input.curvature_1pm;
  states.push_back(state);
  const auto curvature_at = [&](double time_sec) {
    return input.curvature_1pm +
           input.curvature_rate_1pmps *
               config_.curvature_rate_decay_time_sec *
               (1.0 - std::exp(
                   -time_sec /
                   config_.curvature_rate_decay_time_sec));
  };
  for (int step = 0; step < step_count; ++step) {
    const double start_time = step * config_.time_step_sec;
    const double end_time =
        std::min(config_.horizon_sec,
                 start_time + config_.time_step_sec);
    const double dt = end_time - start_time;
    const double start_curvature = curvature_at(start_time);
    const double end_curvature = curvature_at(end_time);
    const double start_yaw_acceleration =
        (input.speed_mps * start_curvature -
         state.yaw_rate_rad_per_s) /
        config_.yaw_rate_time_constant_sec;
    const double predicted_yaw_rate =
        state.yaw_rate_rad_per_s + start_yaw_acceleration * dt;
    const double end_yaw_acceleration =
        (input.speed_mps * end_curvature - predicted_yaw_rate) /
        config_.yaw_rate_time_constant_sec;
    const double next_yaw_rate =
        state.yaw_rate_rad_per_s +
        0.5 * (start_yaw_acceleration + end_yaw_acceleration) * dt;
    const double next_heading = NormalizeAngle(
        state.heading_rad +
        0.5 * (state.yaw_rate_rad_per_s + next_yaw_rate) * dt);
    const double start_x_rate =
        input.speed_mps * std::cos(state.heading_rad);
    const double start_y_rate =
        input.speed_mps * std::sin(state.heading_rad);
    const double end_x_rate =
        input.speed_mps * std::cos(next_heading);
    const double end_y_rate =
        input.speed_mps * std::sin(next_heading);
    state.rear_axle_x += 0.5 * (start_x_rate + end_x_rate) * dt;
    state.rear_axle_y += 0.5 * (start_y_rate + end_y_rate) * dt;
    state.relative_time_sec = end_time;
    state.heading_rad = next_heading;
    state.yaw_rate_rad_per_s = next_yaw_rate;
    state.curvature_1pm = end_curvature;
    states.push_back(std::move(state));
  }
  return states;
}

bool EgoEnvelopeCollisionChecker::SetConfig(
    const EgoEnvelopeConfig& config) {
  if (!ValidateConfig(config).empty()) {
    return false;
  }
  config_ = config;
  return true;
}

const EgoEnvelopeConfig& EgoEnvelopeCollisionChecker::Config()
    const noexcept {
  return config_;
}

std::vector<std::string> EgoEnvelopeCollisionChecker::ValidateConfig(
    const EgoEnvelopeConfig& config) {
  std::vector<std::string> errors;
  if (!IsFinite(config.vehicle_length_m) ||
      config.vehicle_length_m <= 0.0) {
    errors.emplace_back("vehicle length must be finite and > 0.");
  }
  if (!IsFinite(config.vehicle_width_m) ||
      config.vehicle_width_m <= 0.0) {
    errors.emplace_back("vehicle width must be finite and > 0.");
  }
  if (!IsFinite(config.rear_axle_to_center_m)) {
    errors.emplace_back("rear axle to center must be finite.");
  }
  if (!IsFinite(config.longitudinal_margin_m) ||
      config.longitudinal_margin_m < 0.0 ||
      !IsFinite(config.lateral_margin_m) ||
      config.lateral_margin_m < 0.0) {
    errors.emplace_back("envelope margins must be finite and >= 0.");
  }
  return errors;
}

EgoEnvelopeCollisionResult EgoEnvelopeCollisionChecker::Check(
    const std::vector<EgoPredictedState>& states,
    const std::vector<EgoEnvelopeOccPolygon>& polygons) const {
  EgoEnvelopeCollisionResult result;
  for (const auto& state : states) {
    const double cosine = std::cos(state.heading_rad);
    const double sine = std::sin(state.heading_rad);
    const double center_x =
        state.rear_axle_x +
        config_.rear_axle_to_center_m * cosine;
    const double center_y =
        state.rear_axle_y +
        config_.rear_axle_to_center_m * sine;
    const pnc::Box2d ego_box(
        center_x, center_y, state.heading_rad,
        config_.vehicle_length_m +
            2.0 * config_.longitudinal_margin_m,
        config_.vehicle_width_m +
            2.0 * config_.lateral_margin_m);
    for (const auto& polygon_input : polygons) {
      if (polygon_input.points.size() < 3U) {
        continue;
      }
      pnc::Polygon2d polygon(polygon_input.points);
      pnc::Polygon2d ego_polygon(ego_box);
      result.minimum_clearance_m =
          std::min(result.minimum_clearance_m,
                   polygon.DistanceTo(ego_polygon));
      if (!polygon.IsOverlap(ego_box)) {
        continue;
      }
      double centroid_x = 0.0;
      double centroid_y = 0.0;
      for (const auto& point : polygon_input.points) {
        centroid_x += point.x();
        centroid_y += point.y();
      }
      centroid_x /= static_cast<double>(polygon_input.points.size());
      centroid_y /= static_cast<double>(polygon_input.points.size());
      const double dx = centroid_x - center_x;
      const double dy = centroid_y - center_y;
      double local_y = -sine * dx + cosine * dy;
      pnc::Vec2d representative(centroid_x, centroid_y);
      if (std::fabs(local_y) < 1e-3) {
        double largest_abs_local_y = 0.0;
        for (const auto& point : polygon_input.points) {
          const double point_dx = point.x() - center_x;
          const double point_dy = point.y() - center_y;
          const double point_local_y =
              -sine * point_dx + cosine * point_dy;
          if (std::fabs(point_local_y) > largest_abs_local_y) {
            largest_abs_local_y = std::fabs(point_local_y);
            local_y = point_local_y;
            representative = point;
          }
        }
      }
      if (std::fabs(local_y) < 1e-3) {
        continue;
      }
      result.collision = true;
      result.ttc_sec = state.relative_time_sec;
      result.side =
          local_y > 0.0 ? CollisionSide::kLeft : CollisionSide::kRight;
      result.collision_polygon_index = polygon_input.original_index;
      result.collision_x = representative.x();
      result.collision_y = representative.y();
      result.collision_lateral_distance_to_trajectory_m = local_y;
      return result;
    }
  }
  return result;
}

}  // namespace safety
}  // namespace deepway
