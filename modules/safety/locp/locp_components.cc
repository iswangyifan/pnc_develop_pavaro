/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "locp/locp_components.h"

#include <algorithm>
#include <cmath>

#include "common/local_view.h"
#include "common/math/box2d.h"
#include "common/math/math_utils.h"
#include "common/math/polygon2d.h"
#include "prediction_obstacle.pb.h"
#include "common/logger.h"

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
  output.curvature_disagreement_1pm =
      std::fabs(output.steering_curvature_1pm -
                output.yaw_rate_curvature_1pm);
  output.confidence = pnc::Clamp(
      1.0 - output.curvature_disagreement_1pm /
                config_.curvature_disagreement_full_scale_1pm,
      0.0, 1.0);

  // Fuse curvature sources: at low speed prefer steering-based (kinematic),
  // at high speed prefer yaw-rate-based (actual measurement).
  // Confidence adjusts the blend: when steering and yaw rate disagree,
  // reduce yaw rate weight to avoid noise.
  const double speed_factor =
      std::min(1.0, input.speed_mps / 5.0);
  const double yaw_rate_weight = output.confidence * speed_factor;
  output.curvature_1pm =
      (1.0 - yaw_rate_weight) * output.steering_curvature_1pm +
      yaw_rate_weight * output.filtered_yaw_rate_curvature_1pm;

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
  constexpr double kTimeMatchToleranceSec = 0.15;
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
      // Time matching logic:
      //   relative_time=0  (OCC polygon): only check against ego at t≈0.
      //   relative_time>0  (predicted):  check against ego at matching time.
      if (polygon_input.relative_time_sec <= 0.0) {
        // Static OCC polygon: only valid for current frame, not future.
        if (state.relative_time_sec > kTimeMatchToleranceSec) {
          continue;
        }
      } else {
        // Predicted obstacle polygon: must match the ego time step.
        if (std::fabs(polygon_input.relative_time_sec -
                      state.relative_time_sec) > kTimeMatchToleranceSec) {
          continue;
        }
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

// =============================================================================
// Phase 2: LeadTrailManager — 前车轨迹漏斗
// =============================================================================

bool LeadTrailManager::SetConfig(const LeadTrailConfig& config) {
  config_ = config;
  return true;
}

const LeadTrailManager::LeadTrailConfig& LeadTrailManager::Config() const noexcept {
  return config_;
}

void LeadTrailManager::Reset() {
  trails_.clear();
  current_time_ms_ = 0.0;
}

pnc::Vec2d LeadTrailManager::TransformToEgoFrame(
    const pnc::LocalizationPose& pose,
    double ego_x, double ego_y, double ego_heading) const {
  double dx = pose.x() - ego_x;
  double dy = pose.y() - ego_y;
  double cos_h = std::cos(-ego_heading);
  double sin_h = std::sin(-ego_heading);
  return pnc::Vec2d(dx * cos_h - dy * sin_h,
                     dx * sin_h + dy * cos_h);
}

void LeadTrailManager::Update(const LocalView& local_view,
                               double ego_x, double ego_y,
                               double ego_heading,
                               double current_time_ms) {
  current_time_ms_ = current_time_ms;

  if (!local_view.lead_vehicles) return;

  // Prune expired trails
  const double expiry_time_ms =
      current_time_ms_ - config_.max_history_sec * 1000.0;
  trails_.erase(
      std::remove_if(trails_.begin(), trails_.end(),
                     [expiry_time_ms](const LeadVehicleTrail& t) {
                       return t.last_update_time_ms < expiry_time_ms;
                     }),
      trails_.end());

  // Update or add trails
  for (const auto& lead : local_view.lead_vehicles->lead_vehicles()) {
    if (!lead.has_position()) continue;
    if (!std::isfinite(lead.position().x()) ||
        !std::isfinite(lead.position().y())) continue;

    pnc::Vec2d pt = TransformToEgoFrame(
        lead.position(), ego_x, ego_y, ego_heading);

    // Only keep points ahead of ego
    if (pt.x() < -5.0) continue;

    // Find existing trail or create new one
    auto it = std::find_if(trails_.begin(), trails_.end(),
                           [&](const LeadVehicleTrail& t) {
                             return t.vehicle_id == lead.id();
                           });
    if (it == trails_.end()) {
      LeadVehicleTrail trail;
      trail.vehicle_id = lead.id();
      trail.history.push_back(pt);
      trail.last_update_time_ms = current_time_ms_;
      trails_.push_back(trail);
    } else {
      it->history.push_back(pt);
      it->last_update_time_ms = current_time_ms_;
      // Limit history size
      while (it->history.size() > 200) {
        it->history.pop_front();
      }
    }
  }
}

FunnelBoundary LeadTrailManager::GetFunnel(double ego_half_width) const {
  FunnelBoundary funnel;

  // Collect all trail points in [0, lookahead_x]
  std::vector<double> left_ys, right_ys;
  double lead_half_width = ego_half_width + config_.vehicle_width_margin_m;

  for (const auto& trail : trails_) {
    for (const auto& pt : trail.history) {
      if (pt.x() >= 0.0 && pt.x() <= config_.lookahead_x_m) {
        left_ys.push_back(pt.y() + lead_half_width);
        right_ys.push_back(pt.y() - lead_half_width);
      }
    }
  }

  if (left_ys.size() < config_.min_trail_count_for_funnel) {
    return funnel;
  }

  // Funnel: max left y, min right y
  double max_left = *std::max_element(left_ys.begin(), left_ys.end());
  double min_right = *std::min_element(right_ys.begin(), right_ys.end());

  // Ensure ego is inside funnel
  max_left = std::max(max_left, ego_half_width + 0.3);
  min_right = std::min(min_right, -ego_half_width - 0.3);

  // Estimate lane boundaries: assume ego is roughly centered in its lane
  // lane_width ≈ funnel_width if single lead, or default_lane_width
  double funnel_width = max_left - min_right;
  double est_lane_width = std::min(funnel_width, config_.default_lane_width_m);
  double est_lane_half = est_lane_width * 0.5;

  funnel.left_boundary_m = max_left;
  funnel.right_boundary_m = min_right;
  funnel.left_lane_boundary_m = ego_half_width + est_lane_half;
  funnel.right_lane_boundary_m = -ego_half_width - est_lane_half;
  funnel.valid = true;
  funnel.confidence = std::min(1.0,
      static_cast<double>(left_ys.size()) / 20.0);
  funnel.trail_count = static_cast<int>(trails_.size());

  return funnel;
}

// =============================================================================
// Phase 3: ObstaclePredictor — 障碍物预测
// =============================================================================

bool ObstaclePredictor::SetConfig(const ObstaclePredictorConfig& config) {
  config_ = config;
  return true;
}

const ObstaclePredictorConfig& ObstaclePredictor::Config() const noexcept {
  return config_;
}

void ObstaclePredictor::Reset() {}

std::vector<ObstaclePredictedState> ObstaclePredictor::Predict(
    const pnc::PredictionObstacle& obs,
    double ego_x, double ego_y, double ego_heading) const {
  int obs_id = -1;
  if (obs.has_perception_obstacle()) obs_id = obs.perception_obstacle().id();
  
      // Use prediction module trajectories if available
  if (config_.use_prediction_module &&
      obs.prediction_trajectory_size() > 0) {
    // Find the highest-probability trajectory
    const pnc::PredictionTrajectory* best = nullptr;
    double best_prob = -1.0;
    for (const auto& traj : obs.prediction_trajectory()) {
      double prob = traj.has_probability() ? traj.probability() : 0.5;
      if (prob > best_prob) {
        best_prob = prob;
        best = &traj;
      }
    }
    if (best && best->has_trajectory() &&
        best->trajectory().trajectory_point_size() > 0) {
      std::vector<ObstaclePredictedState> result;
      double half_w = 1.0;
      double half_l = 1.0;
      if (obs.has_perception_obstacle()) {
        const auto& perc = obs.perception_obstacle();
        half_w = std::max(0.5, perc.width() * 0.5);
        half_l = std::max(0.5, perc.length() * 0.5);
      }
      for (const auto& tp : best->trajectory().trajectory_point()) {
        double rel_t = tp.has_relative_time() ? tp.relative_time() : 0.0;
        if (rel_t > config_.prediction_horizon_sec) break;
        ObstaclePredictedState state;
        state.relative_time_sec = rel_t;
        state.x = tp.path_point().x();   
        state.y = tp.path_point().y();   
        state.heading_rad = 0.0;
        state.half_width = half_w;
        state.half_length = half_l;
        result.push_back(state);
        // if (obs_id == 5050) {
        //    AINFO << "[DEBUG_PRED_MODE] obs_id=" << obs_id
        //       << " using PREDICTION_MODULE, size=" << result.size();
        //   for (const auto& s : result)
        //    AINFO << "[DEBUG_PRED_5050] mode=module, t=" << s.relative_time_sec
        //         << " x=" << s.x << " y=" << s.y;
        // }
      }
      return result;
    }
  }

  // Fallback: constant velocity model
  if (!obs.has_perception_obstacle()) return {};

  const auto& perc = obs.perception_obstacle();
  double half_w = std::max(0.5, perc.width() * 0.5);
  double half_l = std::max(0.5, perc.length() * 0.5);

  // Transform position to ego frame
  double x0 = perc.position().x();
  double y0 = perc.position().y();

  // Velocity and acceleration in ego frame (simplified: assume same orientation)
  double vx = perc.velocity().x();
  double vy = perc.velocity().y();
  double ax = perc.has_acceleration() ? perc.acceleration().x() : 0.0;
  double ay = perc.has_acceleration() ? perc.acceleration().y() : 0.0;

  return PredictConstantVelocity(x0, y0, vx, vy, ax, ay, half_w, half_l);
}

std::vector<ObstaclePredictedState> ObstaclePredictor::PredictConstantVelocity(
    double x0, double y0, double vx, double vy,
    double ax, double ay,
    double half_width, double half_length) const {
  std::vector<ObstaclePredictedState> result;
  int steps = static_cast<int>(
      config_.prediction_horizon_sec / config_.time_step_sec);
  for (int i = 0; i <= steps; ++i) {
    double t = i * config_.time_step_sec;
    ObstaclePredictedState state;
    state.relative_time_sec = t;
    state.x = x0 + vx * t + 0.5 * ax * t * t;
    state.y = y0 + vy * t + 0.5 * ay * t * t;
    state.heading_rad = 0.0;
    state.half_width = half_width;
    state.half_length = half_length;
    result.push_back(state);
  }
  return result;
}

}  // namespace safety
}  // namespace deepway
