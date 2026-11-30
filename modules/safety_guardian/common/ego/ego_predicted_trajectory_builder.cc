/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/ego_predicted_trajectory_builder.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "common/geometry/collision_buffer.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/trailer_kinematics.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

void FillSampleMirrorPolygon(const EgoGeometryConfig& ego_geometry, double x,
                             double y, double theta,
                             EgoPredictedTrajectorySample* sample) {
  if (sample == nullptr || !ego_geometry.enable_side_mirrors) {
    return;
  }
  // Extents grow (not InflatePolygon): outer/front/rear only; inner stays flush
  // to tractor. Buffer is mirror-only, not tractor's collision_buffer_m.
  const double buffer =
      std::max(0.0, ego_geometry.mirror_collision_buffer_m);
  sample->mirror_polygon = geom::BuildMirrorPolygon(
      {x, y}, theta, ego_geometry.ego_front_offset_m,
      ego_geometry.ego_half_width_m,
      ego_geometry.mirror_protrusion_m + buffer,
      ego_geometry.mirror_length_m + 2.0 * buffer,
      ego_geometry.mirror_rear_of_front_m - buffer);
}

// Assign each sample the ConvexHull coarse envelope of its time window
// (tractor and trailer separately). Window length = coarse_window_sec.
// Sample at time t belongs to window
//   [floor(t/w)*w, min(horizon, (floor(t/w)+1)*w)].
void FillSampleCoarseEnvelopes(double coarse_window_sec, double horizon_sec,
                               std::vector<EgoPredictedTrajectorySample>* samples) {
  if (samples == nullptr || samples->empty()) {
    return;
  }
  const double window =
      coarse_window_sec > geom::kEpsilon ? coarse_window_sec : 1.0;
  const double horizon = std::max(
      {0.0, horizon_sec, samples->back().relative_time});

  auto window_bounds = [&](double time_sec) {
    int window_idx = 0;
    if (window > geom::kEpsilon) {
      window_idx =
          static_cast<int>(std::floor((time_sec + 1.0e-12) / window));
      if (window_idx < 0) {
        window_idx = 0;
      }
    }
    const double t_begin = static_cast<double>(window_idx) * window;
    const double t_end = std::min(horizon, t_begin + window);
    return std::make_pair(t_begin, t_end);
  };

  std::size_t index = 0;
  while (index < samples->size()) {
    const auto bounds = window_bounds((*samples)[index].relative_time);
    const double t_begin = bounds.first;
    const double t_end = bounds.second;

    std::size_t end_index = index;
    while (end_index < samples->size()) {
      const auto sample_bounds =
          window_bounds((*samples)[end_index].relative_time);
      if (std::fabs(sample_bounds.first - t_begin) > geom::kEpsilon ||
          std::fabs(sample_bounds.second - t_end) > geom::kEpsilon) {
        break;
      }
      ++end_index;
    }
    if (end_index <= index) {
      end_index = index + 1;
    }

    std::vector<geom::Point2D> tractor_corners;
    std::vector<geom::Point2D> trailer_corners;
    tractor_corners.reserve((end_index - index) * 4U);
    trailer_corners.reserve((end_index - index) * 4U);
    for (std::size_t i = index; i < end_index; ++i) {
      const auto& sample = (*samples)[i];
      tractor_corners.insert(tractor_corners.end(),
                             sample.tractor_polygon.begin(),
                             sample.tractor_polygon.end());
      if (sample.trailer_valid) {
        trailer_corners.insert(trailer_corners.end(),
                               sample.trailer_polygon.begin(),
                               sample.trailer_polygon.end());
      }
    }
    geom::Polygon2D tractor_hull = geom::ConvexHull(std::move(tractor_corners));
    geom::Polygon2D trailer_hull = geom::ConvexHull(std::move(trailer_corners));
    const bool valid = tractor_hull.size() >= 3U || trailer_hull.size() >= 3U;

    for (std::size_t i = index; i < end_index; ++i) {
      auto& sample = (*samples)[i];
      sample.coarse_envelope_valid = valid;
      sample.coarse_window_t_begin = t_begin;
      sample.coarse_window_t_end = t_end;
      sample.tractor_coarse_envelope = tractor_hull;
      sample.trailer_coarse_envelope = trailer_hull;
    }
    index = end_index;
  }
}

void ExpandHorizonBoundsPoint(const geom::Point2D& point,
                              EgoPredictedHorizonBounds* bounds) {
  if (bounds == nullptr) {
    return;
  }
  if (!bounds->valid) {
    bounds->min_x = bounds->max_x = point.x;
    bounds->min_y = bounds->max_y = point.y;
    bounds->valid = true;
    return;
  }
  bounds->min_x = std::min(bounds->min_x, point.x);
  bounds->max_x = std::max(bounds->max_x, point.x);
  bounds->min_y = std::min(bounds->min_y, point.y);
  bounds->max_y = std::max(bounds->max_y, point.y);
}

void ExpandHorizonBoundsPolygon(const geom::Polygon2D& polygon,
                                EgoPredictedHorizonBounds* bounds) {
  for (const auto& point : polygon) {
    ExpandHorizonBoundsPoint(point, bounds);
  }
}

void FillHorizonBounds(const std::vector<EgoPredictedTrajectorySample>& samples,
                       EgoPredictedHorizonBounds* tractor_bounds,
                       EgoPredictedHorizonBounds* trailer_bounds) {
  if (tractor_bounds != nullptr) {
    *tractor_bounds = EgoPredictedHorizonBounds{};
  }
  if (trailer_bounds != nullptr) {
    *trailer_bounds = EgoPredictedHorizonBounds{};
  }
  for (const auto& sample : samples) {
    ExpandHorizonBoundsPolygon(sample.tractor_polygon, tractor_bounds);
    if (sample.trailer_valid) {
      ExpandHorizonBoundsPolygon(sample.trailer_polygon, trailer_bounds);
    }
  }
}

double InterpolateAngle(double start, double end, double ratio) {
  return geom::NormalizeAngle(start +
                              ratio * geom::NormalizeAngle(end - start));
}

bool IsUsablePathPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.theta);
}

bool ResolveEgoPositionForPath(const EgoModel& ego_model, double* ego_x,
                               double* ego_y) {
  if (ego_x == nullptr || ego_y == nullptr) {
    return false;
  }
  if (ego_model.HasState()) {
    const auto& ego = ego_model.State();
    if (!geom::IsFinite(ego.loc_x) || !geom::IsFinite(ego.loc_y)) {
      return false;
    }
    *ego_x = ego.loc_x;
    *ego_y = ego.loc_y;
    return true;
  }
  *ego_x = 0.0;
  *ego_y = 0.0;
  return true;
}

EgoPredictedPathPoint InterpolatePathPoint(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end, double ratio) {
  EgoPredictedPathPoint point;
  point.x = start.x + ratio * (end.x - start.x);
  point.y = start.y + ratio * (end.y - start.y);
  point.theta = InterpolateAngle(start.theta, end.theta, ratio);
  point.kappa = start.kappa + ratio * (end.kappa - start.kappa);
  point.theta_sub_valid = start.theta_sub_valid && end.theta_sub_valid;
  if (point.theta_sub_valid) {
    point.theta_sub = InterpolateAngle(start.theta_sub, end.theta_sub, ratio);
  }
  return point;
}

EgoPredictedPathPoint ToPathPoint(const WorldModelTrajectoryPoint& input) {
  EgoPredictedPathPoint point;
  point.x = input.x;
  point.y = input.y;
  point.theta = input.theta;
  point.theta_sub = input.theta_sub;
  point.theta_sub_valid = input.theta_sub_valid;
  point.kappa = input.kappa;
  return point;
}

bool BuildProjectedPathGeometry(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_path,
    std::vector<EgoPredictedPathPoint>* output) {
  if (output == nullptr) {
    return false;
  }
  output->clear();

  std::vector<WorldModelTrajectoryPoint> usable;
  usable.reserve(planning_path.size());
  for (const auto& point : planning_path) {
    if (IsUsablePathPoint(point)) {
      usable.emplace_back(point);
    }
  }
  if (usable.size() < 2U) {
    return false;
  }

  double ego_x = 0.0;
  double ego_y = 0.0;
  if (!ResolveEgoPositionForPath(ego_model, &ego_x, &ego_y)) {
    return false;
  }

  double best_distance_sq = std::numeric_limits<double>::infinity();
  std::size_t best_end_index = 0U;
  double best_ratio = 0.0;
  double best_x = 0.0;
  double best_y = 0.0;
  bool best_uses_front_extension = false;
  bool found = false;

  // Planning path points can start in front of the ego reference point. Use
  // the backward extension of the first segment in that case, otherwise a
  // clamped segment projection would incorrectly place t=0 at path.front().
  {
    const auto& start = usable[0];
    const auto& end = usable[1];
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    if (length_sq > geom::kEpsilon) {
      const double ratio =
          ((ego_x - start.x) * dx + (ego_y - start.y) * dy) / length_sq;
      if (ratio < 0.0) {
        best_x = start.x + ratio * dx;
        best_y = start.y + ratio * dy;
        best_distance_sq =
            geom::SquaredDistance({ego_x, ego_y}, {best_x, best_y});
        best_end_index = 1U;
        best_ratio = ratio;
        best_uses_front_extension = true;
        found = true;
      }
    }
  }
  for (std::size_t i = 1; i < usable.size(); ++i) {
    const auto& start = usable[i - 1];
    const auto& end = usable[i];
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    if (length_sq <= geom::kEpsilon) {
      continue;
    }
    const double ratio = geom::Clamp(
        ((ego_x - start.x) * dx + (ego_y - start.y) * dy) / length_sq, 0.0,
        1.0);
    const double x = start.x + ratio * dx;
    const double y = start.y + ratio * dy;
    const double distance_sq = geom::SquaredDistance({ego_x, ego_y}, {x, y});
    if (distance_sq < best_distance_sq) {
      best_distance_sq = distance_sq;
      best_end_index = i;
      best_ratio = ratio;
      best_x = x;
      best_y = y;
      best_uses_front_extension = false;
      found = true;
    }
  }
  if (!found) {
    return false;
  }

  EgoPredictedPathPoint projected =
      best_uses_front_extension
          ? ToPathPoint(usable.front())
          : InterpolatePathPoint(usable[best_end_index - 1],
                                 usable[best_end_index], best_ratio);
  projected.x = best_x;
  projected.y = best_y;
  projected.s = 0.0;
  output->emplace_back(projected);

  const std::size_t first_forward_index =
      best_uses_front_extension ? 0U : best_end_index;
  for (std::size_t i = first_forward_index; i < usable.size(); ++i) {
    EgoPredictedPathPoint point = ToPathPoint(usable[i]);
    const auto& previous = output->back();
    const double ds = std::hypot(point.x - previous.x, point.y - previous.y);
    if (ds <= geom::kEpsilon) {
      continue;
    }
    point.s = previous.s + ds;
    output->emplace_back(point);
  }
  return !output->empty();
}

bool SamplePathAtS(const std::vector<EgoPredictedPathPoint>& path,
                   double path_s, EgoPredictedPathPoint* sample) {
  if (sample == nullptr || path.empty() || !geom::IsFinite(path_s)) {
    return false;
  }
  const double query_s = std::max(0.0, path_s);
  if (query_s <= path.front().s + geom::kEpsilon) {
    *sample = path.front();
    sample->s = query_s;
    return true;
  }
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto& start = path[i - 1];
    const auto& end = path[i];
    if (query_s > end.s + geom::kEpsilon) {
      continue;
    }
    const double ds = end.s - start.s;
    const double ratio = ds > geom::kEpsilon
                             ? geom::Clamp((query_s - start.s) / ds, 0.0, 1.0)
                             : 0.0;
    sample->x = start.x + ratio * (end.x - start.x);
    sample->y = start.y + ratio * (end.y - start.y);
    sample->theta = InterpolateAngle(start.theta, end.theta, ratio);
    sample->kappa = start.kappa + ratio * (end.kappa - start.kappa);
    sample->theta_sub_valid = start.theta_sub_valid && end.theta_sub_valid;
    if (sample->theta_sub_valid) {
      sample->theta_sub =
          InterpolateAngle(start.theta_sub, end.theta_sub, ratio);
    }
    sample->s = query_s;
    return true;
  }

  *sample = path.back();
  const double extension_s = query_s - path.back().s;
  // Continue the planning curve instead of discarding its terminal curvature.
  // The midpoint/sinc form also handles a straight or nearly straight tail
  // without subtracting nearly equal sine/cosine values.
  const double kappa = geom::IsFinite(sample->kappa) ? sample->kappa : 0.0;
  const double half_turn = 0.5 * kappa * extension_s;
  const double sinc = std::fabs(half_turn) > geom::kEpsilon
                          ? std::sin(half_turn) / half_turn
                          : 1.0;
  const double chord = extension_s * sinc;
  sample->x += chord * std::cos(sample->theta + half_turn);
  sample->y += chord * std::sin(sample->theta + half_turn);
  sample->theta = geom::NormalizeAngle(sample->theta + 2.0 * half_turn);
  sample->kappa = kappa;
  sample->s = query_s;
  sample->theta_sub_valid = false;
  return true;
}

double EmaAlpha(double delta_time_sec, double time_constant_sec) {
  if (time_constant_sec <= geom::kEpsilon) {
    return 1.0;
  }
  return geom::Clamp(1.0 - std::exp(-delta_time_sec / time_constant_sec), 0.0,
                     1.0);
}

double DistanceAtTime(double speed_mps, double acceleration_mps2,
                      double time_sec) {
  if (acceleration_mps2 < -geom::kEpsilon) {
    const double stop_time = speed_mps / -acceleration_mps2;
    const double integration_time = std::min(time_sec, stop_time);
    return std::max(
        0.0, speed_mps * integration_time +
                 0.5 * acceleration_mps2 * integration_time * integration_time);
  }
  return std::max(0.0, speed_mps * time_sec +
                           0.5 * acceleration_mps2 * time_sec * time_sec);
}

double SpeedAtTime(double speed_mps, double acceleration_mps2,
                   double time_sec) {
  return std::max(0.0, speed_mps + acceleration_mps2 * time_sec);
}

double EffectivePredictionAcceleration(double acceleration_mps2,
                                     double deadband_mps2) {
  if (deadband_mps2 <= geom::kEpsilon) {
    return acceleration_mps2;
  }
  if (std::fabs(acceleration_mps2) <= deadband_mps2) {
    return 0.0;
  }
  return acceleration_mps2;
}

}  // namespace

void EgoLongitudinalMotionEstimator::Reset() {
  initialized_ = false;
  last_timestamp_sec_ = 0.0;
  filtered_speed_mps_ = 0.0;
  filtered_acceleration_mps2_ = 0.0;
}

EgoLongitudinalMotionEstimate EgoLongitudinalMotionEstimator::Update(
    double timestamp_sec, double localization_speed_mps,
    const EgoPredictedTrajectoryConfig& config) {
  EgoLongitudinalMotionEstimate estimate;
  if (!geom::IsFinite(timestamp_sec) || timestamp_sec <= 0.0 ||
      !geom::IsFinite(localization_speed_mps)) {
    return estimate;
  }
  const double speed_mps = std::max(0.0, localization_speed_mps);
  if (!initialized_) {
    initialized_ = true;
    last_timestamp_sec_ = timestamp_sec;
    filtered_speed_mps_ = speed_mps;
    filtered_acceleration_mps2_ = 0.0;
  } else {
    const double delta_time_sec = timestamp_sec - last_timestamp_sec_;
    const double max_gap_sec =
        std::max(geom::kEpsilon, config.max_filter_gap_sec);
    if (delta_time_sec < -geom::kEpsilon || delta_time_sec > max_gap_sec) {
      Reset();
      initialized_ = true;
      last_timestamp_sec_ = timestamp_sec;
      filtered_speed_mps_ = speed_mps;
    } else if (delta_time_sec > geom::kEpsilon) {
      const double previous_speed_mps = filtered_speed_mps_;
      const double speed_alpha =
          EmaAlpha(delta_time_sec, config.speed_filter_time_constant_sec);
      filtered_speed_mps_ += speed_alpha * (speed_mps - filtered_speed_mps_);
      const double acceleration_mps2 =
          (filtered_speed_mps_ - previous_speed_mps) / delta_time_sec;
      const double acceleration_alpha = EmaAlpha(
          delta_time_sec, config.acceleration_filter_time_constant_sec);
      filtered_acceleration_mps2_ +=
          acceleration_alpha *
          (acceleration_mps2 - filtered_acceleration_mps2_);
      last_timestamp_sec_ = timestamp_sec;
    }
  }
  estimate.valid = initialized_;
  estimate.speed_mps = filtered_speed_mps_;
  estimate.acceleration_mps2 = filtered_acceleration_mps2_;
  return estimate;
}

void EgoYawRateEstimator::Reset() {
  initialized_ = false;
  last_timestamp_sec_ = 0.0;
  filtered_yaw_rate_radps_ = 0.0;
}

double EgoYawRateEstimator::UpdateWithTimeConstant(
    double timestamp_sec, double raw_yaw_rate_radps, double time_constant_sec,
    double max_filter_gap_sec) {
  if (!geom::IsFinite(timestamp_sec) || timestamp_sec <= 0.0 ||
      !geom::IsFinite(raw_yaw_rate_radps)) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  if (!initialized_) {
    initialized_ = true;
    last_timestamp_sec_ = timestamp_sec;
    filtered_yaw_rate_radps_ = raw_yaw_rate_radps;
    return filtered_yaw_rate_radps_;
  }

  const double delta_time_sec = timestamp_sec - last_timestamp_sec_;
  const double max_gap_sec = std::max(geom::kEpsilon, max_filter_gap_sec);
  if (delta_time_sec < -geom::kEpsilon || delta_time_sec > max_gap_sec) {
    Reset();
    initialized_ = true;
    last_timestamp_sec_ = timestamp_sec;
    filtered_yaw_rate_radps_ = raw_yaw_rate_radps;
    return filtered_yaw_rate_radps_;
  }

  if (delta_time_sec > geom::kEpsilon) {
    const double alpha = EmaAlpha(delta_time_sec, time_constant_sec);
    filtered_yaw_rate_radps_ +=
        alpha * (raw_yaw_rate_radps - filtered_yaw_rate_radps_);
    last_timestamp_sec_ = timestamp_sec;
  }
  return filtered_yaw_rate_radps_;
}

double EgoYawRateEstimator::Update(
    double timestamp_sec, double raw_yaw_rate_radps,
    const EgoPredictedTrajectoryConfig& config) {
  return UpdateWithTimeConstant(timestamp_sec, raw_yaw_rate_radps,
                                config.yaw_rate_filter_time_constant_sec,
                                config.max_filter_gap_sec);
}

namespace {

double BilinearClampLookup(const std::vector<double>& xs,
                            const std::vector<double>& ys,
                            const std::vector<double>& zs, double x,
                            double y) {
  const int nx = static_cast<int>(xs.size());
  const int ny = static_cast<int>(ys.size());
  if (nx <= 0 || ny <= 0 ||
      static_cast<int>(zs.size()) != nx * ny) {
    return 0.0;
  }
  auto axis_bracket = [](const std::vector<double>& axis, double v, int* i0,
                         int* i1, double* t) {
    const int n = static_cast<int>(axis.size());
    if (v <= axis.front()) {
      *i0 = 0;
      *i1 = 0;
      *t = 0.0;
      return;
    }
    if (v >= axis.back()) {
      *i0 = n - 1;
      *i1 = n - 1;
      *t = 0.0;
      return;
    }
    for (int i = 1; i < n; ++i) {
      if (v <= axis[i]) {
        *i0 = i - 1;
        *i1 = i;
        const double span = axis[i] - axis[i - 1];
        *t = span > 1.0e-12 ? (v - axis[i - 1]) / span : 0.0;
        return;
      }
    }
    *i0 = n - 1;
    *i1 = n - 1;
    *t = 0.0;
  };
  int ix0 = 0;
  int ix1 = 0;
  int iy0 = 0;
  int iy1 = 0;
  double tx = 0.0;
  double ty = 0.0;
  axis_bracket(xs, x, &ix0, &ix1, &tx);
  axis_bracket(ys, y, &iy0, &iy1, &ty);
  const auto at = [&](int ix, int iy) {
    return zs[static_cast<std::size_t>(ix) * static_cast<std::size_t>(ny) +
              static_cast<std::size_t>(iy)];
  };
  const double z00 = at(ix0, iy0);
  const double z01 = at(ix0, iy1);
  const double z10 = at(ix1, iy0);
  const double z11 = at(ix1, iy1);
  const double z0 = z00 + ty * (z01 - z00);
  const double z1 = z10 + ty * (z11 - z10);
  return z0 + tx * (z1 - z0);
}

}  // namespace

void EgoYawRateSanitizer::Reset() {
  has_last_timestamp_ = false;
  last_timestamp_sec_ = 0.0;
  has_last_out_ = false;
  last_out_yaw_rate_radps_ = 0.0;
  has_last_steer_ = false;
  last_steer_angle_rad_ = 0.0;
}

double EgoYawRateSanitizer::Update(
    double timestamp_sec, double yaw_rate_radps, double speed_mps,
    bool steer_valid, double steer_angle_rad, double wheel_base_m,
    double steering_ratio, const EgoPredictedTrajectoryConfig& config,
    bool* clamped) {
  if (clamped != nullptr) {
    *clamped = false;
  }
  if (!geom::IsFinite(timestamp_sec) || timestamp_sec <= 0.0 ||
      !geom::IsFinite(yaw_rate_radps)) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  const double max_gap_sec =
      std::max(geom::kEpsilon, config.max_filter_gap_sec);
  if (has_last_timestamp_) {
    const double delta_time_sec = timestamp_sec - last_timestamp_sec_;
    if (delta_time_sec < -geom::kEpsilon || delta_time_sec > max_gap_sec) {
      has_last_out_ = false;
      last_out_yaw_rate_radps_ = 0.0;
      has_last_steer_ = false;
      last_steer_angle_rad_ = 0.0;
    }
  }
  has_last_timestamp_ = true;
  last_timestamp_sec_ = timestamp_sec;

  const bool table_on = config.yaw_rate_steer_delta_table_enabled;
  const bool bike_on = config.yaw_rate_steer_bicycle_band_enabled;
  const bool speed_ok = geom::IsFinite(speed_mps) &&
                        speed_mps > config.yaw_rate_steer_validate_min_speed_mps;

  double out = yaw_rate_radps;
  if ((table_on || bike_on) && speed_ok) {
    bool have_table = false;
    double table_lo = 0.0;
    double table_hi = 0.0;
    if (table_on && has_last_out_) {
      const double deadzone =
          std::max(0.0, config.yaw_rate_steer_delta_deadzone_radps);
      double d_lo = -deadzone;
      double d_hi = deadzone;
      const bool use_steer_budget =
          steer_valid && geom::IsFinite(steer_angle_rad) && has_last_steer_;
      if (use_steer_budget) {
        constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
        const double delta_steer_deg =
            (steer_angle_rad - last_steer_angle_rad_) * kRadToDeg;
        const double abs_delta_steer_deg = std::fabs(delta_steer_deg);
        const double eps_deg =
            std::max(0.0, config.yaw_rate_steer_delta_eps_deg);
        double budget = BilinearClampLookup(
            config.yaw_rate_steer_delta_speed_mps,
            config.yaw_rate_steer_delta_abs_deg,
            config.yaw_rate_steer_delta_max_dw_radps, speed_mps,
            abs_delta_steer_deg);
        if (!geom::IsFinite(budget) || budget < 0.0) {
          budget = 0.0;
        }
        budget = std::max(budget, deadzone);
        if (abs_delta_steer_deg >= eps_deg - geom::kEpsilon) {
          if (delta_steer_deg > 0.0) {
            d_lo = -deadzone;
            d_hi = budget;
          } else {
            d_lo = -budget;
            d_hi = deadzone;
          }
        }
      }
      table_lo = last_out_yaw_rate_radps_ + d_lo;
      table_hi = last_out_yaw_rate_radps_ + d_hi;
      have_table = true;
    }

    bool have_bike = false;
    double bike_lo = 0.0;
    double bike_hi = 0.0;
    if (bike_on && steer_valid && geom::IsFinite(steer_angle_rad) &&
        geom::IsFinite(wheel_base_m) && wheel_base_m > geom::kEpsilon &&
        geom::IsFinite(steering_ratio) && steering_ratio > geom::kEpsilon) {
      const double front_wheel = steer_angle_rad / steering_ratio;
      const double omega_bike =
          speed_mps * std::tan(front_wheel) / wheel_base_m;
      if (geom::IsFinite(omega_bike)) {
        const double tol =
            std::max(0.0, config.yaw_rate_steer_bicycle_abs_tol_radps);
        bike_lo = omega_bike - tol;
        bike_hi = omega_bike + tol;
        have_bike = true;
      }
    }

    if (have_table && have_bike) {
      const double lo = std::max(table_lo, bike_lo);
      const double hi = std::min(table_hi, bike_hi);
      if (lo <= hi + geom::kEpsilon) {
        out = geom::Clamp(yaw_rate_radps, lo, hi);
      } else {
        // Empty intersection: fall back to table only.
        out = geom::Clamp(yaw_rate_radps, table_lo, table_hi);
      }
    } else if (have_table) {
      out = geom::Clamp(yaw_rate_radps, table_lo, table_hi);
    } else if (have_bike) {
      out = geom::Clamp(yaw_rate_radps, bike_lo, bike_hi);
    }

    if (clamped != nullptr &&
        std::fabs(out - yaw_rate_radps) > 1.0e-9) {
      *clamped = true;
    }
  }

  has_last_out_ = true;
  last_out_yaw_rate_radps_ = out;
  if (steer_valid && geom::IsFinite(steer_angle_rad)) {
    has_last_steer_ = true;
    last_steer_angle_rad_ = steer_angle_rad;
  } else {
    has_last_steer_ = false;
  }
  return out;
}

void BuildEgoPredictedTrajectory(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_path,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    EgoPredictedTrajectory* predicted_trajectory) {
  if (predicted_trajectory == nullptr) {
    return;
  }
  predicted_trajectory->Clear();
  predicted_trajectory->source = EgoPredictedTrajectorySource::PLANNING;
  predicted_trajectory->sample_dt_sec = trajectory_config.sample_dt_sec;
  predicted_trajectory->path_valid = BuildProjectedPathGeometry(
      ego_model, planning_path, &predicted_trajectory->path_points);
  if (predicted_trajectory->HasPathGeometry()) {
    auto tractor_path = predicted_trajectory->PathPointsAsTrajectory();
    geom::AnnotateTrajectoryTrailerFromEgo(ego_model, trailer_config,
                                           &tractor_path);
    for (std::size_t i = 0; i < tractor_path.size(); ++i) {
      predicted_trajectory->path_points[i].theta_sub =
          tractor_path[i].theta_sub;
      predicted_trajectory->path_points[i].theta_sub_valid =
          tractor_path[i].theta_sub_valid;
    }
  }
  if (!trajectory_config.enabled || !motion.valid ||
      !predicted_trajectory->HasPathGeometry()) {
    return;
  }

  const double sample_dt = trajectory_config.sample_dt_sec > geom::kEpsilon
                               ? trajectory_config.sample_dt_sec
                               : 0.2;
  const double horizon = std::max(0.0, trajectory_config.max_horizon_sec);
  predicted_trajectory->sample_dt_sec = sample_dt;
  predicted_trajectory->horizon_sec = horizon;
  predicted_trajectory->coarse_window_sec =
      trajectory_config.coarse_window_sec > geom::kEpsilon
          ? trajectory_config.coarse_window_sec
          : 1.0;

  double tractor_front = std::max(0.0, ego_geometry.ego_front_offset_m);
  double tractor_rear = std::max(0.0, ego_geometry.ego_rear_offset_m);
  double tractor_half = std::max(0.0, ego_geometry.ego_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m, &tractor_front,
                              &tractor_rear, &tractor_half);
  const bool trailer_enabled = ego_model.HasChassis() &&
                               ego_model.Chassis().trailer_jointed &&
                               trailer_config.enabled;

  double trailer_heading = 0.0;
  const bool trailer_heading_ready =
      trailer_enabled &&
      geom::ResolveInitialTrailerHeading(
          ego_model, predicted_trajectory->path_points.front().theta,
          &trailer_heading);
  const double rear_axle_to_hitch =
      std::max(0.0, trailer_config.tractor_rear_axle_to_hitch_m);
  const double hitch_to_axle =
      trailer_config.hitch_to_trailer_axle_m > geom::kEpsilon
          ? trailer_config.hitch_to_trailer_axle_m
          : 9.0;
  double trailer_front =
      std::max(0.0, trailer_config.trailer_front_offset_m);
  double trailer_rear =
      std::max(0.0, trailer_config.trailer_rear_offset_m);
  double trailer_half =
      std::max(0.0, trailer_config.trailer_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m, &trailer_front,
                              &trailer_rear, &trailer_half);

  const double prediction_acceleration = EffectivePredictionAcceleration(
      motion.acceleration_mps2,
      trajectory_config.acceleration_deadband_mps2);

  geom::Point2D previous_hitch;
  bool has_previous_hitch = false;
  auto append_sample = [&](double time_sec) {
    const double path_s =
        DistanceAtTime(motion.speed_mps, prediction_acceleration, time_sec);
    EgoPredictedPathPoint path_point;
    if (!SamplePathAtS(predicted_trajectory->path_points, path_s,
                       &path_point)) {
      return;
    }
    EgoPredictedTrajectorySample sample;
    sample.relative_time = time_sec;
    sample.path_s = path_s;
    sample.x = path_point.x;
    sample.y = path_point.y;
    sample.theta = path_point.theta;
    sample.kappa = path_point.kappa;
    sample.v =
        SpeedAtTime(motion.speed_mps, prediction_acceleration, time_sec);
    const bool stopped_by_deceleration =
        prediction_acceleration < -geom::kEpsilon &&
        time_sec >= motion.speed_mps / -prediction_acceleration - geom::kEpsilon;
    sample.a = stopped_by_deceleration ? 0.0 : prediction_acceleration;
    sample.tractor_polygon = geom::BuildVehicleBoxFromReference(
        {sample.x, sample.y}, sample.theta, tractor_front, tractor_rear,
        tractor_half);
    FillSampleMirrorPolygon(ego_geometry, sample.x, sample.y, sample.theta,
                            &sample);
    FillSampleMirrorPolygon(ego_geometry, sample.x, sample.y, sample.theta,
                            &sample);

    if (trailer_heading_ready) {
      const geom::Point2D hitch = geom::HitchFromTractorRearAxle(
          sample.x, sample.y, sample.theta, rear_axle_to_hitch);
      if (has_previous_hitch) {
        geom::IntegrateTrailerHeading(previous_hitch, hitch, hitch_to_axle,
                                      &trailer_heading);
      }
      sample.trailer_valid = true;
      sample.trailer_heading = trailer_heading;
      sample.trailer_axle_x =
          hitch.x - hitch_to_axle * std::cos(trailer_heading);
      sample.trailer_axle_y =
          hitch.y - hitch_to_axle * std::sin(trailer_heading);
      sample.trailer_polygon = geom::BuildVehicleBoxFromReference(
          {sample.trailer_axle_x, sample.trailer_axle_y}, trailer_heading,
          trailer_front, trailer_rear, trailer_half);
      previous_hitch = hitch;
      has_previous_hitch = true;
    }
    predicted_trajectory->trajectory_samples.emplace_back(std::move(sample));
  };

  for (double time_sec = 0.0; time_sec < horizon - geom::kEpsilon;
       time_sec += sample_dt) {
    append_sample(time_sec);
  }
  append_sample(horizon);
  FillSampleCoarseEnvelopes(predicted_trajectory->coarse_window_sec,
                            predicted_trajectory->horizon_sec,
                            &predicted_trajectory->trajectory_samples);
  FillHorizonBounds(predicted_trajectory->trajectory_samples,
                    &predicted_trajectory->horizon_tractor_bounds,
                    &predicted_trajectory->horizon_trailer_bounds);
  predicted_trajectory->trajectory_valid =
      !predicted_trajectory->trajectory_samples.empty();
}

void BuildEgoPredictedFromTimedTrajectory(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& timed_trajectory,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    EgoPredictedTrajectory* predicted_trajectory) {
  if (predicted_trajectory == nullptr) {
    return;
  }
  predicted_trajectory->Clear();
  predicted_trajectory->source = EgoPredictedTrajectorySource::PLANNING;
  predicted_trajectory->sample_dt_sec = trajectory_config.sample_dt_sec;
  if (!trajectory_config.enabled) {
    return;
  }

  const double horizon = std::max(0.0, trajectory_config.max_horizon_sec);
  predicted_trajectory->horizon_sec = horizon;
  predicted_trajectory->coarse_window_sec =
      trajectory_config.coarse_window_sec > geom::kEpsilon
          ? trajectory_config.coarse_window_sec
          : 1.0;

  double tractor_front = std::max(0.0, ego_geometry.ego_front_offset_m);
  double tractor_rear = std::max(0.0, ego_geometry.ego_rear_offset_m);
  double tractor_half = std::max(0.0, ego_geometry.ego_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m, &tractor_front,
                              &tractor_rear, &tractor_half);
  const bool trailer_enabled = ego_model.HasChassis() &&
                               ego_model.Chassis().trailer_jointed &&
                               trailer_config.enabled;

  double trailer_heading = 0.0;
  bool trailer_heading_ready = false;
  const double rear_axle_to_hitch =
      std::max(0.0, trailer_config.tractor_rear_axle_to_hitch_m);
  const double hitch_to_axle =
      trailer_config.hitch_to_trailer_axle_m > geom::kEpsilon
          ? trailer_config.hitch_to_trailer_axle_m
          : 9.0;
  double trailer_front = std::max(0.0, trailer_config.trailer_front_offset_m);
  double trailer_rear = std::max(0.0, trailer_config.trailer_rear_offset_m);
  double trailer_half = std::max(0.0, trailer_config.trailer_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m, &trailer_front,
                              &trailer_rear, &trailer_half);

  geom::Point2D previous_hitch;
  bool has_previous_hitch = false;
  double previous_x = 0.0;
  double previous_y = 0.0;
  bool has_previous_pose = false;
  double accumulated_s = 0.0;

  const auto append_sample = [&](const WorldModelTrajectoryPoint& point) {
    if (has_previous_pose) {
      accumulated_s += std::hypot(point.x - previous_x, point.y - previous_y);
    }
    previous_x = point.x;
    previous_y = point.y;
    has_previous_pose = true;

    const double path_s =
        geom::IsFinite(point.s) ? point.s : accumulated_s;
    const double kappa = geom::IsFinite(point.kappa) ? point.kappa : 0.0;

    EgoPredictedPathPoint path_point;
    path_point.x = point.x;
    path_point.y = point.y;
    path_point.theta = point.theta;
    path_point.kappa = kappa;
    path_point.s = path_s;
    predicted_trajectory->path_points.emplace_back(path_point);

    if (!trailer_heading_ready && trailer_enabled) {
      trailer_heading_ready = geom::ResolveInitialTrailerHeading(
          ego_model, point.theta, &trailer_heading);
    }

    EgoPredictedTrajectorySample sample;
    sample.relative_time = point.relative_time;
    sample.path_s = path_s;
    sample.x = point.x;
    sample.y = point.y;
    sample.theta = point.theta;
    sample.kappa = kappa;
    sample.v = geom::IsFinite(point.v) ? point.v : 0.0;
    sample.a = geom::IsFinite(point.a) ? point.a : 0.0;
    sample.tractor_polygon = geom::BuildVehicleBoxFromReference(
        {sample.x, sample.y}, sample.theta, tractor_front, tractor_rear,
        tractor_half);
    FillSampleMirrorPolygon(ego_geometry, sample.x, sample.y, sample.theta,
                            &sample);

    if (trailer_heading_ready) {
      const geom::Point2D hitch = geom::HitchFromTractorRearAxle(
          sample.x, sample.y, sample.theta, rear_axle_to_hitch);
      if (has_previous_hitch) {
        geom::IntegrateTrailerHeading(previous_hitch, hitch, hitch_to_axle,
                                      &trailer_heading);
      }
      sample.trailer_valid = true;
      sample.trailer_heading = trailer_heading;
      sample.trailer_axle_x =
          hitch.x - hitch_to_axle * std::cos(trailer_heading);
      sample.trailer_axle_y =
          hitch.y - hitch_to_axle * std::sin(trailer_heading);
      sample.trailer_polygon = geom::BuildVehicleBoxFromReference(
          {sample.trailer_axle_x, sample.trailer_axle_y}, trailer_heading,
          trailer_front, trailer_rear, trailer_half);
      previous_hitch = hitch;
      has_previous_hitch = true;
    }
    predicted_trajectory->trajectory_samples.emplace_back(std::move(sample));
  };

  const WorldModelTrajectoryPoint* previous = nullptr;
  for (const auto& point : timed_trajectory) {
    if (!IsUsablePathPoint(point) || !geom::IsFinite(point.relative_time)) {
      previous = nullptr;
      continue;
    }
    if (point.relative_time < -geom::kEpsilon) {
      previous = &point;
      continue;
    }
    if (point.relative_time > horizon + geom::kEpsilon) break;
    if (predicted_trajectory->trajectory_samples.empty()) {
      if (std::fabs(point.relative_time) <= geom::kEpsilon) {
        auto zero = point;
        zero.relative_time = 0.0;
        append_sample(zero);
        previous = &point;
        continue;
      }
      // Timed planning points straddle the current frame, but need not contain
      // exactly t=0. Interpolate the current pose without retiming raw points.
      if (previous != nullptr && previous->relative_time < 0.0) {
        const double ratio = -previous->relative_time /
                             (point.relative_time - previous->relative_time);
        const auto pose = InterpolatePathPoint(*previous, point, ratio);
        WorldModelTrajectoryPoint zero = point;
        zero.relative_time = 0.0;
        zero.x = pose.x;
        zero.y = pose.y;
        zero.theta = pose.theta;
        zero.kappa = pose.kappa;
        zero.s = previous->s + ratio * (point.s - previous->s);
        zero.v = previous->v + ratio * (point.v - previous->v);
        zero.a = previous->a + ratio * (point.a - previous->a);
        append_sample(zero);
      }
    }
    append_sample(point);
    previous = &point;
  }

  predicted_trajectory->path_valid =
      !predicted_trajectory->path_points.empty();
  if (predicted_trajectory->trajectory_samples.empty()) {
    return;
  }
  FillSampleCoarseEnvelopes(predicted_trajectory->coarse_window_sec,
                            predicted_trajectory->horizon_sec,
                            &predicted_trajectory->trajectory_samples);
  FillHorizonBounds(predicted_trajectory->trajectory_samples,
                    &predicted_trajectory->horizon_tractor_bounds,
                    &predicted_trajectory->horizon_trailer_bounds);
  predicted_trajectory->trajectory_valid = true;
}

void BuildEgoPredictedTrajectoryFromVehicleMotion(
    const EgoModel& ego_model,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    double wheel_base_m,
    double steering_ratio,
    EgoPredictedTrajectory* predicted_trajectory) {
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego_model, motion, trajectory_config, ego_geometry,
      trailer_config, wheel_base_m, steering_ratio,
      std::numeric_limits<double>::quiet_NaN(), predicted_trajectory);
}

void BuildEgoPredictedTrajectoryFromVehicleMotion(
    const EgoModel& ego_model,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config,
    double wheel_base_m,
    double steering_ratio,
    double filtered_yaw_rate_radps,
    EgoPredictedTrajectory* predicted_trajectory) {
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego_model, motion, trajectory_config, ego_geometry, trailer_config,
      wheel_base_m, steering_ratio, filtered_yaw_rate_radps, true, true,
      predicted_trajectory);
}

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
    EgoPredictedTrajectory* predicted_trajectory) {
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego_model, motion, trajectory_config, ego_geometry, trailer_config,
      wheel_base_m, steering_ratio, filtered_yaw_rate_radps,
      build_collision_geometry, build_collision_geometry,
      predicted_trajectory);
}

namespace {

constexpr double kKappaPathMinIntervalM = 0.05;

double Smoothstep01(double u) {
  const double x = geom::Clamp(u, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

bool LookupKappaByS(const std::vector<WorldModelTrajectoryPoint>& kappa_path,
                    double path_s, double* kappa) {
  if (kappa == nullptr || kappa_path.size() < 2U) {
    return false;
  }
  const WorldModelTrajectoryPoint* previous = nullptr;
  for (const auto& point : kappa_path) {
    if (!geom::IsFinite(point.s) || !geom::IsFinite(point.kappa)) {
      continue;
    }
    if (previous == nullptr) {
      previous = &point;
      continue;
    }
    const double s0 = previous->s;
    const double s1 = point.s;
    if (s1 + geom::kEpsilon < s0) {
      previous = &point;
      continue;
    }
    if (path_s <= s0 + geom::kEpsilon) {
      *kappa = previous->kappa;
      return true;
    }
    if (path_s <= s1 + geom::kEpsilon) {
      const double span = s1 - s0;
      const double ratio =
          span > geom::kEpsilon ? (path_s - s0) / span : 0.0;
      *kappa = previous->kappa + ratio * (point.kappa - previous->kappa);
      return true;
    }
    previous = &point;
  }
  if (previous != nullptr && geom::IsFinite(previous->kappa)) {
    *kappa = previous->kappa;
    return true;
  }
  return false;
}

int CountUsableKappaPoints(
    const std::vector<WorldModelTrajectoryPoint>* kappa_path) {
  if (kappa_path == nullptr) {
    return 0;
  }
  int count = 0;
  for (const auto& point : *kappa_path) {
    if (geom::IsFinite(point.s) && geom::IsFinite(point.kappa)) {
      ++count;
    }
  }
  return count;
}

// 0 = constant ω0, 1 = ω0 → v·κ(blend_kappa_path) smoothstep.
int ResolveYawRateRolloutMode(const VehicleMotionYawRateOptions& options) {
  if (!options.kappa_blend_enable) {
    return 0;
  }
  if (CountUsableKappaPoints(options.blend_kappa_path) >= 2) {
    return 1;
  }
  return 0;
}


}  // namespace

std::vector<WorldModelTrajectoryPoint> BuildKappaPathFromXyPoints(
    const std::vector<WorldModelTrajectoryPoint>& points) {
  std::vector<WorldModelTrajectoryPoint> path;
  path.reserve(points.size());
  for (const auto& point : points) {
    if (!geom::IsFinite(point.x) || !geom::IsFinite(point.y)) {
      continue;
    }
    if (path.empty()) {
      WorldModelTrajectoryPoint sample = point;
      sample.s = 0.0;
      sample.kappa = 0.0;
      if (!geom::IsFinite(sample.theta)) {
        sample.theta = 0.0;
      }
      path.push_back(sample);
      continue;
    }
    WorldModelTrajectoryPoint& previous = path.back();
    const double dx = point.x - previous.x;
    const double dy = point.y - previous.y;
    const double ds = std::hypot(dx, dy);
    if (ds < kKappaPathMinIntervalM) {
      continue;
    }
    WorldModelTrajectoryPoint sample = point;
    sample.s = previous.s + ds;
    sample.theta = geom::IsFinite(point.theta) ? point.theta
                                               : std::atan2(dy, dx);
    if (path.size() == 1U && std::fabs(previous.theta) <= geom::kEpsilon &&
        !geom::IsFinite(points.front().theta)) {
      previous.theta = sample.theta;
    }
    sample.kappa = geom::NormalizeAngle(sample.theta - previous.theta) / ds;
    path.push_back(sample);
  }
  if (path.size() < 2U) {
    path.clear();
  }
  return path;
}

void SmoothKappaPathAlongS(std::vector<WorldModelTrajectoryPoint>* path) {
  if (path == nullptr || path->size() < 3U) {
    return;
  }
  std::vector<double> smoothed(path->size(), 0.0);
  smoothed.front() = path->front().kappa;
  smoothed.back() = path->back().kappa;
  for (std::size_t i = 1; i + 1U < path->size(); ++i) {
    smoothed[i] =
        (path->at(i - 1U).kappa + path->at(i).kappa + path->at(i + 1U).kappa) /
        3.0;
  }
  for (std::size_t i = 0; i < path->size(); ++i) {
    path->at(i).kappa = smoothed[i];
  }
}

void EgoKappaPathFilter::Reset() {
  initialized_ = false;
  last_timestamp_sec_ = 0.0;
  ds_m_ = 1.0;
  kappa_ema_.clear();
}

std::vector<WorldModelTrajectoryPoint> EgoKappaPathFilter::Update(
    const std::vector<WorldModelTrajectoryPoint>& measured_path,
    double timestamp_sec, double s_max_m,
    const EgoPredictedTrajectoryConfig& config) {
  std::vector<WorldModelTrajectoryPoint> working = measured_path;
  SmoothKappaPathAlongS(&working);
  if (working.size() < 2U) {
    Reset();
    return {};
  }

  const double filter_tc = config.yaw_rate_kappa_path_filter_time_constant_sec;
  const double ds =
      std::max(0.2, config.yaw_rate_kappa_path_sample_ds_m > geom::kEpsilon
                        ? config.yaw_rate_kappa_path_sample_ds_m
                        : 1.0);
  const double path_s_max = working.back().s;
  const double horizon_s =
      s_max_m > geom::kEpsilon ? std::min(s_max_m, path_s_max) : path_s_max;
  if (horizon_s < ds) {
    if (filter_tc <= geom::kEpsilon) {
      return working;
    }
  }

  const std::size_t count =
      static_cast<std::size_t>(std::floor(horizon_s / ds)) + 1U;
  std::vector<double> measured_kappa(count, 0.0);
  for (std::size_t i = 0; i < count; ++i) {
    const double s = static_cast<double>(i) * ds;
    double kappa = 0.0;
    if (!LookupKappaByS(working, s, &kappa)) {
      kappa = 0.0;
    }
    measured_kappa[i] = kappa;
  }

  if (filter_tc <= geom::kEpsilon) {
    std::vector<WorldModelTrajectoryPoint> out;
    out.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      WorldModelTrajectoryPoint sample;
      sample.s = static_cast<double>(i) * ds;
      sample.kappa = measured_kappa[i];
      out.push_back(sample);
    }
    return out;
  }

  if (!geom::IsFinite(timestamp_sec) || timestamp_sec <= 0.0) {
    return working;
  }

  const double max_gap_sec =
      std::max(geom::kEpsilon, config.max_filter_gap_sec);
  if (!initialized_ || std::fabs(ds_m_ - ds) > 1.0e-9) {
    initialized_ = true;
    last_timestamp_sec_ = timestamp_sec;
    ds_m_ = ds;
    kappa_ema_ = measured_kappa;
  } else {
    if (kappa_ema_.size() < count) {
      const std::size_t old_size = kappa_ema_.size();
      kappa_ema_.resize(count);
      for (std::size_t i = old_size; i < count; ++i) {
        kappa_ema_[i] = measured_kappa[i];
      }
    } else if (kappa_ema_.size() > count) {
      kappa_ema_.resize(count);
    }
    const double delta_time_sec = timestamp_sec - last_timestamp_sec_;
    if (delta_time_sec < -geom::kEpsilon || delta_time_sec > max_gap_sec) {
      kappa_ema_ = measured_kappa;
      last_timestamp_sec_ = timestamp_sec;
    } else if (delta_time_sec > geom::kEpsilon) {
      const double alpha = EmaAlpha(delta_time_sec, filter_tc);
      for (std::size_t i = 0; i < count; ++i) {
        kappa_ema_[i] += alpha * (measured_kappa[i] - kappa_ema_[i]);
      }
      last_timestamp_sec_ = timestamp_sec;
    }
  }

  std::vector<WorldModelTrajectoryPoint> out;
  out.reserve(kappa_ema_.size());
  for (std::size_t i = 0; i < kappa_ema_.size(); ++i) {
    WorldModelTrajectoryPoint sample;
    sample.s = static_cast<double>(i) * ds_m_;
    sample.kappa = kappa_ema_[i];
    out.push_back(sample);
  }
  return out;
}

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
    EgoPredictedTrajectory* predicted_trajectory) {
  VehicleMotionYawRateOptions options;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ego_model, motion, trajectory_config, ego_geometry, trailer_config,
      wheel_base_m, steering_ratio, filtered_yaw_rate_radps,
      build_collision_geometry, build_coarse_envelopes, options,
      predicted_trajectory);
}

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
    EgoPredictedTrajectory* predicted_trajectory) {
  if (yaw_rate_options.effective_rollout_mode != nullptr) {
    *yaw_rate_options.effective_rollout_mode = 0;
  }
  if (yaw_rate_options.effective_curve_u != nullptr) {
    *yaw_rate_options.effective_curve_u = 0.0;
  }
  if (yaw_rate_options.effective_hold_sec != nullptr) {
    *yaw_rate_options.effective_hold_sec = 0.0;
  }
  if (yaw_rate_options.effective_blend_time_sec != nullptr) {
    *yaw_rate_options.effective_blend_time_sec = 0.0;
  }
  if (yaw_rate_options.effective_max_weight != nullptr) {
    *yaw_rate_options.effective_max_weight = 0.0;
  }
  if (predicted_trajectory == nullptr) {
    return;
  }
  predicted_trajectory->Clear();
  predicted_trajectory->source = EgoPredictedTrajectorySource::SAFETY_GUARDIAN;

  const EgoState& ego = ego_model.State();
  if (!ego_model.HasState() || !geom::IsFinite(ego.loc_x) ||
      !geom::IsFinite(ego.loc_y) || !geom::IsFinite(ego.loc_heading)) {
    return;
  }

  const double sample_dt = trajectory_config.sample_dt_sec > geom::kEpsilon
                               ? trajectory_config.sample_dt_sec
                               : 0.2;
  const double horizon = std::max(0.0, trajectory_config.max_horizon_sec);
  const double speed_mps =
      std::max(0.0, geom::IsFinite(motion.speed_mps)
                        ? motion.speed_mps
                        : ego.speed_mps);
  const double acceleration_mps2 =
      EffectivePredictionAcceleration(
          geom::IsFinite(motion.acceleration_mps2)
              ? motion.acceleration_mps2
              : 0.0,
          trajectory_config.acceleration_deadband_mps2);

  double omega0 = std::numeric_limits<double>::quiet_NaN();
  if (geom::IsFinite(filtered_yaw_rate_radps)) {
    omega0 = filtered_yaw_rate_radps;
  } else if (ego_model.HasChassis() &&
             ego_model.Chassis().steer_angle_valid &&
             geom::IsFinite(ego_model.Chassis().steer_angle_rad) &&
             wheel_base_m > geom::kEpsilon && steering_ratio > geom::kEpsilon) {
    const double front_wheel_angle =
        ego_model.Chassis().steer_angle_rad / steering_ratio;
    omega0 = speed_mps * std::tan(front_wheel_angle) / wheel_base_m;
  }
  if (!geom::IsFinite(omega0)) {
    omega0 = 0.0;
  }

  const int rollout_mode = ResolveYawRateRolloutMode(yaw_rate_options);
  if (yaw_rate_options.effective_rollout_mode != nullptr) {
    *yaw_rate_options.effective_rollout_mode = rollout_mode;
  }

  // |ω| → curve_u → lerp straight/curve hold,blend,w_max.
  const double hold_straight =
      std::max(0.0, trajectory_config.yaw_rate_kappa_blend_hold_sec);
  const double blend_straight =
      std::max(geom::kEpsilon, trajectory_config.yaw_rate_blend_time_sec);
  const double w_max_straight = std::min(
      1.0, std::max(0.0, trajectory_config.yaw_rate_kappa_blend_max_weight));
  const double hold_curve =
      std::max(0.0, trajectory_config.yaw_rate_kappa_blend_hold_sec_curve);
  const double blend_curve =
      std::max(geom::kEpsilon, trajectory_config.yaw_rate_blend_time_sec_curve);
  const double w_max_curve = std::min(
      1.0,
      std::max(0.0, trajectory_config.yaw_rate_kappa_blend_max_weight_curve));
  const double enter_radps = trajectory_config.yaw_rate_curve_enter_radps;
  const double full_radps = trajectory_config.yaw_rate_curve_full_radps;
  // schedule_ω drives curve_u; omega0 (rollout) integrates the path.
  const double schedule_omega =
      geom::IsFinite(yaw_rate_options.schedule_yaw_rate_radps)
          ? yaw_rate_options.schedule_yaw_rate_radps
          : omega0;
  double curve_u = 0.0;
  if (enter_radps > 0.0 && full_radps > enter_radps) {
    curve_u = Smoothstep01((std::fabs(schedule_omega) - enter_radps) /
                           (full_radps - enter_radps));
  }
  // curve_u filter: slow enter, fast exit (task-owned state).
  const double curve_u_tc_up =
      trajectory_config.yaw_rate_curve_u_filter_time_constant_sec;
  const double curve_u_tc_down_cfg =
      trajectory_config.yaw_rate_curve_u_filter_time_constant_sec_down;
  const double curve_u_tc_down =
      curve_u_tc_down_cfg < 0.0 ? curve_u_tc_up : curve_u_tc_down_cfg;
  const double curve_u_max_step_up =
      std::max(0.0, trajectory_config.yaw_rate_curve_u_max_step);
  const double curve_u_max_step_down_cfg =
      trajectory_config.yaw_rate_curve_u_max_step_down;
  const double curve_u_max_step_down =
      curve_u_max_step_down_cfg < 0.0 ? curve_u_max_step_up
                                     : std::max(0.0, curve_u_max_step_down_cfg);
  const bool curve_u_filter_enabled =
      curve_u_tc_up > geom::kEpsilon || curve_u_tc_down > geom::kEpsilon ||
      curve_u_max_step_up > geom::kEpsilon ||
      curve_u_max_step_down > geom::kEpsilon;
  if (yaw_rate_options.has_filtered_curve_u != nullptr &&
      yaw_rate_options.filtered_curve_u != nullptr && curve_u_filter_enabled) {
    const double dt = yaw_rate_options.curve_u_filter_dt_sec;
    if (!(*yaw_rate_options.has_filtered_curve_u) || !geom::IsFinite(dt) ||
        dt < -geom::kEpsilon ||
        dt > std::max(geom::kEpsilon, trajectory_config.max_filter_gap_sec)) {
      *yaw_rate_options.filtered_curve_u = curve_u;
      *yaw_rate_options.has_filtered_curve_u = true;
    } else {
      const double previous = *yaw_rate_options.filtered_curve_u;
      const bool rising = curve_u > previous;
      const double curve_u_tc = rising ? curve_u_tc_up : curve_u_tc_down;
      const double curve_u_max_step =
          rising ? curve_u_max_step_up : curve_u_max_step_down;
      double filtered = previous;
      if (dt > geom::kEpsilon && curve_u_tc > geom::kEpsilon) {
        filtered += EmaAlpha(dt, curve_u_tc) * (curve_u - filtered);
      } else {
        filtered = curve_u;
      }
      if (curve_u_max_step > geom::kEpsilon) {
        filtered = previous + geom::Clamp(filtered - previous, -curve_u_max_step,
                                          curve_u_max_step);
      }
      *yaw_rate_options.filtered_curve_u = geom::Clamp(filtered, 0.0, 1.0);
    }
    curve_u = *yaw_rate_options.filtered_curve_u;
  }
  const double hold_sec =
      (1.0 - curve_u) * hold_straight + curve_u * hold_curve;
  const double blend_time_sec =
      std::max(geom::kEpsilon,
               (1.0 - curve_u) * blend_straight + curve_u * blend_curve);
  const double max_weight =
      (1.0 - curve_u) * w_max_straight + curve_u * w_max_curve;
  if (yaw_rate_options.effective_curve_u != nullptr) {
    *yaw_rate_options.effective_curve_u = curve_u;
  }
  if (yaw_rate_options.effective_hold_sec != nullptr) {
    *yaw_rate_options.effective_hold_sec = hold_sec;
  }
  if (yaw_rate_options.effective_blend_time_sec != nullptr) {
    *yaw_rate_options.effective_blend_time_sec = blend_time_sec;
  }
  if (yaw_rate_options.effective_max_weight != nullptr) {
    *yaw_rate_options.effective_max_weight = max_weight;
  }

  auto yaw_rate_at_time = [&](double time_sec, double path_s_hint,
                              double speed_at_time) -> double {
    if (rollout_mode != 1) {
      return omega0;
    }
    double kappa = 0.0;
    if (yaw_rate_options.blend_kappa_path == nullptr ||
        !LookupKappaByS(*yaw_rate_options.blend_kappa_path, path_s_hint,
                        &kappa)) {
      return omega0;
    }
    const double omega_target = speed_at_time * kappa;
    const double u =
        std::max(0.0, (std::max(0.0, time_sec) - hold_sec) / blend_time_sec);
    const double weight = max_weight * Smoothstep01(u);
    return (1.0 - weight) * omega0 + weight * omega_target;
  };

  predicted_trajectory->sample_dt_sec = sample_dt;
  predicted_trajectory->horizon_sec = horizon;
  predicted_trajectory->coarse_window_sec =
      trajectory_config.coarse_window_sec > geom::kEpsilon
          ? trajectory_config.coarse_window_sec
          : 1.0;

  double tractor_front = std::max(0.0, ego_geometry.ego_front_offset_m);
  double tractor_rear = std::max(0.0, ego_geometry.ego_rear_offset_m);
  double tractor_half = std::max(0.0, ego_geometry.ego_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m, &tractor_front,
                              &tractor_rear, &tractor_half);
  const bool trailer_enabled = build_collision_geometry &&
                               ego_model.HasChassis() &&
                               ego_model.Chassis().trailer_jointed &&
                               trailer_config.enabled;
  double trailer_heading = ego.loc_heading;
  bool trailer_heading_ready = false;
  if (trailer_enabled) {
    double resolved_heading = 0.0;
    if (geom::ResolveInitialTrailerHeading(ego_model, ego.loc_heading,
                                           &resolved_heading)) {
      trailer_heading = resolved_heading;
      trailer_heading_ready = true;
    }
  }

  const double rear_axle_to_hitch =
      std::max(0.0, trailer_config.tractor_rear_axle_to_hitch_m);
  const double hitch_to_axle =
      trailer_config.hitch_to_trailer_axle_m > geom::kEpsilon
          ? trailer_config.hitch_to_trailer_axle_m
          : 9.0;
  double trailer_front =
      std::max(0.0, trailer_config.trailer_front_offset_m);
  double trailer_rear =
      std::max(0.0, trailer_config.trailer_rear_offset_m);
  double trailer_half =
      std::max(0.0, trailer_config.trailer_half_width_m);
  AddCollisionBufferToExtents(ego_geometry.collision_buffer_m, &trailer_front,
                              &trailer_rear, &trailer_half);

  geom::Point2D position{ego.loc_x, ego.loc_y};
  double heading = ego.loc_heading;
  double path_s = 0.0;
  double last_time_sec = 0.0;
  double last_yaw_rate = omega0;
  geom::Point2D previous_hitch;
  bool has_previous_hitch = false;

  auto append_sample = [&](double time_sec) {
    const double bounded_time = std::max(0.0, time_sec);
    const double speed_at_time =
        SpeedAtTime(speed_mps, acceleration_mps2, bounded_time);
    const double integration_dt = std::max(0.0, bounded_time - last_time_sec);
    if (integration_dt > 0.0) {
      const double speed_at_last_time =
          SpeedAtTime(speed_mps, acceleration_mps2, last_time_sec);
      const double distance = std::max(
          0.0, 0.5 * (speed_at_last_time + speed_at_time) * integration_dt);
      const double mid_speed = 0.5 * (speed_at_last_time + speed_at_time);
      const double yaw_rate =
          yaw_rate_at_time(bounded_time, path_s + distance, mid_speed);
      last_yaw_rate = yaw_rate;
      const double heading_delta =
          distance > geom::kEpsilon ? yaw_rate * integration_dt : 0.0;
      if (std::fabs(heading_delta) > geom::kEpsilon) {
        const double next_heading = heading + heading_delta;
        const double radius = distance / heading_delta;
        position.x +=
            radius * (std::sin(next_heading) - std::sin(heading));
        position.y +=
            radius * (std::cos(heading) - std::cos(next_heading));
        heading = geom::NormalizeAngle(next_heading);
      } else {
        position.x += distance * std::cos(heading);
        position.y += distance * std::sin(heading);
      }
      path_s += distance;
    } else {
      last_yaw_rate =
          yaw_rate_at_time(bounded_time, path_s, speed_at_time);
    }
    last_time_sec = bounded_time;

    EgoPredictedTrajectorySample sample;
    sample.relative_time = bounded_time;
    sample.path_s = path_s;
    sample.x = position.x;
    sample.y = position.y;
    sample.theta = heading;
    sample.kappa = speed_at_time > geom::kEpsilon
                       ? last_yaw_rate / speed_at_time
                       : 0.0;
    sample.v = speed_at_time;
    sample.a = speed_at_time > geom::kEpsilon ? acceleration_mps2 : 0.0;
    if (build_collision_geometry) {
      sample.tractor_polygon = geom::BuildVehicleBoxFromReference(
          {sample.x, sample.y}, sample.theta, tractor_front, tractor_rear,
          tractor_half);
      FillSampleMirrorPolygon(ego_geometry, sample.x, sample.y, sample.theta,
                              &sample);
    }

    if (trailer_heading_ready) {
      const geom::Point2D hitch = geom::HitchFromTractorRearAxle(
          sample.x, sample.y, sample.theta, rear_axle_to_hitch);
      if (has_previous_hitch) {
        geom::IntegrateTrailerHeading(previous_hitch, hitch, hitch_to_axle,
                                      &trailer_heading);
      }
      sample.trailer_valid = true;
      sample.trailer_heading = trailer_heading;
      sample.trailer_axle_x =
          hitch.x - hitch_to_axle * std::cos(trailer_heading);
      sample.trailer_axle_y =
          hitch.y - hitch_to_axle * std::sin(trailer_heading);
      sample.trailer_polygon = geom::BuildVehicleBoxFromReference(
          {sample.trailer_axle_x, sample.trailer_axle_y}, trailer_heading,
          trailer_front, trailer_rear, trailer_half);
      previous_hitch = hitch;
      has_previous_hitch = true;
    }
    predicted_trajectory->trajectory_samples.emplace_back(std::move(sample));
  };

  append_sample(0.0);
  for (double time_sec = sample_dt;
       time_sec < horizon - geom::kEpsilon; time_sec += sample_dt) {
    append_sample(time_sec);
  }
  if (horizon > geom::kEpsilon) {
    append_sample(horizon);
  }

  if (build_collision_geometry) {
    for (const auto& sample : predicted_trajectory->trajectory_samples) {
      EgoPredictedPathPoint path_point;
      path_point.x = sample.x;
      path_point.y = sample.y;
      path_point.theta = sample.theta;
      path_point.kappa = sample.kappa;
      path_point.s = sample.path_s;
      predicted_trajectory->path_points.emplace_back(path_point);
    }
  }
  predicted_trajectory->path_valid =
      !predicted_trajectory->path_points.empty();
  if (build_collision_geometry && build_coarse_envelopes) {
    FillSampleCoarseEnvelopes(predicted_trajectory->coarse_window_sec,
                              predicted_trajectory->horizon_sec,
                              &predicted_trajectory->trajectory_samples);
    FillHorizonBounds(predicted_trajectory->trajectory_samples,
                      &predicted_trajectory->horizon_tractor_bounds,
                      &predicted_trajectory->horizon_trailer_bounds);
  }
  predicted_trajectory->trajectory_valid =
      !predicted_trajectory->trajectory_samples.empty();
}

}  // namespace safety_guardian
}  // namespace deepway
