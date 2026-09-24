/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/obstacle_frenet_converter.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "common/logger.h"
#include "common/math/path_matcher.h"

namespace deepway {
namespace safety {
namespace {

constexpr double kMinFrenetJacobian = 1.0e-6;
constexpr double kMinProjectionExtensionLength = 60.0;
constexpr double kProjectionPointSpacing = 1.0;
constexpr double kCurvatureAverageWindow = 10.0;
constexpr double kMinSegmentLength = 1.0e-6;
constexpr std::size_t kMaxProjectionPointCount = 512;
constexpr std::size_t kMaxProjectionExtensionPointCount = 60;
constexpr double kMaxProjectionDeviationM = 0.02;
constexpr double kMaxProjectionHeadingErrorRad = 0.0872664626;
constexpr double kEgoDenseRadiusM = 5.0;
constexpr double kEgoSampleSpacingM = 0.5;
constexpr double kTwoPi = 6.28318530717958647692;

bool IsFiniteReferencePath(const std::vector<pnc::PathPoint>& path_points) {
  if (path_points.empty()) {
    return false;
  }
  for (const auto& point : path_points) {
    if (!std::isfinite(point.x()) || !std::isfinite(point.y()) ||
        !std::isfinite(point.s()) || !std::isfinite(point.theta()) ||
        !std::isfinite(point.kappa())) {
      return false;
    }
  }
  return true;
}

double CalculateEndCurvature(const std::vector<pnc::PathPoint>& path_points) {
  if (path_points.empty()) {
    return 0.0;
  }
  if (path_points.size() == 1) {
    return path_points.back().kappa();
  }

  // Average the curvature over the last 10 m by arc length.  Using the
  // segment length as the weight prevents dense sampling near the endpoint
  // from dominating the extrapolated curvature.
  double weighted_kappa = 0.0;
  double accumulated_length = 0.0;
  for (std::size_t i = path_points.size() - 1; i > 0; --i) {
    const auto& point = path_points[i];
    const auto& previous = path_points[i - 1];
    const double dx = point.x() - previous.x();
    const double dy = point.y() - previous.y();
    const double segment_length = std::hypot(dx, dy);
    if (segment_length < kMinSegmentLength) {
      continue;
    }

    const double weight = std::min(segment_length,
                                   kCurvatureAverageWindow -
                                       accumulated_length);
    weighted_kappa += point.kappa() * weight;
    accumulated_length += weight;
    if (accumulated_length >= kCurvatureAverageWindow) {
      break;
    }
  }
  if (accumulated_length < kMinSegmentLength) {
    return path_points.back().kappa();
  }
  return weighted_kappa / accumulated_length;
}

void IntegrateConstantCurvature(const pnc::PathPoint& start,
                                const double curvature, const double ds,
                                pnc::PathPoint* end) {
  *end = start;
  const double next_theta = start.theta() + curvature * ds;
  double delta_x = ds * std::cos(start.theta());
  double delta_y = ds * std::sin(start.theta());
  if (std::fabs(curvature) > kMinSegmentLength) {
    delta_x = (std::sin(next_theta) - std::sin(start.theta())) / curvature;
    delta_y = (std::cos(start.theta()) - std::cos(next_theta)) / curvature;
  }
  end->set_x(start.x() + delta_x);
  end->set_y(start.y() + delta_y);
  end->set_s(start.s() + ds);
  end->set_theta(next_theta);
  end->set_kappa(curvature);
  end->set_dkappa(0.0);
  end->set_ddkappa(0.0);
  end->set_theta_sub(next_theta);
}

std::vector<pnc::PathPoint> BuildProjectionPath(
    const std::vector<pnc::PathPoint>& source_path,
    const double extension_length, const double end_curvature) {
  std::vector<pnc::PathPoint> projection_path = source_path;
  if (projection_path.empty() || extension_length <= kMinSegmentLength) {
    return projection_path;
  }

  pnc::PathPoint previous = projection_path.back();
  double remaining_length = extension_length;
  while (remaining_length > kMinSegmentLength) {
    const double step = std::min(kProjectionPointSpacing, remaining_length);
    pnc::PathPoint next;
    IntegrateConstantCurvature(previous, end_curvature, step, &next);
    projection_path.push_back(next);
    previous = next;
    remaining_length -= step;
  }
  return projection_path;
}

std::vector<pnc::PathPoint> RemoveConsecutiveDuplicatePoints(
    const std::vector<pnc::PathPoint> &path_points) {
  std::vector<pnc::PathPoint> unique_points;
  unique_points.reserve(path_points.size());
  for (const auto &point : path_points) {
    if (!unique_points.empty()) {
      const auto &previous = unique_points.back();
      if (std::hypot(point.x() - previous.x(), point.y() - previous.y()) <
          kMinSegmentLength) {
        unique_points.back() = point;
        continue;
      }
    }
    unique_points.push_back(point);
  }
  return unique_points;
}

std::vector<double>
BuildCumulativeArcLength(const std::vector<pnc::PathPoint> &path_points) {
  std::vector<double> arc_length(path_points.size(), 0.0);
  for (std::size_t i = 1; i < path_points.size(); ++i) {
    arc_length[i] = arc_length[i - 1] +
                    std::hypot(path_points[i].x() - path_points[i - 1].x(),
                               path_points[i].y() - path_points[i - 1].y());
  }
  return arc_length;
}

std::size_t
FindNearestPathPointIndex(const std::vector<pnc::PathPoint> &path_points,
                          const double x, const double y) {
  std::size_t nearest_index = 0;
  double nearest_distance_square = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < path_points.size(); ++i) {
    const double dx = path_points[i].x() - x;
    const double dy = path_points[i].y() - y;
    const double distance_square = dx * dx + dy * dy;
    if (distance_square < nearest_distance_square) {
      nearest_distance_square = distance_square;
      nearest_index = i;
    }
  }
  return nearest_index;
}

void MarkNearestArcLengthPoint(const std::vector<double> &arc_length,
                               const double target_arc_length,
                               std::vector<bool> *keep) {
  const auto upper =
      std::lower_bound(arc_length.begin(), arc_length.end(), target_arc_length);
  if (upper == arc_length.begin()) {
    keep->front() = true;
    return;
  }
  if (upper == arc_length.end()) {
    keep->back() = true;
    return;
  }
  const std::size_t upper_index =
      static_cast<std::size_t>(upper - arc_length.begin());
  const std::size_t lower_index = upper_index - 1;
  const double lower_delta = target_arc_length - arc_length[lower_index];
  const double upper_delta = arc_length[upper_index] - target_arc_length;
  (*keep)[lower_delta <= upper_delta ? lower_index : upper_index] = true;
}

double DistanceToSegment(const pnc::PathPoint &start, const pnc::PathPoint &end,
                         const pnc::PathPoint &point) {
  const double dx = end.x() - start.x();
  const double dy = end.y() - start.y();
  const double length_square = dx * dx + dy * dy;
  if (length_square < kMinSegmentLength * kMinSegmentLength) {
    return std::hypot(point.x() - start.x(), point.y() - start.y());
  }
  const double ratio =
      std::clamp(((point.x() - start.x()) * dx + (point.y() - start.y()) * dy) /
                     length_square,
                 0.0, 1.0);
  return std::hypot(point.x() - (start.x() + ratio * dx),
                    point.y() - (start.y() + ratio * dy));
}

std::size_t FindWorstSplit(const std::vector<pnc::PathPoint> &path_points,
                           const std::vector<double> &arc_length,
                           const std::size_t start_index,
                           const std::size_t end_index,
                           double *worst_error_ratio) {
  const double interval_length =
      arc_length[end_index] - arc_length[start_index];
  const double heading_delta = std::remainder(
      path_points[end_index].theta() - path_points[start_index].theta(),
      kTwoPi);
  std::size_t worst_index = start_index;
  *worst_error_ratio = 0.0;
  for (std::size_t i = start_index + 1; i < end_index; ++i) {
    const double deviation = DistanceToSegment(
        path_points[start_index], path_points[end_index], path_points[i]);
    const double ratio =
        interval_length > kMinSegmentLength
            ? (arc_length[i] - arc_length[start_index]) / interval_length
            : 0.0;
    const double expected_heading =
        path_points[start_index].theta() + ratio * heading_delta;
    const double heading_error = std::fabs(
        std::remainder(path_points[i].theta() - expected_heading, kTwoPi));
    const double error_ratio =
        std::max(deviation / kMaxProjectionDeviationM,
                 heading_error / kMaxProjectionHeadingErrorRad);
    if (error_ratio > *worst_error_ratio) {
      *worst_error_ratio = error_ratio;
      worst_index = i;
    }
  }
  return worst_index;
}

bool SimplifyProjectionPath(const std::vector<pnc::PathPoint> &source_path,
                            const std::vector<double> &arc_length,
                            const std::size_t ego_index,
                            const std::size_t point_budget,
                            std::vector<pnc::PathPoint> *simplified_path,
                            double *max_unmet_error_ratio) {
  if (source_path.size() <= point_budget) {
    *simplified_path = source_path;
    *max_unmet_error_ratio = 0.0;
    return true;
  }
  if (point_budget < 2 || source_path.empty()) {
    return false;
  }

  std::vector<bool> keep(source_path.size(), false);
  keep.front() = true;
  keep.back() = true;
  keep[ego_index] = true;
  const double ego_arc_length = arc_length[ego_index];
  const double dense_begin = std::max(0.0, ego_arc_length - kEgoDenseRadiusM);
  const double dense_end =
      std::min(arc_length.back(), ego_arc_length + kEgoDenseRadiusM);
  for (double target = dense_begin; target <= dense_end;
       target += kEgoSampleSpacingM) {
    MarkNearestArcLengthPoint(arc_length, target, &keep);
  }
  MarkNearestArcLengthPoint(arc_length, dense_end, &keep);

  std::size_t kept_count = 0;
  std::vector<std::size_t> anchors;
  anchors.reserve(point_budget);
  for (std::size_t i = 0; i < keep.size(); ++i) {
    if (keep[i]) {
      ++kept_count;
      anchors.push_back(i);
    }
  }
  if (kept_count > point_budget) {
    return false;
  }

  std::vector<std::pair<std::size_t, std::size_t>> intervals;
  intervals.reserve(point_budget);
  for (std::size_t i = 1; i < anchors.size(); ++i) {
    intervals.emplace_back(anchors[i - 1], anchors[i]);
  }
  *max_unmet_error_ratio = 0.0;
  while (!intervals.empty()) {
    const auto interval = intervals.back();
    intervals.pop_back();
    double error_ratio = 0.0;
    const std::size_t split_index = FindWorstSplit(
        source_path, arc_length, interval.first, interval.second, &error_ratio);
    if (error_ratio <= 1.0 || split_index == interval.first) {
      continue;
    }
    if (kept_count >= point_budget) {
      *max_unmet_error_ratio = std::max(*max_unmet_error_ratio, error_ratio);
      continue;
    }

    keep[split_index] = true;
    ++kept_count;
    intervals.emplace_back(interval.first, split_index);
    intervals.emplace_back(split_index, interval.second);
  }

  simplified_path->clear();
  simplified_path->reserve(kept_count);
  for (std::size_t i = 0; i < keep.size(); ++i) {
    if (keep[i]) {
      simplified_path->push_back(source_path[i]);
    }
  }
  return simplified_path->size() <= point_budget;
}

bool CalculateFrenetState(const std::vector<pnc::PathPoint> &path_points,
                          const double x, const double y, const double vx,
                          const double vy, const double s_ego,
                          ObstacleFrenetState *state) {
  *state = ObstacleFrenetState();
  if (!std::isfinite(x) || !std::isfinite(y)) {
    return false;
  }

  const pnc::PathPoint matched_point =
      pnc::PathMatcher::MatchToPath(path_points, x, y);
  if (!std::isfinite(matched_point.x()) ||
      !std::isfinite(matched_point.y()) ||
      !std::isfinite(matched_point.s()) ||
      !std::isfinite(matched_point.theta()) ||
      !std::isfinite(matched_point.kappa())) {
    return false;
  }

  const double delta_x = x - matched_point.x();
  const double delta_y = y - matched_point.y();
  const double cos_theta = std::cos(matched_point.theta());
  const double sin_theta = std::sin(matched_point.theta());
  const double cross = cos_theta * delta_y - sin_theta * delta_x;
  state->s = matched_point.s() - s_ego;  // Relative to ego position
  state->l = std::copysign(std::hypot(delta_x, delta_y), cross);
  state->sl_valid = true;

  if (!std::isfinite(vx) || !std::isfinite(vy)) {
    return false;
  }
  if (vx == 0.0 && vy == 0.0) {
    state->velocity_valid = true;
    return true;
  }

  const double frenet_jacobian = 1.0 - matched_point.kappa() * state->l;
  if (!std::isfinite(frenet_jacobian) ||
      std::fabs(frenet_jacobian) < kMinFrenetJacobian) {
    return false;
  }
  const double tangent_velocity = vx * cos_theta + vy * sin_theta;
  const double normal_velocity = -vx * sin_theta + vy * cos_theta;
  state->s_dot = tangent_velocity / frenet_jacobian;
  state->l_dot = normal_velocity;
  if (!std::isfinite(state->s_dot) || !std::isfinite(state->l_dot)) {
    state->s_dot = 0.0;
    state->l_dot = 0.0;
    return false;
  }
  state->velocity_valid = true;
  return true;
}

void CalculateOccPointFrenetStates(
    const std::vector<pnc::PathPoint>& path_points,
    const pnc::EmOccObstacle& obstacle,
    const double s_ego,
    std::vector<ObstacleFrenetState>* states,
    int* failure_count) {
  states->clear();
  const double vx = obstacle.velocity().x();
  const double vy = obstacle.velocity().y();
  states->resize(obstacle.points_size());
  for (int j = 0; j < obstacle.points_size(); ++j) {
    const auto& pt = obstacle.points(j);
    if (!CalculateFrenetState(path_points, pt.x(), pt.y(), vx, vy, s_ego,
                              &states->at(j))) {
      ++(*failure_count);
    }
  }
}

void LogConversionFailures(const int failure_count) {
  if (failure_count == 0) {
    return;
  }
  static std::atomic<uint64_t> warning_count{0};
  const uint64_t count = warning_count.fetch_add(1, std::memory_order_relaxed);
  if (count % 100 == 0) {
    AWARN << "Failed to populate Frenet state for " << failure_count
          << " safety obstacles in the current frame.";
  }
}

void ClearFrenetStates(LocalView* local_view) {
  local_view->safety_related_obstacle_frenet_states.clear();
  local_view->occ_obstacle_frenet_states.clear();
  local_view->occ_target_frenet_states.clear();
  local_view->lead_vehicle_frenet_states.clear();
}

}  // namespace

void PopulateObstacleFrenetState(LocalView* local_view) {
  if (local_view == nullptr) {
    AERROR << "Cannot populate safety obstacle Frenet state: local_view is null.";
    return;
  }
  ClearFrenetStates(local_view);
  AINFO << "PopulateObstacleFrenetState: adc_trajectory="
        << (local_view->adc_trajectory != nullptr)
        << ", safety_obstacles="
        << (local_view->safety_related_obstacles != nullptr);
  if (local_view->adc_trajectory == nullptr) {
    AERROR << "Cannot populate safety obstacle Frenet state: "
           << "adc_trajectory is null; Frenet states remain empty.";
    return;
  }

  std::vector<pnc::PathPoint> path_points(
      local_view->adc_trajectory->path_point().begin(),
      local_view->adc_trajectory->path_point().end());
  const char* path_source = "path_point";
  if (path_points.empty()) {
    path_source = "trajectory_point.path_point";
    path_points.reserve(local_view->adc_trajectory->trajectory_point_size());
    for (const auto& trajectory_point :
         local_view->adc_trajectory->trajectory_point()) {
      path_points.push_back(trajectory_point.path_point());
    }
  }
  AINFO << "PopulateObstacleFrenetState: path_source=" << path_source
        << ", path_point_count=" << path_points.size()
        << ", adc_path_point_count="
        << local_view->adc_trajectory->path_point_size()
        << ", trajectory_point_count="
        << local_view->adc_trajectory->trajectory_point_size();
  if (!IsFiniteReferencePath(path_points)) {
    if (path_points.empty()) {
      AERROR << "ADC reference path is empty; cannot calculate Frenet states.";
    } else {
      for (int i = 0; i < static_cast<int>(path_points.size()); ++i) {
        const auto& point = path_points[i];
        if (!std::isfinite(point.x()) || !std::isfinite(point.y()) ||
            !std::isfinite(point.s()) || !std::isfinite(point.theta()) ||
            !std::isfinite(point.kappa())) {
          AERROR << "ADC reference path has invalid point: index=" << i
                 << ", x=" << point.x() << ", y=" << point.y()
                 << ", s=" << point.s() << ", theta=" << point.theta()
                 << ", kappa=" << point.kappa();
          break;
        }
      }
    }
    static std::atomic<uint64_t> warning_count{0};
    const uint64_t count =
        warning_count.fetch_add(1, std::memory_order_relaxed);
    if (count % 100 == 0) {
      AWARN << "Cannot populate safety obstacle Frenet state: ADC path is "
               "empty or invalid; path point count="
            << path_points.size();
    }
    return;
  }

  // Keep the point count passed to obstacle MatchToPath bounded.  Reserve
  // the maximum 60 one-meter extension points before simplifying the source.
  const std::size_t raw_source_count = path_points.size();
  const std::size_t source_point_budget =
      kMaxProjectionPointCount - kMaxProjectionExtensionPointCount;
  if (raw_source_count > source_point_budget) {
    path_points = RemoveConsecutiveDuplicatePoints(path_points);
  }
  if (!IsFiniteReferencePath(path_points)) {
    AWARN << "Cannot populate safety obstacle Frenet state: "
          << "reference path has no usable segment.";
    return;
  }
  const std::size_t source_path_size = path_points.size();
  const std::size_t ego_index =
      FindNearestPathPointIndex(path_points, 0.0, 0.0);
  const std::vector<double> arc_length = BuildCumulativeArcLength(path_points);
  const double end_curvature = CalculateEndCurvature(path_points);
  std::vector<pnc::PathPoint> projection_source_path;
  double max_unmet_error_ratio = 0.0;
  if (!SimplifyProjectionPath(path_points, arc_length, ego_index,
                              source_point_budget, &projection_source_path,
                              &max_unmet_error_ratio)) {
    AWARN << "Cannot simplify ADC path within the Frenet point budget: "
          << "path_point_count=" << source_path_size
          << ", point_budget=" << source_point_budget;
    return;
  }
  const bool downsampled =
      projection_source_path.size() < raw_source_count;

  // Planning may shorten trajectory_point during deceleration.  Extend only
  // the local projection path; do not modify adc_trajectory or invent speed,
  // acceleration, or relative_time values for the added geometric points.
  const pnc::PathPoint source_ego_matched =
      pnc::PathMatcher::MatchToPath(projection_source_path, 0.0, 0.0);
  const double source_s_ego = source_ego_matched.s();
  const double source_end_s = projection_source_path.back().s();
  const double source_ahead_length = std::max(0.0, source_end_s - source_s_ego);
  const double extension_length =
      std::max(0.0, kMinProjectionExtensionLength - source_ahead_length);
  path_points = BuildProjectionPath(projection_source_path, extension_length,
                                    end_curvature);
  if (path_points.size() > kMaxProjectionPointCount) {
    AWARN << "Frenet projection path exceeds the configured point limit: "
          << "point_count=" << path_points.size()
          << ", point_limit=" << kMaxProjectionPointCount;
    return;
  }
  const auto &projected_end = path_points.back();
  AINFO << "PopulateObstacleFrenetState: projection_path_summary"
        << ", raw_source_count=" << raw_source_count
        << ", source_count_after_dedup=" << source_path_size
        << ", source_budget=" << source_point_budget
        << ", sampled_source_count=" << projection_source_path.size()
        << ", downsampled=" << downsampled
        << ", max_unmet_error_ratio=" << max_unmet_error_ratio
        << ", extension_point_count="
        << (path_points.size() - projection_source_path.size())
        << ", projected_count=" << path_points.size()
        << ", point_limit=" << kMaxProjectionPointCount
        << ", source_s_ego=" << source_s_ego
        << ", source_end_s=" << source_end_s
        << ", source_ahead_length=" << source_ahead_length
        << ", extension_length=" << extension_length
        << ", end_curvature=" << end_curvature << ", projected_end=("
        << projected_end.x() << "," << projected_end.y() << ")"
        << ", projected_end_s=" << projected_end.s()
        << ", projected_ahead_length=" << (projected_end.s() - source_s_ego);

  // Calculate ego's projection on the reference path to get s_ego
  // This ensures Frenet s is relative to ego's current position
  const pnc::PathPoint ego_matched =
      pnc::PathMatcher::MatchToPath(path_points, 0.0, 0.0);
  const double s_ego = ego_matched.s();

  int failure_count = 0;
  if (local_view->safety_related_obstacles != nullptr) {
    const auto& obstacles =
        local_view->safety_related_obstacles->perception_obstacle();
    local_view->safety_related_obstacle_frenet_states.resize(
        obstacles.size());
    int success_count = 0;
    for (int i = 0; i < obstacles.size(); ++i) {
      const auto& obstacle = obstacles.Get(i);
      if (!CalculateFrenetState(
              path_points, obstacle.position().x(), obstacle.position().y(),
              obstacle.velocity().x(), obstacle.velocity().y(), s_ego,
              &local_view->safety_related_obstacle_frenet_states[i])) {
        ++failure_count;
        if (failure_count <= 3) {
          AWARN << "Failed to calculate safety obstacle Frenet state: index="
                << i << ", id=" << obstacle.id()
                << ", type=" << obstacle.type()
                << ", position=(" << obstacle.position().x() << ","
                << obstacle.position().y() << ")"
                << ", velocity=(" << obstacle.velocity().x() << ","
                << obstacle.velocity().y() << ")";
        }
      } else {
        ++success_count;
      }
    }
    AINFO << "Safety obstacle Frenet conversion result: obstacle_count="
          << obstacles.size() << ", state_count="
          << local_view->safety_related_obstacle_frenet_states.size()
          << ", success_count=" << success_count
          << ", failure_count=" << failure_count
          << ", s_ego=" << s_ego;
    const int state_count = static_cast<int>(
        local_view->safety_related_obstacle_frenet_states.size());
    for (int i = 0; i < std::min(6, state_count); ++i) {
      const auto& state = local_view->safety_related_obstacle_frenet_states[i];
      AINFO << "Safety obstacle Frenet state[" << i << "]: sl_valid="
            << state.sl_valid << ", velocity_valid="
            << state.velocity_valid << ", s=" << state.s << ", l="
            << state.l << ", s_dot=" << state.s_dot
            << ", l_dot=" << state.l_dot;
    }
  } else {
    AERROR << "Cannot populate safety obstacle Frenet state: "
           << "safety_related_obstacles is null.";
  }

  const auto populate_occ_obstacles =
      [&path_points, s_ego, &failure_count](
          const pnc::EmOccObstacles* obstacles,
          std::vector<std::vector<ObstacleFrenetState>>* states) {
        if (obstacles == nullptr) {
          return;
        }
        states->resize(obstacles->occ_obstacles_size());
        for (int i = 0; i < obstacles->occ_obstacles_size(); ++i) {
          CalculateOccPointFrenetStates(path_points,
                                        obstacles->occ_obstacles(i),
                                        s_ego,
                                        &states->at(i),
                                        &failure_count);
        }
      };
  populate_occ_obstacles(local_view->occ_obstacles.get(),
                         &local_view->occ_obstacle_frenet_states);
  populate_occ_obstacles(local_view->occ_obstacles_targets.get(),
                         &local_view->occ_target_frenet_states);

  if (local_view->lead_vehicles != nullptr) {
    const auto& lead_vehicles = local_view->lead_vehicles->lead_vehicles();
    local_view->lead_vehicle_frenet_states.resize(lead_vehicles.size());
    for (int i = 0; i < lead_vehicles.size(); ++i) {
      const auto& lead_vehicle = lead_vehicles.Get(i);
      if (i >= static_cast<int>(local_view->lead_vehicle_velocities.size())) {
        ++failure_count;
        continue;
      }
      const auto& velocity = local_view->lead_vehicle_velocities[i];
      if (!CalculateFrenetState(
              path_points, lead_vehicle.position().x(),
              lead_vehicle.position().y(), velocity.x(), velocity.y(), s_ego,
              &local_view->lead_vehicle_frenet_states[i])) {
        ++failure_count;
      }
    }
  }
  LogConversionFailures(failure_count);
}

}  // namespace safety
}  // namespace deepway
