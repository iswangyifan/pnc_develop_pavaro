/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/primary_driver_model_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/ego/trailer_signal_resolver.h"
#include "common/geometry/geometry2d.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

// IPTS_PLATOON_FOLLOW_MODE — gate for lead-history yaw-rate blend.
constexpr uint32_t kIptsPlatoonFollowMode = 2U;

geom::Point2D WorldPointToEgoLocal(double ego_world_x, double ego_world_y,
                                   double ego_world_heading, double world_x,
                                   double world_y) {
  const double dx = world_x - ego_world_x;
  const double dy = world_y - ego_world_y;
  const double cosine = std::cos(ego_world_heading);
  const double sine = std::sin(ego_world_heading);
  return geom::Point2D{dx * cosine + dy * sine, -dx * sine + dy * cosine};
}

double ProjectPathSAtOrigin(
    const std::vector<WorldModelTrajectoryPoint>& path) {
  if (path.size() < 2U) {
    return 0.0;
  }
  double best_dist2 = std::numeric_limits<double>::infinity();
  double best_s = path.front().s;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto& a = path[i - 1U];
    const auto& b = path[i];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    if (len2 <= geom::kEpsilon) {
      continue;
    }
    const double t = geom::Clamp((-a.x * dx - a.y * dy) / len2, 0.0, 1.0);
    const double px = a.x + t * dx;
    const double py = a.y + t * dy;
    const double dist2 = px * px + py * py;
    if (dist2 < best_dist2) {
      best_dist2 = dist2;
      best_s = a.s + t * (b.s - a.s);
    }
  }
  return best_s;
}

std::vector<WorldModelTrajectoryPoint> BuildLeadHistoryKappaPath(
    const Frame& frame) {
  if (!frame.world_model().HasLeadHistoryPath() ||
      !frame.ego_model().HasState()) {
    return {};
  }
  const auto& ego = frame.ego_model().State();
  if (!geom::IsFinite(ego.world_x) || !geom::IsFinite(ego.world_y) ||
      !geom::IsFinite(ego.world_heading)) {
    return {};
  }
  const auto& history = frame.world_model().QueryLeadHistoryPath();
  std::vector<WorldModelTrajectoryPoint> raw;
  raw.reserve(history.points.size());
  for (const auto& point : history.points) {
    if (!geom::IsFinite(point.x) || !geom::IsFinite(point.y)) {
      continue;
    }
    const geom::Point2D local = WorldPointToEgoLocal(
        ego.world_x, ego.world_y, ego.world_heading, point.x, point.y);
    WorldModelTrajectoryPoint sample;
    sample.x = local.x;
    sample.y = local.y;
    if (geom::IsFinite(point.theta)) {
      sample.theta = geom::NormalizeAngle(point.theta - ego.world_heading);
    }
    raw.push_back(sample);
  }
  auto path = BuildKappaPathFromXyPoints(raw);
  if (path.size() < 2U) {
    return {};
  }
  const double s0 = ProjectPathSAtOrigin(path);
  for (auto& point : path) {
    point.s -= s0;
  }
  return path;
}

constexpr double kMaxAbsLateralErrorM = 20.0;
constexpr double kMaxAbsHeadingErrorRad = 1.5;  // ~86 deg
// Keep the centerline extent aligned with Planning's 8 s trajectory horizon.
constexpr double kLaneCenterlinePredictionHorizonSec = 8.0;
// Preserve the previously requested hard output limit.
constexpr double kMaxCenterlineDistanceM = 150.0;

struct LaneCenterlinePerf {
  std::size_t candidate_lane_count = 0U;
  std::size_t geometry_point_count = 0U;
  std::size_t projection_segment_count = 0U;
  std::size_t selected_point_count = 0U;
  double geometry_build_ms = 0.0;
  double projection_ms = 0.0;
};

double ElapsedMs(const std::chrono::steady_clock::time_point& start) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - start)
      .count();
}

void AddPerfTrace(Frame* frame, const std::string& name, double duration_ms,
                  const std::string& summary = std::string()) {
  if (frame == nullptr) {
    return;
  }
  TaskTraceDebug trace;
  trace.name = "PrimaryDriverModelTask/" + name;
  trace.success = true;
  trace.duration_ms = duration_ms;
  trace.summary = summary;
  frame->mutable_task_trace_debug()->emplace_back(std::move(trace));
}

bool IsFresh(const TopicState& topic_state, double now_sec,
             double timeout_sec) {
  return topic_state.received &&
         now_sec - topic_state.last_receive_time_sec <= timeout_sec;
}

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.theta) && geom::IsFinite(point.relative_time);
}

bool IsUsablePathPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.theta);
}

double PredictLongitudinalDistance(double speed_mps, double acceleration_mps2,
                                   double horizon_sec,
                                   double acceleration_deadband_mps2) {
  const double speed =
      std::max(0.0, geom::IsFinite(speed_mps) ? speed_mps : 0.0);
  double acceleration = geom::IsFinite(acceleration_mps2)
                            ? acceleration_mps2
                            : 0.0;
  if (acceleration_deadband_mps2 > geom::kEpsilon &&
      std::fabs(acceleration) <= acceleration_deadband_mps2) {
    acceleration = 0.0;
  }

  double integration_time = horizon_sec;
  if (acceleration < -geom::kEpsilon) {
    integration_time = std::min(integration_time, speed / -acceleration);
  }
  return std::max(0.0, speed * integration_time +
                           0.5 * acceleration * integration_time *
                               integration_time);
}

std::vector<WorldModelTrajectoryPoint> BuildLaneCenterlineGeometry(
    const WorldModel& world, int32_t lane_id, LaneCenterlinePerf* perf) {
  std::vector<WorldModelTrajectoryPoint> points;
  const std::string id = "lane_center_" + std::to_string(lane_id);
  for (const auto& line : world.QueryLaneLines()) {
    if (line.type != "LANE_CENTER" || line.id != id) continue;
    for (const auto& point : line.points) {
      if (!geom::IsFinite(point.x) || !geom::IsFinite(point.y)) continue;
      WorldModelTrajectoryPoint converted;
      converted.x = point.x;
      converted.y = point.y;
      if (points.empty() ||
          geom::SquaredDistance({points.back().x, points.back().y},
                                {converted.x, converted.y}) >
              geom::kEpsilon * geom::kEpsilon) {
        points.push_back(converted);
        if (perf != nullptr) ++perf->geometry_point_count;
      }
    }
    break;
  }
  return points;
}

bool ProjectLaneCenterlineFromEgo(
    const std::vector<WorldModelTrajectoryPoint>& geometry,
    std::vector<WorldModelTrajectoryPoint>* projected,
    double max_distance_m,
    LaneCenterlinePerf* perf,
    bool allow_reverse = true) {
  if (projected == nullptr || geometry.size() < 2U) {
    return false;
  }
  projected->clear();

  std::size_t best_segment = 0U;
  double best_ratio = 0.0;
  double best_dist_sq = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1U < geometry.size(); ++i) {
    if (perf != nullptr) {
      ++perf->projection_segment_count;
    }
    const auto& start = geometry[i];
    const auto& end = geometry[i + 1U];
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    if (length_sq <= geom::kEpsilon * geom::kEpsilon) {
      continue;
    }
    const double ratio = geom::Clamp(
        -(start.x * dx + start.y * dy) / length_sq, 0.0, 1.0);
    const double x = start.x + ratio * dx;
    const double y = start.y + ratio * dy;
    const double dist_sq = x * x + y * y;
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      best_segment = i;
      best_ratio = ratio;
    }
  }
  if (!geom::IsFinite(best_dist_sq)) {
    return false;
  }

  // EM center points are ordered along the lane. Ensure the emitted trajectory
  // follows the ego vehicle's forward x direction when input order is reversed.
  if (allow_reverse &&
      geometry[best_segment + 1U].x < geometry[best_segment].x) {
    std::vector<WorldModelTrajectoryPoint> reversed(geometry.rbegin(),
                                                    geometry.rend());
    return ProjectLaneCenterlineFromEgo(reversed, projected, max_distance_m,
                                        perf, false);
  }

  const auto& start = geometry[best_segment];
  const auto& end = geometry[best_segment + 1U];
  const double dx = end.x - start.x;
  const double dy = end.y - start.y;
  WorldModelTrajectoryPoint origin;
  origin.x = start.x + best_ratio * dx;
  origin.y = start.y + best_ratio * dy;
  origin.theta = std::atan2(dy, dx);
  projected->emplace_back(origin);

  auto append_point = [&](const WorldModelTrajectoryPoint& source,
                          double theta) {
    WorldModelTrajectoryPoint point = source;
    point.theta = theta;
    const auto& previous = projected->back();
    const double distance = std::hypot(point.x - previous.x,
                                        point.y - previous.y);
    if (distance <= geom::kEpsilon) {
      return;
    }
    point.s = previous.s + distance;
    projected->emplace_back(point);
  };

  if (best_ratio < 1.0 - geom::kEpsilon) {
    append_point(end, std::atan2(dy, dx));
  }
  for (std::size_t i = best_segment + 2U; i < geometry.size(); ++i) {
    const auto& previous = geometry[i - 1U];
    const auto& current = geometry[i];
    append_point(current,
                 std::atan2(current.y - previous.y, current.x - previous.x));
  }
  // End at the distance predicted for the 8 s motion horizon, with the
  // existing 150 m ceiling. Interpolate the endpoint when it falls inside a
  // centerline segment.
  max_distance_m = geom::Clamp(max_distance_m, 0.0,
                               kMaxCenterlineDistanceM);
  for (std::size_t i = 1U; i < projected->size(); ++i) {
    if ((*projected)[i].s <= max_distance_m) {
      continue;
    }
    const auto& previous = (*projected)[i - 1U];
    if (previous.s >= max_distance_m - geom::kEpsilon) {
      projected->resize(i);
      break;
    }
    auto& last = (*projected)[i];
    const double ratio = (max_distance_m - previous.s) /
                         (last.s - previous.s);
    last.x = previous.x + ratio * (last.x - previous.x);
    last.y = previous.y + ratio * (last.y - previous.y);
    last.s = max_distance_m;
    projected->resize(i + 1U);
    break;
  }
  return projected->size() >= 2U;
}

// EM lane center points are in the ego-vehicle frame. Select the lane whose
// center is closest to the vehicle origin at its current longitudinal position.
// Keep the selection independent of Planning so it also runs in manual driving.
template <typename EmLanes>
bool SelectEgoLaneCenterline(
    const EmLanes& em_lanes, const WorldModel& world, int32_t* lane_id,
    std::vector<WorldModelTrajectoryPoint>* centerline,
    double max_distance_m, LaneCenterlinePerf* perf) {
  if (lane_id == nullptr || centerline == nullptr) {
    return false;
  }
  constexpr double kDefaultLaneWidthM = 3.75;
  constexpr double kMaxLongitudinalOffsetM = 2.0;
  constexpr double kMaxHeadingDifferenceRad = 1.3;
  double best_distance_sq = std::numeric_limits<double>::infinity();
  bool found = false;
  for (const auto& lane_info : em_lanes.lane_info()) {
    if (!lane_info.has_lane_id()) {
      continue;
    }
    if (perf != nullptr) {
      ++perf->candidate_lane_count;
    }
    const auto geometry_begin = std::chrono::steady_clock::now();
    auto geometry = BuildLaneCenterlineGeometry(world, lane_info.lane_id(), perf);
    if (perf != nullptr) {
      perf->geometry_build_ms += ElapsedMs(geometry_begin);
    }
    std::vector<WorldModelTrajectoryPoint> candidate;
    const auto projection_begin = std::chrono::steady_clock::now();
    if (!ProjectLaneCenterlineFromEgo(geometry, &candidate, max_distance_m,
                                      perf)) {
      if (perf != nullptr) {
        perf->projection_ms += ElapsedMs(projection_begin);
      }
      continue;
    }
    if (perf != nullptr) {
      perf->projection_ms += ElapsedMs(projection_begin);
    }
    const auto& projected = candidate.front();
    const double width = lane_info.has_width() &&
                                 geom::IsFinite(lane_info.width()) &&
                                 lane_info.width() > 0.0
                             ? lane_info.width()
                             : kDefaultLaneWidthM;
    const double distance_sq = projected.x * projected.x +
                               projected.y * projected.y;
    if (std::fabs(projected.x) > kMaxLongitudinalOffsetM ||
        std::fabs(projected.theta) > kMaxHeadingDifferenceRad ||
        distance_sq > 0.25 * width * width ||
        distance_sq >= best_distance_sq) {
      continue;
    }
    best_distance_sq = distance_sq;
    *lane_id = lane_info.lane_id();
    if (perf != nullptr) {
      perf->selected_point_count = candidate.size();
    }
    *centerline = std::move(candidate);
    found = true;
  }
  return found;
}

bool InterpolateMotionAtPathS(const EgoPredictedTrajectory& trajectory,
                              double path_s, double* relative_time,
                              double* speed_mps, double* acceleration_mps2) {
  if (!trajectory.HasTimeTrajectory() || !geom::IsFinite(path_s) ||
      relative_time == nullptr || speed_mps == nullptr ||
      acceleration_mps2 == nullptr) {
    return false;
  }
  const auto& samples = trajectory.trajectory_samples;
  if (path_s < samples.front().path_s - geom::kEpsilon ||
      path_s > samples.back().path_s + geom::kEpsilon) {
    return false;
  }
  for (std::size_t i = 0; i < samples.size(); ++i) {
    if (std::fabs(path_s - samples[i].path_s) <= geom::kEpsilon) {
      *relative_time = samples[i].relative_time;
      *speed_mps = samples[i].v;
      *acceleration_mps2 = samples[i].a;
      return true;
    }
    if (i == 0U || path_s > samples[i].path_s) {
      continue;
    }
    const auto& start = samples[i - 1U];
    const auto& end = samples[i];
    const double span = end.path_s - start.path_s;
    if (span <= geom::kEpsilon) {
      continue;
    }
    const double ratio =
        geom::Clamp((path_s - start.path_s) / span, 0.0, 1.0);
    *relative_time = start.relative_time +
                     ratio * (end.relative_time - start.relative_time);
    *speed_mps = start.v + ratio * (end.v - start.v);
    *acceleration_mps2 = start.a + ratio * (end.a - start.a);
    return true;
  }
  return false;
}

bool ExtrapolateMotionAtPathS(const EgoPredictedTrajectory& trajectory,
                              double path_s, double* relative_time,
                              double* speed_mps,
                              double* acceleration_mps2) {
  if (!trajectory.HasTimeTrajectory() || !geom::IsFinite(path_s) ||
      relative_time == nullptr || speed_mps == nullptr ||
      acceleration_mps2 == nullptr) {
    return false;
  }
  const auto& last = trajectory.trajectory_samples.back();
  const double extra_distance = path_s - last.path_s;
  if (extra_distance < -geom::kEpsilon ||
      !geom::IsFinite(last.relative_time) || !geom::IsFinite(last.v) ||
      !geom::IsFinite(last.a)) {
    return false;
  }
  if (extra_distance <= geom::kEpsilon) {
    *relative_time = last.relative_time;
    *speed_mps = std::max(0.0, last.v);
    *acceleration_mps2 = last.a;
    return true;
  }

  const double initial_speed = std::max(0.0, last.v);
  const double acceleration = last.a;
  if (acceleration < -geom::kEpsilon) {
    const double stopping_distance =
        initial_speed * initial_speed / (-2.0 * acceleration);
    if (extra_distance > stopping_distance + geom::kEpsilon) {
      // The constant-acceleration profile stops before reaching this point.
      // Preserve the lane geometry and zero speed, but do not invent an arrival
      // time for a point that is unreachable under this motion estimate.
      *speed_mps = 0.0;
      *acceleration_mps2 = 0.0;
      return true;
    }
  }

  const double final_speed_sq = std::max(
      0.0, initial_speed * initial_speed + 2.0 * acceleration * extra_distance);
  const double final_speed = std::sqrt(final_speed_sq);
  double extra_time = 0.0;
  if (std::fabs(acceleration) <= geom::kEpsilon) {
    constexpr double kMinimumSpeedForTimeMps = 0.1;
    if (initial_speed <= kMinimumSpeedForTimeMps) {
      // A nearly stationary vehicle cannot provide a useful arrival-time
      // estimate for distant lane points.
      *speed_mps = initial_speed;
      *acceleration_mps2 = 0.0;
      return true;
    }
    extra_time = extra_distance / initial_speed;
    *acceleration_mps2 = 0.0;
  } else {
    const double speed_sum = initial_speed + final_speed;
    if (speed_sum <= geom::kEpsilon) {
      *speed_mps = 0.0;
      *acceleration_mps2 = 0.0;
      return true;
    }
    extra_time = 2.0 * extra_distance / speed_sum;
    *acceleration_mps2 = acceleration;
  }
  const double extended_relative_time = last.relative_time + extra_time;
  const double annotation_horizon =
      std::max(trajectory.horizon_sec, last.relative_time);
  if (extended_relative_time <= annotation_horizon + geom::kEpsilon) {
    *relative_time = extended_relative_time;
  }
  *speed_mps = final_speed;
  return geom::IsFinite(*speed_mps) &&
         geom::IsFinite(*acceleration_mps2) &&
         (std::isnan(*relative_time) || geom::IsFinite(*relative_time));
}

void AddMotionToLaneCenterline(
    const EgoPredictedTrajectory& motion_trajectory,
    std::vector<WorldModelTrajectoryPoint>* centerline) {
  if (centerline == nullptr) {
    return;
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (auto& point : *centerline) {
    point.v = nan;
    point.a = nan;
    point.relative_time = nan;
    if (!InterpolateMotionAtPathS(motion_trajectory, point.s,
                                  &point.relative_time, &point.v,
                                  &point.a)) {
      ExtrapolateMotionAtPathS(motion_trajectory, point.s,
                               &point.relative_time, &point.v, &point.a);
    }
  }
}

bool IsReasonableControlError(double value, double max_abs_value) {
  return geom::IsFinite(value) && std::fabs(value) <= max_abs_value;
}

bool ResolveEgoPoseForTrajectory(const EgoModel& ego_model, double* ego_x,
                                 double* ego_y, double* ego_heading) {
  if (ego_x == nullptr || ego_y == nullptr || ego_heading == nullptr) {
    return false;
  }
  if (ego_model.HasState()) {
    const auto& ego = ego_model.State();
    if (!geom::IsFinite(ego.loc_x) || !geom::IsFinite(ego.loc_y) ||
        !geom::IsFinite(ego.loc_heading)) {
      return false;
    }
    *ego_x = ego.loc_x;
    *ego_y = ego.loc_y;
    *ego_heading = ego.loc_heading;
    return true;
  }
  *ego_x = 0.0;
  *ego_y = 0.0;
  *ego_heading = 0.0;
  return true;
}

bool FindClosestTrajectoryPose(
    const std::vector<WorldModelTrajectoryPoint>& trajectory, double ego_x,
    double ego_y, WorldModelTrajectoryPoint* matched) {
  if (matched == nullptr || trajectory.empty()) {
    return false;
  }

  double best_dist_sq = std::numeric_limits<double>::infinity();
  bool found = false;
  auto consider = [&](const WorldModelTrajectoryPoint& candidate) {
    if (!IsUsablePathPoint(candidate)) {
      return;
    }
    const double dist_sq =
        geom::SquaredDistance({ego_x, ego_y}, {candidate.x, candidate.y});
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      *matched = candidate;
      found = true;
    }
  };

  consider(trajectory.front());
  for (std::size_t i = 1; i < trajectory.size(); ++i) {
    const auto& start = trajectory[i - 1];
    const auto& end = trajectory[i];
    if (!IsUsablePathPoint(start) || !IsUsablePathPoint(end)) {
      continue;
    }
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    WorldModelTrajectoryPoint sample = start;
    if (length_sq > geom::kEpsilon) {
      const double t = geom::Clamp(
          ((ego_x - start.x) * dx + (ego_y - start.y) * dy) / length_sq, 0.0,
          1.0);
      sample.x = start.x + t * dx;
      sample.y = start.y + t * dy;
      sample.theta =
          geom::NormalizeAngle(start.theta + t * geom::NormalizeAngle(
                                                     end.theta - start.theta));
      sample.s = start.s + t * (end.s - start.s);
    }
    consider(sample);
  }
  return found;
}

// Self-compute lateral / heading tracking error vs planning. Do not trust
// upstream MPC debug values for geometry adjustment.
bool ComputePlanningTrackingError(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& trajectory,
    double* lateral_error_m, double* heading_error_rad) {
  if (lateral_error_m == nullptr || heading_error_rad == nullptr ||
      trajectory.empty()) {
    return false;
  }
  *lateral_error_m = 0.0;
  *heading_error_rad = 0.0;

  const WorldModelTrajectoryPoint& frame_ref = trajectory.front();
  if (!IsUsablePathPoint(frame_ref)) {
    return false;
  }

  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_heading = 0.0;
  if (!ResolveEgoPoseForTrajectory(ego_model, &ego_x, &ego_y, &ego_heading)) {
    return false;
  }

  WorldModelTrajectoryPoint matched;
  if (!FindClosestTrajectoryPose(trajectory, ego_x, ego_y, &matched)) {
    return false;
  }

  const double dx = ego_x - matched.x;
  const double dy = ego_y - matched.y;
  // Same left-normal convention as control lat_controller:
  // lateral = cosθ * dy - sinθ * dx.
  const double lateral_error =
      std::cos(matched.theta) * dy - std::sin(matched.theta) * dx;
  const double heading_error =
      geom::NormalizeAngle(ego_heading - matched.theta);
  if (!IsReasonableControlError(lateral_error, kMaxAbsLateralErrorM) ||
      !IsReasonableControlError(heading_error, kMaxAbsHeadingErrorRad)) {
    return false;
  }
  *lateral_error_m = lateral_error;
  *heading_error_rad = heading_error;
  return true;
}

// Lateral parallel shift only. Keep planning theta (path tangent); do not bake
// heading tracking error into the adjusted trajectory / occupancy boxes.
void ApplyTrackingErrorToTrajectory(
    double lateral_error_m,
    std::vector<WorldModelTrajectoryPoint>* trajectory) {
  if (trajectory == nullptr || !geom::IsFinite(lateral_error_m)) {
    return;
  }
  for (auto& point : *trajectory) {
    if (!IsUsableTrajectoryPoint(point)) {
      continue;
    }
    const double normal_x = -std::sin(point.theta);
    const double normal_y = std::cos(point.theta);
    point.x += lateral_error_m * normal_x;
    point.y += lateral_error_m * normal_y;
    // Do not propagate planning theta_sub; trailer heading is annotated from
    // TrailerDetection after the tractor path is finalized.
    point.theta_sub_valid = false;
    point.articulation_angle_valid = false;
  }
}

std::vector<WorldModelTrajectoryPoint> BuildPlanningPathGeometry(
    const PrimaryDriverModel& primary_driver) {
  std::vector<WorldModelTrajectoryPoint> path;
  path.reserve(primary_driver.Planning().trajectory.size());
  for (const auto& point : primary_driver.Planning().trajectory) {
    if (!IsUsablePathPoint(point)) {
      continue;
    }
    WorldModelTrajectoryPoint geometry;
    geometry.x = point.x;
    geometry.y = point.y;
    geometry.theta = point.theta;
    geometry.kappa = geom::IsFinite(point.kappa) ? point.kappa : 0.0;
    geometry.s = point.s;
    path.emplace_back(geometry);
  }
  return path;
}

std::vector<WorldModelTrajectoryPoint> BuildTrackingAdjustedPlanningPath(
    const PrimaryDriverModel& primary_driver) {
  auto path = BuildPlanningPathGeometry(primary_driver);
  if (!primary_driver.HasTrackingError()) {
    return path;
  }
  const double lateral_error_m = primary_driver.tracking_lateral_error_m;
  if (!geom::IsFinite(lateral_error_m)) {
    return path;
  }
  for (auto& point : path) {
    const double normal_x = -std::sin(point.theta);
    const double normal_y = std::cos(point.theta);
    point.x += lateral_error_m * normal_x;
    point.y += lateral_error_m * normal_y;
  }
  return path;
}

void FillControlAdjustedPlanningTrajectory(
    const EgoModel& ego_model, PrimaryDriverModel* primary_driver) {
  if (primary_driver == nullptr) {
    return;
  }
  primary_driver->control_adjusted_planning_trajectory.clear();
  primary_driver->has_control_adjusted_planning_trajectory = false;
  primary_driver->has_tracking_error = false;
  primary_driver->tracking_lateral_error_m = 0.0;
  primary_driver->tracking_heading_error_rad = 0.0;

  // Tracking uses path geometry (x/y/theta); control-adjusted keeps only
  // timed samples (finite relative_time) from the same trajectory_point stream.
  std::vector<WorldModelTrajectoryPoint> path_geometry;
  std::vector<WorldModelTrajectoryPoint> timed_trajectory;
  path_geometry.reserve(primary_driver->planning.trajectory.size());
  timed_trajectory.reserve(primary_driver->planning.trajectory.size());
  for (const auto& point : primary_driver->planning.trajectory) {
    if (IsUsablePathPoint(point)) {
      path_geometry.emplace_back(point);
    }
    if (IsUsableTrajectoryPoint(point)) {
      timed_trajectory.emplace_back(point);
    }
  }
  double lateral_error_m = 0.0;
  double heading_error_rad = 0.0;
  if (!ComputePlanningTrackingError(ego_model, path_geometry, &lateral_error_m,
                                    &heading_error_rad)) {
    return;
  }
  primary_driver->tracking_lateral_error_m = lateral_error_m;
  primary_driver->tracking_heading_error_rad = heading_error_rad;
  primary_driver->has_tracking_error = true;

  if (timed_trajectory.empty()) {
    return;
  }
  ApplyTrackingErrorToTrajectory(lateral_error_m, &timed_trajectory);
  primary_driver->control_adjusted_planning_trajectory =
      std::move(timed_trajectory);
  primary_driver->has_control_adjusted_planning_trajectory =
      !primary_driver->control_adjusted_planning_trajectory.empty();
}

WorldModelTrajectoryPoint ToTrajectoryPoint(
    const PlanningTrajectoryPointSnapshot& point) {
  WorldModelTrajectoryPoint output;
  output.x = point.x;
  output.y = point.y;
  output.theta = point.theta;
  output.theta_sub = point.theta_sub;
  output.theta_sub_valid = point.theta_sub_valid;
  if (point.theta_sub_valid) {
    output.articulation_angle_rad =
        std::atan2(std::sin(point.theta - point.theta_sub),
                   std::cos(point.theta - point.theta_sub));
    output.articulation_angle_valid = true;
  }
  output.kappa = geom::IsFinite(point.kappa) ? point.kappa : 0.0;
  output.s = point.s;
  output.v = point.v;
  output.a = point.a;
  output.relative_time = point.relative_time;
  return output;
}

std::vector<WorldModelTrajectoryPoint> ToTrajectory(
    const std::vector<PlanningTrajectoryPointSnapshot>& points) {
  std::vector<WorldModelTrajectoryPoint> output;
  output.reserve(points.size());
  for (const auto& point : points) {
    output.emplace_back(ToTrajectoryPoint(point));
  }
  return output;
}

void FillPlanningBehavior(const PlanningSnapshot& snapshot,
                          PrimaryPlanningBehavior* behavior) {
  if (behavior == nullptr) {
    return;
  }
  behavior->valid = true;
  behavior->timestamp_sec = snapshot.timestamp_sec;
  behavior->total_path_length = snapshot.total_path_length;
  behavior->total_path_time = snapshot.total_path_time;
  behavior->trajectory_type = snapshot.trajectory_type;
  behavior->platooning_mode = snapshot.platooning_mode;
  behavior->scenario_type = snapshot.scenario_type;
  behavior->stage_type = snapshot.stage_type;
  behavior->ipts_function_mode = snapshot.ipts_function_mode;
  behavior->lane_id = snapshot.lane_id;
  behavior->target_lane_id = snapshot.target_lane_id;
  behavior->error_code = snapshot.error_code;
  behavior->target_speed_mps = snapshot.target_speed_mps;
  behavior->is_replan = snapshot.is_replan;
  behavior->replan_reason = snapshot.replan_reason;
  behavior->follow_vehicle_id = snapshot.follow_vehicle_id;
  behavior->estop = snapshot.estop;
  behavior->collision_risk = snapshot.collision_risk;
  behavior->lane_change_status = snapshot.lane_change_status;
  behavior->turn_signal = snapshot.turn_signal;
  behavior->trajectory = ToTrajectory(snapshot.trajectory_points);
}

void FillControlBehavior(const ControlSnapshot& snapshot,
                         PrimaryControlBehavior* behavior) {
  if (behavior == nullptr) {
    return;
  }
  behavior->valid = true;
  behavior->timestamp_sec = snapshot.timestamp_sec;
  behavior->decelerate = snapshot.decelerate;
  behavior->steering = snapshot.steering;
  behavior->steering_rate = snapshot.steering_rate;
  behavior->acceleration = snapshot.acceleration;
  behavior->speed_mps = snapshot.speed_mps;
  behavior->decelerate_isvalid = snapshot.decelerate_isvalid;
  behavior->steering_isvalid = snapshot.steering_isvalid;
  behavior->emergency_brake = snapshot.emergency_brake;
  behavior->standstill_brake = snapshot.standstill_brake;
  behavior->parking_brake = snapshot.parking_brake;
  behavior->error_code = snapshot.error_code;
  behavior->control_cycle_time_ms = snapshot.control_cycle_time_ms;
  behavior->control_node_cost_time_ms = snapshot.control_node_cost_time_ms;
  behavior->mpc_acceleration = snapshot.mpc_acceleration;
  behavior->mpc_steering = snapshot.mpc_steering;
  behavior->mpc_lateral_error_m = snapshot.mpc_lateral_error_m;
  behavior->mpc_longitudinal_error_m = snapshot.mpc_longitudinal_error_m;
  behavior->mpc_solve_status = snapshot.mpc_solve_status;
  behavior->mpc_iteration_number = snapshot.mpc_iteration_number;
}

void FillPlatoonBehavior(const PlanningSnapshot& planning,
                         const pnc::LeadVehicles* lead_vehicles,
                         PrimaryPlatoonBehavior* behavior) {
  if (behavior == nullptr) {
    return;
  }
  behavior->valid = true;
  behavior->timestamp_sec = planning.timestamp_sec;
  behavior->platooning_mode = planning.platooning_mode;
  behavior->scenario_type = planning.scenario_type;
  behavior->stage_type = planning.stage_type;
  behavior->ipts_function_mode = planning.ipts_function_mode;
  behavior->follow_vehicle_id = planning.follow_vehicle_id;
  behavior->time_headway_sec = planning.time_headway_sec;
  behavior->speed_difference_kph = planning.speed_difference_kph;
  behavior->front_bumper_distance_m = planning.front_bumper_distance_m;
  behavior->distance_to_leader_m = planning.distance_to_leader_m;
  behavior->find_valid_leading_vehicle = planning.find_valid_leading_vehicle;
  behavior->is_in_same_lane = planning.is_in_same_lane;
  behavior->has_blocking_obstacles = planning.has_blocking_obstacles;
  behavior->lead_vehicle_count =
      lead_vehicles == nullptr ? 0U : lead_vehicles->lead_vehicles_size();
}

}  // namespace

PrimaryDriverModelTask::PrimaryDriverModelTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PrimaryDriverModelTask";
}

bool PrimaryDriverModelTask::Init() { return true; }

void PrimaryDriverModelTask::Reset() {
  motion_estimator_.Reset();
  yaw_rate_estimator_.Reset();
  yaw_rate_rollout_estimator_.Reset();
  yaw_rate_sanitizer_.Reset();
  kappa_path_filter_.Reset();
  has_filtered_curve_u_ = false;
  filtered_curve_u_ = 0.0;
  last_curve_u_filter_timestamp_sec_ = 0.0;
}

bool PrimaryDriverModelTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  const auto input_model_begin = std::chrono::steady_clock::now();
  const auto& input = frame->input_snapshot();
  const auto& config = injector_->internal()->config().world_model;
  auto* primary_driver = frame->mutable_primary_driver_model();
  *primary_driver = PrimaryDriverModel{};

  primary_driver->planning_input_received = input.planning.received;
  primary_driver->planning_last_receive_time_sec =
      input.planning.last_receive_time_sec;
  primary_driver->planning_message_available =
      input.planning_snapshot.has_message;
  if (input.planning_snapshot.has_message) {
    FillPlanningBehavior(frame->planning_snapshot(), &primary_driver->planning);
    primary_driver->has_planning_behavior = primary_driver->planning.valid;
  }

  const bool control_fresh =
      IsFresh(input.control, frame->timestamp_sec(), config.topic_timeout_sec);
  if (control_fresh && input.control_snapshot.has_message) {
    FillControlBehavior(input.control_snapshot, &primary_driver->control);
    primary_driver->has_control_behavior = primary_driver->control.valid;
  }

  const bool lead_vehicles_fresh = IsFresh(input.lead_vehicles,
                                           frame->timestamp_sec(),
                                           config.topic_timeout_sec);
  if (input.planning_snapshot.has_message) {
    const pnc::LeadVehicles* lead_vehicles =
        lead_vehicles_fresh ? &input.lead_vehicles_snapshot : nullptr;
    FillPlatoonBehavior(input.planning_snapshot, lead_vehicles,
                        &primary_driver->platoon);
    primary_driver->has_platoon_behavior = primary_driver->platoon.valid;
  }

  auto* ego_model = frame->mutable_ego_model();
  FillControlAdjustedPlanningTrajectory(*ego_model, primary_driver);
  AddPerfTrace(frame, "InputModelPreparation", ElapsedMs(input_model_begin));

  const auto& guardian_config = injector_->internal()->config();
  const auto& trailer_config = EffectiveTrailerConfig(
      *ego_model, guardian_config.ego_geometry.trailer);
  // Same source/fallback as planning_monitor_task hard-steering check.
  const double truck_wheel_base =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  const double wheel_base_m =
      std::isfinite(truck_wheel_base) && truck_wheel_base >= 1.0
          ? truck_wheel_base
          : 5.9;
  const double truck_steer_ratio =
      pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
  const double steering_ratio =
      std::isfinite(truck_steer_ratio) && truck_steer_ratio > 1.0e-3
          ? truck_steer_ratio
          : 18.0;
  EgoLongitudinalMotionEstimate motion;
  const bool localization_fresh =
      IsFresh(input.localization, frame->timestamp_sec(),
              guardian_config.world_model.topic_timeout_sec);
  if (localization_fresh && ego_model->HasState()) {
    motion = motion_estimator_.Update(
        input.localization_snapshot.header().timestamp_sec(),
        input.localization_snapshot.linear_velocity().x(),
        guardian_config.ego_predicted_trajectory);
  }
  double filtered_yaw_rate_radps =
      std::numeric_limits<double>::quiet_NaN();
  ego_model->yaw_rate_sanitize_valid = false;
  ego_model->yaw_rate_sanitize_clamped = false;
  ego_model->yaw_rate_sanitize_raw_radps =
      std::numeric_limits<double>::quiet_NaN();
  ego_model->yaw_rate_sanitize_ema_radps =
      std::numeric_limits<double>::quiet_NaN();
  ego_model->yaw_rate_sanitize_result_radps =
      std::numeric_limits<double>::quiet_NaN();
  const bool yaw_measurement_valid =
      localization_fresh &&
      input.localization_snapshot.has_angular_velocity() &&
      input.localization_snapshot.angular_velocity().has_z() &&
      geom::IsFinite(input.localization_snapshot.angular_velocity().z());
  if (yaw_measurement_valid) {
    const double speed_for_validate =
        motion.valid && geom::IsFinite(motion.speed_mps)
            ? motion.speed_mps
            : (ego_model->HasState() &&
                       geom::IsFinite(ego_model->State().speed_mps)
                   ? ego_model->State().speed_mps
                   : 0.0);
    // Use copied chassis even when chassis.valid is false (speed invalid);
    // HasChassis() would skip clamp entirely on those frames.
    const bool steer_valid =
        ego_model->has_chassis && ego_model->Chassis().steer_angle_valid &&
        geom::IsFinite(ego_model->Chassis().steer_angle_rad);
    const double steer_angle_rad =
        steer_valid ? ego_model->Chassis().steer_angle_rad : 0.0;
    const double timestamp_sec =
        input.localization_snapshot.header().timestamp_sec();
    const double raw_yaw_rate_radps =
        input.localization_snapshot.angular_velocity().z();
    bool yaw_rate_clamped = false;
    const double sanitized_yaw_rate_radps = yaw_rate_sanitizer_.Update(
        timestamp_sec, raw_yaw_rate_radps, speed_for_validate, steer_valid,
        steer_angle_rad, wheel_base_m, steering_ratio,
        guardian_config.ego_predicted_trajectory, &yaw_rate_clamped);
    filtered_yaw_rate_radps = yaw_rate_estimator_.Update(
        timestamp_sec, sanitized_yaw_rate_radps,
        guardian_config.ego_predicted_trajectory);
    ego_model->yaw_rate_sanitize_valid =
        geom::IsFinite(raw_yaw_rate_radps) &&
        geom::IsFinite(sanitized_yaw_rate_radps) &&
        geom::IsFinite(filtered_yaw_rate_radps);
    ego_model->yaw_rate_sanitize_clamped = yaw_rate_clamped;
    ego_model->yaw_rate_sanitize_raw_radps = raw_yaw_rate_radps;
    ego_model->yaw_rate_sanitize_result_radps = sanitized_yaw_rate_radps;
    ego_model->yaw_rate_sanitize_ema_radps = filtered_yaw_rate_radps;
  } else {
    yaw_rate_estimator_.Reset();
    yaw_rate_rollout_estimator_.Reset();
    yaw_rate_sanitizer_.Reset();
  }
  double rollout_yaw_rate_radps = filtered_yaw_rate_radps;
  const double rollout_tc = guardian_config.ego_predicted_trajectory
                                .yaw_rate_rollout_filter_time_constant_sec;
  if (geom::IsFinite(filtered_yaw_rate_radps) &&
      rollout_tc > geom::kEpsilon && yaw_measurement_valid) {
    const double timestamp_sec =
        input.localization_snapshot.header().timestamp_sec();
    rollout_yaw_rate_radps = yaw_rate_rollout_estimator_.UpdateWithTimeConstant(
        timestamp_sec, filtered_yaw_rate_radps, rollout_tc,
        guardian_config.ego_predicted_trajectory.max_filter_gap_sec);
  } else if (!yaw_measurement_valid) {
    yaw_rate_rollout_estimator_.Reset();
  }
  const auto planning_path_begin = std::chrono::steady_clock::now();
  const auto adjusted_planning_path =
      BuildTrackingAdjustedPlanningPath(*primary_driver);
  const double planning_path_ms = ElapsedMs(planning_path_begin);
  const auto& body = input.chassis_snapshot.vehicle_body_info();
  const bool chassis_fresh =
      IsFresh(input.chassis, frame->timestamp_sec(), config.topic_timeout_sec);
  // Keep diagnostics available when the yaw-rate field alone makes the full
  // safety ego state invalid. This copy never enters safety decision tasks.
  EgoModel diagnostic_ego;
  diagnostic_ego.state = ego_model->state;
  diagnostic_ego.has_state =
      localization_fresh && geom::IsFinite(diagnostic_ego.state.loc_x) &&
      geom::IsFinite(diagnostic_ego.state.loc_y) &&
      geom::IsFinite(diagnostic_ego.state.loc_heading) &&
      geom::IsFinite(diagnostic_ego.state.speed_mps);
  diagnostic_ego.state.valid = diagnostic_ego.has_state;
  diagnostic_ego.chassis = ego_model->chassis;
  diagnostic_ego.has_chassis =
      chassis_fresh && diagnostic_ego.chassis.steer_angle_valid &&
      geom::IsFinite(diagnostic_ego.chassis.steer_angle_rad);
  diagnostic_ego.chassis.valid = diagnostic_ego.has_chassis;
  // Yaw-rate rollout only reads this copy. Trailer heading must start from the
  // same articulation the planning ego trajectory uses; otherwise the hitch
  // integrator begins straight behind the tractor.
  diagnostic_ego.has_trailer_articulation =
      ego_model->has_trailer_articulation;
  diagnostic_ego.trailer_articulation_rad =
      ego_model->trailer_articulation_rad;
  diagnostic_ego.has_trailer_heading = ego_model->has_trailer_heading;
  diagnostic_ego.trailer_heading = ego_model->trailer_heading;
  if (geom::IsFinite(filtered_yaw_rate_radps)) {
    ego_model->yaw_rate_prediction_input =
        YawRatePredictionInput::FILTERED_YAW_RATE;
  } else if (diagnostic_ego.HasChassis() &&
             guardian_config.lateral_escape.tractor_wheel_base_m >
                 geom::kEpsilon &&
             geom::IsFinite(steering_ratio) &&
             steering_ratio > geom::kEpsilon) {
    ego_model->yaw_rate_prediction_input =
        YawRatePredictionInput::STEERING_ANGLE;
  } else {
    ego_model->yaw_rate_prediction_input =
        YawRatePredictionInput::ZERO_YAW_RATE;
  }
  const bool is_autonomous =
      chassis_fresh && body.has_hnp_work_status() &&
      body.hnp_work_status() == 3;  // HNP_CONTROL
  const auto CountUsablePathPoints =
      [](const std::vector<WorldModelTrajectoryPoint>& path) {
        return std::count_if(path.begin(), path.end(),
                             [](const WorldModelTrajectoryPoint& point) {
                               return IsUsablePathPoint(point);
                             });
      };
  const std::size_t usable_planning_point_count =
      CountUsablePathPoints(adjusted_planning_path);
  const bool has_planning_path = usable_planning_point_count >= 2U;

  // FSM IDLE check: occupancy at planning.trajectory timed poses (LTCP Mode A).
  // Bake the planning-clear ego buffer (risk ego buffer + speed-looked-up add)
  // into tractor/trailer polygons so PlanningPathHasImminentCollision uses it.
  EgoGeometryConfig planning_ego_geometry = guardian_config.ego_geometry;
  planning_ego_geometry.trailer = trailer_config;
  planning_ego_geometry.collision_buffer_m = PlanningEgoCollisionBufferM(
      guardian_config, ego_model->SpeedMpsOr(0.0));
  BuildEgoPredictedFromTimedTrajectory(
      *ego_model, primary_driver->planning.trajectory,
      guardian_config.ego_predicted_trajectory, planning_ego_geometry,
      trailer_config, &ego_model->planning_ego_predicted_trajectory);

  std::vector<WorldModelTrajectoryPoint> followed_escape_path;
  const bool has_followed_escape = LoadFollowedEscapePathInCurrentFrame(
      *injector_->internal(), *frame, &followed_escape_path);
  // Reuse the tracked escape path as the ACTIVE safety trajectory, but do NOT
  // return early: the yaw-rate and lane-centerline trajectories built below are
  // required by the predicted road-departure check and by ELKA, so they must be
  // rebuilt every frame regardless of which active trajectory was chosen.
  const bool active_from_followed_escape =
      has_followed_escape &&
      BuildEgoPredictedFromTrackedEscapePath(
          *ego_model, followed_escape_path, motion, guardian_config,
          &ego_model->ego_predicted_trajectory,
          injector_->internal()->followed_escape_path().deceleration_mps2);

  // Ego-lane centerline geometry first (κ source for yaw blend); motion
  // annotation comes after yaw_rate_predicted_trajectory is ready.
  ego_model->ego_lane_centerline_trajectory.clear();
  ego_model->ego_lane_centerline_trajectory_valid = false;
  ego_model->has_ego_lane_id = false;
  ego_model->ego_lane_id = 0;
  const double centerline_speed_mps =
      motion.valid && geom::IsFinite(motion.speed_mps)
          ? motion.speed_mps
          : (diagnostic_ego.HasState() ? diagnostic_ego.State().speed_mps
                                       : 0.0);
  const double centerline_acceleration_mps2 =
      motion.valid && geom::IsFinite(motion.acceleration_mps2)
          ? motion.acceleration_mps2
          : (diagnostic_ego.HasState() &&
                     geom::IsFinite(diagnostic_ego.State().acceleration_mps2)
                 ? diagnostic_ego.State().acceleration_mps2
                 : 0.0);
  const double centerline_prediction_distance_m = PredictLongitudinalDistance(
      centerline_speed_mps, centerline_acceleration_mps2,
      kLaneCenterlinePredictionHorizonSec,
      guardian_config.ego_predicted_trajectory.acceleration_deadband_mps2);
  LaneCenterlinePerf lane_perf;
  const auto lane_select_begin = std::chrono::steady_clock::now();
  const bool lane_selected =
      diagnostic_ego.HasState() &&
      IsFresh(input.em_lanes, frame->timestamp_sec(),
              guardian_config.world_model.topic_timeout_sec) &&
      SelectEgoLaneCenterline(input.em_lane_snapshot, frame->world_model(),
                              &ego_model->ego_lane_id,
                              &ego_model->ego_lane_centerline_trajectory,
                              centerline_prediction_distance_m, &lane_perf);
  AddPerfTrace(frame, "LaneCenterlineSelectAndProject",
               ElapsedMs(lane_select_begin),
               "candidate_lanes=" +
                   std::to_string(lane_perf.candidate_lane_count) +
                   ";geometry_points=" +
                   std::to_string(lane_perf.geometry_point_count) +
                   ";projection_segments=" +
                   std::to_string(lane_perf.projection_segment_count) +
                   ";geometry_build_ms=" +
                   std::to_string(lane_perf.geometry_build_ms) +
                   ";projection_ms=" +
                   std::to_string(lane_perf.projection_ms) +
                   ";selected_points=" +
                   std::to_string(lane_perf.selected_point_count) +
                   ";em_lanes=" +
                   std::to_string(input.em_lane_snapshot.lane_info_size()));
  if (lane_selected) {
    ego_model->has_ego_lane_id = true;
  }

  // κ path: lead_history (platoon) else centerline; then smooth + s-grid EMA.
  const bool is_platoon =
      input.planning_snapshot.has_message &&
      input.planning_snapshot.ipts_function_mode == kIptsPlatoonFollowMode;
  const std::vector<WorldModelTrajectoryPoint> lead_history_kappa_path =
      BuildLeadHistoryKappaPath(*frame);
  std::vector<WorldModelTrajectoryPoint> lane_centerline_kappa_path;
  std::vector<WorldModelTrajectoryPoint> filtered_kappa_path;
  std::string kappa_blend_source = "none";
  const std::vector<WorldModelTrajectoryPoint>* blend_kappa_path = nullptr;
  const double kappa_filter_timestamp_sec =
      localization_fresh
          ? input.localization_snapshot.header().timestamp_sec()
          : frame->timestamp_sec();
  const double kappa_s_max_m =
      std::max(10.0, (yaw_measurement_valid || motion.valid
                          ? (motion.valid ? motion.speed_mps
                                          : (ego_model->HasState()
                                                 ? ego_model->State().speed_mps
                                                 : 5.0))
                          : 5.0) *
                         std::max(1.0, guardian_config.ego_predicted_trajectory
                                           .max_horizon_sec));
  auto apply_kappa_filter =
      [&](const std::vector<WorldModelTrajectoryPoint>& measured)
      -> const std::vector<WorldModelTrajectoryPoint>* {
    filtered_kappa_path = kappa_path_filter_.Update(
        measured, kappa_filter_timestamp_sec, kappa_s_max_m,
        guardian_config.ego_predicted_trajectory);
    if (filtered_kappa_path.size() < 2U && measured.size() >= 2U) {
      filtered_kappa_path = measured;
      SmoothKappaPathAlongS(&filtered_kappa_path);
    }
    return filtered_kappa_path.size() >= 2U ? &filtered_kappa_path : nullptr;
  };
  if (is_platoon && lead_history_kappa_path.size() >= 2U) {
    blend_kappa_path = apply_kappa_filter(lead_history_kappa_path);
    kappa_blend_source = "lead_history";
  } else if (lane_selected &&
             ego_model->ego_lane_centerline_trajectory.size() >= 2U) {
    lane_centerline_kappa_path =
        BuildKappaPathFromXyPoints(ego_model->ego_lane_centerline_trajectory);
    if (lane_centerline_kappa_path.size() >= 2U) {
      blend_kappa_path = apply_kappa_filter(lane_centerline_kappa_path);
      kappa_blend_source = "ego_lane_centerline";
    } else {
      kappa_path_filter_.Reset();
    }
  } else {
    kappa_path_filter_.Reset();
  }

  // YawRate first (κ flag); manual Ego copies it. Escape keeps its own Ego.
  VehicleMotionYawRateOptions yaw_options;
  yaw_options.kappa_blend_enable =
      guardian_config.ego_predicted_trajectory.yaw_rate_kappa_blend_enable;
  yaw_options.blend_kappa_path = blend_kappa_path;

  EgoLongitudinalMotionEstimate yaw_rate_motion = motion;
  if (!yaw_rate_motion.valid || !geom::IsFinite(yaw_rate_motion.speed_mps)) {
    yaw_rate_motion.speed_mps = diagnostic_ego.HasState()
                                    ? diagnostic_ego.State().speed_mps
                                    : 0.0;
  }
  if (!yaw_rate_motion.valid ||
      !geom::IsFinite(yaw_rate_motion.acceleration_mps2)) {
    yaw_rate_motion.acceleration_mps2 =
        diagnostic_ego.HasState() &&
                geom::IsFinite(diagnostic_ego.State().acceleration_mps2)
            ? diagnostic_ego.State().acceleration_mps2
            : 0.0;
  }
  const auto yaw_trajectory_begin = std::chrono::steady_clock::now();
  ego_model->yaw_rate_rollout_mode_effective = 0;
  ego_model->yaw_rate_kappa_blend_source = "none";
  ego_model->yaw_rate_curve_u = 0.0;
  ego_model->yaw_rate_kappa_blend_hold_sec_effective = 0.0;
  ego_model->yaw_rate_blend_time_sec_effective = 0.0;
  ego_model->yaw_rate_kappa_blend_max_weight_effective = 0.0;
  int effective_mode = 0;
  double curve_u = 0.0;
  double hold_eff = 0.0;
  double blend_eff = 0.0;
  double w_max_eff = 0.0;
  yaw_options.effective_rollout_mode = &effective_mode;
  yaw_options.effective_curve_u = &curve_u;
  yaw_options.effective_hold_sec = &hold_eff;
  yaw_options.effective_blend_time_sec = &blend_eff;
  yaw_options.effective_max_weight = &w_max_eff;
  yaw_options.has_filtered_curve_u = &has_filtered_curve_u_;
  yaw_options.filtered_curve_u = &filtered_curve_u_;
  if (geom::IsFinite(kappa_filter_timestamp_sec) &&
      last_curve_u_filter_timestamp_sec_ > geom::kEpsilon) {
    yaw_options.curve_u_filter_dt_sec =
        kappa_filter_timestamp_sec - last_curve_u_filter_timestamp_sec_;
  }
  if (geom::IsFinite(filtered_yaw_rate_radps)) {
    yaw_options.schedule_yaw_rate_radps = filtered_yaw_rate_radps;
  }
  const double yaw_omega0 = geom::IsFinite(rollout_yaw_rate_radps)
                               ? rollout_yaw_rate_radps
                               : filtered_yaw_rate_radps;
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      diagnostic_ego, yaw_rate_motion,
      guardian_config.ego_predicted_trajectory, guardian_config.ego_geometry,
      trailer_config, guardian_config.lateral_escape.tractor_wheel_base_m,
      steering_ratio, yaw_omega0, true, true, yaw_options,
      &ego_model->yaw_rate_predicted_trajectory);
  if (geom::IsFinite(kappa_filter_timestamp_sec)) {
    last_curve_u_filter_timestamp_sec_ = kappa_filter_timestamp_sec;
  }
  ego_model->yaw_rate_rollout_mode_effective = effective_mode;
  ego_model->yaw_rate_kappa_blend_source =
      effective_mode == 1 ? kappa_blend_source : "none";
  ego_model->yaw_rate_curve_u = curve_u;
  ego_model->yaw_rate_kappa_blend_hold_sec_effective = hold_eff;
  ego_model->yaw_rate_blend_time_sec_effective = blend_eff;
  ego_model->yaw_rate_kappa_blend_max_weight_effective = w_max_eff;
  AddPerfTrace(frame, "YawRateTrajectoryBuild",
               ElapsedMs(yaw_trajectory_begin),
               "rollout_mode=" +
                   std::to_string(ego_model->yaw_rate_rollout_mode_effective) +
                   ";kappa_source=" + ego_model->yaw_rate_kappa_blend_source +
                   ";curve_u=" + std::to_string(ego_model->yaw_rate_curve_u) +
                   ";w_max_eff=" +
                   std::to_string(
                       ego_model->yaw_rate_kappa_blend_max_weight_effective) +
                   ";sample_count=" +
                   std::to_string(ego_model->yaw_rate_predicted_trajectory
                                      .trajectory_samples.size()));

  const auto const_yaw_begin = std::chrono::steady_clock::now();
  if (effective_mode == 1) {
    VehicleMotionYawRateOptions const_yaw_options;
    BuildEgoPredictedTrajectoryFromVehicleMotion(
        diagnostic_ego, yaw_rate_motion,
        guardian_config.ego_predicted_trajectory, guardian_config.ego_geometry,
        trailer_config, guardian_config.lateral_escape.tractor_wheel_base_m,
        steering_ratio, yaw_omega0, true, false, const_yaw_options,
        &ego_model->yaw_rate_const_predicted_trajectory);
  } else {
    ego_model->yaw_rate_const_predicted_trajectory =
        ego_model->yaw_rate_predicted_trajectory;
  }
  AddPerfTrace(frame, "YawRateConstTrajectoryBuild",
               ElapsedMs(const_yaw_begin),
               "copied=" +
                   std::string(effective_mode == 1 ? "false" : "true") +
                   ";sample_count=" +
                   std::to_string(ego_model->yaw_rate_const_predicted_trajectory
                                      .trajectory_samples.size()));

  if (!active_from_followed_escape) {
    const auto ego_trajectory_begin = std::chrono::steady_clock::now();
    const char* ego_source = "yaw_rate";
    if (is_autonomous && has_planning_path) {
      BuildEgoPredictedTrajectory(
          *ego_model, adjusted_planning_path, motion,
          guardian_config.ego_predicted_trajectory,
          guardian_config.ego_geometry, trailer_config,
          &ego_model->ego_predicted_trajectory);
      ego_source = "planning";
    } else {
      ego_model->ego_predicted_trajectory =
          ego_model->yaw_rate_predicted_trajectory;
    }
    AddPerfTrace(frame, "ActiveEgoTrajectoryBuild",
                 ElapsedMs(ego_trajectory_begin),
                 "planning_points=" +
                     std::to_string(adjusted_planning_path.size()) +
                     ";usable_points=" +
                     std::to_string(usable_planning_point_count) +
                     ";autonomous=" + (is_autonomous ? "true" : "false") +
                     ";source=" + ego_source);
  } else {
    AddPerfTrace(frame, "ActiveEgoTrajectoryBuild", 0.0,
                 "planning_points=0;usable_points=0;autonomous=" +
                     std::string(is_autonomous ? "true" : "false") +
                     ";source=followed_escape");
  }
  AddPerfTrace(frame, "TrackingAdjustedPlanningPath", planning_path_ms,
               "planning_points=" +
                   std::to_string(primary_driver->planning.trajectory.size()) +
                   ";adjusted_points=" +
                   std::to_string(adjusted_planning_path.size()));

  if (lane_selected) {
    const auto lane_annotation_begin = std::chrono::steady_clock::now();
    AddMotionToLaneCenterline(ego_model->yaw_rate_predicted_trajectory,
                              &ego_model->ego_lane_centerline_trajectory);
    AddPerfTrace(frame, "LaneCenterlineMotionAnnotation",
                 ElapsedMs(lane_annotation_begin),
                 "centerline_points=" +
                     std::to_string(
                         ego_model->ego_lane_centerline_trajectory.size()) +
                     ";motion_samples=" +
                     std::to_string(ego_model->yaw_rate_predicted_trajectory
                                        .trajectory_samples.size()));
    ego_model->ego_lane_centerline_trajectory_valid = true;
  }

  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
