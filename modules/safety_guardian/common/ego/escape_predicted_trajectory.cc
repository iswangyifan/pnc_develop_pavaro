/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/escape_predicted_trajectory.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/foundation/safety_internal.h"
#include "common/frame/frame.h"
#include "common/geometry/geometry2d.h"
#include "common/util/coordinate.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kMaxAbsLateralErrorM = 20.0;
constexpr double kMaxAbsHeadingErrorRad = 1.5;

bool IsUsablePathPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.theta);
}

bool ResolveEgoPose(const EgoModel& ego_model, double* ego_x, double* ego_y,
                    double* ego_heading) {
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

bool FindClosestPathPose(const std::vector<WorldModelTrajectoryPoint>& path,
                         double ego_x, double ego_y,
                         WorldModelTrajectoryPoint* matched) {
  if (matched == nullptr || path.empty()) {
    return false;
  }
  double best_dist_sq = std::numeric_limits<double>::infinity();
  bool found = false;
  for (const auto& candidate : path) {
    if (!IsUsablePathPoint(candidate)) {
      continue;
    }
    const double dist_sq =
        geom::SquaredDistance({ego_x, ego_y}, {candidate.x, candidate.y});
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      *matched = candidate;
      found = true;
    }
  }
  return found;
}

bool ComputePathTrackingErrorImpl(const EgoModel& ego_model,
                                  const std::vector<WorldModelTrajectoryPoint>& path,
                                  double* lateral_error_m,
                                  double* heading_error_rad) {
  if (lateral_error_m == nullptr || heading_error_rad == nullptr) {
    return false;
  }
  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_heading = 0.0;
  if (!ResolveEgoPose(ego_model, &ego_x, &ego_y, &ego_heading)) {
    return false;
  }
  WorldModelTrajectoryPoint matched;
  if (!FindClosestPathPose(path, ego_x, ego_y, &matched)) {
    return false;
  }
  const double dx = ego_x - matched.x;
  const double dy = ego_y - matched.y;
  const double lateral_error =
      std::cos(matched.theta) * dy - std::sin(matched.theta) * dx;
  const double heading_error =
      geom::NormalizeAngle(ego_heading - matched.theta);
  if (!geom::IsFinite(lateral_error) || !geom::IsFinite(heading_error) ||
      std::fabs(lateral_error) > kMaxAbsLateralErrorM ||
      std::fabs(heading_error) > kMaxAbsHeadingErrorRad) {
    return false;
  }
  *lateral_error_m = lateral_error;
  *heading_error_rad = heading_error;
  return true;
}

// Lateral parallel shift only; keep path theta unchanged.
void ApplyPathTrackingOffset(double lateral_error_m,
                             std::vector<WorldModelTrajectoryPoint>* path) {
  if (path == nullptr || !geom::IsFinite(lateral_error_m)) {
    return;
  }
  for (auto& point : *path) {
    if (!IsUsablePathPoint(point)) {
      continue;
    }
    const double normal_x = -std::sin(point.theta);
    const double normal_y = std::cos(point.theta);
    point.x += lateral_error_m * normal_x;
    point.y += lateral_error_m * normal_y;
  }
}

EgoLongitudinalMotionEstimate MotionFromPredictedOrEgo(const EgoModel& ego) {
  EgoLongitudinalMotionEstimate motion;
  const auto& predicted = ego.PredictedTrajectory();
  if (predicted.HasTimeTrajectory()) {
    motion.valid = true;
    motion.speed_mps = predicted.trajectory_samples.front().v;
    motion.acceleration_mps2 = predicted.trajectory_samples.front().a;
    return motion;
  }
  motion.valid = ego.HasState();
  motion.speed_mps = ego.SpeedMpsOr(0.0);
  motion.acceleration_mps2 =
      ego.HasState() && geom::IsFinite(ego.State().acceleration_mps2)
          ? ego.State().acceleration_mps2
          : 0.0;
  return motion;
}

std::vector<WorldModelTrajectoryPoint> FollowRegenFallbackPath(
    const Frame& frame) {
  auto planning =
      frame.ego_model().planning_ego_predicted_trajectory.PathPointsAsTrajectory();
  if (planning.size() >= 2U) {
    return planning;
  }
  return {};
}

bool TryRegenerateFollowedEscapePath(
    const SafetyInternal& internal, const Frame& frame, double plan_target_l,
    std::vector<WorldModelTrajectoryPoint>* path,
    LateralEscapeQuinticStitch* stitch) {
  if (path == nullptr) {
    return false;
  }
  const auto& stored = internal.followed_escape_path();
  // A pursuit rollout must be transformed as stored geometry, rather than
  // silently replaced by the quintic generator while loading it next frame.
  if (!stored.stitch.samples.empty()) {
    return false;
  }
  double target_l = plan_target_l;
  if (!std::isfinite(target_l)) {
    if (!stored.sticky_target_valid || !std::isfinite(stored.sticky_target_l_m)) {
      return false;
    }
    target_l = stored.sticky_target_l_m;
  }
  const double ay_limit =
      frame.ego_model().HasCapabilityLimits()
          ? frame.ego_model().CapabilityLimits().max_lateral_acceleration_mps2
          : 0.0;
  const auto plan =
      stored.stitch.acceleration_limited
          ? PlanAccelerationLimitedEscapePathToTargetL(
                frame.world_model(), frame.ego_model(),
                FollowRegenFallbackPath(frame), target_l,
                internal.config().lateral_escape, stored.stitch, ay_limit)
          : PlanLateralEscapePathToTargetL(
                frame.world_model(), frame.ego_model(),
                FollowRegenFallbackPath(frame), target_l,
                internal.config().lateral_escape, stored.stitch, ay_limit);
  if (plan.points.size() < 2U ||
      (stored.stitch.acceleration_limited && !plan.reject_reason.empty())) {
    return false;
  }
  *path = EscapePointsToPath(plan.points);
  if (path->size() < 2U) {
    return false;
  }
  if (stitch != nullptr) {
    *stitch = plan.stitch;
  }
  return true;
}

}  // namespace

bool ComputePathTrackingError(const EgoModel& ego_model,
                              const std::vector<WorldModelTrajectoryPoint>& path,
                              double* lateral_error_m,
                              double* heading_error_rad) {
  return ComputePathTrackingErrorImpl(ego_model, path, lateral_error_m,
                                      heading_error_rad);
}

bool IsLateralEscapeType(ResponseTrajectoryType type) {
  return type == ResponseTrajectoryType::LATERAL_LEFT ||
         type == ResponseTrajectoryType::LATERAL_RIGHT;
}

std::vector<WorldModelTrajectoryPoint> EscapePointsToPath(
    const std::vector<ResponseTrajectoryPoint>& points) {
  std::vector<WorldModelTrajectoryPoint> path;
  path.reserve(points.size());
  for (const auto& point : points) {
    if (!geom::IsFinite(point.x) || !geom::IsFinite(point.y) ||
        !geom::IsFinite(point.theta)) {
      continue;
    }
    WorldModelTrajectoryPoint converted;
    converted.x = point.x;
    converted.y = point.y;
    converted.theta = point.theta;
    converted.kappa = geom::IsFinite(point.curvature) ? point.curvature : 0.0;
    converted.s = geom::IsFinite(point.s) ? point.s : 0.0;
    converted.v = geom::IsFinite(point.v) ? point.v : 0.0;
    converted.a =
        geom::IsFinite(point.acceleration) ? point.acceleration : 0.0;
    converted.relative_time =
        geom::IsFinite(point.relative_time) ? point.relative_time : 0.0;
    path.emplace_back(converted);
  }
  return path;
}

void ClearFollowedEscapePath(SafetyInternal* internal) {
  if (internal == nullptr) {
    return;
  }
  internal->clear_followed_escape_path();
}

void CaptureFollowedEscapePath(SafetyInternal* internal, const Frame& frame,
                               const SelectedTrajectory& selected) {
  if (internal == nullptr) {
    return;
  }
  FollowedEscapePath stored;
  if (!selected.valid || !IsLateralEscapeType(selected.type)) {
    internal->set_followed_escape_path(stored);
    return;
  }
  stored.points = EscapePointsToPath(selected.points);
  if (stored.points.size() < 2U) {
    internal->set_followed_escape_path(FollowedEscapePath{});
    return;
  }
  if (frame.ego_model().HasState()) {
    const auto& ego = frame.ego_model().State();
    stored.origin_world_x = ego.world_x;
    stored.origin_world_y = ego.world_y;
    stored.origin_world_heading = ego.world_heading;
  }
  stored.valid = true;
  stored.deceleration_mps2 =
      std::max(0.0, selected.deceleration_mps2);
  stored.type = selected.type;
  stored.source = selected.source;
  stored.direction = selected.direction;
  stored.lateral_shift_m = selected.lateral_shift_m;
  stored.stitch = selected.stitch;
  const auto& prev = internal->followed_escape_path();
  if (selected.sticky_target_valid) {
    stored.sticky_target_valid = true;
    stored.sticky_target_l_m = selected.sticky_target_l_m;
  } else if (prev.valid && prev.sticky_target_valid) {
    stored.sticky_target_valid = true;
    stored.sticky_target_l_m = prev.sticky_target_l_m;
  }
  if (selected.current_target_valid) {
    stored.current_target_valid = true;
    stored.current_target_l_m = selected.current_target_l_m;
  } else if (prev.valid && prev.current_target_valid) {
    stored.current_target_valid = true;
    stored.current_target_l_m = prev.current_target_l_m;
  }
  internal->set_followed_escape_path(stored);
}

bool LoadFollowedEscapePathInCurrentFrame(
    const SafetyInternal& internal, const Frame& frame,
    std::vector<WorldModelTrajectoryPoint>* path) {
  if (path == nullptr) {
    return false;
  }
  path->clear();
  if (TryRegenerateFollowedEscapePath(
          internal, frame, std::numeric_limits<double>::quiet_NaN(), path,
          nullptr)) {
    return true;
  }
  const auto& stored = internal.followed_escape_path();
  if (!stored.valid || stored.points.size() < 2U) {
    return false;
  }

  double current_world_x = stored.origin_world_x;
  double current_world_y = stored.origin_world_y;
  double current_world_heading = stored.origin_world_heading;
  if (frame.ego_model().HasState()) {
    const auto& ego = frame.ego_model().State();
    current_world_x = ego.world_x;
    current_world_y = ego.world_y;
    current_world_heading = ego.world_heading;
  }

  path->reserve(stored.points.size());
  for (const auto& point : stored.points) {
    if (!IsUsablePathPoint(point)) {
      continue;
    }
    double x = point.x;
    double y = point.y;
    double theta = point.theta;
    pnc::TransformVehicleToLocalCoord(stored.origin_world_x,
                                      stored.origin_world_y,
                                      stored.origin_world_heading, &x, &y,
                                      &theta);
    pnc::TransformLocalToVehicleCoord(current_world_x, current_world_y,
                                      current_world_heading, &x, &y, &theta);
    WorldModelTrajectoryPoint converted = point;
    converted.x = x;
    converted.y = y;
    converted.theta = theta;
    path->emplace_back(converted);
  }
  return path->size() >= 2U;
}

EgoLongitudinalMotionEstimate MotionWithCommandedBrake(
    const EgoLongitudinalMotionEstimate& motion,
    double commanded_deceleration_mps2) {
  EgoLongitudinalMotionEstimate adjusted = motion;
  if (!adjusted.valid || !std::isfinite(commanded_deceleration_mps2) ||
      commanded_deceleration_mps2 <= 1.0e-6) {
    return adjusted;
  }
  adjusted.acceleration_mps2 =
      std::min(adjusted.acceleration_mps2, -commanded_deceleration_mps2);
  return adjusted;
}

bool BuildEgoPredictedFromTrackedEscapePath(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& escape_path,
    const EgoLongitudinalMotionEstimate& motion,
    const SafetyGuardianConfig& config, EgoPredictedTrajectory* predicted,
    double commanded_deceleration_mps2, bool apply_tracking_offset) {
  if (predicted == nullptr) {
    return false;
  }
  std::vector<WorldModelTrajectoryPoint> adjusted = escape_path;
  std::size_t usable = 0;
  for (const auto& point : adjusted) {
    if (IsUsablePathPoint(point)) {
      ++usable;
    }
  }
  if (usable < 2U) {
    return false;
  }
  double lateral_error_m = 0.0;
  double heading_error_rad = 0.0;
  if (apply_tracking_offset &&
      ComputePathTrackingErrorImpl(ego_model, adjusted, &lateral_error_m,
                                   &heading_error_rad)) {
    ApplyPathTrackingOffset(lateral_error_m, &adjusted);
  }
  BuildEgoPredictedTrajectory(
      ego_model, adjusted,
      MotionWithCommandedBrake(motion, commanded_deceleration_mps2),
      config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, predicted);
  predicted->source = EgoPredictedTrajectorySource::SAFETY_GUARDIAN;
  return predicted->HasPathGeometry();
}

bool RebuildEgoPredictedFromSelectedEscape(
    Frame* frame, const SelectedTrajectory& selected,
    const SafetyGuardianConfig& config) {
  if (frame == nullptr || !selected.valid ||
      !IsLateralEscapeType(selected.type)) {
    return false;
  }
  const auto path = EscapePointsToPath(selected.points);
  auto* ego_model = frame->mutable_ego_model();
  return BuildEgoPredictedFromTrackedEscapePath(
      *ego_model, path, MotionFromPredictedOrEgo(*ego_model), config,
      &ego_model->ego_predicted_trajectory, selected.deceleration_mps2);
}

bool FillSelectedFromFollowedEscapePath(const SafetyInternal& internal,
                                        const Frame& frame,
                                        SelectedTrajectory* selected) {
  const auto& stored = internal.followed_escape_path();
  const double path_target_l =
      stored.sticky_target_valid && std::isfinite(stored.sticky_target_l_m)
          ? stored.sticky_target_l_m
          : std::numeric_limits<double>::quiet_NaN();
  return FillSelectedFromFollowedEscapePath(internal, frame, path_target_l,
                                            selected);
}

bool FillSelectedFromFollowedEscapePath(const SafetyInternal& internal,
                                        const Frame& frame,
                                        double path_target_l,
                                        SelectedTrajectory* selected) {
  if (selected == nullptr) {
    return false;
  }
  const auto& stored = internal.followed_escape_path();
  if (!IsLateralEscapeType(stored.type)) {
    return false;
  }
  std::vector<WorldModelTrajectoryPoint> path;
  LateralEscapeQuinticStitch regenerated_stitch = stored.stitch;
  const bool regenerated =
      TryRegenerateFollowedEscapePath(internal, frame, path_target_l, &path,
                                      &regenerated_stitch);
  if (!regenerated &&
      !LoadFollowedEscapePathInCurrentFrame(internal, frame, &path)) {
    return false;
  }
  if (path.size() < 2U) {
    return false;
  }
  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_heading = 0.0;
  if (!ResolveEgoPose(frame.ego_model(), &ego_x, &ego_y, &ego_heading) ||
      (path.back().x - ego_x) * std::cos(ego_heading) +
          (path.back().y - ego_y) * std::sin(ego_heading) <= geom::kEpsilon) {
    // A transformed old path can keep all its points after the ego has
    // passed its end. Do not publish that geometry as a valid HOLD path.
    return false;
  }
  *selected = SelectedTrajectory{};
  selected->valid = true;
  selected->collision_avoidable = true;
  selected->type = stored.type;
  selected->direction = stored.direction;
  selected->lateral_shift_m = stored.lateral_shift_m;
  selected->sticky_target_valid = stored.sticky_target_valid;
  selected->sticky_target_l_m = stored.sticky_target_l_m;
  if (std::isfinite(path_target_l)) {
    selected->current_target_valid = true;
    selected->current_target_l_m = path_target_l;
  } else if (stored.current_target_valid) {
    selected->current_target_valid = true;
    selected->current_target_l_m = stored.current_target_l_m;
  }
  selected->stitch = regenerated_stitch;
  selected->dynamics_valid = true;
  selected->trailer_jointed = frame.ego_model().HasChassis() &&
                              frame.ego_model().Chassis().trailer_jointed;
  selected->points.reserve(path.size());
  for (const auto& point : path) {
    ResponseTrajectoryPoint converted;
    converted.x = point.x;
    converted.y = point.y;
    converted.theta = point.theta;
    converted.s = point.s;
    converted.v = point.v;
    converted.relative_time =
        geom::IsFinite(point.relative_time) ? point.relative_time : 0.0;
    converted.acceleration = point.a;
    converted.curvature = point.kappa;
    converted.dynamics_valid = true;
    selected->points.emplace_back(converted);
  }
  selected->check.valid = true;
  selected->check.collision_free = true;
  selected->check.control_reachable = true;
  selected->reason = "keep followed escape while planning path still collides";
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
