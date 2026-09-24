/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/prediction_obstacle_collision_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/debug/prediction_obstacle_collision_debug.h"
#include "common/geometry/collision_decision_stage.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/logger.h"
#include "common/risk/risk_common.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;
using SteadyClock = std::chrono::steady_clock;

double ElapsedMs(const SteadyClock::time_point& start) {
  return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
             SteadyClock::now() - start)
      .count();
}

void FillBodyCollisionInfo(WorldModelObstacle::CollisionInfo* collision,
                           const CollisionContactDetail& contact,
                           double ttc_sec) {
  if (collision == nullptr || !contact.valid) {
    return;
  }
  collision->evaluated = true;
  collision->has_collision = true;
  collision->contact_region = contact.region;
  collision->ttc_sec =
      geom::IsFinite(contact.time_sec) ? contact.time_sec : ttc_sec;
  collision->collision_x = contact.point.x;
  collision->collision_y = contact.point.y;
  collision->path_s = contact.path_s;
  collision->decision_stage = collision_decision_stage::kPrecise;
  if (!contact.body.empty()) {
    collision->contact_body = contact.body;
  }
}

double NonNegative(double value) { return std::max(0.0, value); }

double EstimateLongitudinalClearance(
    const WorldModelObstacle& obstacle,
    const EgoGeometryConfig& ego_geometry) {
  const double obstacle_half_length = NonNegative(obstacle.length) * 0.5;
  return obstacle.x - obstacle_half_length - ego_geometry.ego_front_offset_m;
}

bool IsInEgoDrivingCorridor(
    const WorldModelObstacle& obstacle,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config) {
  if (obstacle.x > config.max_consider_distance_m) {
    return false;
  }
  const double obstacle_half_width = obstacle.width * 0.5;
  const double lateral_limit = ego_geometry.ego_half_width_m + obstacle_half_width +
                               config.lateral_buffer_m;
  return std::fabs(obstacle.y) <= lateral_limit;
}

bool BuildObstaclePolygon(const WorldModelObstacle& obstacle,
                          Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(obstacle.x) ||
      !geom::IsFinite(obstacle.y)) {
    return false;
  }
  const double half_length = obstacle.length * 0.5;
  const double half_width = obstacle.width * 0.5;
  const double heading =
      geom::IsFinite(obstacle.heading) ? obstacle.heading : 0.0;
  Point2D center;
  center.x = obstacle.x;
  center.y = obstacle.y;
  *polygon = geom::BuildOrientedBox(center, heading, half_length, half_width);
  return true;
}

struct PathCollisionClearance {
  bool valid = false;
  double body_clearance_m = std::numeric_limits<double>::infinity();
  double buffered_clearance_m = std::numeric_limits<double>::infinity();
  WorldModelTrajectoryPoint closest_point;
  CollisionContactDetail contact_detail;
  std::string decision_stage;
};

CollisionQueryVehicleShape BuildPredictionEgoShape(
    const EgoGeometryConfig& ego_geometry,
    const std::string& label,
    double lateral_buffer_m) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRACTOR";
  shape.ego_half_width_m = ego_geometry.ego_half_width_m;
  shape.ego_front_offset_m = ego_geometry.ego_front_offset_m;
  shape.ego_rear_offset_m = ego_geometry.ego_rear_offset_m;
  shape.lateral_buffer_m = lateral_buffer_m;
  return shape;
}

CollisionQueryVehicleShape BuildPredictionTrailerShape(
    const TrailerCollisionConfig& config,
    const std::string& label,
    double lateral_buffer_m) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRAILER";
  shape.ego_half_width_m = config.trailer_half_width_m;
  shape.ego_front_offset_m = config.trailer_front_offset_m;
  shape.ego_rear_offset_m = config.trailer_rear_offset_m;
  shape.lateral_buffer_m = lateral_buffer_m;
  return shape;
}

CollisionQueryObject BuildCollisionObject(const WorldModelObstacle& obstacle,
                                          const Polygon2D& polygon) {
  CollisionQueryObject object;
  object.id = std::to_string(obstacle.id);
  object.index = obstacle.id;
  object.polygon = polygon;
  object.has_velocity = false;
  return object;
}

RiskDirection ContactRegionToRiskDirection(CollisionContactRegion region) {
  switch (region) {
    case CollisionContactRegion::LEFT:
    case CollisionContactRegion::FRONT_LEFT:
    case CollisionContactRegion::REAR_LEFT:
      return RiskDirection::LEFT;
    case CollisionContactRegion::RIGHT:
    case CollisionContactRegion::FRONT_RIGHT:
    case CollisionContactRegion::REAR_RIGHT:
      return RiskDirection::RIGHT;
    case CollisionContactRegion::REAR:
      return RiskDirection::REAR;
    case CollisionContactRegion::FRONT:
      return RiskDirection::FRONT;
    case CollisionContactRegion::UNKNOWN:
    default:
      return RiskDirection::NONE;
  }
}

PathCollisionClearance QueryPredictionPathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const WorldModelObstacle& obstacle,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    bool trailer_jointed) {
  PathCollisionClearance clearance;
  Polygon2D obstacle_polygon;
  if (!BuildObstaclePolygon(obstacle, &obstacle_polygon)) {
    return clearance;
  }
  if (!predicted_path.HasTimeTrajectory()) {
    return clearance;
  }

  std::vector<CollisionQueryObject> objects;
  objects.emplace_back(BuildCollisionObject(obstacle, obstacle_polygon));

  const auto sample_clearance = QueryStaticPredictionPathCollision(
      predicted_path, objects, ego_geometry, trailer_jointed,
      config.future_trajectory_horizon_sec, /*broad_phase_expansion_m=*/0.0,
      config.lateral_buffer_m);
  clearance.valid = sample_clearance.valid;
  clearance.body_clearance_m = sample_clearance.body_clearance_m;
  clearance.buffered_clearance_m = sample_clearance.buffered_clearance_m;
  clearance.closest_point = sample_clearance.closest_point;
  clearance.contact_detail = sample_clearance.contact_detail;
  clearance.decision_stage = sample_clearance.decision_stage;
  return clearance;
}

bool BuildObstacleFuturePolygon(
    const WorldModelObstacle& obstacle,
    const WorldModelObstacle::TrajectoryPoint& point,
    Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(point.x) ||
      !geom::IsFinite(point.y)) {
    return false;
  }
  const double half_length = obstacle.length * 0.5;
  const double half_width = obstacle.width * 0.5;
  const double heading =
      geom::IsFinite(point.theta) ? point.theta : obstacle.heading;
  Point2D center;
  center.x = point.x;
  center.y = point.y;
  *polygon = geom::BuildOrientedBox(center, heading, half_length, half_width);
  return true;
}

WorldModelObstacle::TrajectoryPoint InterpolatePredictionPoint(
    const WorldModelObstacle::TrajectoryPoint& start,
    const WorldModelObstacle::TrajectoryPoint& end, double time_sec);
bool SamplePredictionTrajectory(
    const WorldModelObstacle::PredictionTrajectory& trajectory, double time_sec,
    WorldModelObstacle::TrajectoryPoint* sample);

// Inline AABB reject + precise polygon distance (avoids per-call vector /
// QueryPolygonSamplesCollision wrapper overhead on the dynamic path).
double QueryPolygonClearanceInline(const Polygon2D& ego_polygon,
                                   const Polygon2D& obstacle_polygon,
                                   double broad_phase_expansion_m) {
  return geom::DistancePolygonToPolygonWithBroadPhase(
      ego_polygon, obstacle_polygon, broad_phase_expansion_m);
}

geom::Aabb2D ToAabb(const EgoPredictedHorizonBounds& bounds) {
  if (!bounds.valid) {
    return geom::Aabb2D{};
  }
  return geom::MakeAabb(bounds.min_x, bounds.max_x, bounds.min_y, bounds.max_y);
}

bool EgoHorizonMayOverlap(const EgoPredictedTrajectory& predicted_path,
                          bool trailer_jointed,
                          const TrailerCollisionConfig& trailer_config,
                          const geom::Aabb2D& obstacle_bounds,
                          double expansion_m) {
  if (!obstacle_bounds.valid) {
    return true;
  }
  bool has_ego_bounds = false;
  if (predicted_path.horizon_tractor_bounds.valid) {
    has_ego_bounds = true;
    if (geom::AabbOverlap(ToAabb(predicted_path.horizon_tractor_bounds),
                          obstacle_bounds, expansion_m)) {
      return true;
    }
  }
  if (trailer_jointed && trailer_config.enabled &&
      predicted_path.horizon_trailer_bounds.valid) {
    has_ego_bounds = true;
    if (geom::AabbOverlap(ToAabb(predicted_path.horizon_trailer_bounds),
                          obstacle_bounds, expansion_m)) {
      return true;
    }
  }
  return !has_ego_bounds;
}

struct FutureCoarseWindow {
  double t_begin = 0.0;
  double t_end = 0.0;
  std::vector<const EgoPredictedTrajectorySample*> samples;
  const EgoPredictedTrajectorySample* representative = nullptr;
};

std::vector<FutureCoarseWindow> BuildFutureCoarseWindows(
    const std::vector<const EgoPredictedTrajectorySample*>& samples) {
  std::vector<FutureCoarseWindow> windows;
  windows.reserve(samples.size());
  for (const auto* sample : samples) {
    if (sample == nullptr) {
      continue;
    }
    if (!windows.empty() && windows.back().representative != nullptr &&
        std::fabs(windows.back().representative->coarse_window_t_begin -
                  sample->coarse_window_t_begin) <= geom::kEpsilon &&
        std::fabs(windows.back().representative->coarse_window_t_end -
                  sample->coarse_window_t_end) <= geom::kEpsilon) {
      windows.back().samples.push_back(sample);
      continue;
    }
    FutureCoarseWindow window;
    window.t_begin = sample->coarse_window_t_begin;
    window.t_end = sample->coarse_window_t_end;
    window.samples.push_back(sample);
    window.representative = sample;
    windows.emplace_back(std::move(window));
  }
  return windows;
}

bool ExpandObstacleAabbAtTime(
    const WorldModelObstacle& obstacle,
    const WorldModelObstacle::PredictionTrajectory& trajectory,
    double time_sec, geom::Aabb2D* bounds) {
  WorldModelObstacle::TrajectoryPoint point;
  if (!SamplePredictionTrajectory(trajectory, time_sec, &point)) {
    return false;
  }
  Polygon2D obstacle_polygon;
  if (!BuildObstacleFuturePolygon(obstacle, point, &obstacle_polygon)) {
    return false;
  }
  geom::ExpandAabb(obstacle_polygon, bounds);
  return true;
}

bool EgoCoarseEnvelopeMayOverlap(const EgoPredictedTrajectorySample& rep,
                                 bool trailer_jointed,
                                 const TrailerCollisionConfig& trailer_config,
                                 const geom::Aabb2D& obstacle_bounds,
                                 double expansion_m) {
  if (!obstacle_bounds.valid) {
    return true;
  }
  if (!rep.coarse_envelope_valid) {
    return true;
  }
  bool has_ego = false;
  if (rep.tractor_coarse_envelope.size() >= 3U) {
    has_ego = true;
    if (geom::AabbOverlap(geom::ComputeAabb(rep.tractor_coarse_envelope),
                          obstacle_bounds, expansion_m)) {
      return true;
    }
  }
  if (trailer_jointed && trailer_config.enabled && rep.trailer_valid &&
      rep.trailer_coarse_envelope.size() >= 3U) {
    has_ego = true;
    if (geom::AabbOverlap(geom::ComputeAabb(rep.trailer_coarse_envelope),
                          obstacle_bounds, expansion_m)) {
      return true;
    }
  }
  return !has_ego;
}

WorldModelObstacle::TrajectoryPoint InterpolatePredictionPoint(
    const WorldModelObstacle::TrajectoryPoint& start,
    const WorldModelObstacle::TrajectoryPoint& end,
    double time_sec) {
  const double dt = end.relative_time - start.relative_time;
  const double ratio =
      std::fabs(dt) > geom::kEpsilon
          ? geom::Clamp((time_sec - start.relative_time) / dt, 0.0, 1.0)
          : 0.0;
  WorldModelObstacle::TrajectoryPoint point;
  point.x = start.x + (end.x - start.x) * ratio;
  point.y = start.y + (end.y - start.y) * ratio;
  const double angle_delta =
      std::atan2(std::sin(end.theta - start.theta),
                 std::cos(end.theta - start.theta));
  point.theta = start.theta + angle_delta * ratio;
  point.v = start.v + (end.v - start.v) * ratio;
  point.a = start.a + (end.a - start.a) * ratio;
  point.relative_time = time_sec;
  return point;
}

bool SamplePredictionTrajectory(
    const WorldModelObstacle::PredictionTrajectory& trajectory,
    double time_sec,
    WorldModelObstacle::TrajectoryPoint* sample) {
  if (sample == nullptr || trajectory.points.empty()) {
    return false;
  }
  if (time_sec <= trajectory.points.front().relative_time + geom::kEpsilon) {
    *sample = trajectory.points.front();
    sample->relative_time = time_sec;
    return true;
  }
  for (std::size_t i = 1; i < trajectory.points.size(); ++i) {
    const auto& start = trajectory.points[i - 1];
    const auto& end = trajectory.points[i];
    if (time_sec <= end.relative_time + geom::kEpsilon) {
      *sample = InterpolatePredictionPoint(start, end, time_sec);
      return true;
    }
  }
  return false;
}

RiskSeverity ClassifyBodyOverlapSeverity(
    double time_sec, const PredictionObstacleCollisionConfig& config) {
  if (!std::isfinite(time_sec) || time_sec > config.warning_ttc_sec) {
    return RiskSeverity::NONE;
  }
  return RiskSeverity::WARNING;
}

bool IsFrontContactRegion(CollisionContactRegion region) {
  return region == CollisionContactRegion::FRONT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

RiskSeverity GradeForwardCollisionTtc(double ttc_sec, double imminent_ttc_sec,
                                      double critical_ttc_sec) {
  if (!std::isfinite(ttc_sec)) {
    return RiskSeverity::WARNING;
  }
  if (ttc_sec <= critical_ttc_sec) {
    return RiskSeverity::CRITICAL;
  }
  if (ttc_sec <= imminent_ttc_sec) {
    return RiskSeverity::IMMINENT;
  }
  return RiskSeverity::WARNING;
}

void RefineFutureContactRegion(
    const EgoPredictedTrajectorySample* clear_sample,
    const geometry::Polygon2D& clear_obstacle_polygon,
    const geometry::Polygon2D& hit_obstacle_polygon,
    const CollisionQueryVehicleShape& hit_shape,
    CollisionContactDetail* hit_detail) {
  if (clear_sample == nullptr || hit_detail == nullptr ||
      !hit_detail->valid || clear_obstacle_polygon.empty() ||
      hit_obstacle_polygon.empty()) {
    return;
  }
  const bool hit_trailer = hit_shape.body == "TRAILER";
  if (hit_trailer && !clear_sample->trailer_valid) {
    return;
  }
  const Point2D clear_reference =
      hit_trailer ? Point2D{clear_sample->trailer_axle_x,
                            clear_sample->trailer_axle_y}
                  : Point2D{clear_sample->x, clear_sample->y};
  const double clear_heading =
      hit_trailer ? clear_sample->trailer_heading : clear_sample->theta;
  const Polygon2D& clear_ego_polygon =
      hit_trailer ? clear_sample->trailer_polygon
                  : clear_sample->tractor_polygon;
  const CollisionContactDetail clear_detail = DescribeCollisionContact(
      clear_ego_polygon, clear_obstacle_polygon, clear_reference, clear_heading,
      hit_shape, clear_sample->relative_time, clear_sample->path_s);
  CollisionContactDetail annotated_detail;
  RefineContactRegion(clear_detail, *hit_detail, clear_obstacle_polygon,
                      hit_obstacle_polygon, hit_shape, &annotated_detail);
  *hit_detail = annotated_detail;
}

void AppendForwardCollisionLedger(Frame* frame,
                                  const WorldModelObstacle& obstacle,
                                  double ttc_sec,
                                  CollisionContactRegion region,
                                  const SafetyGuardianConfig& guardian_config) {
  if (frame == nullptr || !IsFrontContactRegion(region)) {
    return;
  }
  const bool is_vru = classified_alarm::IsVru(obstacle);
  const RiskType type =
      is_vru ? RiskType::FRONT_VRU : RiskType::FRONT_VEHICLE;
  const double imminent_ttc_sec =
      is_vru ? guardian_config.classified_risk.front_vru_collision
                   .imminent_ttc_sec
             : guardian_config.classified_risk.front_vehicle_collision
                   .imminent_ttc_sec;
  const double critical_ttc_sec =
      is_vru ? guardian_config.classified_risk.front_vru_collision
                   .critical_ttc_sec
             : guardian_config.classified_risk.front_vehicle_collision
                   .critical_ttc_sec;
  const RiskSeverity severity =
      GradeForwardCollisionTtc(ttc_sec, imminent_ttc_sec, critical_ttc_sec);
  classified_alarm::AppendClassifiedEvidenceWithSeverity(
      &frame->mutable_safety_codriver_model()->risk_ledger, type, severity,
      "prediction_forward_collision", RiskDirection::FRONT, false, false, true,
      &obstacle, &frame->ego_model().state);
}

struct FutureCollisionResult {
  bool valid = false;
  RiskSeverity severity = RiskSeverity::NONE;
  double clearance_m = std::numeric_limits<double>::infinity();
  double body_clearance_m = std::numeric_limits<double>::infinity();
  double envelope_clearance_m = std::numeric_limits<double>::infinity();
  double time_sec = std::numeric_limits<double>::infinity();
  double probability = 0.0;
  uint32_t maneuver_type = 0;
  std::string trigger_type;
  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_heading = 0.0;
  double ego_s = 0.0;
  double obstacle_x = 0.0;
  double obstacle_y = 0.0;
  double obstacle_heading = 0.0;
  CollisionContactDetail contact_detail;
  std::string decision_stage;
};

int DecisionStageRank(const std::string& stage) {
  using namespace collision_decision_stage;
  if (stage == kPrecise) {
    return 3;
  }
  if (stage == kCoarseWindow) {
    return 2;
  }
  if (stage == kCoarseAabb) {
    return 1;
  }
  return 0;
}

void UpgradeDecisionStage(std::string* stage, const char* candidate) {
  if (stage == nullptr || candidate == nullptr) {
    return;
  }
  if (DecisionStageRank(candidate) > DecisionStageRank(*stage)) {
    *stage = candidate;
  }
}

FutureCollisionResult EvaluateFutureTrajectoryCollision(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& predicted_path,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config,
    bool trailer_jointed,
    PredictionObstacleCollisionDebug* debug) {
  FutureCollisionResult best;
  if (!predicted_path.HasTimeTrajectory()) {
    return best;
  }
  std::vector<WorldModelObstacle::PredictionTrajectory> trajectories;
  if (config.use_constant_velocity_trajectory) {
    trajectories.emplace_back(BuildConstantVelocityTrajectory(
        obstacle, config.future_trajectory_horizon_sec,
        /*maneuver_type=*/0));
  } else {
    trajectories = obstacle.prediction_trajectories;
    for (auto& trajectory : trajectories) {
      if (trajectory.points.empty() ||
          trajectory.points.front().relative_time <= geom::kEpsilon) {
        continue;
      }
      WorldModelObstacle::TrajectoryPoint current;
      current.x = obstacle.x;
      current.y = obstacle.y;
      current.theta = obstacle.heading;
      current.v = std::hypot(obstacle.vx, obstacle.vy);
      current.relative_time = 0.0;
      trajectory.points.insert(trajectory.points.begin(), current);
    }
    if (trajectories.empty()) {
      WorldModelObstacle::PredictionTrajectory fallback;
      fallback.probability = 1.0;
      WorldModelObstacle::TrajectoryPoint start;
      start.x = obstacle.x;
      start.y = obstacle.y;
      start.theta = obstacle.heading;
      start.v = std::hypot(obstacle.vx, obstacle.vy);
      start.relative_time = 0.0;
      fallback.points.emplace_back(start);
      auto end = start;
      end.x += obstacle.vx * config.future_trajectory_horizon_sec;
      end.y += obstacle.vy * config.future_trajectory_horizon_sec;
      if (std::hypot(obstacle.vx, obstacle.vy) > geom::kEpsilon) {
        end.theta = std::atan2(obstacle.vy, obstacle.vx);
      }
      end.relative_time = config.future_trajectory_horizon_sec;
      fallback.points.emplace_back(end);
      trajectories.emplace_back(std::move(fallback));
    }
  }

  std::vector<const EgoPredictedTrajectorySample*> horizon_samples;
  horizon_samples.reserve(predicted_path.trajectory_samples.size());
  for (const auto& sample : predicted_path.trajectory_samples) {
    if (sample.relative_time <=
        config.future_trajectory_horizon_sec + geom::kEpsilon) {
      horizon_samples.push_back(&sample);
    }
  }
  if (horizon_samples.empty()) {
    return best;
  }
  const auto coarse_windows = BuildFutureCoarseWindows(horizon_samples);
  // Body-overlap only: AABB / coarse cull with zero expansion (no warning
  // distance padding). Buffer / near-miss samples are not ranked as evidence.
  constexpr double broad_expand = 0.0;

  for (const auto& trajectory : trajectories) {
    if (trajectory.probability < config.min_future_trajectory_probability) {
      continue;
    }

    // Horizon AABB reject: obstacle occupancy over all refine sample times.
    geom::Aabb2D obstacle_horizon_bounds;
    for (const auto* sample : horizon_samples) {
      ExpandObstacleAabbAtTime(obstacle, trajectory, sample->relative_time,
                               &obstacle_horizon_bounds);
    }
    if (!EgoHorizonMayOverlap(predicted_path, trailer_jointed, trailer_config,
                              obstacle_horizon_bounds, broad_expand)) {
      if (debug != nullptr) {
        ++debug->dynamic_horizon_reject_count;
      }
      UpgradeDecisionStage(&best.decision_stage,
                           collision_decision_stage::kCoarseAabb);
      continue;
    }
    if (debug != nullptr) {
      ++debug->dynamic_horizon_pass_count;
    }

    bool trajectory_body_overlap = false;
    const EgoPredictedTrajectorySample* previous_clear_sample = nullptr;
    Polygon2D previous_clear_obstacle_polygon;
    for (const auto& window : coarse_windows) {
      if (window.representative == nullptr || window.samples.empty()) {
        continue;
      }

      geom::Aabb2D obstacle_window_bounds;
      for (const auto* sample : window.samples) {
        ExpandObstacleAabbAtTime(obstacle, trajectory, sample->relative_time,
                                 &obstacle_window_bounds);
      }
      if (!EgoCoarseEnvelopeMayOverlap(*window.representative, trailer_jointed,
                                       trailer_config, obstacle_window_bounds,
                                       broad_expand)) {
        if (debug != nullptr) {
          ++debug->dynamic_window_reject_count;
        }
        UpgradeDecisionStage(&best.decision_stage,
                             collision_decision_stage::kCoarseWindow);
        continue;
      }
      if (debug != nullptr) {
        ++debug->dynamic_window_pass_count;
      }

      for (const auto* occ_ptr : window.samples) {
        if (occ_ptr == nullptr) {
          continue;
        }
        if (debug != nullptr) {
          ++debug->dynamic_sample_refine_count;
        }
        UpgradeDecisionStage(&best.decision_stage,
                             collision_decision_stage::kPrecise);
        const auto& occ = *occ_ptr;
        const double time_sec = occ.relative_time;
        WorldModelObstacle::TrajectoryPoint point;
        if (!SamplePredictionTrajectory(trajectory, time_sec, &point)) {
          continue;
        }
        Polygon2D obstacle_polygon;
        if (!BuildObstacleFuturePolygon(obstacle, point, &obstacle_polygon)) {
          continue;
        }
        const Polygon2D buffered_tractor = geom::BuildVehicleBoxFromReference(
            {occ.x, occ.y}, occ.theta, ego_geometry.ego_front_offset_m,
            ego_geometry.ego_rear_offset_m,
            ego_geometry.ego_half_width_m + config.lateral_buffer_m);
        double body_clearance = QueryPolygonClearanceInline(
            occ.tractor_polygon, obstacle_polygon, broad_expand);
        double buffered_clearance = QueryPolygonClearanceInline(
            buffered_tractor, obstacle_polygon, broad_expand);
        if (debug != nullptr) {
          debug->dynamic_precise_distance_count += 2;
        }
        WorldModelTrajectoryPoint collision_body_point;
        collision_body_point.x = occ.x;
        collision_body_point.y = occ.y;
        collision_body_point.theta = occ.theta;
        collision_body_point.s = occ.path_s;
        collision_body_point.relative_time = time_sec;
        Polygon2D collision_body_polygon = occ.tractor_polygon;
        CollisionQueryVehicleShape collision_body_shape =
            BuildPredictionEgoShape(ego_geometry, "body", 0.0);

        if (trailer_jointed && trailer_config.enabled && occ.trailer_valid) {
          const Polygon2D buffered_trailer =
              geom::BuildVehicleBoxFromReference(
                  {occ.trailer_axle_x, occ.trailer_axle_y}, occ.trailer_heading,
                  trailer_config.trailer_front_offset_m,
                  trailer_config.trailer_rear_offset_m,
                  trailer_config.trailer_half_width_m +
                      config.lateral_buffer_m);
          const double trailer_body_clearance = QueryPolygonClearanceInline(
              occ.trailer_polygon, obstacle_polygon, broad_expand);
          const double trailer_buffered_clearance = QueryPolygonClearanceInline(
              buffered_trailer, obstacle_polygon, broad_expand);
          if (debug != nullptr) {
            debug->dynamic_precise_distance_count += 2;
          }
          if (trailer_body_clearance < body_clearance) {
            body_clearance = trailer_body_clearance;
            collision_body_point.x = occ.trailer_axle_x;
            collision_body_point.y = occ.trailer_axle_y;
            collision_body_point.theta = occ.trailer_heading;
            collision_body_point.articulation_angle_valid = true;
            collision_body_point.articulation_angle_rad =
                geom::NormalizeAngle(occ.theta - occ.trailer_heading);
            collision_body_polygon = occ.trailer_polygon;
            collision_body_shape =
                BuildPredictionTrailerShape(trailer_config, "trailer_body", 0.0);
          }
          buffered_clearance =
              std::min(buffered_clearance, trailer_buffered_clearance);
        }

        const bool body_overlap = body_clearance <= geom::kEpsilon;
        const bool buffered_overlap = buffered_clearance <= geom::kEpsilon;
        const RiskSeverity severity =
            body_overlap ? ClassifyBodyOverlapSeverity(point.relative_time,
                                                       config)
                         : RiskSeverity::NONE;
        const double clearance =
            body_overlap ? body_clearance : buffered_clearance;
        const bool better =
            !best.valid ||
            static_cast<int>(severity) > static_cast<int>(best.severity) ||
            (severity == best.severity &&
             std::fabs(clearance - best.clearance_m) > geom::kEpsilon &&
             clearance < best.clearance_m) ||
            (severity == best.severity &&
             std::fabs(clearance - best.clearance_m) <= geom::kEpsilon &&
             point.relative_time < best.time_sec);
        if (better) {
          best.valid = true;
          best.severity = severity;
          best.clearance_m = clearance;
          best.body_clearance_m = body_clearance;
          best.envelope_clearance_m = buffered_clearance;
          best.time_sec = point.relative_time;
          best.probability = trajectory.probability;
          best.maneuver_type = trajectory.maneuver_type;
          if (body_overlap) {
            best.trigger_type = "FUTURE_BODY_OVERLAP";
          } else if (buffered_overlap) {
            best.trigger_type = "FUTURE_BUFFER_OVERLAP";
          } else {
            best.trigger_type = "FUTURE_NEAR";
          }
          best.ego_x = collision_body_point.x;
          best.ego_y = collision_body_point.y;
          best.ego_heading = collision_body_point.theta;
          best.ego_s = collision_body_point.s;
          best.obstacle_x = point.x;
          best.obstacle_y = point.y;
          best.obstacle_heading = point.theta;
          best.contact_detail = CollisionContactDetail{};
          if (body_overlap) {
            best.contact_detail = DescribeCollisionContact(
                collision_body_polygon, obstacle_polygon,
                Point2D{collision_body_point.x, collision_body_point.y},
                geom::IsFinite(collision_body_point.theta)
                    ? collision_body_point.theta
                    : 0.0,
                collision_body_shape, point.relative_time,
                collision_body_point.s);
            best.contact_detail.articulation_angle_valid =
                collision_body_point.articulation_angle_valid;
            best.contact_detail.articulation_angle_rad =
                collision_body_point.articulation_angle_rad;
            RefineFutureContactRegion(
                previous_clear_sample, previous_clear_obstacle_polygon,
                obstacle_polygon, collision_body_shape, &best.contact_detail);
            if (best.contact_detail.valid &&
                geom::IsFinite(best.contact_detail.time_sec)) {
              best.time_sec = best.contact_detail.time_sec;
            }
          }
        }
        if (body_overlap) {
          trajectory_body_overlap = true;
          break;
        }
        previous_clear_sample = occ_ptr;
        previous_clear_obstacle_polygon = obstacle_polygon;
      }
      if (trajectory_body_overlap) {
        break;
      }
    }
  }
  return best;
}

CollisionEventDebug BuildCurrentCollisionEvent(
    const WorldModelObstacle& obstacle,
    RiskSeverity severity,
    double effective_clearance,
    bool overlap,
    const WorldModelTrajectoryPoint* ego_collision_point,
    const CollisionContactDetail* contact_detail,
    const std::string& reason) {
  CollisionEventDebug event;
  event.valid = true;
  event.source = CollisionEventSource::PREDICTION;
  event.severity = severity;
  event.target_id = std::to_string(obstacle.id);
  event.ttc_sec =
      ego_collision_point != nullptr ? ego_collision_point->relative_time : 0.0;
  if (contact_detail != nullptr && contact_detail->valid) {
    event.contact_valid = true;
    event.contact_x = contact_detail->point.x;
    event.contact_y = contact_detail->point.y;
    event.contact_region =
        CollisionContactRegionToString(contact_detail->region);
    event.contact_body = contact_detail->body;
    if (contact_detail->articulation_angle_valid) {
      event.articulation_angle_rad =
          contact_detail->articulation_angle_rad;
    }
  }
  event.ego_x = ego_collision_point != nullptr ? ego_collision_point->x : 0.0;
  event.ego_y = ego_collision_point != nullptr ? ego_collision_point->y : 0.0;
  event.ego_heading =
      ego_collision_point != nullptr ? ego_collision_point->theta : 0.0;
  event.ego_s = ego_collision_point != nullptr ? ego_collision_point->s : 0.0;
  event.path_s_begin = event.ego_s;
  event.path_s_end = event.ego_s;
  event.obstacle_x = obstacle.x;
  event.obstacle_y = obstacle.y;
  event.obstacle_heading = obstacle.heading;
  event.risk_distance_m = effective_clearance;
  event.overlap = overlap;
  event.probability = 1.0;
  event.maneuver_type = 0;
  event.reason = reason;
  return event;
}

CollisionEventDebug BuildFutureCollisionEvent(
    const WorldModelObstacle& obstacle,
    RiskSeverity severity,
    const FutureCollisionResult& result,
    const std::string& reason) {
  CollisionEventDebug event;
  event.valid = true;
  event.source = CollisionEventSource::PREDICTION;
  event.severity = severity;
  event.target_id = std::to_string(obstacle.id);
  event.ttc_sec = result.time_sec;
  if (result.contact_detail.valid) {
    event.contact_valid = true;
    event.contact_x = result.contact_detail.point.x;
    event.contact_y = result.contact_detail.point.y;
    event.contact_region =
        CollisionContactRegionToString(result.contact_detail.region);
    event.contact_body = result.contact_detail.body;
    if (result.contact_detail.articulation_angle_valid) {
      event.articulation_angle_rad =
          result.contact_detail.articulation_angle_rad;
    }
  }
  event.ego_x = result.ego_x;
  event.ego_y = result.ego_y;
  event.ego_heading = result.ego_heading;
  event.ego_s = result.ego_s;
  event.path_s_begin = result.ego_s;
  event.path_s_end = result.ego_s;
  event.obstacle_x = result.obstacle_x;
  event.obstacle_y = result.obstacle_y;
  event.obstacle_heading = result.obstacle_heading;
  event.risk_distance_m = result.clearance_m;
  event.overlap = result.body_clearance_m <= geom::kEpsilon;
  event.trigger_type = result.trigger_type;
  event.contour_distance_m = result.body_clearance_m;
  event.buffered_contour_distance_m = result.envelope_clearance_m;
  event.probability = result.probability;
  event.maneuver_type = result.maneuver_type;
  event.reason = reason;
  return event;
}

std::string BuildReason(uint32_t obstacle_id, double longitudinal_distance,
                        double buffered_contour_distance,
                        double lateral_distance,
                        double relative_speed, double ttc_sec) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "prediction obstacle collision risk: id=" << obstacle_id
      << " longitudinal_distance_m=" << longitudinal_distance
      << " buffered_contour_distance_m=";
  if (std::isfinite(buffered_contour_distance)) {
    oss << buffered_contour_distance;
  } else {
    oss << "inf";
  }
  oss
      << " lateral_distance_m=" << lateral_distance
      << " relative_speed_mps=" << relative_speed;
  if (std::isfinite(ttc_sec)) {
    oss << " ttc_sec=" << ttc_sec;
  } else {
    oss << " ttc_sec=inf";
  }
  return oss.str();
}

std::string BuildFutureReason(uint32_t obstacle_id,
                              const FutureCollisionResult& result) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "prediction obstacle future collision risk: id=" << obstacle_id
      << " time_sec=" << result.time_sec
      << " risk_distance_m=" << result.clearance_m
      << " contour_distance_m=" << result.body_clearance_m
      << " buffered_contour_distance_m=" << result.envelope_clearance_m
      << " trigger_type=" << result.trigger_type
      << " probability=" << result.probability
      << " maneuver_type=" << result.maneuver_type
      << " obstacle_xy=(" << result.obstacle_x << "," << result.obstacle_y
      << ")";
  return oss.str();
}

void AppendStaticCollisionEvidence(
    Frame* frame, const WorldModelObstacle& obstacle, double body_clearance,
    double buffered_clearance, double longitudinal_clearance,
    double collision_time_sec, double relative_speed,
    const WorldModelTrajectoryPoint& geometry_collision_point,
    const CollisionContactDetail& geometry_contact_detail,
    bool has_geometry_collision_point,
    const PredictionObstacleCollisionConfig& config,
    const SafetyGuardianConfig& guardian_config,
    std::vector<CollisionEventDebug>* collision_events) {
  const RiskSeverity severity =
      ClassifyBodyOverlapSeverity(collision_time_sec, config);
  if (severity == RiskSeverity::NONE) {
    return;
  }
  const std::string reason =
      BuildReason(obstacle.id, longitudinal_clearance, body_clearance,
                  std::fabs(obstacle.y), relative_speed, collision_time_sec);
  if (geometry_contact_detail.valid && collision_events != nullptr) {
    CollisionEventDebug event = BuildCurrentCollisionEvent(
        obstacle, severity, body_clearance, true,
        has_geometry_collision_point ? &geometry_collision_point : nullptr,
        &geometry_contact_detail, reason);
    event.contour_distance_m = body_clearance;
    event.buffered_contour_distance_m = buffered_clearance;
    collision_events->push_back(std::move(event));
  }
  if (geometry_contact_detail.valid) {
    AppendForwardCollisionLedger(frame, obstacle, collision_time_sec,
                                 geometry_contact_detail.region,
                                 guardian_config);
  }
}

void AppendFutureCollisionEvidence(
    Frame* frame, const WorldModelObstacle& obstacle,
    const FutureCollisionResult& future_result,
    const SafetyGuardianConfig& guardian_config,
    std::vector<CollisionEventDebug>* collision_events) {
  if (future_result.severity == RiskSeverity::NONE) {
    return;
  }
  const std::string reason = BuildFutureReason(obstacle.id, future_result);
  if (future_result.contact_detail.valid && collision_events != nullptr) {
    collision_events->push_back(BuildFutureCollisionEvent(
        obstacle, future_result.severity, future_result, reason));
  }
  if (future_result.contact_detail.valid) {
    AppendForwardCollisionLedger(frame, obstacle,
                                 obstacle.collision_info.ttc_sec,
                                 future_result.contact_detail.region,
                                 guardian_config);
  }
}

}  // namespace

PredictionObstacleCollisionTask::PredictionObstacleCollisionTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PredictionObstacleCollisionTask";
}

bool PredictionObstacleCollisionTask::Init() { return true; }

void PredictionObstacleCollisionTask::Reset() {}

bool PredictionObstacleCollisionTask::Execute(Frame* frame,
                                              GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  auto* debug = frame->mutable_prediction_obstacle_collision_debug();
  *debug = PredictionObstacleCollisionDebug{};
  const auto total_start = SteadyClock::now();

  const auto& guardian_config = injector_->internal()->config();
  const auto& config = guardian_config.prediction_obstacle_collision;
  debug->use_constant_velocity_trajectory =
      config.use_constant_velocity_trajectory;
  if (!config.collision_enabled) {
    ADEBUG << "prediction obstacle collision enabled=N miss=disabled";
    return true;
  }
  const auto& ego_geometry = guardian_config.ego_geometry;
  const auto& trailer_config = ego_geometry.trailer;
  auto* world_model = frame->mutable_world_model();
  const auto& ego_model = frame->ego_model();
  const bool trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  if (world_model == nullptr || !world_model->valid ||
      !world_model->HasProcessedPredictionObstacles()) {
    debug->total_ms = ElapsedMs(total_start);
    return true;
  }
  debug->evaluated = true;
  const auto& ego_trajectory = ego_model.PredictedTrajectory();
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, ego_geometry.ego_rear_offset_m);
  const double ignore_behind_m = config.ignore_behind_trailer_rear_m;

  std::vector<CollisionEventDebug> collision_events;
  const bool use_sample_collision = ego_trajectory.HasTimeTrajectory();

  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    obstacle.collision_info = WorldModelObstacle::CollisionInfo{};
    ++debug->obstacle_count;
    const bool is_static = obstacle.is_static;
    if (is_static) {
      ++debug->static_obstacle_count;
    } else {
      ++debug->dynamic_obstacle_count;
    }
    if (obstacle.x > config.max_consider_distance_m) {
      ++debug->skipped_far_ahead_count;
      obstacle.collision_info.evaluated = true;
      obstacle.collision_info.decision_stage =
          collision_decision_stage::kSkipFarAhead;
      continue;
    }
    Polygon2D obstacle_polygon;
    if (BuildObstaclePolygon(obstacle, &obstacle_polygon) &&
        collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(obstacle_polygon), rear_x,
            ignore_behind_m)) {
      ++debug->skipped_behind_count;
      obstacle.collision_info.evaluated = true;
      obstacle.collision_info.decision_stage =
          collision_decision_stage::kSkipBehind;
      continue;
    }

    // Body-polygon collisions within the prediction horizon. Collision_info
    // is filled for classified intercept; debug events use warning_ttc_sec.
    // These tasks do not write the risk ledger.
    const double evidence_horizon_sec = config.future_trajectory_horizon_sec;
    obstacle.collision_info.evaluated = true;

    if (is_static) {
      const bool in_ego_driving_corridor =
          IsInEgoDrivingCorridor(obstacle, ego_geometry, config);
      const double longitudinal_clearance =
          EstimateLongitudinalClearance(obstacle, ego_geometry);
      if (!use_sample_collision && !in_ego_driving_corridor) {
        obstacle.collision_info.decision_stage =
            collision_decision_stage::kSkipNotInCorridor;
        continue;
      }

      double body_clearance = std::numeric_limits<double>::infinity();
      double buffered_clearance = std::numeric_limits<double>::infinity();
      WorldModelTrajectoryPoint geometry_collision_point;
      CollisionContactDetail geometry_contact_detail;
      bool has_geometry_collision_point = false;
      if (use_sample_collision) {
        const auto path_start = SteadyClock::now();
        ++debug->static_path_query_count;
        const auto path_clearance =
            QueryPredictionPathCollision(ego_trajectory, obstacle, ego_geometry,
                                         config, trailer_jointed);
        debug->static_path_ms += ElapsedMs(path_start);
        obstacle.collision_info.decision_stage = path_clearance.decision_stage;
        if (path_clearance.valid) {
          body_clearance = path_clearance.body_clearance_m;
          buffered_clearance = path_clearance.buffered_clearance_m;
          if (std::isfinite(body_clearance)) {
            geometry_collision_point = path_clearance.closest_point;
            geometry_contact_detail = path_clearance.contact_detail;
            has_geometry_collision_point = true;
          }
        }
      }

      const bool body_overlap =
          std::isfinite(body_clearance) && body_clearance <= geom::kEpsilon;
      const double collision_time_sec =
          geometry_contact_detail.valid
              ? geometry_contact_detail.time_sec
              : (has_geometry_collision_point
                     ? geometry_collision_point.relative_time
                     : 0.0);
      if (!body_overlap || collision_time_sec > evidence_horizon_sec) {
        continue;
      }

      FillBodyCollisionInfo(&obstacle.collision_info, geometry_contact_detail,
                            collision_time_sec);
      const double relative_speed =
          frame->ego_model().SpeedMpsOr(0.0) - obstacle.vx;
      AppendStaticCollisionEvidence(
          frame, obstacle, body_clearance, buffered_clearance,
          longitudinal_clearance, collision_time_sec, relative_speed,
          geometry_collision_point, geometry_contact_detail,
          has_geometry_collision_point, config, guardian_config,
          &collision_events);
    }

    if (!is_static) {
      const auto future_start = SteadyClock::now();
      ++debug->dynamic_future_query_count;
      const auto future_result = EvaluateFutureTrajectoryCollision(
          obstacle, ego_trajectory, ego_geometry, config, trailer_config,
          trailer_jointed, debug);
      debug->dynamic_future_ms += ElapsedMs(future_start);
      obstacle.collision_info.decision_stage = future_result.decision_stage;
      const bool future_body_overlap =
          future_result.valid &&
          future_result.body_clearance_m <= geom::kEpsilon &&
          future_result.time_sec <= evidence_horizon_sec;
      if (future_body_overlap) {
        FillBodyCollisionInfo(&obstacle.collision_info,
                              future_result.contact_detail,
                              future_result.time_sec);
        AppendFutureCollisionEvidence(frame, obstacle, future_result,
                                      guardian_config, &collision_events);
      }
    }
  }

  const std::size_t hit_n = collision_events.size();
  for (auto& event : collision_events) {
    frame->mutable_collision_event_debug()->events.emplace_back(
        std::move(event));
  }
  debug->total_ms = ElapsedMs(total_start);
  if (hit_n > 0) {
    ADEBUG << "prediction collision: hits=" << hit_n
           << " obs=" << debug->obstacle_count
           << " static=" << debug->static_obstacle_count
           << " dynamic=" << debug->dynamic_obstacle_count
           << " ms=" << debug->total_ms;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
