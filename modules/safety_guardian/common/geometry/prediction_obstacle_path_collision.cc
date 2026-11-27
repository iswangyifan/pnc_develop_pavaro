/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/prediction_obstacle_path_collision.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_decision_stage.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/world/prediction_obstacle_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;

CollisionQueryObject BuildCollisionObject(const WorldModelObstacle& obstacle,
                                          const Polygon2D& polygon) {
  CollisionQueryObject object;
  object.id = std::to_string(obstacle.id);
  object.index = obstacle.id;
  object.polygon = polygon;
  object.has_velocity = false;
  return object;
}

bool BuildObstacleFuturePolygon(
    const WorldModelObstacle& obstacle,
    const WorldModelObstacle::TrajectoryPoint& point,
    double obstacle_buffer_m, Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(point.x) ||
      !geom::IsFinite(point.y)) {
    return false;
  }
  const double buffer = CollisionBufferOrZero(obstacle_buffer_m);
  const double half_length = obstacle.length * 0.5 + buffer;
  const double half_width = obstacle.width * 0.5 + buffer;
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
    double time_sec, double obstacle_buffer_m, geom::Aabb2D* bounds) {
  WorldModelObstacle::TrajectoryPoint point;
  if (!SamplePredictionTrajectory(trajectory, time_sec, &point)) {
    return false;
  }
  Polygon2D obstacle_polygon;
  if (!BuildObstacleFuturePolygon(obstacle, point, obstacle_buffer_m,
                                  &obstacle_polygon)) {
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
    const WorldModelObstacle::PredictionTrajectory& trajectory, double time_sec,
    WorldModelObstacle::TrajectoryPoint* sample) {
  return SampleSelectedPredictionTrajectory(trajectory, time_sec, sample);
}

RiskSeverity ClassifyBodyOverlapSeverity(
    double time_sec, const PredictionObstacleCollisionConfig& config) {
  if (!std::isfinite(time_sec) || time_sec > config.warning_ttc_sec) {
    return RiskSeverity::NONE;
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


bool IsImminentBodyHit(bool valid, double body_clearance_m, double time_sec,
                       double imminent_ttc_sec) {
  if (!valid || !(body_clearance_m <= geom::kEpsilon)) {
    return false;
  }
  return std::isfinite(time_sec) && time_sec >= 0.0 &&
         time_sec <= imminent_ttc_sec + geom::kEpsilon;
}

}  // namespace

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;

bool BuildPredictionObstaclePolygon(const WorldModelObstacle& obstacle,
                          double obstacle_buffer_m, Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(obstacle.x) ||
      !geom::IsFinite(obstacle.y)) {
    return false;
  }
  const double buffer = CollisionBufferOrZero(obstacle_buffer_m);
  const double half_length = obstacle.length * 0.5 + buffer;
  const double half_width = obstacle.width * 0.5 + buffer;
  const double heading =
      geom::IsFinite(obstacle.heading) ? obstacle.heading : 0.0;
  Point2D center;
  center.x = obstacle.x;
  center.y = obstacle.y;
  *polygon = geom::BuildOrientedBox(center, heading, half_length, half_width);
  return true;
}


PredictionObstaclePathClearance QueryPredictionObstaclePathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const WorldModelObstacle& obstacle,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    bool trailer_jointed) {
  PredictionObstaclePathClearance clearance;
  Polygon2D obstacle_polygon;
  if (!BuildPredictionObstaclePolygon(obstacle, config.obstacle_buffer_m,
                            &obstacle_polygon)) {
    return clearance;
  }
  if (!predicted_path.HasTimeTrajectory()) {
    return clearance;
  }

  std::vector<CollisionQueryObject> objects;
  objects.emplace_back(BuildCollisionObject(obstacle, obstacle_polygon));

  const auto sample_clearance = QueryStaticPredictionPathCollision(
      predicted_path, objects, ego_geometry, trailer_jointed,
      config.future_trajectory_horizon_sec, /*broad_phase_expansion_m=*/0.0);
  clearance.valid = sample_clearance.valid;
  clearance.body_clearance_m = sample_clearance.body_clearance_m;
  clearance.buffered_clearance_m = sample_clearance.buffered_clearance_m;
  clearance.closest_point = sample_clearance.closest_point;
  clearance.contact_detail = sample_clearance.contact_detail;
  clearance.decision_stage = sample_clearance.decision_stage;

  // Large-truck-only: OR mirror_polygon clearance with body result. OCC / VRU /
  // cars never enter this branch (IsLargeTruckObstacle gate).
  if (ego_geometry.enable_side_mirrors && IsLargeTruckObstacle(obstacle) &&
      predicted_path.HasTimeTrajectory()) {
    const double horizon = config.future_trajectory_horizon_sec;
    for (const auto& sample : predicted_path.trajectory_samples) {
      if (sample.relative_time > horizon + geom::kEpsilon) {
        break;
      }
      for (const auto& mirror : sample.mirror_polygon) {
        if (mirror.size() < 3U) {
          continue;
        }
        const double mirror_clearance =
            geom::DistancePolygonToPolygonWithBroadPhase(mirror,
                                                         obstacle_polygon, 0.0);
        if (!clearance.valid ||
            mirror_clearance < clearance.body_clearance_m) {
          clearance.valid = true;
          clearance.body_clearance_m = mirror_clearance;
          clearance.buffered_clearance_m = mirror_clearance;
          clearance.closest_point.x = sample.x;
          clearance.closest_point.y = sample.y;
          clearance.closest_point.theta = sample.theta;
          clearance.closest_point.s = sample.path_s;
          clearance.closest_point.relative_time = sample.relative_time;
          clearance.decision_stage = collision_decision_stage::kPrecise;
        }
        if (mirror_clearance <= geom::kEpsilon) {
          const CollisionQueryVehicleShape mirror_shape =
              MakeCollisionMirrorShape(ego_geometry, "mirror");
          clearance.contact_detail = DescribeCollisionContact(
              mirror, obstacle_polygon, Point2D{sample.x, sample.y},
              sample.theta, mirror_shape, sample.relative_time, sample.path_s);
          // Ensure body tag survives even if Describe leaves the default;
          // mirror-path hits must report MIRROR not TRACTOR.
          clearance.contact_detail.body = "MIRROR";
          return clearance;
        }
      }
    }
  }
  return clearance;
}


namespace {

PredictionObstacleFutureCollision EvaluateFutureCollisionOnTrajectories(
    const WorldModelObstacle& obstacle,
    const std::vector<WorldModelObstacle::PredictionTrajectory>& trajectories,
    const EgoPredictedTrajectory& predicted_path,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config,
    bool trailer_jointed,
    PredictionObstacleCollisionDebug* debug) {
  PredictionObstacleFutureCollision best;
  if (!predicted_path.HasTimeTrajectory()) {
    return best;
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
  // When cabin mirrors are enabled for large trucks, expand cull slightly so
  // pure mirror grazes are not rejected before precise refine.
  const bool check_mirrors = ego_geometry.enable_side_mirrors &&
                             IsLargeTruckObstacle(obstacle);
  const double broad_expand =
      check_mirrors ? std::max(0.0, ego_geometry.mirror_protrusion_m) : 0.0;

  for (const auto& trajectory : trajectories) {
    if (trajectory.probability < config.min_future_trajectory_probability) {
      continue;
    }

    // Horizon AABB reject: obstacle occupancy over all refine sample times.
    geom::Aabb2D obstacle_horizon_bounds;
    for (const auto* sample : horizon_samples) {
      ExpandObstacleAabbAtTime(obstacle, trajectory, sample->relative_time,
                               config.obstacle_buffer_m,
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
                                 config.obstacle_buffer_m,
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
        if (!BuildObstacleFuturePolygon(obstacle, point,
                                        config.obstacle_buffer_m,
                                        &obstacle_polygon)) {
          continue;
        }
        double body_clearance = QueryPolygonClearanceInline(
            occ.tractor_polygon, obstacle_polygon, broad_expand);
        double buffered_clearance = body_clearance;
        if (debug != nullptr) {
          ++debug->dynamic_precise_distance_count;
        }
        WorldModelTrajectoryPoint collision_body_point;
        collision_body_point.x = occ.x;
        collision_body_point.y = occ.y;
        collision_body_point.theta = occ.theta;
        collision_body_point.s = occ.path_s;
        collision_body_point.relative_time = time_sec;
        Polygon2D collision_body_polygon = occ.tractor_polygon;
        CollisionQueryVehicleShape collision_body_shape =
            MakeCollisionTractorShape(ego_geometry, "body");

        if (trailer_jointed && trailer_config.enabled && occ.trailer_valid) {
          const double trailer_body_clearance = QueryPolygonClearanceInline(
              occ.trailer_polygon, obstacle_polygon, broad_expand);
          if (debug != nullptr) {
            ++debug->dynamic_precise_distance_count;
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
            collision_body_shape = MakeCollisionTrailerShape(
                trailer_config, ego_geometry, "trailer_body");
          }
          buffered_clearance = body_clearance;
        }

        if (check_mirrors) {
          for (const auto& mirror : occ.mirror_polygon) {
            if (mirror.size() < 3U) {
              continue;
            }
            const double mirror_clearance = QueryPolygonClearanceInline(
                mirror, obstacle_polygon, broad_expand);
            if (debug != nullptr) {
              ++debug->dynamic_precise_distance_count;
            }
            if (mirror_clearance < body_clearance) {
              body_clearance = mirror_clearance;
              collision_body_point.x = occ.x;
              collision_body_point.y = occ.y;
              collision_body_point.theta = occ.theta;
              collision_body_point.articulation_angle_valid = false;
              collision_body_polygon = mirror;
              collision_body_shape =
                  MakeCollisionMirrorShape(ego_geometry, "mirror");
            }
          }
          buffered_clearance = body_clearance;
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
            if (collision_body_shape.body == "MIRROR") {
              best.contact_detail.body = "MIRROR";
            }
            if (best.contact_detail.valid &&
                geom::IsFinite(best.contact_detail.time_sec)) {
              best.time_sec = best.contact_detail.time_sec;
              // Contact refinement can move TTC between the original samples.
              // Keep the returned poses synchronized with that collision time.
              WorldModelObstacle::TrajectoryPoint contact_obstacle;
              if (SamplePredictionTrajectory(trajectory, best.time_sec,
                                             &contact_obstacle)) {
                best.ego_x = best.contact_detail.ego_reference.x;
                best.ego_y = best.contact_detail.ego_reference.y;
                best.ego_heading = best.contact_detail.ego_heading;
                best.ego_s = best.contact_detail.path_s;
                best.obstacle_x = contact_obstacle.x;
                best.obstacle_y = contact_obstacle.y;
                best.obstacle_heading = contact_obstacle.theta;
              }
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

bool HasFutureBodyOverlap(const PredictionObstacleFutureCollision& result) {
  return result.valid && result.body_clearance_m <= geom::kEpsilon;
}

}  // namespace

PredictionObstacleFutureCollision EvaluatePredictionObstacleFutureCollision(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& predicted_path,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config,
    bool trailer_jointed,
    PredictionObstacleCollisionDebug* debug, bool allow_yaw_rate_relief) {
  if (!obstacle.collision_prediction_cached) {
    return PredictionObstacleFutureCollision{};
  }
  const auto primary = EvaluateFutureCollisionOnTrajectories(
      obstacle, obstacle.collision_prediction_trajectories, predicted_path,
      ego_geometry, config, trailer_config, trailer_jointed, debug);
  if (!allow_yaw_rate_relief || !HasFutureBodyOverlap(primary) ||
      obstacle.yaw_rate_relief_trajectories.empty()) {
    return primary;
  }
  auto relief = EvaluateFutureCollisionOnTrajectories(
      obstacle, obstacle.yaw_rate_relief_trajectories, predicted_path,
      ego_geometry, config, trailer_config, trailer_jointed,
      /*debug=*/nullptr);
  if (HasFutureBodyOverlap(relief)) {
    return primary;
  }
  relief.yaw_rate_relieved = true;
  relief.yaw_rate_relieved_time_sec = primary.time_sec;
  return relief;
}


bool HasImminentPredictionObstacleCollision(
    const EgoPredictedTrajectory& predicted,
    const std::vector<WorldModelObstacle>& obstacles, bool trailer_jointed,
    const SafetyGuardianConfig& config, double imminent_ttc_sec,
    bool exclude_currently_behind_ego,
    std::vector<PathCollisionTarget>* targets, bool allow_yaw_rate_relief) {
  if (!predicted.HasTimeTrajectory()) {
    return false;
  }
  const auto& tractor_config = config.prediction_obstacle_collision;
  const auto& ego_geometry = config.ego_geometry;
  const auto& trailer_config = ego_geometry.trailer;
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, ego_geometry.ego_rear_offset_m);
  const double ignore_behind_m = tractor_config.ignore_behind_trailer_rear_m;
  bool has_collision = false;

  for (const auto& obstacle : obstacles) {
    if (exclude_currently_behind_ego) {
      geometry::Polygon2D current_body;
      if (BuildPredictionObstaclePolygon(obstacle, 0.0, &current_body) &&
          collision_rear_filter::MaxPolygonX(current_body) < rear_x) {
        continue;
      }
    }
    if (obstacle.x > tractor_config.max_consider_distance_m) {
      continue;
    }
    PredictionObstacleCollisionConfig obs_config = tractor_config;
    obs_config.obstacle_buffer_m =
        PredictionObstacleBufferM(tractor_config, obstacle);
    geometry::Polygon2D obstacle_polygon;
    if (!BuildPredictionObstaclePolygon(obstacle, obs_config.obstacle_buffer_m,
                                        &obstacle_polygon)) {
      continue;
    }
    if (collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(obstacle_polygon), rear_x,
            ignore_behind_m)) {
      continue;
    }

    if (obstacle.is_static) {
      const auto clearance = QueryPredictionObstaclePathCollision(
          predicted, obstacle, ego_geometry, obs_config, trailer_jointed);
      const double time_sec =
          clearance.contact_detail.valid ? clearance.contact_detail.time_sec
                                         : clearance.closest_point.relative_time;
      if (IsImminentBodyHit(clearance.valid, clearance.body_clearance_m,
                            time_sec, imminent_ttc_sec)) {
        if (targets == nullptr) return true;
        PathCollisionTarget target;
        target.obstacle_id = obstacle.id;
        target.time_sec = time_sec;
        target.path_s = clearance.contact_detail.valid
            ? clearance.contact_detail.path_s : clearance.closest_point.s;
        target.contact_detail = clearance.contact_detail;
        targets->push_back(target);
        has_collision = true;
      }
      continue;
    }

    const auto future = EvaluatePredictionObstacleFutureCollision(
        obstacle, predicted, ego_geometry, obs_config, trailer_config,
        trailer_jointed, /*debug=*/nullptr, allow_yaw_rate_relief);
    if (IsImminentBodyHit(future.valid, future.body_clearance_m, future.time_sec,
                          imminent_ttc_sec)) {
      if (targets == nullptr) return true;
      PathCollisionTarget target;
      target.obstacle_id = obstacle.id;
      target.time_sec = future.time_sec;
      target.path_s = future.ego_s;
      target.contact_detail = future.contact_detail;
      targets->push_back(target);
      has_collision = true;
    }
  }
  return has_collision;
}

}  // namespace safety_guardian
}  // namespace deepway
