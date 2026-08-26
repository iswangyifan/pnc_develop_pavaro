/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/prediction_obstacle_collision_task.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;

double NonNegative(double value) { return std::max(0.0, value); }

double EstimateLongitudinalClearance(
    const WorldModelObstacle& obstacle,
    const PredictionObstacleCollisionConfig& config) {
  const double obstacle_half_length = NonNegative(obstacle.length) * 0.5;
  return obstacle.x - obstacle_half_length - config.ego_front_offset_m;
}

bool IsInEgoDrivingCorridor(
    const WorldModelObstacle& obstacle,
    const PredictionObstacleCollisionConfig& config) {
  if (obstacle.x <= 0.0 || obstacle.x > config.max_consider_distance_m) {
    return false;
  }
  const double obstacle_half_width = obstacle.width * 0.5;
  const double lateral_limit = config.ego_half_width_m + obstacle_half_width +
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
};

CollisionQueryVehicleShape BuildPredictionEgoShape(
    const PredictionObstacleCollisionConfig& config,
    const std::string& label,
    double lateral_buffer_m) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRACTOR";
  shape.ego_half_width_m = config.ego_half_width_m;
  shape.ego_front_offset_m = config.ego_front_offset_m;
  shape.ego_rear_offset_m = config.ego_rear_offset_m;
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

CollisionQueryTrailerGeometry BuildTrailerCollisionGeometry(
    const TrailerCollisionConfig& config) {
  CollisionQueryTrailerGeometry geometry;
  geometry.enabled = config.enabled;
  geometry.tractor_rear_axle_to_hitch_m =
      config.tractor_rear_axle_to_hitch_m;
  geometry.hitch_to_trailer_axle_m = config.hitch_to_trailer_axle_m;
  geometry.trailer_front_offset_m = config.trailer_front_offset_m;
  geometry.trailer_rear_offset_m = config.trailer_rear_offset_m;
  geometry.trailer_half_width_m = config.trailer_half_width_m;
  return geometry;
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

WorldModelTrajectoryPoint CollisionPointFromContact(
    const CollisionQueryContact& contact) {
  WorldModelTrajectoryPoint point;
  if (contact.contact_detail.valid) {
    point.x = contact.contact_detail.ego_reference.x;
    point.y = contact.contact_detail.ego_reference.y;
    point.theta = contact.contact_detail.ego_heading;
    point.s = contact.contact_detail.path_s;
    point.relative_time = contact.contact_detail.time_sec;
    return point;
  }
  point.x = 0.5 * (contact.ego_begin.x + contact.ego_end.x);
  point.y = 0.5 * (contact.ego_begin.y + contact.ego_end.y);
  const double dx = contact.ego_end.x - contact.ego_begin.x;
  const double dy = contact.ego_end.y - contact.ego_begin.y;
  point.theta = std::hypot(dx, dy) > geom::kEpsilon ? std::atan2(dy, dx) : 0.0;
  point.s = 0.5 * (contact.path_s_begin + contact.path_s_end);
  point.relative_time = 0.5 * (contact.time_begin + contact.time_end);
  return point;
}

void AccumulatePathCollisionResult(
    const CollisionQueryResult& result,
    const std::string& body_label,
    const std::string& buffered_label,
    PathCollisionClearance* clearance) {
  if (clearance == nullptr) {
    return;
  }
  const auto* body = result.FindShape(body_label);
  const auto* buffered = result.FindShape(buffered_label);
  const double prior_buffered_clearance = clearance->buffered_clearance_m;
  if (body != nullptr && body->evaluated) {
    clearance->valid = true;
    clearance->body_clearance_m =
        std::min(clearance->body_clearance_m, body->min_clearance_m);
  }
  if (buffered != nullptr && buffered->evaluated) {
    clearance->valid = true;
    clearance->buffered_clearance_m =
        std::min(clearance->buffered_clearance_m,
                 buffered->min_clearance_m);
  }

  if (body != nullptr && body->has_overlap && body->closest.valid) {
    const auto& detail = body->closest.contact_detail;
    if (detail.valid &&
        (!clearance->contact_detail.valid ||
         detail.time_sec < clearance->contact_detail.time_sec)) {
      clearance->contact_detail = detail;
      clearance->closest_point = CollisionPointFromContact(body->closest);
    } else if (!clearance->contact_detail.valid) {
      clearance->closest_point = CollisionPointFromContact(body->closest);
    }
    return;
  }
  if (!clearance->contact_detail.valid && buffered != nullptr &&
      buffered->closest.valid &&
      buffered->min_clearance_m <= prior_buffered_clearance) {
    clearance->closest_point = CollisionPointFromContact(buffered->closest);
  }
}

PathCollisionClearance QueryPredictionPathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const WorldModelObstacle& obstacle,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config,
    bool trailer_jointed) {
  PathCollisionClearance clearance;
  Polygon2D obstacle_polygon;
  if (!BuildObstaclePolygon(obstacle, &obstacle_polygon)) {
    return clearance;
  }

  std::vector<CollisionQueryObject> objects;
  objects.emplace_back(BuildCollisionObject(obstacle, obstacle_polygon));

  const auto planning_trajectory = predicted_path.PathPointsAsTrajectory();
  if (planning_trajectory.empty()) {
    return clearance;
  }

  CollisionQueryPathOptions options;
  options.max_consider_path_s_m = config.max_consider_distance_m;
  options.broad_phase_expansion_m = config.warning_distance_m;

  const std::vector<CollisionQueryVehicleShape> tractor_shapes = {
      BuildPredictionEgoShape(config, "body", 0.0),
      BuildPredictionEgoShape(config, "buffered",
                              config.lateral_buffer_m)};
  AccumulatePathCollisionResult(
      QueryPathCollision(planning_trajectory, objects, tractor_shapes, options),
      "body", "buffered", &clearance);

  if (trailer_jointed && trailer_config.enabled) {
    const auto trailer_trajectory = BuildTrailerCollisionTrajectory(
        planning_trajectory, BuildTrailerCollisionGeometry(trailer_config));
    if (!trailer_trajectory.empty()) {
      const std::vector<CollisionQueryVehicleShape> trailer_shapes = {
          BuildPredictionTrailerShape(
              trailer_config, "trailer_body", 0.0),
          BuildPredictionTrailerShape(
              trailer_config, "trailer_buffered",
              config.lateral_buffer_m)};
      AccumulatePathCollisionResult(
          QueryPathCollision(trailer_trajectory, objects, trailer_shapes,
                             options),
          "trailer_body", "trailer_buffered", &clearance);
    }
  }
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

double QueryStaticPolygonClearance(
    const Polygon2D& ego_polygon,
    const Polygon2D& obstacle_polygon,
    double time_sec,
    double path_s,
    double broad_phase_expansion_m,
    const std::string& shape_label) {
  CollisionQueryPolygonSample sample;
  sample.polygon = ego_polygon;
  sample.path_s_begin = path_s;
  sample.path_s_end = path_s;
  sample.time_begin = time_sec;
  sample.time_end = time_sec;

  CollisionQueryObject object;
  object.polygon = obstacle_polygon;
  object.has_velocity = false;

  const auto result = QueryPolygonSamplesCollision(
      std::vector<CollisionQueryPolygonSample>{sample},
      std::vector<CollisionQueryObject>{object}, shape_label,
      broad_phase_expansion_m, false);
  const auto* shape = result.FindShape(shape_label);
  if (shape == nullptr || !shape->evaluated) {
    return std::numeric_limits<double>::infinity();
  }
  return shape->min_clearance_m;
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

RiskSeverity ClassifyFutureRisk(
    double clearance_m, double prediction_time_sec, bool overlap,
    const PredictionObstacleCollisionConfig& config) {
  if (overlap) {
    return RiskSeverity::CRITICAL;
  }
  if (clearance_m <= config.imminent_distance_m &&
      prediction_time_sec <= config.warning_ttc_sec) {
    return RiskSeverity::IMMINENT;
  }
  if (clearance_m <= config.warning_distance_m) {
    return RiskSeverity::WARNING;
  }
  return RiskSeverity::NONE;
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
};

struct CandidateRank {
  bool valid = false;
  int severity_level = 0;
  int overlap_priority = 0;
  int source_priority = 0;
  double urgency_sec = std::numeric_limits<double>::infinity();
  double clearance_m = std::numeric_limits<double>::infinity();
  double probability = 0.0;
  int target_lead_priority = 0;
  double lateral_abs_m = std::numeric_limits<double>::infinity();
  uint32_t obstacle_id = 0;
};

FutureCollisionResult EvaluateFutureTrajectoryCollision(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& predicted_path,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config,
    bool trailer_jointed) {
  FutureCollisionResult best;
  if (!predicted_path.HasTimeTrajectory()) {
    return best;
  }
  std::vector<WorldModelObstacle::PredictionTrajectory> trajectories =
      obstacle.prediction_trajectories;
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

  for (const auto& trajectory : trajectories) {
    if (trajectory.probability < config.min_future_trajectory_probability) {
      continue;
    }
    for (const auto& occ : predicted_path.samples) {
      const double time_sec = occ.relative_time;
      if (time_sec > config.future_trajectory_horizon_sec + geom::kEpsilon) {
        break;
      }
      WorldModelObstacle::TrajectoryPoint point;
      if (!SamplePredictionTrajectory(trajectory, time_sec, &point)) {
        continue;
      }
      Polygon2D obstacle_polygon;
      if (!BuildObstacleFuturePolygon(obstacle, point, &obstacle_polygon)) {
        continue;
      }
      const Polygon2D buffered_tractor = geom::BuildVehicleBoxFromReference(
          {occ.x, occ.y}, occ.theta, config.ego_front_offset_m,
          config.ego_rear_offset_m,
          config.ego_half_width_m + config.lateral_buffer_m);
      double body_clearance = QueryStaticPolygonClearance(
          occ.tractor_polygon, obstacle_polygon, time_sec, occ.path_s,
          config.warning_distance_m, "future_body");
      double buffered_clearance = QueryStaticPolygonClearance(
          buffered_tractor, obstacle_polygon, time_sec, occ.path_s,
          config.warning_distance_m, "future_buffered");
      WorldModelTrajectoryPoint collision_body_point;
      collision_body_point.x = occ.x;
      collision_body_point.y = occ.y;
      collision_body_point.theta = occ.theta;
      collision_body_point.s = occ.path_s;
      collision_body_point.relative_time = time_sec;
      Polygon2D collision_body_polygon = occ.tractor_polygon;
      CollisionQueryVehicleShape collision_body_shape =
          BuildPredictionEgoShape(config, "body", 0.0);

      if (trailer_jointed && trailer_config.enabled && occ.trailer_valid) {
        const Polygon2D buffered_trailer = geom::BuildVehicleBoxFromReference(
            {occ.trailer_axle_x, occ.trailer_axle_y}, occ.trailer_heading,
            trailer_config.trailer_front_offset_m,
            trailer_config.trailer_rear_offset_m,
            trailer_config.trailer_half_width_m + config.lateral_buffer_m);
        const double trailer_body_clearance = QueryStaticPolygonClearance(
            occ.trailer_polygon, obstacle_polygon, time_sec, occ.path_s,
                  config.warning_distance_m, "future_trailer_body");
        const double trailer_buffered_clearance = QueryStaticPolygonClearance(
            buffered_trailer, obstacle_polygon, time_sec, occ.path_s,
                  config.warning_distance_m, "future_trailer_buffered");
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
          body_overlap
              ? RiskSeverity::CRITICAL
              : (buffered_overlap
                     ? RiskSeverity::IMMINENT
                     : ClassifyFutureRisk(buffered_clearance,
                                          point.relative_time, false, config));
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
        }
      }
      if (body_overlap) {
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
  event.source = RiskSource::COLLISION;
  event.severity = severity;
  event.target_id = std::to_string(obstacle.id);
  event.time_sec =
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
  event.source = RiskSource::COLLISION;
  event.severity = severity;
  event.target_id = std::to_string(obstacle.id);
  event.time_sec = result.time_sec;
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

double FiniteOrInfinity(double value) {
  return std::isfinite(value) ? value : std::numeric_limits<double>::infinity();
}

CandidateRank BuildCandidateRank(RiskSeverity severity, bool overlap,
                                 int source_priority,
                                 double urgency_sec, double clearance_m,
                                 double probability, bool is_target_lead,
                                 double lateral_m, uint32_t obstacle_id) {
  CandidateRank rank;
  rank.valid = severity != RiskSeverity::NONE;
  rank.severity_level = static_cast<int>(severity);
  rank.overlap_priority = overlap ? 1 : 0;
  rank.source_priority = source_priority;
  rank.urgency_sec = FiniteOrInfinity(urgency_sec);
  rank.clearance_m = FiniteOrInfinity(clearance_m);
  rank.probability = probability;
  rank.target_lead_priority = is_target_lead ? 1 : 0;
  rank.lateral_abs_m = FiniteOrInfinity(std::fabs(lateral_m));
  rank.obstacle_id = obstacle_id;
  return rank;
}

bool IsBetterRank(const CandidateRank& candidate,
                  const CandidateRank& selected) {
  if (!candidate.valid) {
    return false;
  }
  if (!selected.valid) {
    return true;
  }
  if (candidate.severity_level != selected.severity_level) {
    return candidate.severity_level > selected.severity_level;
  }
  if (candidate.overlap_priority != selected.overlap_priority) {
    return candidate.overlap_priority > selected.overlap_priority;
  }
  if (candidate.source_priority != selected.source_priority) {
    return candidate.source_priority > selected.source_priority;
  }
  if (std::fabs(candidate.urgency_sec - selected.urgency_sec) >
      geom::kEpsilon) {
    return candidate.urgency_sec < selected.urgency_sec;
  }
  if (std::fabs(candidate.clearance_m - selected.clearance_m) >
      geom::kEpsilon) {
    return candidate.clearance_m < selected.clearance_m;
  }
  if (std::fabs(candidate.probability - selected.probability) >
      geom::kEpsilon) {
    return candidate.probability > selected.probability;
  }
  if (candidate.target_lead_priority != selected.target_lead_priority) {
    return candidate.target_lead_priority > selected.target_lead_priority;
  }
  if (std::fabs(candidate.lateral_abs_m - selected.lateral_abs_m) >
      geom::kEpsilon) {
    return candidate.lateral_abs_m < selected.lateral_abs_m;
  }
  return candidate.obstacle_id < selected.obstacle_id;
}

bool IsTargetLead(uint32_t obstacle_id, const InputSnapshot& input_snapshot) {
  return !input_snapshot.planning_snapshot.follow_vehicle_id.empty() &&
         input_snapshot.planning_snapshot.follow_vehicle_id ==
             std::to_string(obstacle_id);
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

  const auto& guardian_config = injector_->internal()->config();
  const auto& config = guardian_config.prediction_obstacle_collision;
  const auto& trailer_config = guardian_config.trailer_collision;
  const auto& world_model = frame->world_model();
  const auto& ego_model = frame->ego_model();
  const bool trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  if (!world_model.valid ||
      !world_model.HasProcessedPredictionObstacles()) {
    return true;
  }
  const auto& ego_trajectory = ego_model.PredictedTrajectory();
  std::vector<std::pair<const WorldModelObstacle*, bool>> obstacles;
  for (const auto& obstacle : world_model.QueryStaticPredictionObstacles()) {
    obstacles.emplace_back(&obstacle, true);
  }
  for (const auto& obstacle : world_model.QueryDynamicPredictionObstacles()) {
    obstacles.emplace_back(&obstacle, false);
  }

  RiskEvidence selected_evidence;
  selected_evidence.severity = RiskSeverity::NONE;
  CandidateRank selected_rank;
  CollisionEventDebug selected_collision_event;
  const bool use_planning_geometry = ego_trajectory.HasPathGeometry();

  for (const auto& entry : obstacles) {
    const auto& obstacle = *entry.first;
    const bool is_static = entry.second;
    if (obstacle.x > config.max_consider_distance_m ||
        (is_static && !trailer_jointed && obstacle.x <= 0.0)) {
      continue;
    }

    // Temporarily only emit evidence for body-polygon collisions within the
    // prediction horizon. Buffer / near-miss / distance-TTC risks are ignored.
    const double evidence_horizon_sec = config.future_trajectory_horizon_sec;

    if (is_static) {
      const bool in_ego_driving_corridor =
          IsInEgoDrivingCorridor(obstacle, config);
      const double longitudinal_clearance =
          EstimateLongitudinalClearance(obstacle, config);
      if (!use_planning_geometry && !in_ego_driving_corridor) {
        continue;
      }

      double body_clearance = std::numeric_limits<double>::infinity();
      double buffered_clearance = std::numeric_limits<double>::infinity();
      WorldModelTrajectoryPoint geometry_collision_point;
      CollisionContactDetail geometry_contact_detail;
      bool has_geometry_collision_point = false;
      if (use_planning_geometry) {
        const auto path_clearance =
            QueryPredictionPathCollision(ego_trajectory, obstacle, config,
                                         trailer_config, trailer_jointed);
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

      const double relative_speed =
          frame->ego_model().SpeedMpsOr(0.0) - obstacle.vx;
      const double ttc_sec = collision_time_sec;
      const RiskSeverity severity = RiskSeverity::CRITICAL;
      const CandidateRank current_rank = BuildCandidateRank(
          severity, true, 2, collision_time_sec, body_clearance, 1.0,
          IsTargetLead(obstacle.id, frame->input_snapshot()), obstacle.y,
          obstacle.id);
      if (IsBetterRank(current_rank, selected_rank)) {
        selected_rank = current_rank;
        selected_collision_event = CollisionEventDebug{};
        selected_evidence = RiskEvidence{};
        selected_evidence.source = RiskSource::COLLISION;
        selected_evidence.severity = severity;
        selected_evidence.direction =
            geometry_contact_detail.valid
                ? ContactRegionToRiskDirection(geometry_contact_detail.region)
                : RiskDirection::FRONT;
        selected_evidence.target_id = std::to_string(obstacle.id);
        selected_evidence.ttc_sec = ttc_sec;
        selected_evidence.center_distance_m =
            std::hypot(obstacle.x, obstacle.y);
        selected_evidence.contour_distance_m = body_clearance;
        selected_evidence.buffered_contour_distance_m = buffered_clearance;
        selected_evidence.longitudinal_distance_m = longitudinal_clearance;
        selected_evidence.lateral_distance_m = std::fabs(obstacle.y);
        selected_evidence.time_to_min_distance_sec = collision_time_sec;
        selected_evidence.time_to_overlap_sec =
            geometry_contact_detail.valid ? geometry_contact_detail.time_sec
                                          : collision_time_sec;
        selected_evidence.confidence = 1.0;
        selected_evidence.reason =
            BuildReason(obstacle.id, longitudinal_clearance, body_clearance,
                        std::fabs(obstacle.y), relative_speed, ttc_sec);
        if (geometry_contact_detail.valid) {
          selected_collision_event = BuildCurrentCollisionEvent(
              obstacle, severity, body_clearance, true,
              has_geometry_collision_point ? &geometry_collision_point
                                           : nullptr,
              &geometry_contact_detail, selected_evidence.reason);
          selected_collision_event.contour_distance_m = body_clearance;
          selected_collision_event.buffered_contour_distance_m =
              buffered_clearance;
        }
      }
    }

    if (!is_static) {
      const auto future_result = EvaluateFutureTrajectoryCollision(
          obstacle, ego_trajectory, config, trailer_config, trailer_jointed);
      const bool future_body_overlap =
          future_result.valid &&
          future_result.body_clearance_m <= geom::kEpsilon &&
          future_result.time_sec <= evidence_horizon_sec;
      if (future_body_overlap) {
        const RiskSeverity future_severity = RiskSeverity::CRITICAL;
        const CandidateRank future_rank = BuildCandidateRank(
            future_severity, true, 0, future_result.time_sec,
            future_result.body_clearance_m, future_result.probability,
            IsTargetLead(obstacle.id, frame->input_snapshot()),
            future_result.obstacle_y, obstacle.id);
        if (IsBetterRank(future_rank, selected_rank)) {
          selected_rank = future_rank;
          selected_collision_event = CollisionEventDebug{};
          selected_evidence = RiskEvidence{};
          selected_evidence.source = RiskSource::COLLISION;
          selected_evidence.severity = future_severity;
          selected_evidence.direction =
              future_result.contact_detail.valid
                  ? ContactRegionToRiskDirection(
                        future_result.contact_detail.region)
                  : RiskDirection::FRONT;
          selected_evidence.target_id = std::to_string(obstacle.id);
          selected_evidence.ttc_sec = future_result.time_sec;
          selected_evidence.center_distance_m = std::hypot(
              future_result.obstacle_x - future_result.ego_x,
              future_result.obstacle_y - future_result.ego_y);
          selected_evidence.contour_distance_m =
              future_result.body_clearance_m;
          selected_evidence.buffered_contour_distance_m =
              future_result.envelope_clearance_m;
          selected_evidence.lateral_distance_m =
              std::fabs(future_result.obstacle_y - future_result.ego_y);
          selected_evidence.time_to_min_distance_sec = future_result.time_sec;
          selected_evidence.time_to_overlap_sec = future_result.time_sec;
          selected_evidence.confidence = future_result.probability;
          selected_evidence.reason =
              BuildFutureReason(obstacle.id, future_result);
          if (future_result.contact_detail.valid) {
            selected_collision_event = BuildFutureCollisionEvent(
                obstacle, future_severity, future_result,
                selected_evidence.reason);
          }
        }
      }
    }
  }

  if (selected_evidence.severity != RiskSeverity::NONE) {
    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        selected_evidence);
    if (selected_collision_event.valid) {
      selected_collision_event.absolute_time_sec =
          frame->timestamp_sec() + selected_collision_event.time_sec;
      frame->mutable_collision_event_debug()->events.emplace_back(
          selected_collision_event);
    }
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
