/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/planning_path_collision.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/foundation/safety_internal.h"
#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/lon_brake_decel.h"
#include "common/world/prediction_obstacle_utils.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

// Escape / non-planning callers (matches previous planning-clear default).
constexpr double kDefaultImminentCollisionTtcSec = 2.0;

bool IsImminentBodyOverlap(const OccupancyPathCollisionClearance& clearance,
                           double imminent_ttc_sec) {
  if (!clearance.valid ||
      !(clearance.body_clearance_m <= geom::kEpsilon)) {
    return false;
  }
  const double time_sec =
      clearance.contact_detail.valid ? clearance.contact_detail.time_sec
                                     : clearance.closest_point.relative_time;
  return std::isfinite(time_sec) && time_sec >= 0.0 &&
         time_sec <= imminent_ttc_sec + geom::kEpsilon;
}


geom::Polygon2D OccPolygonToQueryPolygon(const WorldModelOccPolygon& occ) {
  geom::Polygon2D polygon;
  polygon.reserve(occ.points.size());
  for (const auto& point : occ.points) {
    if (!geom::IsFinite(point.x) || !geom::IsFinite(point.y)) {
      continue;
    }
    polygon.push_back({point.x, point.y});
  }
  return polygon;
}

bool QueryObjectOnPredictedPath(
    const EgoPredictedTrajectory& predicted, const CollisionQueryObject& object,
    const EgoGeometryConfig& ego_geometry, bool trailer_jointed,
    double imminent_ttc_sec,
    std::vector<PathCollisionTarget>* targets = nullptr) {
  if (object.polygon.size() < 3U) {
    return false;
  }
  std::vector<CollisionQueryObject> objects;
  objects.push_back(object);
  const auto clearance = QueryStaticPredictionPathCollision(
      predicted, objects, ego_geometry, trailer_jointed, imminent_ttc_sec,
      /*broad_phase_expansion_m=*/0.0);
  const bool hit = IsImminentBodyOverlap(clearance, imminent_ttc_sec);
  if (hit && targets != nullptr) {
    PathCollisionTarget target;
    target.source = PathCollisionTargetSource::OCC;
    target.object_index = object.index;
    target.contact_detail = clearance.contact_detail;
    target.time_sec = clearance.contact_detail.valid
        ? clearance.contact_detail.time_sec : clearance.closest_point.relative_time;
    target.path_s = clearance.contact_detail.valid
        ? clearance.contact_detail.path_s : clearance.closest_point.s;
    targets->push_back(target);
  }
  return hit;
}

bool PredictedHasImminentCollision(const EgoPredictedTrajectory& predicted,
                                   const Frame& frame,
                                   const SafetyGuardianConfig& config,
                                   double imminent_ttc_sec, bool include_occ,
                                   bool exclude_currently_behind_ego = false,
                                   std::vector<PathCollisionTarget>* targets = nullptr) {
  if (!predicted.HasTimeTrajectory()) {
    return false;
  }

  const auto& ego_geometry = config.ego_geometry;
  const auto& trailer_config = ego_geometry.trailer;
  const bool trailer_jointed = frame.ego_model().HasChassis() &&
                               frame.ego_model().Chassis().trailer_jointed;
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, ego_geometry.ego_rear_offset_m);

  const auto& world_model = frame.world_model();
  const auto& prediction_obstacles =
      world_model.HasProcessedPredictionObstacles()
          ? world_model.QueryProcessedPredictionObstacles()
          : world_model.QueryPredictionObstacles();
  // Same static/dynamic geometry as PredictionObstacleCollisionTask; does not
  // write obstacle.collision_info.
  bool has_collision = HasImminentPredictionObstacleCollision(
          predicted, prediction_obstacles, trailer_jointed, config,
          imminent_ttc_sec, exclude_currently_behind_ego, targets);
  if (has_collision && targets == nullptr) {
    return true;
  }

  const auto& occ_config = config.occ_collision;
  if (!include_occ) {
    return has_collision;
  }
  const auto& occ_polygons = world_model.HasProcessedOccPolygons()
                                 ? world_model.QueryProcessedOccPolygons()
                                 : world_model.QueryOccPolygons();
  const double occ_ignore_behind_m = occ_config.ignore_behind_trailer_rear_m;
  for (std::size_t i = 0; i < occ_polygons.size(); ++i) {
    CollisionQueryObject object;
    object.id = "occ/" + std::to_string(i);
    object.index = i;
    if (exclude_currently_behind_ego &&
        collision_rear_filter::MaxPolygonX(
            OccPolygonToQueryPolygon(occ_polygons[i])) < rear_x) {
      continue;
    }
    object.polygon = geom::InflatePolygon(
        OccPolygonToQueryPolygon(occ_polygons[i]),
        CollisionBufferOrZero(occ_config.collision_buffer_m));
    if (object.polygon.size() < 3U) {
      continue;
    }
    if (collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(object.polygon), rear_x,
            occ_ignore_behind_m)) {
      continue;
    }
    if (QueryObjectOnPredictedPath(predicted, object, ego_geometry,
                                   trailer_jointed, imminent_ttc_sec, targets)) {
      if (targets == nullptr) return true;
      has_collision = true;
    }
  }
  return has_collision;
}

double PlanningCollisionTtcSec(const SafetyGuardianConfig& config) {
  const double ttc = config.lateral_escape.planning_collision_ttc_sec;
  if (!std::isfinite(ttc) || ttc < 0.0) {
    return kDefaultImminentCollisionTtcSec;
  }
  return ttc;
}

// Match BuildLeadQueryPath / ego_region_map ExtendPathPointToS: advance along
// the sample attitude (straight when |kappa|~0, otherwise constant-kappa arc).
void ExtendPathPointToS(WorldModelTrajectoryPoint* point, double target_s) {
  if (point == nullptr || !std::isfinite(point->s) || !std::isfinite(target_s) ||
      !std::isfinite(point->x) || !std::isfinite(point->y) ||
      !std::isfinite(point->theta)) {
    return;
  }
  const double ds = target_s - point->s;
  if (!(ds > geom::kEpsilon)) {
    point->s = target_s;
    return;
  }
  const double kappa = std::isfinite(point->kappa) ? point->kappa : 0.0;
  if (std::fabs(kappa) <= geom::kEpsilon) {
    point->x += ds * std::cos(point->theta);
    point->y += ds * std::sin(point->theta);
  } else {
    const double end_theta = point->theta + kappa * ds;
    point->x += (std::sin(end_theta) - std::sin(point->theta)) / kappa;
    point->y += (std::cos(point->theta) - std::cos(end_theta)) / kappa;
    point->theta = geom::NormalizeAngle(end_theta);
  }
  point->s = target_s;
}

WorldModelTrajectoryPoint InterpolatePathPointAtS(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end, double s) {
  WorldModelTrajectoryPoint point = start;
  const double span = end.s - start.s;
  const double ratio =
      span > geom::kEpsilon ? geom::Clamp((s - start.s) / span, 0.0, 1.0) : 0.0;
  point.x = start.x + ratio * (end.x - start.x);
  point.y = start.y + ratio * (end.y - start.y);
  point.theta = geom::NormalizeAngle(
      start.theta + ratio * geom::NormalizeAngle(end.theta - start.theta));
  point.kappa = start.kappa + ratio * (end.kappa - start.kappa);
  point.s = s;
  return point;
}

void TruncatePathToS(std::vector<WorldModelTrajectoryPoint>* path,
                     double max_s) {
  if (path == nullptr || path->size() < 2U || !std::isfinite(max_s)) {
    return;
  }
  for (std::size_t i = 1; i < path->size(); ++i) {
    if ((*path)[i].s <= max_s + geom::kEpsilon) {
      continue;
    }
    const auto& previous = (*path)[i - 1];
    if (previous.s >= max_s - geom::kEpsilon) {
      path->resize(i);
      return;
    }
    (*path)[i] = InterpolatePathPointAtS(previous, (*path)[i], max_s);
    path->resize(i + 1U);
    return;
  }
}

std::vector<WorldModelTrajectoryPoint> SlicePathByS(
    const std::vector<WorldModelTrajectoryPoint>& path, double min_s,
    double max_s) {
  std::vector<WorldModelTrajectoryPoint> sliced;
  if (path.size() < 2U || !std::isfinite(min_s) || !std::isfinite(max_s) ||
      max_s < min_s) {
    return sliced;
  }
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto& start = path[i - 1];
    const auto& end = path[i];
    if (!std::isfinite(start.s) || !std::isfinite(end.s) ||
        end.s + geom::kEpsilon < min_s || start.s > max_s + geom::kEpsilon) {
      continue;
    }
    if (sliced.empty()) {
      sliced.push_back(start.s >= min_s - geom::kEpsilon
                           ? start
                           : InterpolatePathPointAtS(start, end, min_s));
    }
    if (end.s <= max_s + geom::kEpsilon) {
      sliced.push_back(end);
    } else {
      sliced.push_back(InterpolatePathPointAtS(start, end, max_s));
      break;
    }
  }
  return sliced;
}

std::vector<WorldModelTrajectoryPoint> BuildStopHoldQueryPath(
    const Frame& frame, double release_s) {
  std::vector<WorldModelTrajectoryPoint> path;
  const auto& predicted = frame.ego_model().planning_ego_predicted_trajectory;
  if (predicted.HasPathGeometry() && predicted.path_points.size() >= 2U) {
    path = predicted.PathPointsAsTrajectory();
  } else if (predicted.HasTimeTrajectory() &&
             predicted.trajectory_samples.size() >= 2U) {
    path = predicted.SamplesAsTrajectory();
  }
  // Drop non-increasing / coincident samples so a parked plan still yields a
  // usable terminal attitude for extension.
  if (path.size() >= 2U) {
    std::vector<WorldModelTrajectoryPoint> cleaned;
    cleaned.reserve(path.size());
    cleaned.push_back(path.front());
    for (std::size_t i = 1; i < path.size(); ++i) {
      const auto& previous = cleaned.back();
      const auto& current = path[i];
      if (!std::isfinite(current.x) || !std::isfinite(current.y) ||
          !std::isfinite(current.s) || !std::isfinite(current.theta)) {
        continue;
      }
      const double ds = current.s - previous.s;
      const double dist = std::hypot(current.x - previous.x, current.y - previous.y);
      if (ds > geom::kEpsilon || dist > geom::kEpsilon) {
        cleaned.push_back(current);
      } else {
        cleaned.back() = current;
      }
    }
    path.swap(cleaned);
  }
  if (path.size() < 2U) {
    // No usable planning geometry: fall back to an ego-frame heading ray.
    WorldModelTrajectoryPoint start;
    start.x = 0.0;
    start.y = 0.0;
    start.theta = 0.0;
    start.kappa = 0.0;
    start.s = 0.0;
    WorldModelTrajectoryPoint end = start;
    ExtendPathPointToS(&end, std::max(release_s, start.s + 1.0));
    path.clear();
    path.push_back(start);
    path.push_back(end);
    return path;
  }
  TruncatePathToS(&path, release_s);
  if (path.back().s + geom::kEpsilon < release_s) {
    auto extended = path.back();
    ExtendPathPointToS(&extended, release_s);
    if (extended.s > path.back().s + geom::kEpsilon) {
      path.push_back(extended);
    }
  }
  return path;
}

geom::Polygon2D BuildStopHoldReleaseCorridor(
    const std::vector<WorldModelTrajectoryPoint>& path, double half_width) {
  if (path.size() < 2U || !(half_width > 0.0)) {
    return {};
  }
  std::vector<geom::Point2D> left;
  std::vector<geom::Point2D> right;
  left.reserve(path.size());
  right.reserve(path.size());
  for (std::size_t i = 0; i < path.size(); ++i) {
    const auto& point = path[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.theta)) {
      continue;
    }
    double heading = point.theta;
    if (i + 1U < path.size()) {
      const double dx = path[i + 1U].x - point.x;
      const double dy = path[i + 1U].y - point.y;
      if (std::hypot(dx, dy) > geom::kEpsilon) {
        heading = std::atan2(dy, dx);
      }
    } else if (i > 0U) {
      const double dx = point.x - path[i - 1U].x;
      const double dy = point.y - path[i - 1U].y;
      if (std::hypot(dx, dy) > geom::kEpsilon) {
        heading = std::atan2(dy, dx);
      }
    }
    const double nx = -std::sin(heading);
    const double ny = std::cos(heading);
    left.push_back({point.x + nx * half_width, point.y + ny * half_width});
    right.push_back({point.x - nx * half_width, point.y - ny * half_width});
  }
  if (left.size() < 2U || right.size() < 2U) {
    return {};
  }
  geom::Polygon2D polygon;
  polygon.reserve(left.size() + right.size());
  polygon.insert(polygon.end(), left.begin(), left.end());
  polygon.insert(polygon.end(), right.rbegin(), right.rend());
  return polygon;
}

bool StopHoldTargetBlocksStartup(const Frame& frame,
                                const SafetyInternal& internal) {
  const auto& config = internal.config();
  const std::string target = EvidenceTargetId(internal.forward_stop_hold.evidence);
  const double half_width = config.ego_geometry.ego_half_width_m +
      CollisionBufferOrZero(config.ego_geometry.collision_buffer_m);
  const auto& world = frame.world_model();
  const auto& obstacles = world.HasProcessedPredictionObstacles()
      ? world.QueryProcessedPredictionObstacles()
      : world.QueryPredictionObstacles();
  for (const auto& obstacle : obstacles) {
    if (std::to_string(obstacle.id) != target &&
        !(obstacle.is_platoon_lead && obstacle.platoon_target_id == target)) {
      continue;
    }
    const double ego_front = config.ego_geometry.ego_front_offset_m;
    const double release_s = ego_front +
        LonBrakeSafetyDistM(0.0, config.lon_brake.safety_dist_speed_kph,
                           config.lon_brake.safety_dist_m,
                           obstacle.is_platoon_lead) +
        config.lon_brake.stop_hold_release_margin_m;
    geom::Polygon2D obstacle_polygon;
    if (!BuildPredictionObstaclePolygon(
            obstacle, PredictionObstacleBufferM(
                          config.prediction_obstacle_collision, obstacle),
            &obstacle_polygon)) {
      return true;  // Invalid target geometry cannot confirm a safe release.
    }
    // Front-of-bumper band along the planning path only. Path shorter than
    // release_s is extended along the terminal attitude first.
    const auto query_path = BuildStopHoldQueryPath(frame, release_s);
    const auto release_segment =
        SlicePathByS(query_path, ego_front, release_s);
    const auto corridor =
        BuildStopHoldReleaseCorridor(release_segment, half_width);
    if (corridor.size() < 3U) {
      return true;
    }
    return geom::DistancePolygonToPolygonWithBroadPhase(
               obstacle_polygon, corridor) <= geom::kEpsilon;
  }
  return false;
}

bool StopHoldCanRelease(Frame& frame, const SafetyInternal& internal) {
  const auto& config = internal.config();
  const auto& input = frame.input_snapshot();
  const double now = frame.timestamp_sec();
  const auto fresh = [now, &config](const TopicState& topic, double timeout) {
    return topic.received && std::isfinite(topic.last_receive_time_sec) &&
           now - topic.last_receive_time_sec <= timeout &&
           topic.last_receive_time_sec - now <=
               config.world_model.prediction_future_tolerance_sec;
  };
  if (!frame.world_model().valid ||
      !frame.input_health().observation_ready ||
      !fresh(input.prediction, config.world_model.topic_timeout_sec) ||
      !fresh(input.planning, config.planning_trajectory_sanity.topic_timeout_sec) ||
      !frame.ego_model().planning_ego_predicted_trajectory.HasTimeTrajectory()) {
    return false;
  }
  return !HasRiskAtLeastImminent(frame) &&
         !StopHoldTargetBlocksStartup(frame, internal) &&
         EvaluatePlanningPathCollision(frame, config).IsClear();
}

}  // namespace

double PlanningBufferAddM(const SafetyGuardianConfig& config,
                          const std::vector<double>& add_m,
                          double ego_speed_mps) {
  const auto& speeds_kph = config.lateral_escape.planning_buffer_add_speed_kph;
  if (speeds_kph.empty() || speeds_kph.size() != add_m.size()) {
    return 0.0;
  }
  const double speed_kph =
      std::isfinite(ego_speed_mps) ? std::fabs(ego_speed_mps) * 3.6 : 0.0;
  return std::max(0.0, PiecewiseClampLookup(speeds_kph.data(), add_m.data(),
                                            static_cast<int>(speeds_kph.size()),
                                            speed_kph));
}

double RiskCollisionBufferBySpeedM(const std::vector<double>& speed_kph,
                                   const std::vector<double>& buffer_m,
                                   double ego_speed_mps, double fallback_m,
                                   bool allow_negative) {
  if (speed_kph.empty() || speed_kph.size() != buffer_m.size()) {
    if (allow_negative && std::isfinite(fallback_m) && fallback_m < 0.0) {
      return fallback_m;
    }
    return CollisionBufferOrZero(fallback_m);
  }
  const double speed_kph_value =
      std::isfinite(ego_speed_mps) ? std::fabs(ego_speed_mps) * 3.6 : 0.0;
  const double looked_up =
      PiecewiseClampLookup(speed_kph.data(), buffer_m.data(),
                           static_cast<int>(speed_kph.size()), speed_kph_value);
  if (allow_negative && std::isfinite(looked_up) && looked_up < 0.0) {
    return looked_up;
  }
  return CollisionBufferOrZero(looked_up);
}

double RiskEgoCollisionBufferM(const SafetyGuardianConfig& config,
                               double ego_speed_mps) {
  const auto& risk = config.prediction_obstacle_collision;
  return RiskCollisionBufferBySpeedM(
      risk.buffer_speed_kph, risk.ego_buffer_m_by_speed, ego_speed_mps,
      config.ego_geometry.collision_buffer_m);
}

double RiskObstacleCollisionBufferM(const SafetyGuardianConfig& config,
                                    double ego_speed_mps) {
  const auto& risk = config.prediction_obstacle_collision;
  return RiskCollisionBufferBySpeedM(
      risk.buffer_speed_kph, risk.obstacle_buffer_m_by_speed, ego_speed_mps,
      risk.obstacle_buffer_m);
}

double RiskTruckObstacleCollisionBufferM(const SafetyGuardianConfig& config,
                                         double ego_speed_mps) {
  const auto& risk = config.prediction_obstacle_collision;
  return RiskCollisionBufferBySpeedM(
      risk.buffer_speed_kph, risk.truck_obstacle_buffer_m_by_speed,
      ego_speed_mps, risk.truck_obstacle_buffer_m,
      /*allow_negative=*/true);
}

double RiskVruObstacleCollisionBufferM(const SafetyGuardianConfig& config,
                                       double ego_speed_mps) {
  const auto& risk = config.prediction_obstacle_collision;
  return RiskCollisionBufferBySpeedM(
      risk.buffer_speed_kph, risk.vru_obstacle_buffer_m_by_speed, ego_speed_mps,
      risk.vru_obstacle_buffer_m, /*allow_negative=*/true);
}

SafetyGuardianConfig MakeSpeedScaledCollisionConfig(
    const SafetyGuardianConfig& config, double ego_speed_mps) {
  SafetyGuardianConfig scaled = config;
  scaled.ego_geometry.collision_buffer_m =
      RiskEgoCollisionBufferM(config, ego_speed_mps);
  auto& risk = scaled.prediction_obstacle_collision;
  risk.obstacle_buffer_m =
      RiskObstacleCollisionBufferM(config, ego_speed_mps);
  risk.truck_obstacle_buffer_m =
      RiskTruckObstacleCollisionBufferM(config, ego_speed_mps);
  risk.vru_obstacle_buffer_m =
      RiskVruObstacleCollisionBufferM(config, ego_speed_mps);
  return scaled;
}

double PlanningEgoCollisionBufferM(const SafetyGuardianConfig& config,
                                   double ego_speed_mps) {
  return RiskEgoCollisionBufferM(config, ego_speed_mps) +
         PlanningBufferAddM(config,
                            config.lateral_escape.planning_ego_buffer_add_m,
                            ego_speed_mps);
}

SafetyGuardianConfig MakePlanningClearCollisionConfig(
    const SafetyGuardianConfig& config, double ego_speed_mps) {
  SafetyGuardianConfig planning_config =
      MakeSpeedScaledCollisionConfig(config, ego_speed_mps);
  const auto& escape = config.lateral_escape;
  auto& planning = planning_config.prediction_obstacle_collision;
  // Speed-scaled risk buffers are already written; planning add stacks on top
  // so clear is never looser than risk. Disabled truck/VRU (<0) keep the
  // type-specific add on the effective generic obstacle buffer.
  const double truck_base = planning.truck_obstacle_buffer_m >= 0.0
                                ? planning.truck_obstacle_buffer_m
                                : planning.obstacle_buffer_m;
  const double vru_base = planning.vru_obstacle_buffer_m >= 0.0
                              ? planning.vru_obstacle_buffer_m
                              : planning.obstacle_buffer_m;
  planning_config.ego_geometry.collision_buffer_m =
      PlanningEgoCollisionBufferM(config, ego_speed_mps);
  planning.obstacle_buffer_m =
      planning.obstacle_buffer_m +
      PlanningBufferAddM(config, escape.planning_obstacle_buffer_add_m,
                         ego_speed_mps);
  planning.truck_obstacle_buffer_m =
      truck_base +
      PlanningBufferAddM(config, escape.planning_truck_obstacle_buffer_add_m,
                         ego_speed_mps);
  planning.vru_obstacle_buffer_m =
      vru_base +
      PlanningBufferAddM(config, escape.planning_vru_obstacle_buffer_add_m,
                         ego_speed_mps);
  return planning_config;
}

void RecordForwardBrakeForStopHold(const Frame& frame,
                                  const GuardianOutput& output,
                                  SafetyInternal* internal) {
  if (internal == nullptr || !output.decelerate_isvalid ||
      !std::isfinite(output.decelerate) || output.decelerate >= 0.0 ||
      internal->search_fsm_state() != SearchFsmState::ACTIVE) {
    return;
  }
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  if (!selected.valid || selected.type != ResponseTrajectoryType::BRAKE) {
    return;
  }
  const RiskEvidence* best = nullptr;
  for (const auto& evidence : frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.reason == "forward_stop_hold" ||
        evidence.severity < RiskSeverity::IMMINENT ||
        EvidenceDirection(evidence) != RiskDirection::FRONT ||
        !std::holds_alternative<ObstacleCollisionDetails>(evidence.details) ||
        EvidenceTargetId(evidence).empty() ||
        ForbidsBrake(evidence.suggested_action.lon_not_action)) {
      continue;
    }
    if (evidence.type != RiskType::FRONT_VEHICLE &&
        evidence.type != RiskType::FRONT_VRU &&
        evidence.type != RiskType::PLATOON_LEAD_FCW &&
        evidence.type != RiskType::WRONG_WAY) {
      continue;
    }
    if (best == nullptr || evidence.severity > best->severity) {
      best = &evidence;
    }
  }
  if (best != nullptr) {
    auto& hold = internal->forward_stop_hold;
    hold.armed = true;
    hold.evidence = *best;
    hold.last_update_sec = frame.timestamp_sec();
  }
}

bool PredictedTrajectoryHasImminentCollision(
    const EgoPredictedTrajectory& predicted, const Frame& frame,
    const SafetyGuardianConfig& config) {
  return PredictedHasImminentCollision(
      predicted, frame, config, kDefaultImminentCollisionTtcSec,
      config.lateral_escape.current_escape_occ_enabled);
}

bool PlanningPathHasImminentCollision(const Frame& frame,
                                      const SafetyGuardianConfig& config,
                                      std::vector<PathCollisionTarget>* targets) {
  return PredictedHasImminentCollision(
      frame.ego_model().planning_ego_predicted_trajectory, frame,
      MakePlanningClearCollisionConfig(config,
                                       frame.ego_model().SpeedMpsOr(0.0)),
      PlanningCollisionTtcSec(config),
      config.lateral_escape.planning_path_occ_enabled, true, targets);
}

bool QueryResponsePathCollision(const EgoPredictedTrajectory& predicted,
                                const Frame& frame,
                                const SafetyGuardianConfig& config,
                                double horizon_sec,
                                std::vector<PathCollisionTarget>* targets,
                                bool exclude_currently_behind_ego) {
  return PredictedHasImminentCollision(
      predicted, frame, config, horizon_sec,
      config.lateral_escape.current_escape_occ_enabled,
      exclude_currently_behind_ego, targets);
}

const PlanningPathCollisionResult& EvaluatePlanningPathCollision(
    Frame& frame, const SafetyGuardianConfig& config) {
  auto* result =
      &frame.mutable_safety_codriver_model()->planning_path_collision;
  if (result->evaluated &&
      result->frame_sequence_num == frame.sequence_num()) {
    return *result;
  }
  *result = PlanningPathCollisionResult{};
  result->frame_sequence_num = frame.sequence_num();
  result->trajectory_available = frame.ego_model()
      .planning_ego_predicted_trajectory.HasTimeTrajectory();
  if (result->trajectory_available) {
    result->has_imminent_collision =
        PlanningPathHasImminentCollision(frame, config, &result->targets);
  }
  result->evaluated = true;
  return *result;
}

bool EscapePathHasImminentCollision(const Frame& frame,
                                    const SafetyInternal& internal) {
  const auto& config = internal.config();
  const auto& stored = internal.followed_escape_path();
  if (stored.valid) {
    std::vector<WorldModelTrajectoryPoint> path;
    if (LoadFollowedEscapePathInCurrentFrame(internal, frame, &path) &&
        path.size() >= 2U) {
      EgoLongitudinalMotionEstimate motion;
      motion.valid = true;
      motion.speed_mps = frame.ego_model().SpeedMpsOr(0.0);
      if (frame.ego_model().HasState() &&
          std::isfinite(frame.ego_model().State().acceleration_mps2)) {
        motion.acceleration_mps2 = frame.ego_model().State().acceleration_mps2;
      }
      EgoPredictedTrajectory predicted;
      if (BuildEgoPredictedFromTrackedEscapePath(
              frame.ego_model(), path, motion, config, &predicted,
              stored.deceleration_mps2, /*apply_tracking_offset=*/false)) {
        return PredictedHasImminentCollision(
            predicted, frame, config, kDefaultImminentCollisionTtcSec,
            config.lateral_escape.current_escape_occ_enabled);
      }
    }
    return true;
  }
  const auto& predicted = frame.ego_model().PredictedTrajectory();
  if (predicted.source == EgoPredictedTrajectorySource::SAFETY_GUARDIAN) {
    return PredictedHasImminentCollision(
        predicted, frame, config, kDefaultImminentCollisionTtcSec,
        config.lateral_escape.current_escape_occ_enabled);
  }
  return false;
}

bool HasRiskAtLeastImminent(const Frame& frame) {
  return static_cast<int>(
             frame.safety_codriver_model().risk_ledger.MaxSeverity()) >=
         static_cast<int>(RiskSeverity::IMMINENT);
}

bool HasImminentLateralSteeringRisk(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (static_cast<int>(evidence.severity) >=
            static_cast<int>(RiskSeverity::IMMINENT) &&
        IsLateralSteeringRiskType(evidence.type)) {
      return true;
    }
  }
  return false;
}

bool UpdateTightCurveBrakeOnly(const Frame& frame, SafetyInternal* internal) {
  if (internal == nullptr) return false;
  if (internal->tight_curve_has_sequence &&
      internal->tight_curve_sequence == frame.sequence_num()) {
    return internal->tight_curve_brake_only &&
           !internal->lateral_avoidance_started &&
           !internal->road_departure_on_active_entry;
  }
  internal->tight_curve_has_sequence = true;
  internal->tight_curve_sequence = frame.sequence_num();
  const auto& root = internal->config();
  const auto& cfg = root.lateral_escape;
  const double now = frame.timestamp_sec();
  if (now < internal->tight_curve_last_time) {
    internal->tight_curve_clear_since = -1.0;
  }
  internal->tight_curve_last_time = now;
  if (!cfg.tight_curve_brake_only_enabled) {
    internal->tight_curve_brake_only = false;
    internal->tight_curve_clear_since = -1.0;
    return false;
  }
  const auto& planning = frame.input_snapshot().planning_snapshot;
  const double age = now - planning.timestamp_sec;
  bool valid = planning.has_message && std::isfinite(age) &&
      age <= root.planning_trajectory_sanity.topic_timeout_sec && age >= -0.5 &&
      cfg.tight_curve_enter_radius_m > 0.0 &&
      cfg.tight_curve_exit_radius_m > cfg.tight_curve_enter_radius_m;
  double run_start = -1.0, previous_t = -1.0;
  double min_radius = 1.0e9;
  int count = 0;
  bool enter = false, clear = true;
  for (const auto& point : planning.trajectory_points) {
    const double t = point.relative_time - std::max(0.0, age);
    if (!std::isfinite(t) || !std::isfinite(point.kappa)) {
      valid = false;
      run_start = -1.0;
      continue;
    }
    if (t < 0.0 || t > cfg.tight_curve_lookahead_sec) continue;
    if (previous_t >= 0.0 &&
        (t <= previous_t ||
         t - previous_t > root.planning_trajectory_sanity.max_time_gap_sec)) {
      valid = false;
      run_start = -1.0;
    }
    previous_t = t;
    ++count;
    const double radius = std::abs(point.kappa) > 1.0e-9
        ? 1.0 / std::abs(point.kappa) : 1.0e9;
    min_radius = std::min(min_radius, radius);
    clear = clear && radius > cfg.tight_curve_exit_radius_m;
    if (radius < cfg.tight_curve_enter_radius_m) {
      if (run_start < 0.0) run_start = t;
      if (t - run_start + 1.0e-6 >= cfg.tight_curve_min_duration_sec) enter = true;
    } else {
      run_start = -1.0;
    }
  }
  valid = valid && count >= 2;
  internal->tight_curve_min_radius_m = count > 0 ? min_radius : 0.0;
  if (valid && enter) {
    internal->tight_curve_brake_only = true;
    internal->tight_curve_clear_since = -1.0;
  } else if (valid && clear) {
    if (internal->tight_curve_clear_since < 0.0)
      internal->tight_curve_clear_since = now;
    if (now - internal->tight_curve_clear_since + 1.0e-6 >= cfg.tight_curve_exit_hold_sec)
      internal->tight_curve_brake_only = false;
  } else {
    internal->tight_curve_clear_since = -1.0;
  }
  return internal->tight_curve_brake_only &&
         !internal->lateral_avoidance_started &&
         !internal->road_departure_on_active_entry;
}

SearchFsmState UpdateSearchFsm(Frame& frame, SafetyInternal* internal,
                              bool separation_brake_pending) {
  if (internal == nullptr) {
    return SearchFsmState::IDLE;
  }
  UpdateTightCurveBrakeOnly(frame, internal);
  if (!internal->begin_search_fsm_update(frame.sequence_num())) {
    return internal->search_fsm_state();
  }

  bool road_departure_imminent = false;
  for (const auto& evidence : frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type != RiskType::EGO_ROAD_DEPARTURE) continue;
    road_departure_imminent = road_departure_imminent ||
        evidence.severity >= RiskSeverity::IMMINENT;
  }

  auto& hold = internal->forward_stop_hold;
  if (hold.armed) {
    if (frame.timestamp_sec() < hold.last_update_sec) {
      hold = SafetyInternal::ForwardStopHold{};
    } else {
      hold.last_update_sec = frame.timestamp_sec();
      const double speed = frame.ego_model().SpeedMpsOr(
          std::numeric_limits<double>::infinity());
      if (std::isfinite(speed) &&
          speed <= internal->config().lon_brake.stop_hold_enter_speed_mps) {
        hold.holding = true;
      }
    }
  }

  SearchFsmState state = internal->search_fsm_state();
  if (state == SearchFsmState::IDLE) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_mode(SearchFsmMode::NONE);
    if (HasRiskAtLeastImminent(frame) || internal->followed_escape_path().valid) {
      // Risk-side evidence is already confirmed; act in the same frame.
      internal->road_departure_on_active_entry = road_departure_imminent;
      internal->set_search_fsm_state(SearchFsmState::ACTIVE);
      internal->set_search_fsm_mode(SearchFsmMode::SEARCH);
      internal->set_search_fsm_reason(
          "enter avoidance: evidence at or above imminent");
      return SearchFsmState::ACTIVE;
    }
    internal->set_search_fsm_reason("no risk at or above imminent");
    return SearchFsmState::IDLE;
  }

  const auto& config = internal->config();
  if (hold.holding && !StopHoldCanRelease(frame, *internal)) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_reason(
        "forward stop hold: target or planning startup not confirmed clear");
    return SearchFsmState::ACTIVE;
  }
  if (HasRiskAtLeastImminent(frame)) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_reason(
        "keep avoidance: evidence at or above imminent");
    return SearchFsmState::ACTIVE;
  }
  if (separation_brake_pending) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_reason(
        "keep avoidance: squeeze separation brake pending");
    return SearchFsmState::ACTIVE;
  }
  if (config.lon_brake.release_max_req_decel_mps2 > 0.0 &&
      internal->published_brake.valid &&
      internal->published_brake.decel_mps2 > 0.0 &&
      frame.ego_model().HasState()) {
    const auto& ego_state = frame.ego_model().State();
    const double front_offset = config.ego_geometry.ego_front_offset_m;
    const auto& world_model = frame.world_model();
    const auto& obstacles = world_model.HasProcessedPredictionObstacles()
                                ? world_model.QueryProcessedPredictionObstacles()
                                : world_model.QueryPredictionObstacles();
    for (const auto& obs : obstacles) {
      if (!obs.is_in_ego_lane || !std::isfinite(obs.x) ||
          obs.x <= front_offset ||
          IsOncomingObstacleForLonBrake(obs, ego_state)) {
        continue;
      }
      double req_decel = 0.0;
      if (ComputeForwardRequiredDecelMps2(
              obs, ego_state, front_offset, &req_decel,
              &config.lon_brake.safety_dist_speed_kph,
              &config.lon_brake.safety_dist_m, config.lon_brake.decel_gain,
              config.lon_brake.response_time_sec,
              config.lon_brake.response_decel_credit_cap_mps2) &&
          std::isfinite(req_decel) &&
          req_decel >= config.lon_brake.release_max_req_decel_mps2) {
        internal->reset_planning_clear_exit_count();
        internal->set_search_fsm_reason(
            "keep avoidance: forward target req_decel above release threshold");
        return SearchFsmState::ACTIVE;
      }
    }
  }
  const auto& planning_collision = EvaluatePlanningPathCollision(frame, config);
  if (!planning_collision.trajectory_available) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_reason(
        "keep avoidance: planning predicted trajectory unavailable");
    return SearchFsmState::ACTIVE;
  }
  if (planning_collision.has_imminent_collision) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_reason(
        "keep followed escape while planning path still collides");
    return SearchFsmState::ACTIVE;
  }
  internal->note_planning_clear_exit_frame(frame.sequence_num());
  // ELKA keeps the ego on the LEAD reference and is triggered by road
  // departure rather than by an obstacle on the planning path, so it gets its
  // own handback budget: the lateral-avoidance value is sized for the
  // obstacle-free planning path and would pin an ELKA correction in SEARCH
  // long after the predicted corner cut has cleared. The override only applies
  // while the followed path was published by ELKA; 0 keeps the shared value.
  const bool elka_episode = internal->elka_episode;
  const std::size_t confirm_frames =
      elka_episode && config.elka.handback_confirm_frames > 0
          ? config.elka.handback_confirm_frames
          : config.lateral_escape.planning_clear_confirm_frames;
  const std::size_t required = std::max<std::size_t>(1U, confirm_frames);
  if (internal->planning_clear_exit_count() < required) {
    internal->set_search_fsm_reason(
        elka_episode && config.elka.handback_confirm_frames > 0
            ? "keep avoidance: waiting planning-clear confirm frames (elka)"
            : "keep avoidance: waiting planning-clear confirm frames");
    return SearchFsmState::ACTIVE;
  }
  internal->clear_followed_escape_path();
  internal->set_search_fsm_state(SearchFsmState::IDLE);
  internal->set_search_fsm_mode(SearchFsmMode::NONE);
  internal->reset_planning_clear_exit_count();
  internal->set_search_fsm_reason(
      "planning path has no imminent collision");
  return SearchFsmState::IDLE;
}

bool IsSearchFsmActive(Frame& frame, SafetyInternal* internal) {
  return UpdateSearchFsm(frame, internal) == SearchFsmState::ACTIVE;
}

}  // namespace safety_guardian
}  // namespace deepway
