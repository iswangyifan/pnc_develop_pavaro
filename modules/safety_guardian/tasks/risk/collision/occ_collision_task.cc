/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/occ_collision_task.h"

#include <algorithm>
#include <chrono>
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
using SteadyClock = std::chrono::steady_clock;

constexpr double kDefaultDynamicOccSpeedThresholdMps = 0.2;

double ElapsedMs(const SteadyClock::time_point &start) {
  return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
             SteadyClock::now() - start)
      .count();
}

struct OccCollisionCandidate {
  bool valid = false;
  bool overlap = false;
  RiskSeverity severity = RiskSeverity::NONE;
  std::size_t occ_polygon_index = std::numeric_limits<std::size_t>::max();
  double distance_m = std::numeric_limits<double>::infinity();
  double body_distance_m = std::numeric_limits<double>::infinity();
  double buffered_distance_m = std::numeric_limits<double>::infinity();
  double stop_corridor_distance_m = std::numeric_limits<double>::infinity();
  double path_s_begin = 0.0;
  double path_s_end = 0.0;
  double time_begin = 0.0;
  double time_end = 0.0;
  Point2D trajectory_begin;
  Point2D trajectory_end;
  Point2D occ_center;
  bool occ_dynamic = false;
  bool occ_has_velocity = false;
  double occ_vx = 0.0;
  double occ_vy = 0.0;
  CollisionContactDetail contact_detail;
  std::string trigger_type = "NEAR_PATH";
};

struct IndexedOccPolygon {
  std::size_t index = 0;
  Polygon2D polygon;
  bool has_velocity = false;
  double vx = 0.0;
  double vy = 0.0;
  std::string source;
};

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

std::string BuildOccTargetId(std::size_t occ_polygon_index) {
  if (occ_polygon_index == std::numeric_limits<std::size_t>::max()) {
    return "occ_polygon";
  }
  return "occ_polygon:" + std::to_string(occ_polygon_index);
}

Point2D ToPoint(const WorldModelTrajectoryPoint &point) {
  Point2D result;
  result.x = point.x;
  result.y = point.y;
  return result;
}

Point2D ToPoint(const WorldModelOccPoint &point) {
  Point2D result;
  result.x = point.x;
  result.y = point.y;
  return result;
}

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint &point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.s);
}

Point2D PolygonCenter(const Polygon2D &polygon) {
  Point2D center;
  if (polygon.empty()) {
    return center;
  }
  for (const auto &point : polygon) {
    center.x += point.x;
    center.y += point.y;
  }
  center.x /= static_cast<double>(polygon.size());
  center.y /= static_cast<double>(polygon.size());
  return center;
}

double SpeedOf(const IndexedOccPolygon &polygon) {
  return polygon.has_velocity ? std::hypot(polygon.vx, polygon.vy) : 0.0;
}

bool IsDynamicOccPolygon(
    const IndexedOccPolygon &polygon,
    double dynamic_speed_threshold_mps = kDefaultDynamicOccSpeedThresholdMps) {
  return polygon.has_velocity &&
         SpeedOf(polygon) > std::max(0.0, dynamic_speed_threshold_mps);
}

bool BuildIndexedOccPolygon(const WorldModelOccPolygon &polygon,
                            std::size_t index,
                            IndexedOccPolygon *indexed_polygon) {
  if (indexed_polygon == nullptr) {
    return false;
  }
  Polygon2D valid_polygon;
  valid_polygon.reserve(polygon.points.size());
  for (const auto &occ_point : polygon.points) {
    const Point2D point = ToPoint(occ_point);
    if (geom::IsFinitePoint(point)) {
      valid_polygon.emplace_back(point);
    }
  }
  if (valid_polygon.empty()) {
    return false;
  }
  indexed_polygon->index =
      polygon.has_occ_source_index
          ? static_cast<std::size_t>(polygon.occ_source_index)
          : index;
  indexed_polygon->polygon = std::move(valid_polygon);
  indexed_polygon->has_velocity = polygon.has_velocity;
  indexed_polygon->vx = polygon.vx;
  indexed_polygon->vy = polygon.vy;
  indexed_polygon->source = polygon.source;
  return true;
}

void AppendIndexedOccPolygonsForCollision(
    const std::vector<WorldModelOccPolygon> &occ_polygons,
    std::vector<IndexedOccPolygon> *indexed_polygons) {
  if (indexed_polygons == nullptr) {
    return;
  }
  indexed_polygons->reserve(indexed_polygons->size() + occ_polygons.size());
  for (std::size_t index = 0; index < occ_polygons.size(); ++index) {
    IndexedOccPolygon indexed_polygon;
    if (BuildIndexedOccPolygon(occ_polygons[index], index, &indexed_polygon)) {
      indexed_polygons->emplace_back(std::move(indexed_polygon));
    }
  }
}

void CollectOccPolygonsForCollision(
    const WorldModel &world_model,
    std::vector<IndexedOccPolygon> *static_polygons,
    std::vector<IndexedOccPolygon> *dynamic_polygons) {
  if (static_polygons == nullptr || dynamic_polygons == nullptr) {
    return;
  }
  static_polygons->clear();
  dynamic_polygons->clear();
  AppendIndexedOccPolygonsForCollision(world_model.QueryStaticOccPolygons(),
                                       static_polygons);
  AppendIndexedOccPolygonsForCollision(world_model.QueryDynamicOccPolygons(),
                                       dynamic_polygons);
}

Polygon2D TranslatePolygon(const Polygon2D &polygon, double dx, double dy) {
  Polygon2D translated;
  translated.reserve(polygon.size());
  for (const auto &point : polygon) {
    Point2D translated_point;
    translated_point.x = point.x + dx;
    translated_point.y = point.y + dy;
    translated.emplace_back(translated_point);
  }
  return translated;
}

Polygon2D OccPolygonAtTime(const IndexedOccPolygon &polygon, double time_sec) {
  if (!IsDynamicOccPolygon(polygon) || !geom::IsFinite(time_sec) ||
      time_sec <= 0.0) {
    return polygon.polygon;
  }
  return TranslatePolygon(polygon.polygon, polygon.vx * time_sec,
                          polygon.vy * time_sec);
}

std::string ClassifyOccTriggerType(double body_distance_m,
                                   double buffered_distance_m,
                                   double stop_corridor_distance_m) {
  if (body_distance_m <= geom::kEpsilon) {
    return "BODY_OVERLAP";
  }
  if (buffered_distance_m <= geom::kEpsilon) {
    return "BUFFER_OVERLAP";
  }
  if (stop_corridor_distance_m <= geom::kEpsilon) {
    return "STOP_CORRIDOR_OVERLAP";
  }
  return "NEAR_PATH";
}

RiskSeverity ClassifyRisk(double body_distance_m, double buffered_distance_m,
                          double stop_corridor_distance_m,
                          const OccCollisionConfig &config) {
  if (body_distance_m <= geom::kEpsilon) {
    return RiskSeverity::CRITICAL;
  }
  if (buffered_distance_m <= geom::kEpsilon ||
      stop_corridor_distance_m <= geom::kEpsilon) {
    return RiskSeverity::IMMINENT;
  }

  const double proximity_threshold_m =
      std::max(std::max(0.0, config.warning_distance_m),
               std::max(std::max(0.0, config.imminent_distance_m),
                        std::max(0.0, config.critical_distance_m)));
  const double safety_clearance_m =
      std::min(buffered_distance_m, stop_corridor_distance_m);
  if (safety_clearance_m <= proximity_threshold_m) {
    return RiskSeverity::WARNING;
  }
  return RiskSeverity::NONE;
}

bool ShouldReplaceCandidate(const OccCollisionCandidate &candidate,
                            const OccCollisionCandidate &selected) {
  if (!candidate.valid) {
    return false;
  }
  if (!selected.valid) {
    return true;
  }
  const int candidate_severity = static_cast<int>(candidate.severity);
  const int selected_severity = static_cast<int>(selected.severity);
  if (candidate_severity != selected_severity) {
    return candidate_severity > selected_severity;
  }
  if (candidate.overlap != selected.overlap) {
    return candidate.overlap;
  }
  const double candidate_time =
      candidate.contact_detail.valid
          ? candidate.contact_detail.time_sec
          : 0.5 * (candidate.time_begin + candidate.time_end);
  const double selected_time =
      selected.contact_detail.valid
          ? selected.contact_detail.time_sec
          : 0.5 * (selected.time_begin + selected.time_end);
  if (std::fabs(candidate_time - selected_time) > geom::kEpsilon) {
    return candidate_time < selected_time;
  }
  if (std::fabs(candidate.distance_m - selected.distance_m) > geom::kEpsilon) {
    return candidate.distance_m < selected.distance_m;
  }
  if (std::fabs(candidate.path_s_begin - selected.path_s_begin) >
      geom::kEpsilon) {
    return candidate.path_s_begin < selected.path_s_begin;
  }
  return candidate.occ_polygon_index < selected.occ_polygon_index;
}

std::string BuildReason(const OccCollisionCandidate &candidate) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "occ swept vehicle overlap risk: risk_distance_m="
      << candidate.distance_m
      << " occ_polygon_index=" << candidate.occ_polygon_index
      << " overlap=" << (candidate.overlap ? "true" : "false")
      << " trigger_type=" << candidate.trigger_type
      << " contour_distance_m=" << candidate.body_distance_m
      << " buffered_contour_distance_m=" << candidate.buffered_distance_m
      << " stop_corridor_distance_m=" << candidate.stop_corridor_distance_m
      << " occ_dynamic=" << (candidate.occ_dynamic ? "true" : "false")
      << " occ_v=(" << candidate.occ_vx << "," << candidate.occ_vy << ")"
      << " path_s_range=[" << candidate.path_s_begin << ","
      << candidate.path_s_end << "] center_segment=("
      << candidate.trajectory_begin.x << "," << candidate.trajectory_begin.y
      << ")->(" << candidate.trajectory_end.x << ","
      << candidate.trajectory_end.y << ")";
  return oss.str();
}

CollisionEventDebug BuildCollisionEvent(const OccCollisionCandidate &candidate,
                                        const std::string &reason) {
  CollisionEventDebug event;
  event.valid = true;
  event.source = RiskSource::OCC_COLLISION;
  event.severity = candidate.severity;
  event.target_id = BuildOccTargetId(candidate.occ_polygon_index);
  event.time_sec = candidate.contact_detail.valid
                       ? candidate.contact_detail.time_sec
                       : 0.5 * (candidate.time_begin + candidate.time_end);
  if (candidate.contact_detail.valid) {
    event.contact_valid = true;
    event.contact_x = candidate.contact_detail.point.x;
    event.contact_y = candidate.contact_detail.point.y;
    event.contact_region =
        CollisionContactRegionToString(candidate.contact_detail.region);
    event.contact_body = candidate.contact_detail.body;
    if (candidate.contact_detail.articulation_angle_valid) {
      event.articulation_angle_rad =
          candidate.contact_detail.articulation_angle_rad;
    }
  }
  event.ego_x =
      candidate.contact_detail.valid
          ? candidate.contact_detail.ego_reference.x
          : 0.5 * (candidate.trajectory_begin.x + candidate.trajectory_end.x);
  event.ego_y =
      candidate.contact_detail.valid
          ? candidate.contact_detail.ego_reference.y
          : 0.5 * (candidate.trajectory_begin.y + candidate.trajectory_end.y);
  const double heading_dx =
      candidate.trajectory_end.x - candidate.trajectory_begin.x;
  const double heading_dy =
      candidate.trajectory_end.y - candidate.trajectory_begin.y;
  if (candidate.contact_detail.valid) {
    event.ego_heading = candidate.contact_detail.ego_heading;
  } else if (std::hypot(heading_dx, heading_dy) > geom::kEpsilon) {
    event.ego_heading = std::atan2(heading_dy, heading_dx);
  }
  event.ego_s = candidate.contact_detail.valid
                    ? candidate.contact_detail.path_s
                    : 0.5 * (candidate.path_s_begin + candidate.path_s_end);
  event.path_s_begin = candidate.path_s_begin;
  event.path_s_end = candidate.path_s_end;
  event.obstacle_x = candidate.occ_center.x;
  event.obstacle_y = candidate.occ_center.y;
  event.obstacle_heading = 0.0;
  event.risk_distance_m = candidate.distance_m;
  event.overlap = candidate.overlap;
  event.trigger_type = candidate.trigger_type;
  event.contour_distance_m = candidate.body_distance_m;
  event.buffered_contour_distance_m = candidate.buffered_distance_m;
  event.stop_corridor_distance_m = candidate.stop_corridor_distance_m;
  event.probability = 1.0;
  event.maneuver_type = 0;
  event.reason = reason;
  return event;
}

}  // namespace

OccCollisionTask::OccCollisionTask(
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(injector) {
  name_ = "OccCollisionTask";
}

bool OccCollisionTask::Init() { return true; }

void OccCollisionTask::Reset() {}

bool OccCollisionTask::Execute(Frame *frame, GuardianOutput *output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  auto *debug = frame->mutable_occ_collision_debug();
  *debug = OccCollisionDebug{};

  const auto &guardian_config = injector_->internal()->config();
  const auto &config = guardian_config.occ_collision;
  const auto &collision_config = guardian_config.prediction_obstacle_collision;
  const auto &trailer_config = guardian_config.trailer_collision;
  const auto& world_model = frame->world_model();
  const auto& ego_model = frame->ego_model();
  const bool trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  const bool has_processed_occ_polygons =
      world_model.HasStaticOccPolygons() || world_model.HasDynamicOccPolygons();
  const auto& predicted_path = ego_model.PredictedTrajectory();
  const double horizon_sec =
      std::max(0.0, collision_config.future_trajectory_horizon_sec);
  const auto raw_trajectory = predicted_path.HasTimeTrajectory()
                                  ? predicted_path.SamplesAsTrajectory()
                                  : predicted_path.PathPointsAsTrajectory();
  if (!world_model.valid || raw_trajectory.empty() ||
      !has_processed_occ_polygons) {
    return true;
  }

  const auto build_occ_start = SteadyClock::now();
  std::vector<IndexedOccPolygon> static_polygons;
  std::vector<IndexedOccPolygon> dynamic_polygons;
  CollectOccPolygonsForCollision(world_model, &static_polygons,
                                 &dynamic_polygons);
  debug->dynamic_occ_polygon_count = dynamic_polygons.size();
  debug->build_occ_polygons_ms = ElapsedMs(build_occ_start);
  debug->valid_occ_polygon_count =
      static_polygons.size() + dynamic_polygons.size();
  if (static_polygons.empty() && dynamic_polygons.empty()) {
    return true;
  }

  const auto collect_trajectory_start = SteadyClock::now();
  std::vector<WorldModelTrajectoryPoint> trajectory_points;
  trajectory_points.reserve(raw_trajectory.size());
  for (const auto &trajectory_point : raw_trajectory) {
    if (!IsUsableTrajectoryPoint(trajectory_point)) {
      continue;
    }
    if (predicted_path.HasTimeTrajectory() &&
        trajectory_point.relative_time > horizon_sec + geom::kEpsilon) {
      break;
    }
    trajectory_points.emplace_back(trajectory_point);
  }
  debug->collect_trajectory_ms = ElapsedMs(collect_trajectory_start);
  debug->trajectory_point_count = trajectory_points.size();
  if (trajectory_points.empty()) {
    return true;
  }
  debug->evaluated = true;

  OccCollisionCandidate selected_candidate;
  const auto update_candidate =
      [&config, &selected_candidate, debug](
          double buffered_distance_m, double body_distance_m,
          double stop_corridor_distance_m, double path_s_begin,
          double path_s_end, double time_begin, double time_end,
          const Point2D &trajectory_begin, const Point2D &trajectory_end,
          const Point2D &occ_center, std::size_t occ_polygon_index,
          bool occ_dynamic, bool occ_has_velocity, double occ_vx, double occ_vy,
          const CollisionContactDetail &body_contact,
          const CollisionContactDetail &buffered_contact) {
        const RiskSeverity severity =
            ClassifyRisk(body_distance_m, buffered_distance_m,
                         stop_corridor_distance_m, config);
        if (severity == RiskSeverity::NONE) {
          return;
        }
        if (debug != nullptr) {
          ++debug->candidate_update_count;
        }
        OccCollisionCandidate candidate;
        candidate.valid = true;
        candidate.overlap = body_distance_m <= geom::kEpsilon;
        candidate.severity = severity;
        candidate.occ_polygon_index = occ_polygon_index;
        candidate.distance_m = buffered_distance_m;
        candidate.body_distance_m = body_distance_m;
        candidate.buffered_distance_m = buffered_distance_m;
        candidate.stop_corridor_distance_m = stop_corridor_distance_m;
        candidate.path_s_begin = path_s_begin;
        candidate.path_s_end = path_s_end;
        candidate.time_begin = time_begin;
        candidate.time_end = time_end;
        candidate.trajectory_begin = trajectory_begin;
        candidate.trajectory_end = trajectory_end;
        candidate.occ_center = occ_center;
        candidate.occ_dynamic = occ_dynamic;
        candidate.occ_has_velocity = occ_has_velocity;
        candidate.occ_vx = occ_vx;
        candidate.occ_vy = occ_vy;
        candidate.contact_detail = body_contact;
        (void)buffered_contact;
        candidate.trigger_type = ClassifyOccTriggerType(
            body_distance_m, buffered_distance_m, stop_corridor_distance_m);
        if (ShouldReplaceCandidate(candidate, selected_candidate)) {
          selected_candidate = candidate;
        }
      };

  std::vector<CollisionQueryObject> query_objects;
  query_objects.reserve(static_polygons.size());
  for (const auto &polygon : static_polygons) {
    CollisionQueryObject object;
    object.id = BuildOccTargetId(polygon.index);
    object.index = polygon.index;
    object.polygon = polygon.polygon;
    object.has_velocity = polygon.has_velocity;
    object.vx = polygon.vx;
    object.vy = polygon.vy;
    query_objects.emplace_back(std::move(object));
  }

  CollisionQueryVehicleShape body_shape;
  body_shape.label = "body";
  body_shape.body = "TRACTOR";
  body_shape.ego_half_width_m = config.ego_half_width_m;
  body_shape.ego_front_offset_m = config.ego_front_offset_m;
  body_shape.ego_rear_offset_m = config.ego_rear_offset_m;
  body_shape.lateral_buffer_m = 0.0;

  CollisionQueryVehicleShape buffered_shape = body_shape;
  buffered_shape.label = "buffered";
  buffered_shape.lateral_buffer_m = config.lateral_buffer_m;

  CollisionQueryPathOptions path_options;
  path_options.max_consider_path_s_m = config.max_consider_path_s_m;
  if (predicted_path.HasTimeTrajectory() && !trajectory_points.empty()) {
    path_options.max_consider_path_s_m =
        std::min(path_options.max_consider_path_s_m,
                 trajectory_points.back().s);
  }
  path_options.broad_phase_expansion_m = config.warning_distance_m;

  const auto shape_result = [](const CollisionQueryPairResult &pair,
                               const std::string &label) {
    for (const auto &result : pair.shape_distances) {
      if (result.label == label) {
        return &result;
      }
    }
    return static_cast<const CollisionQueryShapeDistance *>(nullptr);
  };
  const auto accumulate_query_debug =
      [debug](const CollisionQueryResult &result, const std::string &body_label,
              const std::string &buffered_label) {
        debug->checked_segment_count += result.stats.checked_segment_count;
        debug->checked_pair_count += result.stats.checked_pair_count;
        debug->swept_polygon_build_ms += result.stats.swept_polygon_build_ms;
        debug->occ_projection_ms += result.stats.object_projection_ms;
        const auto *body = result.FindShape(body_label);
        if (body != nullptr) {
          debug->body_precise_distance_count += body->precise_distance_count;
          debug->body_distance_ms += body->precise_distance_ms;
        }
        const auto *buffered = result.FindShape(buffered_label);
        if (buffered != nullptr) {
          debug->buffered_precise_distance_count +=
              buffered->precise_distance_count;
          debug->buffered_distance_ms += buffered->precise_distance_ms;
        }
      };
  const auto consume_path_result = [&shape_result, &update_candidate](
                                       const CollisionQueryResult &result,
                                       const std::string &body_label,
                                       const std::string &buffered_label) {
    for (const auto &pair : result.pairs) {
      const auto *body = shape_result(pair, body_label);
      const auto *buffered = shape_result(pair, buffered_label);
      const double body_distance_m =
          body != nullptr ? body->clearance_m
                          : std::numeric_limits<double>::infinity();
      const double buffered_distance_m =
          buffered != nullptr ? buffered->clearance_m
                              : std::numeric_limits<double>::infinity();
      const CollisionContactDetail no_contact;
      update_candidate(
          buffered_distance_m, body_distance_m,
          std::numeric_limits<double>::infinity(), pair.path_s_begin,
          pair.path_s_end, pair.time_begin, pair.time_end, pair.ego_begin,
          pair.ego_end, pair.object_center, pair.object_index,
          pair.object_dynamic, pair.object_has_velocity, pair.object_vx,
          pair.object_vy, body != nullptr ? body->contact_detail : no_contact,
          buffered != nullptr ? buffered->contact_detail : no_contact);
    }
  };

  const std::vector<CollisionQueryVehicleShape> tractor_shapes = {
      body_shape, buffered_shape};

  {
  const auto tractor_result = QueryPathCollision(
      trajectory_points, query_objects, tractor_shapes, path_options);
  accumulate_query_debug(tractor_result, "body", "buffered");
  consume_path_result(tractor_result, "body", "buffered");

  if (trailer_jointed && trailer_config.enabled) {
    CollisionQueryTrailerGeometry trailer_geometry;
    trailer_geometry.enabled = true;
    trailer_geometry.tractor_rear_axle_to_hitch_m =
        trailer_config.tractor_rear_axle_to_hitch_m;
    trailer_geometry.hitch_to_trailer_axle_m =
        trailer_config.hitch_to_trailer_axle_m;
    trailer_geometry.trailer_front_offset_m =
          trailer_config.trailer_front_offset_m;
    trailer_geometry.trailer_rear_offset_m =
          trailer_config.trailer_rear_offset_m;
      trailer_geometry.trailer_half_width_m =
              trailer_config.trailer_half_width_m;
    const auto trailer_trajectory =
        BuildTrailerCollisionTrajectory(trajectory_points, trailer_geometry);
    if (!trailer_trajectory.empty()) {
      CollisionQueryVehicleShape trailer_body_shape;
      trailer_body_shape.label = "trailer_body";
      trailer_body_shape.body = "TRAILER";
        trailer_body_shape.ego_half_width_m =
              trailer_config.trailer_half_width_m;
      trailer_body_shape.ego_front_offset_m =
            trailer_config.trailer_front_offset_m;
      trailer_body_shape.ego_rear_offset_m =
            trailer_config.trailer_rear_offset_m;
      trailer_body_shape.lateral_buffer_m = 0.0;
      CollisionQueryVehicleShape trailer_buffered_shape = trailer_body_shape;
      trailer_buffered_shape.label = "trailer_buffered";
      trailer_buffered_shape.lateral_buffer_m = config.lateral_buffer_m;
      const std::vector<CollisionQueryVehicleShape> trailer_shapes = {
          trailer_body_shape, trailer_buffered_shape};
      const auto trailer_result = QueryPathCollision(
          trailer_trajectory, query_objects, trailer_shapes, path_options);
      accumulate_query_debug(trailer_result, "trailer_body",
                             "trailer_buffered");
      consume_path_result(trailer_result, "trailer_body", "trailer_buffered");
      }
    }
  }

  for (const auto &polygon : dynamic_polygons) {
    if (!predicted_path.HasTimeTrajectory()) {
      continue;
    }
    bool body_overlap_found = false;
    for (const auto &occ : predicted_path.samples) {
      if (occ.path_s < 0.0 || occ.path_s > config.max_consider_path_s_m) {
        continue;
      }
      const double time_sec = occ.relative_time;
      if (time_sec > horizon_sec + geom::kEpsilon) {
        break;
      }
      const auto projection_start = SteadyClock::now();
      const Polygon2D occ_polygon = OccPolygonAtTime(polygon, time_sec);
      debug->occ_projection_ms += ElapsedMs(projection_start);
      const Point2D occ_center = PolygonCenter(occ_polygon);

      const auto evaluate_polygons =
          [&](const Polygon2D &body_polygon, const Polygon2D &buffered_polygon,
              const WorldModelTrajectoryPoint &body_point,
              const CollisionQueryVehicleShape &dynamic_body_shape,
              bool trailer_contact) {
            ++debug->checked_segment_count;
            ++debug->checked_pair_count;
            const auto distance_start = SteadyClock::now();
            const double body_distance_m =
                geom::DistancePolygonToPolygon(body_polygon, occ_polygon);
            const double buffered_distance_m =
                geom::DistancePolygonToPolygon(buffered_polygon, occ_polygon);
            const double distance_ms = ElapsedMs(distance_start);
            debug->body_distance_ms += distance_ms;
            debug->buffered_distance_ms += distance_ms;
            ++debug->body_precise_distance_count;
            ++debug->buffered_precise_distance_count;

            CollisionContactDetail body_contact;
            if (body_distance_m <= geom::kEpsilon) {
              body_contact = DescribeCollisionContact(
                  body_polygon, occ_polygon, ToPoint(body_point),
                  body_point.theta, dynamic_body_shape, time_sec, body_point.s);
              if (trailer_contact) {
                body_contact.articulation_angle_valid = true;
              body_contact.articulation_angle_rad =
                  body_point.articulation_angle_rad;
              }
            }
            const CollisionContactDetail no_buffer_contact;
            update_candidate(buffered_distance_m, body_distance_m,
                             std::numeric_limits<double>::infinity(),
                             body_point.s, body_point.s, time_sec, time_sec,
                             ToPoint(body_point), ToPoint(body_point),
                             occ_center, polygon.index, true,
                             polygon.has_velocity, polygon.vx, polygon.vy,
                             body_contact, no_buffer_contact);
            return body_distance_m <= geom::kEpsilon;
          };

      WorldModelTrajectoryPoint tractor_point;
      tractor_point.x = occ.x;
      tractor_point.y = occ.y;
      tractor_point.theta = occ.theta;
      tractor_point.s = occ.path_s;
      tractor_point.relative_time = time_sec;
      const Polygon2D buffered_tractor = geom::BuildVehicleBoxFromReference(
          ToPoint(tractor_point), tractor_point.theta,
          config.ego_front_offset_m, config.ego_rear_offset_m,
          config.ego_half_width_m + config.lateral_buffer_m);
      if (evaluate_polygons(occ.tractor_polygon, buffered_tractor,
                            tractor_point, body_shape, false)) {
        body_overlap_found = true;
      }
      if (!body_overlap_found && occ.trailer_valid && trailer_jointed &&
          trailer_config.enabled) {
        WorldModelTrajectoryPoint trailer_point;
        trailer_point.x = occ.trailer_axle_x;
        trailer_point.y = occ.trailer_axle_y;
        trailer_point.theta = occ.trailer_heading;
        trailer_point.s = occ.path_s;
        trailer_point.relative_time = time_sec;
        trailer_point.articulation_angle_valid = true;
        trailer_point.articulation_angle_rad =
            geom::NormalizeAngle(occ.theta - occ.trailer_heading);
      CollisionQueryVehicleShape trailer_body_shape;
      trailer_body_shape.label = "trailer_body";
      trailer_body_shape.body = "TRAILER";
        trailer_body_shape.ego_half_width_m =
              trailer_config.trailer_half_width_m;
      trailer_body_shape.ego_front_offset_m =
            trailer_config.trailer_front_offset_m;
      trailer_body_shape.ego_rear_offset_m =
            trailer_config.trailer_rear_offset_m;
      trailer_body_shape.lateral_buffer_m = 0.0;
        const Polygon2D buffered_trailer = geom::BuildVehicleBoxFromReference(
            ToPoint(trailer_point), trailer_point.theta,
            trailer_config.trailer_front_offset_m,
            trailer_config.trailer_rear_offset_m,
            trailer_config.trailer_half_width_m + config.lateral_buffer_m);
          body_overlap_found =
            evaluate_polygons(occ.trailer_polygon, buffered_trailer,
                              trailer_point, trailer_body_shape, true);
      }
      if (body_overlap_found) {
        break;
      }
    }
  }

  // Temporarily only emit evidence for body-polygon overlaps.
  if (selected_candidate.valid && selected_candidate.overlap) {
    RiskEvidence evidence;
    evidence.source = RiskSource::OCC_COLLISION;
    evidence.severity = selected_candidate.severity;
    evidence.direction = selected_candidate.contact_detail.valid
                             ? ContactRegionToRiskDirection(
                                   selected_candidate.contact_detail.region)
                             : RiskDirection::FRONT;
    evidence.target_id = BuildOccTargetId(selected_candidate.occ_polygon_index);
    evidence.center_distance_m = std::hypot(
        selected_candidate.occ_center.x - selected_candidate.trajectory_begin.x,
        selected_candidate.occ_center.y -
            selected_candidate.trajectory_begin.y);
    evidence.contour_distance_m = selected_candidate.body_distance_m;
    evidence.buffered_contour_distance_m =
        selected_candidate.buffered_distance_m;
    evidence.stop_corridor_distance_m =
        selected_candidate.stop_corridor_distance_m;
    evidence.lateral_distance_m = std::fabs(
        selected_candidate.occ_center.y -
        selected_candidate.trajectory_begin.y);
    evidence.time_to_min_distance_sec =
        selected_candidate.contact_detail.valid
            ? selected_candidate.contact_detail.time_sec
            : 0.5 *
                  (selected_candidate.time_begin + selected_candidate.time_end);
    if (selected_candidate.overlap) {
      evidence.time_to_overlap_sec = evidence.time_to_min_distance_sec;
      evidence.ttc_sec = evidence.time_to_overlap_sec;
    }
    evidence.confidence = 1.0;
    evidence.reason = BuildReason(selected_candidate);

    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    if (selected_candidate.overlap && selected_candidate.contact_detail.valid) {
      auto collision_event =
          BuildCollisionEvent(selected_candidate, evidence.reason);
      collision_event.absolute_time_sec =
          frame->timestamp_sec() + collision_event.time_sec;
      frame->mutable_collision_event_debug()->events.emplace_back(
          std::move(collision_event));
    }
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
