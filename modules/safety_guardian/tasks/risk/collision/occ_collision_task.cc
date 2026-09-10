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
#include <unordered_map>
#include <utility>
#include <vector>

#include "common/geometry/collision_decision_stage.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/logger.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;
using SteadyClock = std::chrono::steady_clock;

constexpr double kDefaultDynamicOccSpeedThresholdMps = 0.2;

WorldModelOccPolygon* FindProcessedOccPolygonBySourceIndex(
    WorldModel* world_model, std::size_t source_index);

void FillBodyCollisionInfo(WorldModelOccPolygon::CollisionInfo* collision,
                           const CollisionContactDetail& contact,
                           double ttc_sec) {
  if (collision == nullptr || !contact.valid) {
    return;
  }
  collision->evaluated = true;
  collision->has_collision = true;
  collision->contact_region = contact.region;
  collision->ttc_sec = ttc_sec;
  collision->collision_x = contact.point.x;
  collision->collision_y = contact.point.y;
  collision->path_s = contact.path_s;
  collision->decision_stage = collision_decision_stage::kPrecise;
  if (!contact.body.empty()) {
    collision->contact_body = contact.body;
  }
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

void SetOccDecisionStage(WorldModel* world_model, std::size_t source_index,
                         const char* stage) {
  if (world_model == nullptr || stage == nullptr) {
    return;
  }
  auto* polygon =
      FindProcessedOccPolygonBySourceIndex(world_model, source_index);
  if (polygon == nullptr) {
    return;
  }
  polygon->collision_info.evaluated = true;
  if (DecisionStageRank(stage) >=
      DecisionStageRank(polygon->collision_info.decision_stage)) {
    polygon->collision_info.decision_stage = stage;
  }
}

WorldModelOccPolygon* FindProcessedOccPolygonBySourceIndex(
    WorldModel* world_model, std::size_t source_index) {
  if (world_model == nullptr) {
    return nullptr;
  }
  for (auto& polygon : world_model->processed_occ_polygons) {
    if (polygon.has_occ_source_index &&
        static_cast<std::size_t>(polygon.occ_source_index) == source_index) {
      return &polygon;
    }
  }
  if (source_index < world_model->processed_occ_polygons.size()) {
    return &world_model->processed_occ_polygons[source_index];
  }
  return nullptr;
}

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

void CollectOccPolygonsForCollision(
    const WorldModel &world_model,
    std::vector<IndexedOccPolygon> *static_polygons,
    std::vector<IndexedOccPolygon> *dynamic_polygons) {
  if (static_polygons == nullptr || dynamic_polygons == nullptr) {
    return;
  }
  static_polygons->clear();
  dynamic_polygons->clear();
  for (std::size_t index = 0;
       index < world_model.QueryProcessedOccPolygons().size(); ++index) {
    const auto &polygon = world_model.QueryProcessedOccPolygons()[index];
    IndexedOccPolygon indexed_polygon;
    if (!BuildIndexedOccPolygon(polygon, index, &indexed_polygon)) {
      continue;
    }
    if (polygon.is_static) {
      static_polygons->emplace_back(std::move(indexed_polygon));
    } else {
      dynamic_polygons->emplace_back(std::move(indexed_polygon));
    }
  }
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

geom::Aabb2D ToAabb(const EgoPredictedHorizonBounds &bounds) {
  if (!bounds.valid) {
    return geom::Aabb2D{};
  }
  return geom::MakeAabb(bounds.min_x, bounds.max_x, bounds.min_y, bounds.max_y);
}

bool EgoHorizonMayOverlapOcc(const EgoPredictedTrajectory &predicted_path,
                             bool trailer_jointed,
                             const TrailerCollisionConfig &trailer_config,
                             const geom::Aabb2D &obstacle_bounds,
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

geom::Aabb2D BuildOccSweptAabb(const IndexedOccPolygon &polygon,
                               double t_begin, double t_end) {
  geom::Aabb2D bounds;
  geom::ExpandAabb(OccPolygonAtTime(polygon, std::max(0.0, t_begin)), &bounds);
  geom::ExpandAabb(OccPolygonAtTime(polygon, std::max(0.0, t_end)), &bounds);
  return bounds;
}

bool EgoCoarseEnvelopeMayOverlapOcc(
    const EgoPredictedTrajectorySample &rep, bool trailer_jointed,
    const TrailerCollisionConfig &trailer_config,
    const geom::Aabb2D &obstacle_bounds, double expansion_m) {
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

struct OccCoarseWindow {
  double t_begin = 0.0;
  double t_end = 0.0;
  std::vector<const EgoPredictedTrajectorySample *> samples;
  const EgoPredictedTrajectorySample *representative = nullptr;
};

std::vector<OccCoarseWindow> BuildOccCoarseWindows(
    const std::vector<const EgoPredictedTrajectorySample *> &samples) {
  std::vector<OccCoarseWindow> windows;
  windows.reserve(samples.size());
  for (const auto *sample : samples) {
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
    OccCoarseWindow window;
    window.t_begin = sample->coarse_window_t_begin;
    window.t_end = sample->coarse_window_t_end;
    window.samples.push_back(sample);
    window.representative = sample;
    windows.emplace_back(std::move(window));
  }
  return windows;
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
  (void)config;
  if (body_distance_m <= geom::kEpsilon) {
    return RiskSeverity::CRITICAL;
  }
  if (buffered_distance_m <= geom::kEpsilon ||
      stop_corridor_distance_m <= geom::kEpsilon) {
    return RiskSeverity::IMMINENT;
  }
  // WARNING / NEAR_PATH proximity grading temporarily disabled; only
  // body/buffer/stop-corridor overlap produces risk for now.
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
      << "occ vehicle overlap risk: risk_distance_m="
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

RiskEvidence BuildOccEvidence(const OccCollisionCandidate &candidate) {
  RiskEvidence evidence;
  evidence.source = RiskSource::OCC_COLLISION;
  evidence.severity = candidate.severity;
  evidence.direction = candidate.contact_detail.valid
                           ? ContactRegionToRiskDirection(
                                 candidate.contact_detail.region)
                           : RiskDirection::FRONT;
  evidence.target_id = BuildOccTargetId(candidate.occ_polygon_index);
  evidence.center_distance_m = std::hypot(
      candidate.occ_center.x - candidate.trajectory_begin.x,
      candidate.occ_center.y - candidate.trajectory_begin.y);
  evidence.contour_distance_m = candidate.body_distance_m;
  evidence.buffered_contour_distance_m = candidate.buffered_distance_m;
  evidence.stop_corridor_distance_m = candidate.stop_corridor_distance_m;
  evidence.lateral_distance_m = std::fabs(
      candidate.occ_center.y - candidate.trajectory_begin.y);
  evidence.time_to_min_distance_sec =
      candidate.contact_detail.valid
          ? candidate.contact_detail.time_sec
          : 0.5 * (candidate.time_begin + candidate.time_end);
  if (candidate.overlap) {
    evidence.time_to_overlap_sec = evidence.time_to_min_distance_sec;
    evidence.ttc_sec = evidence.time_to_overlap_sec;
  }
  evidence.confidence = 1.0;
  evidence.reason = BuildReason(candidate);
  return evidence;
}

PredictionObstacleCollisionConfig BuildOccTractorQueryConfig(
    const OccCollisionConfig &config) {
  PredictionObstacleCollisionConfig tractor_query_config;
  tractor_query_config.ego_half_width_m = config.ego_half_width_m;
  tractor_query_config.ego_front_offset_m = config.ego_front_offset_m;
  tractor_query_config.ego_rear_offset_m = config.ego_rear_offset_m;
  tractor_query_config.lateral_buffer_m = config.lateral_buffer_m;
  return tractor_query_config;
}

void RecordOccCandidate(
    OccCollisionCandidate candidate,
    std::unordered_map<std::size_t, OccCollisionCandidate> *candidates_by_index) {
  if (candidates_by_index == nullptr || !candidate.valid ||
      candidate.severity == RiskSeverity::NONE) {
    return;
  }
  auto &slot = (*candidates_by_index)[candidate.occ_polygon_index];
  if (!slot.valid || ShouldReplaceCandidate(candidate, slot)) {
    slot = std::move(candidate);
  }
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
  if (!config.collision_enabled) {
    ADEBUG << "occ collision enabled=N miss=disabled";
    return true;
  }

  const auto &trailer_config = guardian_config.trailer_collision;
  auto *world_model = frame->mutable_world_model();
  const auto& ego_model = frame->ego_model();
  const bool trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  const auto& predicted_path = ego_model.PredictedTrajectory();
  const double horizon_sec =
      std::max(0.0, config.future_trajectory_horizon_sec);
  if (world_model == nullptr || !world_model->valid ||
      !world_model->HasProcessedOccPolygons()) {
    return true;
  }
  for (auto &polygon : world_model->processed_occ_polygons) {
    polygon.collision_info = WorldModelOccPolygon::CollisionInfo{};
  }
  if (!predicted_path.HasTimeTrajectory()) {
    return true;
  }

  const auto build_occ_start = SteadyClock::now();
  std::vector<IndexedOccPolygon> static_polygons;
  std::vector<IndexedOccPolygon> dynamic_polygons;
  CollectOccPolygonsForCollision(*world_model, &static_polygons,
                                 &dynamic_polygons);
  debug->dynamic_occ_polygon_count = dynamic_polygons.size();
  debug->build_occ_polygons_ms = ElapsedMs(build_occ_start);
  debug->valid_occ_polygon_count =
      static_polygons.size() + dynamic_polygons.size();
  if (static_polygons.empty() && dynamic_polygons.empty()) {
    return true;
  }

  debug->evaluated = true;
  debug->trajectory_point_count = predicted_path.trajectory_samples.size();
  auto mark_evaluated = [world_model](std::size_t source_index) {
    if (auto *polygon =
            FindProcessedOccPolygonBySourceIndex(world_model, source_index)) {
      polygon->collision_info.evaluated = true;
    }
  };
  for (const auto &polygon : static_polygons) {
    mark_evaluated(polygon.index);
  }
  for (const auto &polygon : dynamic_polygons) {
    mark_evaluated(polygon.index);
  }

  const PredictionObstacleCollisionConfig tractor_query_config =
      BuildOccTractorQueryConfig(config);
  std::unordered_map<std::size_t, OccCollisionCandidate> candidates_by_index;
  const auto update_candidate =
      [&config, &candidates_by_index, debug](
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
        RecordOccCandidate(std::move(candidate), &candidates_by_index);
      };

  CollisionQueryVehicleShape body_shape;
  body_shape.label = "body";
  body_shape.body = "TRACTOR";
  body_shape.ego_half_width_m = config.ego_half_width_m;
  body_shape.ego_front_offset_m = config.ego_front_offset_m;
  body_shape.ego_rear_offset_m = config.ego_rear_offset_m;
  body_shape.lateral_buffer_m = 0.0;

  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, config.ego_rear_offset_m);
  const double ignore_behind_m = config.ignore_behind_trailer_rear_m;

  for (const auto &polygon : static_polygons) {
    if (collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(polygon.polygon), rear_x,
            ignore_behind_m)) {
      ++debug->skipped_behind_count;
      SetOccDecisionStage(world_model, polygon.index,
                          collision_decision_stage::kSkipBehind);
      continue;
    }
    std::vector<CollisionQueryObject> objects;
    objects.reserve(1U);
    CollisionQueryObject object;
    object.id = BuildOccTargetId(polygon.index);
    object.index = polygon.index;
    object.polygon = polygon.polygon;
    object.has_velocity = polygon.has_velocity;
    object.vx = polygon.vx;
    object.vy = polygon.vy;
    objects.emplace_back(std::move(object));

    ++debug->checked_pair_count;
    const auto clearance = QueryStaticPredictionPathCollision(
        predicted_path, objects, tractor_query_config, trailer_config,
        trailer_jointed, horizon_sec, /*broad_phase_expansion_m=*/0.0);
    if (!clearance.decision_stage.empty()) {
      SetOccDecisionStage(world_model, polygon.index,
                          clearance.decision_stage.c_str());
    }
    if (!clearance.valid) {
      continue;
    }
    ++debug->body_precise_distance_count;
    ++debug->buffered_precise_distance_count;

    const Point2D occ_center = PolygonCenter(polygon.polygon);
    const Point2D ego_point = {clearance.closest_point.x,
                               clearance.closest_point.y};
    const double time_sec =
        clearance.contact_detail.valid
            ? clearance.contact_detail.time_sec
            : clearance.closest_point.relative_time;
    const double path_s =
        clearance.contact_detail.valid ? clearance.contact_detail.path_s
                                       : clearance.closest_point.s;
    const CollisionContactDetail no_buffer_contact;
    update_candidate(
        clearance.buffered_clearance_m, clearance.body_clearance_m,
        std::numeric_limits<double>::infinity(), path_s, path_s, time_sec,
        time_sec, ego_point, ego_point, occ_center, polygon.index, false,
        polygon.has_velocity, polygon.vx, polygon.vy,
        clearance.contact_detail, no_buffer_contact);
  }

  for (const auto &polygon : dynamic_polygons) {
    if (collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(polygon.polygon), rear_x,
            ignore_behind_m)) {
      ++debug->skipped_behind_count;
      SetOccDecisionStage(world_model, polygon.index,
                          collision_decision_stage::kSkipBehind);
      continue;
    }
    const geom::Aabb2D occ_horizon_bounds =
        BuildOccSweptAabb(polygon, 0.0, horizon_sec);
    if (!EgoHorizonMayOverlapOcc(predicted_path, trailer_jointed, trailer_config,
                                 occ_horizon_bounds,
                                 /*expansion_m=*/0.0)) {
      SetOccDecisionStage(world_model, polygon.index,
                          collision_decision_stage::kCoarseAabb);
      continue;
    }

    std::vector<const EgoPredictedTrajectorySample *> horizon_samples;
    horizon_samples.reserve(predicted_path.trajectory_samples.size());
    for (const auto &sample : predicted_path.trajectory_samples) {
      if (sample.path_s < 0.0 || sample.path_s > config.max_consider_path_s_m) {
        continue;
      }
      if (sample.relative_time > horizon_sec + geom::kEpsilon) {
        break;
      }
      horizon_samples.push_back(&sample);
    }
    if (horizon_samples.empty()) {
      SetOccDecisionStage(world_model, polygon.index,
                          collision_decision_stage::kCoarseAabb);
      continue;
    }

    bool body_overlap_found = false;
    bool entered_precise = false;
    bool any_window_coarse = false;
    for (const auto &window : BuildOccCoarseWindows(horizon_samples)) {
      if (window.representative == nullptr || window.samples.empty()) {
        continue;
      }
      const geom::Aabb2D occ_window_bounds =
          BuildOccSweptAabb(polygon, window.t_begin, window.t_end);
      if (!EgoCoarseEnvelopeMayOverlapOcc(
              *window.representative, trailer_jointed, trailer_config,
              occ_window_bounds, /*expansion_m=*/0.0)) {
        any_window_coarse = true;
        continue;
      }

      for (const auto *occ_ptr : window.samples) {
        if (occ_ptr == nullptr) {
          continue;
        }
        entered_precise = true;
        const auto &occ = *occ_ptr;
        const double time_sec = occ.relative_time;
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
                  geom::DistancePolygonToPolygonWithBroadPhase(
                      body_polygon, occ_polygon, 0.0);
              const double buffered_distance_m =
                  geom::DistancePolygonToPolygonWithBroadPhase(
                      buffered_polygon, occ_polygon, 0.0);
              const double distance_ms = ElapsedMs(distance_start);
              debug->body_distance_ms += distance_ms;
              debug->buffered_distance_ms += distance_ms;
              ++debug->body_precise_distance_count;
              ++debug->buffered_precise_distance_count;

              CollisionContactDetail body_contact;
              if (body_distance_m <= geom::kEpsilon) {
                body_contact = DescribeCollisionContact(
                    body_polygon, occ_polygon, ToPoint(body_point),
                    body_point.theta, dynamic_body_shape, time_sec,
                    body_point.s);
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
          const Polygon2D buffered_trailer =
              geom::BuildVehicleBoxFromReference(
                  ToPoint(trailer_point), trailer_point.theta,
                  trailer_config.trailer_front_offset_m,
                  trailer_config.trailer_rear_offset_m,
                  trailer_config.trailer_half_width_m +
                      config.lateral_buffer_m);
          body_overlap_found =
              evaluate_polygons(occ.trailer_polygon, buffered_trailer,
                                trailer_point, trailer_body_shape, true);
        }
        if (body_overlap_found) {
          break;
        }
      }
      if (body_overlap_found) {
        break;
      }
    }
    if (entered_precise) {
      SetOccDecisionStage(world_model, polygon.index,
                          collision_decision_stage::kPrecise);
    } else if (any_window_coarse) {
      SetOccDecisionStage(world_model, polygon.index,
                          collision_decision_stage::kCoarseWindow);
    } else {
      SetOccDecisionStage(world_model, polygon.index,
                          collision_decision_stage::kCoarseWindow);
    }
  }

  auto *codriver = frame->mutable_safety_codriver_model();
  std::size_t evidence_n = 0;
  for (const auto &entry : candidates_by_index) {
    const auto &candidate = entry.second;
    if (!candidate.valid || candidate.severity == RiskSeverity::NONE) {
      continue;
    }
    const RiskEvidence evidence = BuildOccEvidence(candidate);
    codriver->risk_ledger.AddEvidence(evidence);
    ++evidence_n;
    if (candidate.overlap && candidate.contact_detail.valid) {
      if (auto *polygon = FindProcessedOccPolygonBySourceIndex(
              world_model, candidate.occ_polygon_index)) {
        const double ttc_sec =
            candidate.contact_detail.valid
                ? candidate.contact_detail.time_sec
                : 0.5 * (candidate.time_begin + candidate.time_end);
        FillBodyCollisionInfo(&polygon->collision_info,
                              candidate.contact_detail, ttc_sec);
      }
      auto collision_event = BuildCollisionEvent(candidate, evidence.reason);
      collision_event.absolute_time_sec =
          frame->timestamp_sec() + collision_event.time_sec;
      frame->mutable_collision_event_debug()->events.emplace_back(
          std::move(collision_event));
    }
  }
  if (evidence_n > 0) {
    ADEBUG << "occ collision: hits=" << evidence_n
           << " candidates=" << candidates_by_index.size()
           << " polygons=" << debug->valid_occ_polygon_count;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
