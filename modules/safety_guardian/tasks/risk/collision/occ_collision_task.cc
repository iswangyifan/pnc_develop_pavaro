/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/occ_collision_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "common/ego/ego_predicted_trajectory.h"
#include "common/ego/trailer_signal_resolver.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_decision_stage.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/logger.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_ledger.h"
#include "common/safety_codriver/alarm_output.h"
#include "common/world/world_model.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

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

RiskDirection ContactRegionToRiskDirection(CollisionContactRegion region);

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

bool IsOccAlarmContactRegion(CollisionContactRegion region) {
  switch (region) {
    case CollisionContactRegion::FRONT:
    case CollisionContactRegion::FRONT_LEFT:
    case CollisionContactRegion::FRONT_RIGHT:
    case CollisionContactRegion::LEFT:
    case CollisionContactRegion::RIGHT:
      return true;
    default:
      return false;
  }
}

RiskDirection OccAlarmEvidenceDirection(CollisionContactRegion region) {
  switch (region) {
    case CollisionContactRegion::LEFT:
      return RiskDirection::LEFT;
    case CollisionContactRegion::RIGHT:
      return RiskDirection::RIGHT;
    case CollisionContactRegion::FRONT:
    case CollisionContactRegion::FRONT_LEFT:
    case CollisionContactRegion::FRONT_RIGHT:
      return RiskDirection::FRONT;
    default:
      return RiskDirection::NONE;
  }
}

void ApplyOccDirectionLights(CollisionContactRegion region,
                             AlarmOutput* alarms) {
  if (alarms == nullptr) {
    return;
  }
  // FRONT / FRONT_LEFT / FRONT_RIGHT all light front only (no side dual-light).
  // Also raise reserved_1 as the OCC collision function bit for HMI.
  switch (region) {
    case CollisionContactRegion::FRONT:
    case CollisionContactRegion::FRONT_LEFT:
    case CollisionContactRegion::FRONT_RIGHT:
      alarms->front_warn.active = true;
      alarms->reserved_1.active = true;
      break;
    case CollisionContactRegion::LEFT:
      alarms->left_warn.active = true;
      alarms->reserved_1.active = true;
      break;
    case CollisionContactRegion::RIGHT:
      alarms->right_warn.active = true;
      alarms->reserved_1.active = true;
      break;
    default:
      break;
  }
}

bool BetterOccAlarmHit(const WorldModelOccPolygon& candidate,
                       const WorldModelOccPolygon& selected) {
  const auto& cand = candidate.collision_info;
  const auto& best = selected.collision_info;
  if (cand.ttc_sec + 1.0e-9 < best.ttc_sec) {
    return true;
  }
  if (best.ttc_sec + 1.0e-9 < cand.ttc_sec) {
    return false;
  }
  return cand.path_s + 1.0e-9 < best.path_s;
}

const WorldModelOccPolygon* SelectOccWarningHit(
    const std::vector<WorldModelOccPolygon>& polygons,
    const OccCollisionConfig& config) {
  const WorldModelOccPolygon* selected = nullptr;
  for (const auto& polygon : polygons) {
    if (IsOccGuardrail(polygon)) {
      continue;
    }
    const auto& collision = polygon.collision_info;
    if (!collision.has_collision ||
        !classified_alarm::HasMeaningfulTtc(collision.ttc_sec) ||
        collision.ttc_sec >= config.warning_ttc_sec) {
      continue;
    }
    if (!IsOccAlarmContactRegion(collision.contact_region)) {
      continue;
    }
    if (selected == nullptr || BetterOccAlarmHit(polygon, *selected)) {
      selected = &polygon;
    }
  }
  return selected;
}

std::size_t OccAlarmTargetIndex(const WorldModelOccPolygon& polygon) {
  if (polygon.has_occ_source_index) {
    return static_cast<std::size_t>(polygon.occ_source_index);
  }
  return std::numeric_limits<std::size_t>::max();
}

void AppendOccBodyCollisionEvidence(const WorldModelOccPolygon& polygon,
                                    RiskLedger* ledger) {
  if (ledger == nullptr) {
    return;
  }
  const auto& collision = polygon.collision_info;
  RiskEvidence evidence;
  evidence.type = RiskType::OCC_BODY_COLLISION;
  evidence.severity = RiskSeverity::WARNING;
  evidence.reason = "occ_body_collision";
  ObstacleCollisionDetails details;
  if (polygon.has_id) {
    details.obstacle_id = static_cast<uint32_t>(std::max(0, polygon.id));
  }
  details.target_id = BuildOccTargetId(OccAlarmTargetIndex(polygon));
  details.direction = OccAlarmEvidenceDirection(collision.contact_region);
  details.ttc_sec = collision.ttc_sec;
  details.time_to_overlap_sec = collision.ttc_sec;
  details.longitudinal_distance_m = collision.path_s;
  details.center_distance_m =
      std::hypot(collision.collision_x, collision.collision_y);
  evidence.details = details;
  FillSuggestedAction(&evidence);
  ledger->AddEvidence(std::move(evidence));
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
    // Guardrails (type=3/sub_type=28) are road-boundary geometry; road
    // departure already covers them — do not duplicate as OCC collision.
    if (IsOccGuardrail(polygon)) {
      continue;
    }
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

RiskSeverity ClassifyRisk(double body_distance_m) {
  if (body_distance_m <= geom::kEpsilon) {
    return RiskSeverity::WARNING;
  }
  // Buffer / stop-corridor / near-path do not write debug or the risk ledger.
  return RiskSeverity::NONE;
}

RiskSeverity ClassifyOccDebugSeverity(
    double time_sec, const OccCollisionConfig &config) {
  if (!std::isfinite(time_sec) || time_sec > config.warning_ttc_sec) {
    return RiskSeverity::NONE;
  }
  return RiskSeverity::WARNING;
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
  event.source = CollisionEventSource::OCC;
  event.severity = candidate.severity;
  event.target_id = BuildOccTargetId(candidate.occ_polygon_index);
  event.ttc_sec = candidate.contact_detail.valid
                      ? candidate.contact_detail.time_sec
                      : 0.5 * (candidate.time_begin + candidate.time_end);
  if (candidate.contact_detail.valid) {
    event.contact_valid = true;
    event.contact_x = candidate.contact_detail.point.x;
    event.contact_y = candidate.contact_detail.point.y;
    event.contact_region =
        CollisionContactRegionToString(candidate.contact_detail.region);
    // Kept for side/rear contact mapping. This task only emits WARNING events.
    (void)ContactRegionToRiskDirection(candidate.contact_detail.region);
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

void CollectOccCandidatesForEgoTrajectory(
    const EgoPredictedTrajectory& predicted_path, double horizon_sec,
    const OccCollisionConfig& config, const EgoGeometryConfig& ego_geometry,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    const std::vector<IndexedOccPolygon>& static_polygons,
    const std::vector<IndexedOccPolygon>& dynamic_polygons,
    WorldModel* world_model, bool write_decision_stage,
    OccCollisionDebug* debug,
    std::unordered_map<std::size_t, OccCollisionCandidate>* candidates_by_index) {
  if (candidates_by_index == nullptr || !predicted_path.HasTimeTrajectory() ||
      horizon_sec <= 0.0) {
    return;
  }

  const auto update_candidate =
      [&config, candidates_by_index, debug](
          double buffered_distance_m, double body_distance_m,
          double stop_corridor_distance_m, double path_s_begin,
          double path_s_end, double time_begin, double time_end,
          const Point2D &trajectory_begin, const Point2D &trajectory_end,
          const Point2D &occ_center, std::size_t occ_polygon_index,
          bool occ_dynamic, bool occ_has_velocity, double occ_vx, double occ_vy,
          const CollisionContactDetail &body_contact,
          const CollisionContactDetail &buffered_contact) {
        const RiskSeverity severity = ClassifyRisk(body_distance_m);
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
        RecordOccCandidate(std::move(candidate), candidates_by_index);
      };

  CollisionQueryVehicleShape body_shape =
      MakeCollisionTractorShape(ego_geometry, "body");

  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, ego_geometry.ego_rear_offset_m);
  const double ignore_behind_m = config.ignore_behind_trailer_rear_m;

  for (const auto &polygon : static_polygons) {
    if (collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(polygon.polygon), rear_x,
            ignore_behind_m)) {
      if (debug != nullptr) {
        ++debug->skipped_behind_count;
      }
      if (write_decision_stage) {
        SetOccDecisionStage(world_model, polygon.index,
                            collision_decision_stage::kSkipBehind);
      }
      continue;
    }
    std::vector<CollisionQueryObject> objects;
    objects.reserve(1U);
    CollisionQueryObject object;
    object.id = BuildOccTargetId(polygon.index);
    object.index = polygon.index;
    object.polygon = geom::InflatePolygon(
        polygon.polygon, CollisionBufferOrZero(config.collision_buffer_m));
    object.has_velocity = polygon.has_velocity;
    object.vx = polygon.vx;
    object.vy = polygon.vy;
    objects.emplace_back(std::move(object));

    if (debug != nullptr) {
      ++debug->checked_pair_count;
    }
    const auto clearance = QueryStaticPredictionPathCollision(
        predicted_path, objects, ego_geometry, trailer_jointed, horizon_sec,
        /*broad_phase_expansion_m=*/0.0);
    if (write_decision_stage && !clearance.decision_stage.empty()) {
      SetOccDecisionStage(world_model, polygon.index,
                          clearance.decision_stage.c_str());
    }
    if (!clearance.valid) {
      continue;
    }
    if (debug != nullptr) {
      ++debug->body_precise_distance_count;
      ++debug->buffered_precise_distance_count;
    }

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
      if (debug != nullptr) {
        ++debug->skipped_behind_count;
      }
      if (write_decision_stage) {
        SetOccDecisionStage(world_model, polygon.index,
                            collision_decision_stage::kSkipBehind);
      }
      continue;
    }
    const geom::Aabb2D occ_horizon_bounds =
        BuildOccSweptAabb(polygon, 0.0, horizon_sec);
    if (!EgoHorizonMayOverlapOcc(predicted_path, trailer_jointed, trailer_config,
                                 occ_horizon_bounds,
                                 /*expansion_m=*/0.0)) {
      if (write_decision_stage) {
        SetOccDecisionStage(world_model, polygon.index,
                            collision_decision_stage::kCoarseAabb);
      }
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
      if (write_decision_stage) {
        SetOccDecisionStage(world_model, polygon.index,
                            collision_decision_stage::kCoarseAabb);
      }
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
        const Polygon2D occ_polygon = geom::InflatePolygon(
            OccPolygonAtTime(polygon, time_sec),
            CollisionBufferOrZero(config.collision_buffer_m));
        if (debug != nullptr) {
          debug->occ_projection_ms += ElapsedMs(projection_start);
        }
        const Point2D occ_center = PolygonCenter(occ_polygon);

        const auto evaluate_polygons =
            [&](const Polygon2D &body_polygon, const Polygon2D &buffered_polygon,
                const WorldModelTrajectoryPoint &body_point,
                const CollisionQueryVehicleShape &dynamic_body_shape,
                bool trailer_contact) {
              if (debug != nullptr) {
                ++debug->checked_segment_count;
                ++debug->checked_pair_count;
              }
              const auto distance_start = SteadyClock::now();
              const double body_distance_m =
                  geom::DistancePolygonToPolygonWithBroadPhase(
                      body_polygon, occ_polygon, 0.0);
              const double buffered_distance_m =
                  geom::DistancePolygonToPolygonWithBroadPhase(
                      buffered_polygon, occ_polygon, 0.0);
              if (debug != nullptr) {
                const double distance_ms = ElapsedMs(distance_start);
                debug->body_distance_ms += distance_ms;
                debug->buffered_distance_ms += distance_ms;
                ++debug->body_precise_distance_count;
                ++debug->buffered_precise_distance_count;
              }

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
        if (evaluate_polygons(occ.tractor_polygon, occ.tractor_polygon,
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
          const CollisionQueryVehicleShape trailer_body_shape =
              MakeCollisionTrailerShape(trailer_config, ego_geometry,
                                        "trailer_body");
          body_overlap_found =
              evaluate_polygons(occ.trailer_polygon, occ.trailer_polygon,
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
    if (write_decision_stage) {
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
  }
}

}  // namespace

OccCollisionTask::OccCollisionTask(
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(injector) {
  name_ = "OccCollisionTask";
}

bool OccCollisionTask::Init() { return true; }

void OccCollisionTask::Reset() { consecutive_hit_frames_ = 0; }

void OccCollisionTask::ApplyWarningLatch(Frame* frame,
                                         const OccCollisionConfig& config) {
  if (frame == nullptr) {
    consecutive_hit_frames_ = 0;
    return;
  }
  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  const bool speed_ok = ego_speed_mps > config.min_ego_speed_mps;
  const WorldModelOccPolygon* hit = nullptr;
  if (speed_ok && frame->world_model().HasProcessedOccPolygons()) {
    hit = SelectOccWarningHit(frame->world_model().QueryProcessedOccPolygons(),
                              config);
  }
  const bool raw_hit = hit != nullptr;
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  const bool latched = classified_alarm::UpdateConsecutive(
      raw_hit && speed_ok, required_frames, &consecutive_hit_frames_);
  if (latched && hit != nullptr) {
    auto* model = frame->mutable_safety_codriver_model();
    ApplyOccDirectionLights(hit->collision_info.contact_region, &model->alarms);
    AppendOccBodyCollisionEvidence(*hit, &model->risk_ledger);
  }
  {
    std::ostringstream info;
    info << "occ body collision: active="
         << classified_alarm::Yn(latched) << " raw_hit="
         << classified_alarm::Yn(raw_hit) << " speed_ok="
         << classified_alarm::Yn(speed_ok) << " consecutive="
         << consecutive_hit_frames_ << "/" << required_frames;
    if (hit != nullptr) {
      info << " target=" << BuildOccTargetId(OccAlarmTargetIndex(*hit))
           << " ttc=" << hit->collision_info.ttc_sec << " contact="
           << classified_alarm::ContactRegionName(
                  hit->collision_info.contact_region);
    }
    classified_alarm::LogClassifiedStatus(latched, info.str());
  }
}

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
    consecutive_hit_frames_ = 0;
    ADEBUG << "occ collision enabled=N miss=disabled";
    return true;
  }

  const auto finish = [this, frame, &config]() {
    ApplyWarningLatch(frame, config);
    return true;
  };

  const auto &ego_geometry = guardian_config.ego_geometry;
  auto *world_model = frame->mutable_world_model();
  const auto& ego_model = frame->ego_model();
  const auto &trailer_config =
      EffectiveTrailerConfig(ego_model, ego_geometry.trailer);
  const bool trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  const auto& predicted_path = ego_model.PredictedTrajectory();
  const auto& yaw_rate_path = ego_model.YawRatePredictedTrajectory();
  const double horizon_sec =
      std::max(0.0, config.future_trajectory_horizon_sec);
  const double yaw_rate_horizon_sec =
      config.yaw_rate_collision_horizon_sec > 0.0
          ? std::min(horizon_sec, config.yaw_rate_collision_horizon_sec)
          : 0.0;
  if (world_model == nullptr || !world_model->valid ||
      !world_model->HasProcessedOccPolygons()) {
    return finish();
  }
  for (auto &polygon : world_model->processed_occ_polygons) {
    polygon.collision_info = WorldModelOccPolygon::CollisionInfo{};
    polygon.target_source = TargetSource::OCC;
  }
  if (!predicted_path.HasTimeTrajectory() &&
      !(yaw_rate_horizon_sec > 0.0 && yaw_rate_path.HasTimeTrajectory())) {
    return finish();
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
    return finish();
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

  std::unordered_map<std::size_t, OccCollisionCandidate> predicted_candidates;
  CollectOccCandidatesForEgoTrajectory(
      predicted_path, horizon_sec, config, ego_geometry, trailer_config,
      trailer_jointed, static_polygons, dynamic_polygons, world_model,
      /*write_decision_stage=*/true, debug, &predicted_candidates);

  std::unordered_map<std::size_t, OccCollisionCandidate> yaw_rate_candidates;
  if (yaw_rate_horizon_sec > 0.0 && yaw_rate_path.HasTimeTrajectory()) {
    CollectOccCandidatesForEgoTrajectory(
        yaw_rate_path, yaw_rate_horizon_sec, config, ego_geometry,
        trailer_config, trailer_jointed, static_polygons, dynamic_polygons,
        world_model, /*write_decision_stage=*/false, /*debug=*/nullptr,
        &yaw_rate_candidates);
  }

  struct OccHit {
    OccCollisionCandidate candidate;
    EgoCollisionTrajectorySource traj_source =
        EgoCollisionTrajectorySource::UNKNOWN;
  };
  std::unordered_map<std::size_t, OccHit> best_hits;
  for (const auto& entry : predicted_candidates) {
    const auto& candidate = entry.second;
    if (!candidate.valid || !candidate.overlap ||
        !candidate.contact_detail.valid) {
      continue;
    }
    const double ttc_sec = candidate.contact_detail.time_sec;
    if (!std::isfinite(ttc_sec) || ttc_sec > horizon_sec) {
      continue;
    }
    OccHit hit;
    hit.candidate = candidate;
    hit.traj_source = EgoCollisionTrajectorySource::PREDICTED;
    best_hits[entry.first] = std::move(hit);
  }
  for (const auto& entry : yaw_rate_candidates) {
    const auto& candidate = entry.second;
    if (!candidate.valid || !candidate.overlap ||
        !candidate.contact_detail.valid) {
      continue;
    }
    const double ttc_sec = candidate.contact_detail.time_sec;
    if (!std::isfinite(ttc_sec) || ttc_sec > yaw_rate_horizon_sec) {
      continue;
    }
    auto& slot = best_hits[entry.first];
    if (!slot.candidate.valid || !slot.candidate.overlap ||
        ttc_sec < slot.candidate.contact_detail.time_sec) {
      slot.candidate = candidate;
      slot.traj_source = EgoCollisionTrajectorySource::YAW_RATE;
    }
  }

  std::size_t hit_n = 0;
  for (const auto &entry : best_hits) {
    const auto &hit = entry.second;
    const auto &candidate = hit.candidate;
    if (!candidate.valid || !candidate.overlap ||
        !candidate.contact_detail.valid) {
      continue;
    }
    const double ttc_sec = candidate.contact_detail.time_sec;
    ++hit_n;
    WorldModelOccPolygon* polygon = FindProcessedOccPolygonBySourceIndex(
        world_model, candidate.occ_polygon_index);
    if (polygon != nullptr) {
      FillBodyCollisionInfo(&polygon->collision_info, candidate.contact_detail,
                            ttc_sec);
      polygon->collision_info.trajectory_source = hit.traj_source;
      polygon->target_source = TargetSource::OCC;
    }
    // collision_info is filled for the search window. Debug events use
    // warning_ttc_sec and stay WARNING. Internal OCC warning latch (WARNING
    // ledger + direction lights) runs after all polygons are filled.
    if (ClassifyOccDebugSeverity(ttc_sec, config) == RiskSeverity::NONE) {
      continue;
    }
    auto collision_event = BuildCollisionEvent(candidate, BuildReason(candidate));
    collision_event.trajectory_source =
        EgoCollisionTrajectorySourceToString(hit.traj_source);
    frame->mutable_collision_event_debug()->events.emplace_back(
        std::move(collision_event));
  }
  if (hit_n > 0) {
    ADEBUG << "occ collision: hits=" << hit_n
           << " candidates="
           << (predicted_candidates.size() + yaw_rate_candidates.size())
           << " polygons=" << debug->valid_occ_polygon_count;
  }
  return finish();
}

#ifdef SAFETY_GUARDIAN_ENABLE_TEST_HOOKS
namespace occ_collision_test_hooks {

int ContactRegionToRiskDirectionForTest(CollisionContactRegion region) {
  return static_cast<int>(ContactRegionToRiskDirection(region));
}

int DecisionStageRankForTest(const std::string& stage) {
  return DecisionStageRank(stage);
}

void FillBodyCollisionInfoForTest(WorldModelOccPolygon::CollisionInfo* collision,
                                  const CollisionContactDetail& contact,
                                  double ttc_sec) {
  FillBodyCollisionInfo(collision, contact, ttc_sec);
}

bool BetterOccAlarmHitForTest(const WorldModelOccPolygon& candidate,
                              const WorldModelOccPolygon& selected) {
  return BetterOccAlarmHit(candidate, selected);
}

bool IsDynamicOccPolygonForTest(const WorldModelOccPolygon& polygon,
                                double threshold_mps) {
  IndexedOccPolygon indexed;
  indexed.has_velocity = polygon.has_velocity;
  indexed.vx = polygon.vx;
  indexed.vy = polygon.vy;
  return IsDynamicOccPolygon(indexed, threshold_mps);
}

geometry::Aabb2D ToAabbForTest(bool valid, double min_x, double max_x,
                           double min_y, double max_y) {
  EgoPredictedHorizonBounds bounds;
  bounds.valid = valid;
  bounds.min_x = min_x;
  bounds.max_x = max_x;
  bounds.min_y = min_y;
  bounds.max_y = max_y;
  return ToAabb(bounds);
}

void CollectOccCountsForTest(const WorldModel& world_model, int* static_count,
                             int* dynamic_count) {
  std::vector<IndexedOccPolygon> static_polygons;
  std::vector<IndexedOccPolygon> dynamic_polygons;
  CollectOccPolygonsForCollision(world_model, &static_polygons,
                                 &dynamic_polygons);
  if (static_count != nullptr) {
    *static_count = static_cast<int>(static_polygons.size());
  }
  if (dynamic_count != nullptr) {
    *dynamic_count = static_cast<int>(dynamic_polygons.size());
  }
}

geometry::Polygon2D TranslatePolygonForTest(const geometry::Polygon2D& polygon, double dx,
                                  double dy) {
  return TranslatePolygon(polygon, dx, dy);
}

}  // namespace occ_collision_test_hooks
#endif

}  // namespace safety_guardian
}  // namespace deepway
