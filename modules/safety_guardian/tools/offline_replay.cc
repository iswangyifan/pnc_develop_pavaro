/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "common/guardian/guardian_output.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/input/input_snapshot.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_ordering.h"
#include "common/config/safety_guardian_config_loader.h"
#include "safety_guardian.h"
#include "common/debug/debug_frame_jsonl_writer.h"

namespace deepway {
namespace safety_guardian {
namespace {

struct ReplayOptions {
  std::string input_file;
  std::string config_file;
  std::string debug_jsonl_file;
  double planning_horizon_m = 80.0;
  double planning_step_m = 2.0;
};

struct CsvTable {
  std::vector<std::string> header;
  std::vector<std::vector<std::string>> rows;
  std::map<std::string, std::size_t> index;
};

std::string RiskSeverityName(RiskSeverity severity);
std::string RiskSourceName(RiskSource source);

std::string Trim(const std::string& value) {
  std::size_t begin = 0;
  while (begin < value.size() &&
         std::isspace(static_cast<unsigned char>(value[begin]))) {
    ++begin;
  }
  std::size_t end = value.size();
  while (end > begin &&
         std::isspace(static_cast<unsigned char>(value[end - 1]))) {
    --end;
  }
  return value.substr(begin, end - begin);
}

std::vector<std::string> SplitCsvLine(const std::string& line) {
  std::vector<std::string> fields;
  std::string field;
  std::stringstream ss(line);
  while (std::getline(ss, field, ',')) {
    fields.emplace_back(Trim(field));
  }
  if (!line.empty() && line.back() == ',') {
    fields.emplace_back("");
  }
  return fields;
}

bool LoadCsv(const std::string& file_path, CsvTable* table) {
  if (table == nullptr) {
    return false;
  }
  std::ifstream input(file_path);
  if (!input.is_open()) {
    std::cerr << "failed to open replay csv: " << file_path << std::endl;
    return false;
  }

  std::string line;
  while (std::getline(input, line)) {
    line = Trim(line);
    if (line.empty() || line[0] == '#') {
      continue;
    }
    table->header = SplitCsvLine(line);
    break;
  }
  if (table->header.empty()) {
    std::cerr << "replay csv has no header" << std::endl;
    return false;
  }
  for (std::size_t i = 0; i < table->header.size(); ++i) {
    table->index[table->header[i]] = i;
  }

  while (std::getline(input, line)) {
    line = Trim(line);
    if (line.empty() || line[0] == '#') {
      continue;
    }
    table->rows.emplace_back(SplitCsvLine(line));
  }
  return true;
}

bool ParseDouble(const std::string& text, double* value) {
  if (value == nullptr || text.empty()) {
    return false;
  }
  char* end = nullptr;
  const double parsed = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0') {
    return false;
  }
  *value = parsed;
  return true;
}

double GetDouble(const CsvTable& table, const std::vector<std::string>& row,
                 const std::string& key, double default_value) {
  const auto iter = table.index.find(key);
  if (iter == table.index.end() || iter->second >= row.size()) {
    return default_value;
  }
  double value = default_value;
  if (!ParseDouble(row[iter->second], &value)) {
    return default_value;
  }
  return value;
}

uint32_t GetUint(const CsvTable& table, const std::vector<std::string>& row,
                 const std::string& key, uint32_t default_value) {
  const double value = GetDouble(table, row, key, default_value);
  if (!std::isfinite(value) || value < 0.0) {
    return default_value;
  }
  return static_cast<uint32_t>(value);
}

double NowInSeconds() {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::duration<double>>(now)
      .count();
}

void MarkReceived(double now_sec, TopicState* topic) {
  if (topic == nullptr) {
    return;
  }
  topic->received = true;
  topic->last_receive_time_sec = now_sec;
}

void FillStraightPlanning(double horizon_m, double step_m,
                          double ego_speed_mps, PlanningSnapshot* planning) {
  if (planning == nullptr) {
    return;
  }
  planning->has_message = true;
  planning->total_path_length = horizon_m;
  planning->total_path_time =
      ego_speed_mps > 1.0e-3 ? horizon_m / ego_speed_mps : 0.0;
  const double safe_step = step_m > 1.0e-3 ? step_m : 5.0;
  for (double s = 0.0; s <= horizon_m + 1.0e-6; s += safe_step) {
    PlanningTrajectoryPointSnapshot point;
    point.x = s;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = s;
    point.v = ego_speed_mps;
    point.relative_time = ego_speed_mps > 1.0e-3 ? s / ego_speed_mps : 0.0;
    planning->trajectory_points.emplace_back(point);
  }
  if (planning->trajectory_points.size() < 2) {
    PlanningTrajectoryPointSnapshot point;
    point.x = horizon_m;
    point.s = horizon_m;
    planning->trajectory_points.emplace_back(point);
  }
}

void FillOccRectangle(double x, double y, double half_length,
                      double half_width, double timestamp_sec,
                      pnc::EmOccObstacles* occ) {
  if (occ == nullptr || !std::isfinite(x) || !std::isfinite(y)) {
    return;
  }
  occ->mutable_header()->set_timestamp_sec(timestamp_sec);
  auto* polygon = occ->add_occ_obstacles();
  const auto add_point = [polygon](double point_x, double point_y) {
    auto* point = polygon->add_points();
    point->set_x(point_x);
    point->set_y(point_y);
  };
  if (half_length > 0.0 && half_width > 0.0) {
    add_point(x + half_length, y + half_width);
    add_point(x + half_length, y - half_width);
    add_point(x - half_length, y - half_width);
    add_point(x - half_length, y + half_width);
  } else {
    add_point(x, y);
  }
}

InputSnapshot BuildInputSnapshot(const CsvTable& table,
                                 const std::vector<std::string>& row,
                                 const ReplayOptions& options) {
  InputSnapshot input;
  const double now_sec = NowInSeconds();
  MarkReceived(now_sec, &input.localization);
  MarkReceived(now_sec, &input.chassis);
  MarkReceived(now_sec, &input.planning);
  MarkReceived(now_sec, &input.control);
  MarkReceived(now_sec, &input.prediction);

  const double ego_speed_mps =
      GetDouble(table, row, "ego_speed_mps", 0.0);
  input.localization_snapshot.mutable_header()->set_timestamp_sec(now_sec);
  input.localization_snapshot.mutable_linear_velocity()->set_x(ego_speed_mps);
  input.chassis_snapshot.mutable_vehicle_speed_info()
      ->mutable_header()->set_timestamp_sec(now_sec);
  input.chassis_snapshot.mutable_vehicle_speed_info()->set_isvalid(true);
  input.chassis_snapshot.mutable_vehicle_speed_info()->set_speed(ego_speed_mps);

  FillStraightPlanning(options.planning_horizon_m, options.planning_step_m,
                       ego_speed_mps, &input.planning_snapshot);

  const double obstacle_x =
      GetDouble(table, row, "obstacle_x", std::nan(""));
  const double obstacle_y =
      GetDouble(table, row, "obstacle_y", std::nan(""));
  if (std::isfinite(obstacle_x) && std::isfinite(obstacle_y)) {
    auto* obstacle = input.prediction_snapshot.add_prediction_obstacle()
                         ->mutable_perception_obstacle();
    obstacle->set_id(GetUint(table, row, "obstacle_id", 1));
    obstacle->mutable_position()->set_x(obstacle_x);
    obstacle->mutable_position()->set_y(obstacle_y);
    obstacle->mutable_velocity()->set_x(
        GetDouble(table, row, "obstacle_vx", 0.0));
    obstacle->mutable_velocity()->set_y(
        GetDouble(table, row, "obstacle_vy", 0.0));
    obstacle->set_heading(
        GetDouble(table, row, "obstacle_heading", 0.0));
    obstacle->set_length(GetDouble(table, row, "obstacle_length", 4.0));
    obstacle->set_width(GetDouble(table, row, "obstacle_width", 2.0));
  }
  input.prediction_snapshot.mutable_header()->set_timestamp_sec(now_sec);

  const double occ_x = GetDouble(table, row, "occ_x", std::nan(""));
  const double occ_y = GetDouble(table, row, "occ_y", std::nan(""));
  if (std::isfinite(occ_x) && std::isfinite(occ_y)) {
    MarkReceived(now_sec, &input.occ_obstacles);
    FillOccRectangle(occ_x, occ_y,
                     GetDouble(table, row, "occ_half_length", 0.0),
                     GetDouble(table, row, "occ_half_width", 0.0), now_sec,
                     &input.occ_obstacle_snapshot);
  }
  return input;
}

DebugPoint2D ToDebugPoint(const geometry::Point2D& point) {
  DebugPoint2D debug_point;
  debug_point.x = point.x;
  debug_point.y = point.y;
  return debug_point;
}

std::vector<DebugPoint2D> ToDebugPoints(
    const geometry::Polygon2D& polygon) {
  std::vector<DebugPoint2D> debug_points;
  debug_points.reserve(polygon.size());
  for (const auto& point : polygon) {
    debug_points.emplace_back(ToDebugPoint(point));
  }
  return debug_points;
}

geometry::Point2D ToPoint(const WorldModelTrajectoryPoint& point) {
  geometry::Point2D result;
  result.x = point.x;
  result.y = point.y;
  return result;
}

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint& point) {
  return geometry::IsFinite(point.x) && geometry::IsFinite(point.y) &&
         geometry::IsFinite(point.s);
}

bool BuildDirection(const WorldModelTrajectoryPoint& start,
                    const WorldModelTrajectoryPoint& end,
                    geometry::Point2D* direction) {
  if (direction == nullptr) {
    return false;
  }
  const geometry::Point2D start_point = ToPoint(start);
  const geometry::Point2D end_point = ToPoint(end);
  const double dx = end_point.x - start_point.x;
  const double dy = end_point.y - start_point.y;
  const double length = std::hypot(dx, dy);
  if (length > geometry::kEpsilon) {
    direction->x = dx / length;
    direction->y = dy / length;
    return true;
  }
  if (geometry::IsFinite(start.theta)) {
    direction->x = std::cos(start.theta);
    direction->y = std::sin(start.theta);
    return true;
  }
  if (geometry::IsFinite(end.theta)) {
    direction->x = std::cos(end.theta);
    direction->y = std::sin(end.theta);
    return true;
  }
  return false;
}

bool BuildSweptVehiclePolygon(const WorldModelTrajectoryPoint& start,
                              const WorldModelTrajectoryPoint& end,
                              double ego_front_offset_m,
                              double ego_rear_offset_m,
                              double ego_half_width_m,
                              double lateral_buffer_m,
                              geometry::Polygon2D* polygon) {
  if (polygon == nullptr) {
    return false;
  }
  geometry::Point2D direction;
  if (!BuildDirection(start, end, &direction)) {
    return false;
  }
  const double half_width =
      std::max(0.0, ego_half_width_m + lateral_buffer_m);
  *polygon = geometry::BuildSweptBox(
      ToPoint(start), ToPoint(end), direction,
      std::max(0.0, ego_front_offset_m), std::max(0.0, ego_rear_offset_m),
      half_width);
  return true;
}

void AppendSweptPolygonsForConfig(
    const std::vector<WorldModelTrajectoryPoint>& planning_trajectory,
    const std::string& source, const std::string& label,
    double max_consider_s_m, double ego_front_offset_m,
    double ego_rear_offset_m, double ego_half_width_m,
    double lateral_buffer_m, SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }

  std::vector<WorldModelTrajectoryPoint> trajectory_points;
  trajectory_points.reserve(planning_trajectory.size());
  for (const auto& point : planning_trajectory) {
    if (IsUsableTrajectoryPoint(point)) {
      trajectory_points.emplace_back(point);
    }
  }
  if (trajectory_points.empty()) {
    return;
  }

  const auto append_polygon =
      [&](const WorldModelTrajectoryPoint& start,
          const WorldModelTrajectoryPoint& end) {
        if (std::max(start.s, end.s) < 0.0 ||
            std::min(start.s, end.s) > max_consider_s_m) {
          return;
        }
        geometry::Polygon2D polygon;
        if (!BuildSweptVehiclePolygon(start, end, ego_front_offset_m,
                                      ego_rear_offset_m, ego_half_width_m,
                                      lateral_buffer_m, &polygon)) {
          return;
        }
        DebugSweptPolygon swept_polygon;
        swept_polygon.source = source;
        swept_polygon.label = label;
        swept_polygon.path_s_begin = start.s;
        swept_polygon.path_s_end = end.s;
        swept_polygon.points = ToDebugPoints(polygon);
        debug_frame->swept_polygons.emplace_back(swept_polygon);
      };

  if (trajectory_points.size() == 1) {
    append_polygon(trajectory_points.front(), trajectory_points.front());
    return;
  }
  for (std::size_t i = 1; i < trajectory_points.size(); ++i) {
    append_polygon(trajectory_points[i - 1], trajectory_points[i]);
  }
}

DebugRiskEvidence BuildDebugRiskEvidence(const RiskEvidence& evidence) {
  DebugRiskEvidence debug_evidence;
  debug_evidence.evidence_id = evidence.evidence_id;
  debug_evidence.evidence_key = evidence.evidence_key;
  debug_evidence.source = evidence.source;
  debug_evidence.severity = evidence.severity;
  debug_evidence.direction = evidence.direction;
  debug_evidence.target_id = evidence.target_id;
  debug_evidence.ttc_sec = evidence.ttc_sec;
  debug_evidence.center_distance_m = evidence.center_distance_m;
  debug_evidence.contour_distance_m = evidence.contour_distance_m;
  debug_evidence.buffered_contour_distance_m =
      evidence.buffered_contour_distance_m;
  debug_evidence.stop_corridor_distance_m =
      evidence.stop_corridor_distance_m;
  debug_evidence.longitudinal_distance_m =
      evidence.longitudinal_distance_m;
  debug_evidence.lateral_distance_m = evidence.lateral_distance_m;
  debug_evidence.time_to_overlap_sec = evidence.time_to_overlap_sec;
  debug_evidence.time_to_min_distance_sec =
      evidence.time_to_min_distance_sec;
  debug_evidence.stop_margin_m = evidence.stop_margin_m;
  debug_evidence.confidence = evidence.confidence;
  debug_evidence.reason = evidence.reason;
  return debug_evidence;
}

DebugControlPermissionDecision BuildDebugControlPermission(
    const ControlPermissionDecision& source) {
  DebugControlPermissionDecision target;
  target.configured_level = ControlPermissionLevelName(source.configured_level);
  target.health_ceiling = ControlPermissionLevelName(source.health_ceiling);
  target.effective_level = ControlPermissionLevelName(source.effective_level);
  target.released_level = ControlPermissionLevelName(source.released_level);
  target.configured_level_value = static_cast<int>(source.configured_level);
  target.health_ceiling_value = static_cast<int>(source.health_ceiling);
  target.effective_level_value = static_cast<int>(source.effective_level);
  target.released_level_value = static_cast<int>(source.released_level);
  target.state_duration_sec = source.state_duration_sec;
  target.recovery_progress_sec = source.recovery_progress_sec;
  target.transition_reason = source.transition_reason;
  for (const auto& blocker : source.longitudinal_blockers) {
    target.longitudinal_blockers.push_back({blocker.code, blocker.reason});
  }
  for (const auto& blocker : source.lateral_blockers) {
    target.lateral_blockers.push_back({blocker.code, blocker.reason});
  }
  return target;
}

DebugAction BuildDebugActionSnapshot(
    const SafetyCoDriverActionSnapshot& source) {
  DebugAction target;
  target.emergency_brake = source.emergency_brake_required;
  target.emergency_steering = source.emergency_steering_required;
  target.decelerate_isvalid = source.decelerate_isvalid;
  target.steering_isvalid = source.steering_isvalid;
  target.decelerate = source.decelerate;
  target.steering = source.steering;
  target.steering_rate = source.steering_rate;
  return target;
}

std::string GuardianStateName(GuardianState state) {
  switch (state) {
    case GuardianState::OBSERVE: return "OBSERVE";
    case GuardianState::WARN: return "WARN";
    case GuardianState::REQUEST_MAIN_FUNCTION: return "REQUEST_MAIN_FUNCTION";
    case GuardianState::CONSTRAIN: return "CONSTRAIN";
    case GuardianState::OVERRIDE: return "OVERRIDE";
    case GuardianState::RECOVER: return "RECOVER";
    case GuardianState::FAILSAFE: return "FAILSAFE";
  }
  return "UNKNOWN";
}

void FillDebugLateralEscapeSide(const LateralEscapeSideDebug& source,
                                DebugLateralEscapeSide* target) {
  if (target == nullptr) {
    return;
  }
  target->candidate_id = source.candidate_id;
  target->direction = source.direction;
  target->selected = source.selected;
  target->evaluated = source.evaluated;
  target->drivable = source.drivable;
  target->valid = source.valid;
  target->lateral_shift_m = source.lateral_shift_m;
  target->obstacle_clearance_m = source.obstacle_clearance_m;
  target->restricted_line_clearance_m = source.restricted_line_clearance_m;
  target->evaluation_count = source.evaluation_count;
  target->swept_polygon_count = source.swept_polygon_count;
  target->lane_segment_count = source.lane_segment_count;
  target->lane_precise_distance_count = source.lane_precise_distance_count;
  target->obstacle_precise_distance_count =
      source.obstacle_precise_distance_count;
  target->swept_polygon_build_ms = source.swept_polygon_build_ms;
  target->lane_check_ms = source.lane_check_ms;
  target->obstacle_clearance_ms = source.obstacle_clearance_ms;
  target->avoidance_path_build_ms = source.avoidance_path_build_ms;
  target->blocked_reason = source.blocked_reason;
  target->avoidance_path.reserve(source.avoidance_path.size());
  for (const auto& point : source.avoidance_path) {
    DebugTrajectoryPoint debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_point.theta = point.theta;
    debug_point.s = point.s;
    debug_point.v = point.v;
    debug_point.relative_time = point.relative_time;
    target->avoidance_path.emplace_back(debug_point);
  }
}

void FillDebugLateralEscape(const Frame& processing_frame,
                            SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }
  const auto& source = processing_frame.safety_codriver_model().lateral_escape_debug;
  auto* target = &debug_frame->lateral_escape;
  target->enabled = source.enabled;
  target->evaluated = source.evaluated;
  target->selected_direction = source.selected_direction;
  target->selected_candidate_id = source.selected_candidate_id;
  target->trajectory_point_count = source.trajectory_point_count;
  target->search_trajectory_point_count = source.search_trajectory_point_count;
  target->obstacle_polygon_count = source.obstacle_polygon_count;
  target->filtered_obstacle_polygon_count =
      source.filtered_obstacle_polygon_count;
  target->lane_line_count = source.lane_line_count;
  target->collect_trajectory_ms = source.collect_trajectory_ms;
  target->build_search_trajectory_ms = source.build_search_trajectory_ms;
  target->collect_obstacles_ms = source.collect_obstacles_ms;
  target->filter_obstacles_ms = source.filter_obstacles_ms;
  target->left_search_ms = source.left_search_ms;
  target->right_search_ms = source.right_search_ms;
  FillDebugLateralEscapeSide(source.left, &target->left);
  FillDebugLateralEscapeSide(source.right, &target->right);
  target->candidates.reserve(source.candidates.size());
  for (const auto& candidate : source.candidates) {
    DebugLateralEscapeSide debug_candidate;
    FillDebugLateralEscapeSide(candidate, &debug_candidate);
    target->candidates.emplace_back(std::move(debug_candidate));
  }
}

void AppendThresholdComparisons(const RiskEvidence& evidence,
                                const SafetyGuardianConfig& config,
                                SafetyGuardianDebugFrame* frame) {
  auto append = [&](const std::string& source, const std::string& metric,
                    double value, double warning, double imminent,
                    double critical, const std::string& unit) {
    DebugThresholdComparison item;
    item.source = source;
    item.target_id = evidence.target_id;
    item.metric = metric;
    item.value = value;
    item.warning = warning;
    item.imminent = imminent;
    item.critical = critical;
    item.unit = unit;
    item.result = RiskSeverityName(evidence.severity);
    frame->threshold_comparisons.emplace_back(std::move(item));
  };
  if (evidence.source == RiskSource::COLLISION) {
    const auto& c = config.prediction_obstacle_collision;
    append("COLLISION", "contour_distance",
           RiskEvidenceOrderingMetric(evidence), c.warning_distance_m,
           c.imminent_distance_m, c.critical_distance_m, "m");
    append("COLLISION", "ttc", evidence.ttc_sec, c.warning_ttc_sec,
           c.imminent_ttc_sec, c.critical_ttc_sec, "s");
  } else if (evidence.source == RiskSource::OCC_COLLISION) {
    const auto& c = config.occ_collision;
    append("OCC_COLLISION", "contour_distance",
           RiskEvidenceOrderingMetric(evidence), c.warning_distance_m,
           c.imminent_distance_m, c.critical_distance_m, "m");
  } else if (evidence.source == RiskSource::PLATOON) {
    const auto& c = config.platoon_safety;
    append("PLATOON", "longitudinal_distance",
           evidence.longitudinal_distance_m, c.warning_distance_m,
           c.imminent_distance_m, c.critical_distance_m, "m");
    append("PLATOON", "ttc", evidence.ttc_sec, c.warning_ttc_sec,
           c.imminent_ttc_sec, c.critical_ttc_sec, "s");
  }
}

const WorldModelObstacle* FindProcessedPredictionObstacle(
    const WorldModel& world_model, uint32_t id) {
  for (const auto& obstacle : world_model.QueryProcessedPredictionObstacles()) {
    if (obstacle.id == id) {
      return &obstacle;
    }
  }
  return nullptr;
}

double PredictionObstacleSpeed(const WorldModelObstacle& obstacle) {
  return std::hypot(obstacle.vx, obstacle.vy);
}

std::string PredictionClassificationReason(
    const WorldModelObstacle& obstacle, double static_speed_threshold_mps) {
  const double speed = PredictionObstacleSpeed(obstacle);
  const double speed_threshold = std::max(0.0, static_speed_threshold_mps);
  if (speed <= speed_threshold) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(2) << "speed " << speed
           << " <= static threshold " << speed_threshold;
    return stream.str();
  }
  if (obstacle.is_static) {
    return "is_static flag from prediction";
  }
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(2) << "speed " << speed
         << " > static threshold " << speed_threshold;
  return stream.str();
}

DebugCollisionInfo BuildDebugCollisionInfo(
    const WorldModelObstacle::CollisionInfo& collision) {
  DebugCollisionInfo debug_collision;
  debug_collision.evaluated = collision.evaluated;
  debug_collision.has_collision = collision.has_collision;
  debug_collision.contact_region =
      CollisionContactRegionToString(collision.contact_region);
  debug_collision.ttc_sec = collision.ttc_sec;
  debug_collision.collision_x = collision.collision_x;
  debug_collision.collision_y = collision.collision_y;
  debug_collision.path_s = collision.path_s;
  debug_collision.contact_body = collision.contact_body;
  return debug_collision;
}

DebugObstacle BuildDebugPredictionObstacle(
    const WorldModelObstacle& obstacle, const WorldModel& world_model,
    const SafetyGuardianConfig& config) {
  DebugObstacle debug_obstacle;
  debug_obstacle.id = obstacle.id;
  debug_obstacle.x = obstacle.x;
  debug_obstacle.y = obstacle.y;
  debug_obstacle.heading = obstacle.heading;
  debug_obstacle.vx = obstacle.vx;
  debug_obstacle.vy = obstacle.vy;
  debug_obstacle.length = obstacle.length;
  debug_obstacle.width = obstacle.width;
  debug_obstacle.tracking_time = obstacle.tracking_time;
  debug_obstacle.fusion_state = obstacle.fusion_state;
  debug_obstacle.is_debug_obstacle = obstacle.is_debug_obstacle;

  const double static_speed_threshold_mps =
      config.prediction_obstacle_processing.static_speed_threshold_mps;
  const WorldModelObstacle* processed =
      FindProcessedPredictionObstacle(world_model, obstacle.id);
  if (processed != nullptr) {
    debug_obstacle.is_static = processed->is_static;
    debug_obstacle.classification =
        processed->is_static ? "static" : "dynamic";
    debug_obstacle.used_by_freespace = processed->is_static;
    debug_obstacle.used_by_lateral_escape = true;
    debug_obstacle.classification_reason = PredictionClassificationReason(
        *processed, static_speed_threshold_mps);
    debug_obstacle.collision_info =
        BuildDebugCollisionInfo(processed->collision_info);
  } else {
    debug_obstacle.is_static = obstacle.is_static;
    debug_obstacle.classification = "invalid_geometry";
    debug_obstacle.classification_reason =
        "filtered by PredictionObstacleProcessTask: invalid dimensions";
    debug_obstacle.collision_info =
        BuildDebugCollisionInfo(obstacle.collision_info);
  }

  const auto& trajectories_source =
      processed != nullptr ? processed->prediction_trajectories
                           : obstacle.prediction_trajectories;
  debug_obstacle.prediction_trajectories.reserve(trajectories_source.size());
  for (const auto& trajectory : trajectories_source) {
    DebugObstacle::PredictionTrajectory debug_trajectory;
    debug_trajectory.maneuver_type = trajectory.maneuver_type;
    debug_trajectory.probability = trajectory.probability;
    debug_trajectory.points.reserve(trajectory.points.size());
    for (const auto& point : trajectory.points) {
      DebugObstacle::PredictionTrajectoryPoint debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_point.theta = point.theta;
      debug_point.v = point.v;
      debug_point.relative_time = point.relative_time;
      debug_trajectory.points.emplace_back(debug_point);
    }
    if (!debug_trajectory.points.empty()) {
      debug_obstacle.prediction_trajectories.emplace_back(debug_trajectory);
    }
  }

  if (obstacle.length > 1.0e-3 && obstacle.width > 1.0e-3 &&
      geometry::IsFinite(obstacle.length) &&
      geometry::IsFinite(obstacle.width)) {
    geometry::Point2D obstacle_center;
    obstacle_center.x = obstacle.x;
    obstacle_center.y = obstacle.y;
    debug_obstacle.polygon = ToDebugPoints(geometry::BuildOrientedBox(
        obstacle_center, obstacle.heading, obstacle.length * 0.5,
        obstacle.width * 0.5));
  }
  return debug_obstacle;
}

DebugWorldModelStats BuildDebugWorldModelStats(const Frame& frame) {
  DebugWorldModelStats stats;
  const auto& world_model = frame.world_model();
  const auto& primary_driver = frame.primary_driver_model();
  stats.valid = world_model.valid;
  stats.invalid_reason = world_model.invalid_reason;
  stats.planning_trajectory_point_count =
      primary_driver.planning.trajectory.size();
  stats.control_adjusted_planning_trajectory_point_count =
      primary_driver.control_adjusted_planning_trajectory.size();
  stats.prediction_obstacle_count = world_model.prediction_obstacles.size();
  stats.processed_prediction_obstacle_count =
      world_model.processed_prediction_obstacles.size();
  stats.static_prediction_obstacle_count = 0;
  stats.dynamic_prediction_obstacle_count = 0;
  for (const auto& obstacle : world_model.processed_prediction_obstacles) {
    if (obstacle.is_static) {
      ++stats.static_prediction_obstacle_count;
    } else {
      ++stats.dynamic_prediction_obstacle_count;
    }
  }
  stats.occ_polygon_count = world_model.occ_polygons.size();
  stats.processed_occ_polygon_count =
      world_model.processed_occ_polygons.size();
  stats.static_occ_polygon_count = 0;
  stats.dynamic_occ_polygon_count = 0;
  for (const auto& polygon : world_model.processed_occ_polygons) {
    if (polygon.is_static) {
      ++stats.static_occ_polygon_count;
    } else {
      ++stats.dynamic_occ_polygon_count;
    }
  }
  const auto& freespace = world_model.freespace;
  stats.freespace_valid = freespace.valid;
  stats.freespace_invalid_reason = freespace.invalid_reason;
  stats.freespace_sample_count = freespace.samples.size();
  stats.freespace_static_obstacle_count = freespace.static_obstacle_count;
  stats.freespace_center_corridor_blocked =
      freespace.center_corridor_blocked;
  stats.freespace_nearest_center_blocked_s =
      freespace.nearest_center_blocked_s;
  const auto& lateral_escape = frame.safety_codriver_model().lateral_escape_debug;
  stats.lateral_escape_obstacle_polygon_count =
      lateral_escape.obstacle_polygon_count;
  stats.lateral_escape_filtered_obstacle_polygon_count =
      lateral_escape.filtered_obstacle_polygon_count;
  return stats;
}

SafetyGuardianDebugFrame BuildDebugFrame(std::size_t row_index,
                                         const Frame& processing_frame,
                                         const SafetyGuardianConfig& config,
                                         const GuardianOutput& output) {
  SafetyGuardianDebugFrame frame;
  frame.frame_index = row_index + 1;
  frame.timestamp_sec = processing_frame.timestamp_sec();

  const auto& world_model = processing_frame.world_model();
  const auto& primary_driver = processing_frame.primary_driver_model();
  frame.world_model = BuildDebugWorldModelStats(processing_frame);
  const auto& ego_model = processing_frame.ego_model();
  const auto& ego_state = ego_model.State();
  frame.ego.valid = ego_model.HasState();
  frame.ego.x = ego_state.x;
  frame.ego.y = ego_state.y;
  frame.ego.heading = ego_state.heading;
  frame.ego.speed_mps = ego_model.SpeedMpsOr(ego_state.speed_mps);
  geometry::Point2D ego_center;
  ego_center.x = frame.ego.x;
  ego_center.y = frame.ego.y;
  frame.ego.polygon = ToDebugPoints(
      geometry::BuildVehicleBoxFromReference(
          ego_center, frame.ego.heading,
          config.prediction_obstacle_collision.ego_front_offset_m,
          config.prediction_obstacle_collision.ego_rear_offset_m,
          config.prediction_obstacle_collision.ego_half_width_m));

  frame.planning_trajectory.reserve(
      primary_driver.planning.trajectory.size());
  for (const auto& point : primary_driver.planning.trajectory) {
    DebugTrajectoryPoint debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_point.theta = point.theta;
    debug_point.s = point.s;
    debug_point.v = point.v;
    debug_point.relative_time = point.relative_time;
    frame.planning_trajectory.emplace_back(debug_point);
  }
  frame.control_adjusted_planning_trajectory.reserve(
      primary_driver.control_adjusted_planning_trajectory.size());
  for (const auto& point : primary_driver.control_adjusted_planning_trajectory) {
    DebugTrajectoryPoint debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_point.theta = point.theta;
    debug_point.s = point.s;
    debug_point.v = point.v;
    debug_point.relative_time = point.relative_time;
    frame.control_adjusted_planning_trajectory.emplace_back(debug_point);
  }
  const auto& predicted_path = ego_model.PredictedTrajectory();
  frame.ego_predicted_trajectory.source =
      EgoPredictedTrajectorySourceToString(predicted_path.source);
  frame.ego_predicted_trajectory.path_valid = predicted_path.path_valid;
  frame.ego_predicted_trajectory.path_points.reserve(
      predicted_path.path_points.size());
  for (const auto& point : predicted_path.path_points) {
    DebugEgoPredictedPathPoint debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_point.theta = point.theta;
    debug_point.kappa = point.kappa;
    debug_point.s = point.s;
    debug_point.theta_sub_valid = point.theta_sub_valid;
    debug_point.theta_sub = point.theta_sub;
    frame.ego_predicted_trajectory.path_points.emplace_back(debug_point);
  }
  frame.ego_predicted_trajectory.trajectory_valid =
      predicted_path.trajectory_valid;
  frame.ego_predicted_trajectory.sample_dt_sec = predicted_path.sample_dt_sec;
  frame.ego_predicted_trajectory.horizon_sec = predicted_path.horizon_sec;
  frame.ego_predicted_trajectory.coarse_window_sec =
      predicted_path.coarse_window_sec;
  frame.ego_predicted_trajectory.trajectory_samples.reserve(predicted_path.trajectory_samples.size());
  for (const auto& sample : predicted_path.trajectory_samples) {
    DebugEgoPredictedTrajectorySample debug_sample;
    debug_sample.relative_time = sample.relative_time;
    debug_sample.path_s = sample.path_s;
    debug_sample.x = sample.x;
    debug_sample.y = sample.y;
    debug_sample.theta = sample.theta;
    debug_sample.kappa = sample.kappa;
    debug_sample.v = sample.v;
    debug_sample.a = sample.a;
    for (const auto& point : sample.tractor_polygon) {
      DebugPoint2D debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_sample.tractor_polygon.emplace_back(debug_point);
    }
    debug_sample.trailer_valid = sample.trailer_valid;
    for (const auto& point : sample.trailer_polygon) {
      DebugPoint2D debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_sample.trailer_polygon.emplace_back(debug_point);
    }
    debug_sample.coarse_envelope_valid = sample.coarse_envelope_valid;
    debug_sample.coarse_window_t_begin = sample.coarse_window_t_begin;
    debug_sample.coarse_window_t_end = sample.coarse_window_t_end;
    for (const auto& point : sample.tractor_coarse_envelope) {
      DebugPoint2D debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_sample.tractor_coarse_envelope.emplace_back(debug_point);
    }
    for (const auto& point : sample.trailer_coarse_envelope) {
      DebugPoint2D debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_sample.trailer_coarse_envelope.emplace_back(debug_point);
    }
    frame.ego_predicted_trajectory.trajectory_samples.emplace_back(
        std::move(debug_sample));
  }
  frame.prediction_obstacles.reserve(world_model.prediction_obstacles.size());
  for (const auto& obstacle : world_model.prediction_obstacles) {
    frame.prediction_obstacles.emplace_back(
        BuildDebugPredictionObstacle(obstacle, world_model, config));
  }
  if (!frame.prediction_obstacles.empty()) {
    const auto& obstacle = frame.prediction_obstacles.front();
    DebugPlatoonObject object;
    object.id = std::to_string(obstacle.id);
    object.role = "TARGET_LEAD";
    object.source = "offline_replay_prediction_obstacle";
    object.valid = true;
    object.x = obstacle.x;
    object.y = obstacle.y;
    object.heading = obstacle.heading;
    object.speed_mps = std::hypot(obstacle.vx, obstacle.vy);
    object.polygon = obstacle.polygon;
    frame.platoon_objects.emplace_back(object);
  }

  const auto build_debug_occ_polygon =
      [](const WorldModelOccPolygon& polygon) {
    DebugOccPolygon debug_polygon;
    debug_polygon.id = polygon.id;
    debug_polygon.has_id = polygon.has_id;
    debug_polygon.vx = polygon.vx;
    debug_polygon.vy = polygon.vy;
    debug_polygon.has_velocity = polygon.has_velocity;
    debug_polygon.is_static = polygon.is_static;
    debug_polygon.type = polygon.type;
    debug_polygon.sub_type = polygon.sub_type;
    debug_polygon.tracking_time = polygon.tracking_time;
    debug_polygon.platoon_veh_order = polygon.platoon_veh_order;
    debug_polygon.source = polygon.source;
    debug_polygon.collision_info =
        BuildDebugCollisionInfo(polygon.collision_info);
    debug_polygon.points.reserve(polygon.points.size());
    for (const auto& point : polygon.points) {
      DebugPoint2D debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_polygon.points.emplace_back(debug_point);
    }
    return debug_polygon;
  };

  frame.occ_polygons.reserve(world_model.occ_polygons.size());
  for (std::size_t index = 0; index < world_model.occ_polygons.size();
       ++index) {
    DebugOccPolygon debug_polygon =
        build_debug_occ_polygon(world_model.occ_polygons[index]);
    for (const auto& processed : world_model.processed_occ_polygons) {
      if (processed.has_occ_source_index &&
          static_cast<std::size_t>(processed.occ_source_index) == index) {
        debug_polygon.collision_info =
            BuildDebugCollisionInfo(processed.collision_info);
        break;
      }
    }
    frame.occ_polygons.emplace_back(std::move(debug_polygon));
  }

  frame.processed_occ_polygons.reserve(
      world_model.processed_occ_polygons.size());
  for (const auto& polygon : world_model.processed_occ_polygons) {
    frame.processed_occ_polygons.emplace_back(
        build_debug_occ_polygon(polygon));
  }

  const auto predicted_geometry =
      ego_model.PredictedTrajectory().PathPointsAsTrajectory();
  const auto& debug_ego_trajectory =
      ego_model.HasPathGeometry() ? predicted_geometry
                                         : primary_driver.QueryPlanningTrajectory();
  AppendSweptPolygonsForConfig(
      debug_ego_trajectory, "COLLISION",
      "prediction collision swept area",
      config.prediction_obstacle_collision.max_consider_distance_m,
      config.prediction_obstacle_collision.ego_front_offset_m,
      config.prediction_obstacle_collision.ego_rear_offset_m,
      config.prediction_obstacle_collision.ego_half_width_m,
      config.prediction_obstacle_collision.lateral_buffer_m, &frame);
  AppendSweptPolygonsForConfig(
      debug_ego_trajectory, "OCC_COLLISION",
      "occ collision swept area", config.occ_collision.max_consider_path_s_m,
      config.occ_collision.ego_front_offset_m,
      config.occ_collision.ego_rear_offset_m,
      config.occ_collision.ego_half_width_m,
      config.occ_collision.lateral_buffer_m, &frame);
  frame.risk_evidences.reserve(
      processing_frame.safety_codriver_model().risk_ledger.evidences().size());
  for (const auto& evidence : processing_frame.safety_codriver_model().risk_ledger.evidences()) {
    frame.risk_evidences.emplace_back(BuildDebugRiskEvidence(evidence));
    AppendThresholdComparisons(evidence, config, &frame);
    if (evidence.source == RiskSource::OCC_COLLISION) {
      continue;
    }
    DebugPoint2D trigger_point;
    bool has_trigger = false;
    const uint32_t target_id =
        static_cast<uint32_t>(std::strtoul(evidence.target_id.c_str(), nullptr, 10));
    for (const auto& obstacle : frame.prediction_obstacles) {
      if (!evidence.target_id.empty() && obstacle.id == target_id) {
        trigger_point.x = obstacle.x;
        trigger_point.y = obstacle.y;
        has_trigger = true;
      }
    }
    if (has_trigger) {
      DebugRiskTrigger trigger;
      trigger.source = RiskSourceName(evidence.source);
      trigger.severity = RiskSeverityName(evidence.severity);
      trigger.target_id = evidence.target_id;
      std::ostringstream label;
      label << RiskSourceName(evidence.source) << " "
            << RiskSeverityName(evidence.severity);
      trigger.label = label.str();
      trigger.x = trigger_point.x;
      trigger.y = trigger_point.y;
      frame.risk_triggers.emplace_back(trigger);
    }
  }
  frame.collision_events = processing_frame.collision_event_debug().events;

  frame.risk_severity = output.risk_severity;
  frame.risk_source = output.risk_source;
  frame.reason = output.reason;
  frame.primary_risk_evidence_id = output.primary_risk_evidence_id;
  frame.controlling_evidence_id = output.controlling_evidence_id;
  frame.selected_trajectory_id = output.selected_trajectory_id;
  frame.action.emergency_brake = output.emergency_brake_required;
  frame.action.emergency_steering = output.emergency_steering_required;
  frame.action.decelerate_isvalid = output.decelerate_isvalid;
  frame.action.steering_isvalid = output.steering_isvalid;
  frame.action.decelerate = output.decelerate;
  frame.action.steering = output.steering;
  frame.action.steering_rate = output.steering_rate;
  frame.selected_trajectory =
      processing_frame.safety_codriver_model().action_workspace.selected_trajectory();
  frame.trajectory_tracking_control =
      processing_frame.safety_codriver_model().trajectory_tracking_control;
  const auto& health = processing_frame.input_health();
  frame.input_health.required_inputs_ready = health.required_inputs_ready;
  frame.input_health.allow_control_release = health.allow_control_release;
  frame.input_health.observation_ready = health.observation_ready;
  frame.input_health.longitudinal_ready = health.longitudinal_ready;
  frame.input_health.lateral_ready = health.lateral_ready;
  frame.input_health.reason = health.reason;
  for (const auto& blocker : health.observation_blockers) {
    frame.input_health.observation_blockers.push_back(
        {blocker.code, blocker.reason});
  }
  for (const auto& blocker : health.longitudinal_blockers) {
    frame.input_health.longitudinal_blockers.push_back(
        {blocker.code, blocker.reason});
  }
  for (const auto& blocker : health.lateral_blockers) {
    frame.input_health.lateral_blockers.push_back(
        {blocker.code, blocker.reason});
  }
  const auto& codriver = processing_frame.safety_codriver_model();
  frame.safety_codriver.timestamp_sec = processing_frame.timestamp_sec();
  frame.safety_codriver.guardian_state =
      GuardianStateName(codriver.guardian_state);
  frame.safety_codriver.control_permission =
      BuildDebugControlPermission(codriver.control_permission);
  frame.safety_codriver.risk_evidence_count =
      codriver.risk_ledger.evidences().size();
  const auto* highest_risk = codriver.risk_ledger.HighestSeverityEvidence();
  frame.safety_codriver.has_highest_risk = highest_risk != nullptr;
  if (highest_risk != nullptr) {
    frame.safety_codriver.highest_risk =
        BuildDebugRiskEvidence(*highest_risk);
  }
  frame.safety_codriver.selected_trajectory_id = output.selected_trajectory_id;
  frame.safety_codriver.action_snapshot =
      BuildDebugActionSnapshot(codriver.action_snapshot);
  frame.safety_codriver.final_output_snapshot =
      BuildDebugActionSnapshot(codriver.final_output_snapshot);
  frame.safety_codriver.final_output_released =
      codriver.final_output_released;
  frame.safety_codriver.output_guard_applied = codriver.output_guard_applied;
  frame.safety_codriver.reason = codriver.reason;
  FillDebugLateralEscape(processing_frame, &frame);
  frame.task_trace = processing_frame.task_trace_debug();
  const auto& limits = ego_model.CapabilityLimitsOr(
      processing_frame.ego_model().capability_limits);
  auto& capability_debug = frame.capability_limits_decision;
  capability_debug.valid = limits.valid;
  const auto& selected =
      processing_frame.safety_codriver_model().action_workspace.selected_trajectory();
  const bool action_requested = selected.valid &&
      selected.type != ResponseTrajectoryType::WARNING;
  const bool lateral_requested =
      selected.type == ResponseTrajectoryType::LATERAL_LEFT ||
      selected.type == ResponseTrajectoryType::LATERAL_RIGHT;
  const auto& tracking = processing_frame.safety_codriver_model().trajectory_tracking_control;
  capability_debug.decelerate_requested = action_requested;
  capability_debug.steering_requested =
      lateral_requested && tracking.tracking_valid;
  capability_debug.requested_decelerate = action_requested
      ? -selected.deceleration_mps2
      : 0.0;
  if (lateral_requested && !tracking.tracking_valid) {
    capability_debug.requested_decelerate =
        -processing_frame.safety_codriver_model().action_workspace.search_space()
             .deceleration_max_mps2;
  }
  capability_debug.final_decelerate = output.decelerate;
  capability_debug.min_allowed_decelerate = limits.min_allowed_decelerate_mps2;
  capability_debug.max_allowed_decelerate = limits.max_allowed_decelerate_mps2;
  capability_debug.decelerate_clamped = output.decelerate_isvalid &&
      std::fabs(capability_debug.requested_decelerate - output.decelerate) >
          1.0e-6;
  capability_debug.requested_steering =
      capability_debug.steering_requested
          ? tracking.limited_steering_deg
          : 0.0;
  capability_debug.final_steering = output.steering;
  capability_debug.max_abs_steering = limits.max_abs_steering_deg;
  capability_debug.steering_clamped = output.steering_isvalid &&
      std::fabs(capability_debug.requested_steering - output.steering) >
          1.0e-6;
  capability_debug.requested_steering_rate =
      capability_debug.steering_requested
          ? tracking.steering_rate_degps
          : 0.0;
  capability_debug.final_steering_rate = output.steering_rate;
  capability_debug.max_abs_steering_rate = limits.max_abs_steering_rate_degps;
  capability_debug.steering_rate_clamped = output.steering_isvalid &&
      std::fabs(capability_debug.requested_steering_rate -
                output.steering_rate) > 1.0e-6;
  return frame;
}

std::string RiskSeverityName(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::WARNING:
      return "WARNING";
    case RiskSeverity::IMMINENT:
      return "IMMINENT";
    case RiskSeverity::CRITICAL:
      return "CRITICAL";
    case RiskSeverity::NONE:
    default:
      return "NONE";
  }
}

std::string RiskSourceName(RiskSource source) {
  switch (source) {
    case RiskSource::COLLISION:
      return "COLLISION";
    case RiskSource::OCC_COLLISION:
      return "OCC_COLLISION";
    case RiskSource::INPUT_HEALTH:
      return "INPUT_HEALTH";
    case RiskSource::PLANNING_TRAJECTORY:
      return "PLANNING_TRAJECTORY";
    case RiskSource::WORLD_MODEL:
      return "WORLD_MODEL";
    case RiskSource::MAIN_FUNCTION:
      return "MAIN_FUNCTION";
    case RiskSource::DYNAMICS:
      return "DYNAMICS";
    case RiskSource::PLATOON:
      return "PLATOON";
    case RiskSource::NONE:
    default:
      return "NONE";
  }
}

bool ParseArgs(int argc, char** argv, ReplayOptions* options) {
  if (options == nullptr) {
    return false;
  }
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--input" && i + 1 < argc) {
      options->input_file = argv[++i];
    } else if (arg == "--config" && i + 1 < argc) {
      options->config_file = argv[++i];
    } else if (arg == "--debug_jsonl" && i + 1 < argc) {
      options->debug_jsonl_file = argv[++i];
    } else if (arg == "--planning_horizon_m" && i + 1 < argc) {
      ParseDouble(argv[++i], &options->planning_horizon_m);
    } else if (arg == "--planning_step_m" && i + 1 < argc) {
      ParseDouble(argv[++i], &options->planning_step_m);
    } else if (arg == "--help") {
      return false;
    } else {
      std::cerr << "unknown argument: " << arg << std::endl;
      return false;
    }
  }
  return !options->input_file.empty();
}

void PrintUsage(const char* program) {
  std::cerr << "usage: " << program
            << " --input replay.csv [--config safety_guardian.conf]"
            << " [--debug_jsonl debug_frame.jsonl]"
            << " [--planning_horizon_m 80] [--planning_step_m 2]"
            << std::endl;
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main(int argc, char** argv) {
  using namespace deepway::safety_guardian;

  ReplayOptions options;
  if (!ParseArgs(argc, argv, &options)) {
    PrintUsage(argv[0]);
    return 1;
  }

  CsvTable table;
  if (!LoadCsv(options.input_file, &table)) {
    return 1;
  }

  SafetyGuardianConfig config;
  std::string config_error;
  if (!LoadSafetyGuardianConfig(options.config_file, &config, &config_error)) {
    std::cerr << "failed to load SafetyGuardian config: " << config_error
              << std::endl;
    return 1;
  }

  SafetyGuardian guardian;
  if (!guardian.Init(options.config_file)) {
    std::cerr << "SafetyGuardian init failed." << std::endl;
    return 1;
  }

  std::ofstream debug_jsonl;
  if (!options.debug_jsonl_file.empty()) {
    debug_jsonl.open(options.debug_jsonl_file);
    if (!debug_jsonl.is_open()) {
      std::cerr << "failed to open debug jsonl: " << options.debug_jsonl_file
                << std::endl;
      return 1;
    }
  }

  std::cout << "row,risk_severity,risk_source,emergency_brake,"
               "decelerate_isvalid,decelerate,emergency_steering,"
               "steering_isvalid,steering,steering_rate,reason"
            << std::endl;
  for (std::size_t i = 0; i < table.rows.size(); ++i) {
    const InputSnapshot input =
        BuildInputSnapshot(table, table.rows[i], options);
    GuardianOutput output;
    if (!guardian.Process(input, &output)) {
      std::cerr << "SafetyGuardian process failed at row " << i + 1
                << std::endl;
      return 1;
    }
    if (debug_jsonl.is_open()) {
      if (!guardian.has_last_frame()) {
        std::cerr << "SafetyGuardian has no frame after row " << i + 1
                  << std::endl;
        return 1;
      }
      WriteDebugFrameJsonl(
          BuildDebugFrame(i, guardian.last_frame(), config, output),
          &debug_jsonl);
    }
    std::cout << (i + 1) << "," << RiskSeverityName(output.risk_severity)
              << "," << RiskSourceName(output.risk_source) << ","
              << (output.emergency_brake_required ? 1 : 0) << ","
              << (output.decelerate_isvalid ? 1 : 0) << ","
              << std::fixed << std::setprecision(3) << output.decelerate
              << "," << (output.emergency_steering_required ? 1 : 0)
              << "," << (output.steering_isvalid ? 1 : 0) << ","
              << output.steering << "," << output.steering_rate << ",\""
              << output.reason << "\"" << std::endl;
  }
  return 0;
}
