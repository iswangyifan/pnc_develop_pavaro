/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <chrono>
#include <cmath>
#include <limits>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

#include "common/input/debug_lead_offset.h"
#include "common/guardian/guardian_output.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/input/hnp_status.h"
#include "common/input/input_snapshot.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/lon_brake_decel.h"
#include "common/config/safety_guardian_config_loader.h"
#include "common/world/prediction_obstacle_utils.h"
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
std::string RiskTypeName(RiskType type);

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
  input.cycle_timestamp_sec = now_sec;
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

DebugRiskEvidence BuildDebugRiskEvidence(const RiskEvidence& evidence) {
  DebugRiskEvidence debug_evidence;
  debug_evidence.evidence_id = evidence.evidence_id;
  debug_evidence.evidence_key = evidence.evidence_key;
  debug_evidence.type = evidence.type;
  debug_evidence.severity = evidence.severity;
  debug_evidence.reason = evidence.reason;
  debug_evidence.upgraded_by_observer_emergency =
      evidence.upgraded_by_observer_emergency;

  debug_evidence.suggested_action.lateral_not_action =
      evidence.suggested_action.lateral_not_action;
  debug_evidence.suggested_action.lon_not_action =
      evidence.suggested_action.lon_not_action;
  if (evidence.suggested_action.min_lateral_offset_m.has_value()) {
    debug_evidence.suggested_action.has_min_lateral_offset_m = true;
    debug_evidence.suggested_action.min_lateral_offset_m =
        *evidence.suggested_action.min_lateral_offset_m;
  }
  if (evidence.suggested_action.target_deceleration_mps2.has_value()) {
    debug_evidence.suggested_action.has_target_deceleration_mps2 = true;
    debug_evidence.suggested_action.target_deceleration_mps2 =
        *evidence.suggested_action.target_deceleration_mps2;
  }

  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    debug_evidence.details.kind = "ObstacleCollisionDetails";
    debug_evidence.details.obstacle_id = collision->obstacle_id;
    debug_evidence.details.target_id = collision->target_id;
    debug_evidence.details.obstacle_type = collision->obstacle_type;
    debug_evidence.details.direction = collision->direction;
    debug_evidence.details.ttc_sec = collision->ttc_sec;
    debug_evidence.details.time_to_overlap_sec = collision->time_to_overlap_sec;
    debug_evidence.details.longitudinal_distance_m =
        collision->longitudinal_distance_m;
    debug_evidence.details.lateral_distance_m = collision->lateral_distance_m;
    debug_evidence.details.center_distance_m = collision->center_distance_m;
    debug_evidence.details.d_rss_m = collision->d_rss_m;
    debug_evidence.details.req_decel_mps2 = collision->req_decel_mps2;
    debug_evidence.details.confidence = collision->confidence;
    debug_evidence.details.capped = collision->capped;
    debug_evidence.details.cap_reason = collision->cap_reason;
    debug_evidence.details.gate = collision->gate;
    debug_evidence.details.contact = collision->contact;
    debug_evidence.details.gap_m = collision->gap_m;
    debug_evidence.details.has_opening_exempt = collision->has_opening_exempt;
    debug_evidence.details.opening_exempt = collision->opening_exempt;
    debug_evidence.details.has_grade_arms = collision->has_grade_arms;
    debug_evidence.details.ttc_hit = collision->ttc_hit;
    debug_evidence.details.gap_hit = collision->gap_hit;
    debug_evidence.details.decel_hit = collision->decel_hit;
  } else if (const auto* near =
                 std::get_if<ObstacleNearDetails>(&evidence.details)) {
    debug_evidence.details.kind = "ObstacleNearDetails";
    debug_evidence.details.obstacle_id = near->obstacle_id;
    debug_evidence.details.target_id = near->target_id;
    debug_evidence.details.obstacle_type = near->obstacle_type;
    debug_evidence.details.hit_left = near->hit_left;
    debug_evidence.details.hit_right = near->hit_right;
    debug_evidence.details.gap_m = near->gap_m;
    debug_evidence.details.ttc_lat_sec = near->ttc_lat_sec;
    debug_evidence.details.ttc_coll_sec = near->ttc_coll_sec;
    debug_evidence.details.v_close_mps = near->v_close_mps;
    debug_evidence.details.gate = near->gate;
    debug_evidence.details.contact = near->contact;
    debug_evidence.details.body_gap_m = near->body_gap_m;
    debug_evidence.details.has_cutout = near->has_cutout;
    debug_evidence.details.cutout = near->cutout;
    debug_evidence.details.imm_rear_mode = near->imm_rear_mode;
    debug_evidence.details.lon_departing = near->lon_departing;
    debug_evidence.details.has_lon_gap_rate = near->has_lon_gap_rate;
    debug_evidence.details.lon_gap_rate_mps = near->lon_gap_rate_mps;
    debug_evidence.details.has_behind_imm_rear = near->has_behind_imm_rear;
    debug_evidence.details.behind_imm_rear = near->behind_imm_rear;
    debug_evidence.details.capped = near->capped;
    debug_evidence.details.cap_reason = near->cap_reason;
    debug_evidence.details.confidence = near->confidence;
    debug_evidence.details.direction =
        DirectionFromSides(near->hit_left, near->hit_right);
    debug_evidence.details.ttc_sec = near->ttc_lat_sec;
  } else if (const auto* planning =
                 std::get_if<EgoPlanningDetails>(&evidence.details)) {
    debug_evidence.details.kind = "EgoPlanningDetails";
    debug_evidence.details.side = planning->side;
    debug_evidence.details.metric_name = planning->metric_name;
    debug_evidence.details.metric_value = planning->metric_value;
    debug_evidence.details.metric_unit = planning->metric_unit;
    debug_evidence.details.duration_sec = planning->duration_sec;
    debug_evidence.details.oscillation_count = planning->oscillation_count;
  } else if (const auto* dynamics =
                 std::get_if<EgoDynamicsDetails>(&evidence.details)) {
    debug_evidence.details.kind = "EgoDynamicsDetails";
    debug_evidence.details.metric_name = dynamics->metric_name;
    debug_evidence.details.metric_value = dynamics->metric_value;
    debug_evidence.details.metric_unit = dynamics->metric_unit;
    debug_evidence.details.duration_sec = dynamics->duration_sec;
  } else {
    debug_evidence.details.kind = "Unknown";
  }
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
  target->avoidance_state = source.avoidance_state;
  target->avoidance_mode = source.avoidance_mode;
  target->avoidance_reason = source.avoidance_reason;
  target->planning_clear_exit_count = source.planning_clear_exit_count;
  target->enabled = source.enabled;
  target->evaluated = source.evaluated;
  target->selected_direction = source.selected_direction;
  target->selected_candidate_id = source.selected_candidate_id;
  target->current_target_valid = source.current_target_valid;
  target->sticky_target_l_m = source.sticky_target_l_m;
  target->current_target_l_m = source.current_target_l_m;
  target->current_target_dl_m = source.current_target_dl_m;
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

std::string PredictionClassificationReason(const WorldModelObstacle& obstacle,
                                           double static_speed_threshold_mps) {
  if (obstacle.legacy_is_static) {
    return "static: legacy logic refreshes target state";
  }
  if (obstacle.history_is_static) {
    return "static: retained target state; last confirmation=" +
           obstacle.history_motion_state_source;
  }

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
  debug_collision.decision_stage = collision.decision_stage;
  debug_collision.trajectory_source =
      EgoCollisionTrajectorySourceToString(collision.trajectory_source);
  return debug_collision;
}

DebugObstacleRegion BuildDebugObstacleRegion(
    const WorldModelObstacle::Region& region) {
  DebugObstacleRegion debug_region;
  debug_region.front_driving_area = region.front_driving_area;
  debug_region.front_blind_area = region.front_blind_area;
  debug_region.ego_body_area = region.ego_body_area;
  debug_region.ego_rear_area = region.ego_rear_area;
  debug_region.ego_left_area = region.ego_left_area;
  debug_region.ego_right_area = region.ego_right_area;
  debug_region.ego_left_high_risk_area = region.ego_left_high_risk_area;
  debug_region.ego_right_high_risk_area = region.ego_right_high_risk_area;
  debug_region.left_crossing_area = region.left_crossing_area;
  debug_region.right_crossing_area = region.right_crossing_area;
  return debug_region;
}

DebugObstacle BuildDebugPredictionObstacle(
    const WorldModelObstacle& obstacle, const WorldModel& world_model,
    const SafetyGuardianConfig& config, const EgoState& ego,
    bool defer_lead_message_source) {
  DebugObstacle debug_obstacle;
  debug_obstacle.id = obstacle.id;
  debug_obstacle.x = obstacle.x;
  debug_obstacle.y = obstacle.y;
  debug_obstacle.heading = obstacle.heading;
  const WorldModelObstacle* processed =
      FindProcessedPredictionObstacle(world_model, obstacle.id);
  const WorldModelObstacle& kinematics =
      processed != nullptr ? *processed : obstacle;
  if (processed != nullptr) {
    ComputeForwardRequiredDecelMps2(
        *processed, ego, config.ego_geometry.ego_front_offset_m,
        &debug_obstacle.req_decel_mps2, &config.lon_brake.safety_dist_speed_kph,
        &config.lon_brake.safety_dist_m, config.lon_brake.decel_gain,
        config.lon_brake.response_time_sec,
        config.lon_brake.response_decel_credit_cap_mps2);
  }
  debug_obstacle.vx = kinematics.vx;
  debug_obstacle.vy = kinematics.vy;
  debug_obstacle.native_vx = kinematics.native_vx;
  debug_obstacle.native_vy = kinematics.native_vy;
  debug_obstacle.kalman_vx = kinematics.kalman_vx;
  debug_obstacle.kalman_vy = kinematics.kalman_vy;
  debug_obstacle.fitted_heading = kinematics.fitted_heading;
  debug_obstacle.tangential_accel_mps2 = kinematics.speed_accel_filter.valid
      ? kinematics.speed_accel_filter.accel_mps2
      : std::numeric_limits<double>::quiet_NaN();
  debug_obstacle.has_fitted_direction = kinematics.has_fitted_direction;
  debug_obstacle.direction_source = kinematics.direction_source;
  debug_obstacle.history_timestamp_sec = kinematics.history_timestamp_sec;
  debug_obstacle.history_span_sec = kinematics.history_span_sec;
  debug_obstacle.history_motion_valid = kinematics.history_motion_valid;
  debug_obstacle.history_dimensions_stable =
      kinematics.history_dimensions_stable;
  debug_obstacle.history_speed_mps = kinematics.history_speed_mps;
  debug_obstacle.history_displacement_m = kinematics.history_displacement_m;
  debug_obstacle.history_fit_residual_m = kinematics.history_fit_residual_m;
  debug_obstacle.history_motion_state = kinematics.history_motion_state;
  debug_obstacle.history_motion_state_source =
      kinematics.history_motion_state_source;
  debug_obstacle.history_is_static = kinematics.history_is_static;
  debug_obstacle.legacy_is_static = kinematics.legacy_is_static;

  debug_obstacle.history_ego_frame.reserve(kinematics.history_ego_frame.size());
  for (const auto& point : kinematics.history_ego_frame) {
    DebugPoint2D debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_obstacle.history_ego_frame.emplace_back(debug_point);
  }
  debug_obstacle.has_acceleration = kinematics.has_acceleration;
  debug_obstacle.ax = kinematics.ax;
  debug_obstacle.ay = kinematics.ay;
  debug_obstacle.accel_x_rel = kinematics.accel_x_rel;
  debug_obstacle.accel_y_rel = kinematics.accel_y_rel;
  debug_obstacle.has_raw_kinematics = true;
  debug_obstacle.raw_vx = obstacle.vx;
  debug_obstacle.raw_vy = obstacle.vy;
  debug_obstacle.raw_has_acceleration = obstacle.has_acceleration;
  debug_obstacle.raw_ax = obstacle.ax;
  debug_obstacle.raw_ay = obstacle.ay;
  const auto& sl =
      processed != nullptr ? processed->sl_coordinate : obstacle.sl_coordinate;
  debug_obstacle.s = sl.SL_s;
  debug_obstacle.l = sl.SL_l;
  debug_obstacle.s_dot = sl.SL_s_dot;
  debug_obstacle.l_dot = sl.SL_l_dot;
  debug_obstacle.length = obstacle.length;
  debug_obstacle.width = obstacle.width;
  debug_obstacle.tracking_times = obstacle.tracking_times;
  debug_obstacle.fusion_state = obstacle.fusion_state;
  debug_obstacle.message_source = obstacle.message_source;
  debug_obstacle.is_debug_obstacle = obstacle.is_debug_obstacle;
  debug_obstacle.is_in_ego_lane =
      processed != nullptr && processed->is_in_ego_lane;

  const double static_speed_threshold_mps =
      config.prediction_obstacle_processing.static_speed_threshold_mps;
  if (processed != nullptr) {
    debug_obstacle.is_static = processed->is_static;
    debug_obstacle.used_by_freespace = processed->is_static;
    debug_obstacle.used_by_lateral_escape = true;
    debug_obstacle.collision_info =
        BuildDebugCollisionInfo(processed->collision_info);
    debug_obstacle.region = BuildDebugObstacleRegion(processed->region);
    if (processed->region.ego_body_area) {
      debug_obstacle.classification = "filtered_ego_body";
      debug_obstacle.classification_reason =
          "polygon overlaps tractor or trailer body; other region flags "
          "suppressed";
    } else {
      debug_obstacle.classification =
          processed->is_static ? "static" : "dynamic";
      debug_obstacle.classification_reason = PredictionClassificationReason(
          *processed, static_speed_threshold_mps);
    }
  } else {
    debug_obstacle.is_static = obstacle.is_static;
    const bool valid_length =
        std::isfinite(obstacle.length) && obstacle.length > 0.1;
    const bool valid_width =
        std::isfinite(obstacle.width) && obstacle.width > 0.1;
    const bool occ_consumed =
        IsPredictionOccConsumedFusionState(obstacle.fusion_state);
    const bool lead_message_source =
        defer_lead_message_source &&
        IsLeadVehicleMessageSource(obstacle.message_source);
    if (valid_length && valid_width && !occ_consumed && lead_message_source) {
      debug_obstacle.classification = "filtered_lead_message_source";
      debug_obstacle.classification_reason =
          "filtered by PredictionObstacleProcessTask: lead vehicle "
          "message_source (HNP_CONTROL)";
    } else if (valid_length && valid_width && !occ_consumed &&
               (obstacle.fusion_state == 2 || obstacle.fusion_state == 0) &&
               obstacle.is_debug_obstacle != 1) {
      debug_obstacle.classification = "filtered_radar_only";
      debug_obstacle.classification_reason =
          "filtered by PredictionObstacleProcessTask: radar-only or unset "
          "fusion";
    } else {
      debug_obstacle.classification = "invalid_geometry";
      debug_obstacle.classification_reason =
          valid_length && valid_width && occ_consumed
              ? "filtered by PredictionObstacleProcessTask: occ-consumed "
                "fusion_state"
              : "filtered by PredictionObstacleProcessTask: invalid "
                "dimensions";
    }
    debug_obstacle.collision_info =
        BuildDebugCollisionInfo(obstacle.collision_info);
    debug_obstacle.region = BuildDebugObstacleRegion(obstacle.region);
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

  debug_obstacle.polygon_points.reserve(obstacle.polygon_points.size());
  for (const auto& point : obstacle.polygon_points) {
    if (!geometry::IsFinite(point.x) || !geometry::IsFinite(point.y)) {
      continue;
    }
    DebugPoint2D debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_obstacle.polygon_points.emplace_back(debug_point);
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
  frame.ego.x = ego_state.loc_x;
  frame.ego.y = ego_state.loc_y;
  frame.ego.heading = ego_state.loc_heading;
  frame.ego.speed_mps = ego_model.SpeedMpsOr(ego_state.speed_mps);
  frame.ego.acceleration_mps2 =
      ego_model.HasState() ? ego_state.acceleration_mps2
                           : std::numeric_limits<double>::quiet_NaN();
  frame.ego.lateral_acceleration_mps2 =
      ego_model.HasState() ? ego_state.lateral_acceleration_mps2
                           : std::numeric_limits<double>::quiet_NaN();
  frame.ego.yaw_rate_radps =
      ego_model.HasState() ? ego_state.yaw_rate
                           : std::numeric_limits<double>::quiet_NaN();
  geometry::Point2D ego_center;
  ego_center.x = frame.ego.x;
  ego_center.y = frame.ego.y;
  frame.ego.polygon = ToDebugPoints(
      geometry::BuildVehicleBoxFromReference(
          ego_center, frame.ego.heading,
          config.ego_geometry.ego_front_offset_m,
          config.ego_geometry.ego_rear_offset_m,
          config.ego_geometry.ego_half_width_m));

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
  const bool defer_lead_message_source =
      IsHnpControl(processing_frame.input_snapshot());
  frame.prediction_obstacles.reserve(world_model.prediction_obstacles.size());
  for (const auto& obstacle : world_model.prediction_obstacles) {
    frame.prediction_obstacles.emplace_back(BuildDebugPredictionObstacle(
        obstacle, world_model, config, ego_model.State(),
        defer_lead_message_source));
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
    object.acceleration_mps2 = obstacle.tangential_accel_mps2;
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
    debug_polygon.tracking_times = polygon.tracking_times;
    debug_polygon.platoon_veh_order = polygon.platoon_veh_order;
    debug_polygon.fusion_state = polygon.fusion_state;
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

  frame.risk_evidences.reserve(
      processing_frame.safety_codriver_model().risk_ledger.evidences().size());
  for (const auto& evidence : processing_frame.safety_codriver_model().risk_ledger.evidences()) {
    frame.risk_evidences.emplace_back(BuildDebugRiskEvidence(evidence));
    DebugPoint2D trigger_point;
    bool has_trigger = false;
    const std::string target_id = EvidenceTargetId(evidence);
    const uint32_t parsed_id =
        static_cast<uint32_t>(std::strtoul(target_id.c_str(), nullptr, 10));
    for (const auto& obstacle : frame.prediction_obstacles) {
      if (!target_id.empty() && obstacle.id == parsed_id) {
        trigger_point.x = obstacle.x;
        trigger_point.y = obstacle.y;
        has_trigger = true;
      }
    }
    if (has_trigger) {
      DebugRiskTrigger trigger;
      trigger.source = RiskTypeName(evidence.type);
      trigger.severity = RiskSeverityName(evidence.severity);
      trigger.target_id = target_id;
      std::ostringstream label;
      label << RiskTypeName(evidence.type) << " "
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
  frame.planning_path_collision =
      processing_frame.safety_codriver_model().planning_path_collision;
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
  frame.safety_codriver.hnp_output_suppressed = codriver.hnp_output_suppressed;
  frame.safety_codriver.reason = codriver.reason;
  FillDebugLateralEscape(processing_frame, &frame);
  frame.search_space = processing_frame.safety_codriver_model()
                           .action_workspace.search_space();
  frame.lateral_free_l = frame.search_space.lateral_free_l;
  frame.task_trace = processing_frame.task_trace_debug();
  frame.process_time_ms = processing_frame.process_time_ms();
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
    const auto& limits = processing_frame.ego_model().CapabilityLimits();
    capability_debug.requested_decelerate =
        limits.valid ? SignedMaxBrakeDecelMps2(limits) : -5.0;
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

std::string RiskTypeName(RiskType type) {
  switch (type) {
    case RiskType::EGO_TRAJECTORY_SANITY:
      return "EGO_TRAJECTORY_SANITY";
    case RiskType::EGO_SWAY:
      return "EGO_SWAY";
    case RiskType::EGO_CROSSLANE:
      return "EGO_CROSSLANE";
    case RiskType::EGO_HARD_STEERING:
      return "EGO_HARD_STEERING";
    case RiskType::EGO_ROAD_DEPARTURE:
      return "EGO_ROAD_DEPARTURE";
    case RiskType::EGO_SLIPPERY_ROAD:
      return "EGO_SLIPPERY_ROAD";
    case RiskType::EGO_ROLLOVER:
      return "EGO_ROLLOVER";
    case RiskType::EGO_DRIFTING:
      return "EGO_DRIFTING";
    case RiskType::EGO_INSUFFICIENT_BRAKING:
      return "EGO_INSUFFICIENT_BRAKING";
    case RiskType::FRONT_VEHICLE:
      return "FRONT_VEHICLE";
    case RiskType::FRONT_VRU:
      return "FRONT_VRU";
    case RiskType::FRONT_BLIND_ZONE:
      return "FRONT_BLIND_ZONE";
    case RiskType::SIDE_SQUEEZE:
      return "SIDE_SQUEEZE";
    case RiskType::SIDE_VRU:
      return "SIDE_VRU";
    case RiskType::REAR_FAST_APPROACH:
      return "REAR_FAST_APPROACH";
    case RiskType::WRONG_WAY:
      return "WRONG_WAY";
    case RiskType::PLATOON_LEAD_FCW:
      return "PLATOON_LEAD_FCW";
    case RiskType::OCC_BODY_COLLISION:
      return "OCC_BODY_COLLISION";
    case RiskType::UNKNOWN:
    default:
      return "UNKNOWN";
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
    InputSnapshot input = BuildInputSnapshot(table, table.rows[i], options);
    if (guardian.config() != nullptr) {
      ApplyDebugLeadBackwardOffset(guardian.config()->world_model, &input);
    }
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
              << "," << RiskTypeName(output.risk_source) << ","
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
