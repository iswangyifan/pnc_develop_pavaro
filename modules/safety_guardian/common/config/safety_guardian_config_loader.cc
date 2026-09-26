/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/config/safety_guardian_config_loader.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>

#include "common/logger.h"
#include "common/file/file.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace safety_guardian {
namespace {

std::string Trim(const std::string &value) {
  auto begin = value.begin();
  while (begin != value.end() &&
         std::isspace(static_cast<unsigned char>(*begin))) {
    ++begin;
  }
  auto end = value.end();
  while (end != begin && std::isspace(static_cast<unsigned char>(*(end - 1)))) {
    --end;
  }
  return std::string(begin, end);
}

bool ParseDouble(const std::string &text, double *value) {
  if (value == nullptr) {
    return false;
  }
  char *end = nullptr;
  errno = 0;
  const double parsed = std::strtod(text.c_str(), &end);
  if (errno != 0 || end == text.c_str() || *end != '\0') {
    return false;
  }
  *value = parsed;
  return true;
}

bool ParseSize(const std::string &text, std::size_t *value) {
  if (value == nullptr) {
    return false;
  }
  if (!text.empty() && text[0] == '-') {
    return false;
  }
  char *end = nullptr;
  errno = 0;
  const unsigned long parsed = std::strtoul(text.c_str(), &end, 10);
  if (errno != 0 || end == text.c_str() || *end != '\0') {
    return false;
  }
  *value = static_cast<std::size_t>(parsed);
  return true;
}

bool ParseBool(const std::string &text, bool *value) {
  if (value == nullptr) {
    return false;
  }
  std::string lower;
  lower.reserve(text.size());
  for (char ch : text) {
    lower.push_back(
        static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
  }
  if (lower == "true" || lower == "1" || lower == "yes" || lower == "on") {
    *value = true;
    return true;
  }
  if (lower == "false" || lower == "0" || lower == "no" || lower == "off") {
    *value = false;
    return true;
  }
  return false;
}

bool ParseControlPermissionLevel(const std::string &text,
                                 ControlPermissionLevel *level) {
  if (level == nullptr) {
    return false;
  }
  std::string upper;
  upper.reserve(text.size());
  for (char ch : text) {
    upper.push_back(
        static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
  }
  if (upper == "MONITOR_ONLY") {
    *level = ControlPermissionLevel::MONITOR_ONLY;
    return true;
  }
  if (upper == "ALERT_ONLY") {
    *level = ControlPermissionLevel::ALERT_ONLY;
    return true;
  }
  if (upper == "LONGITUDINAL_BRAKE") {
    *level = ControlPermissionLevel::LONGITUDINAL_BRAKE;
    return true;
  }
  if (upper == "LONGITUDINAL_LATERAL") {
    *level = ControlPermissionLevel::LONGITUDINAL_LATERAL;
    return true;
  }
  return false;
}

bool ParseVirtualSceneTrigger(const std::string &text,
                              VirtualSceneRuntimeConfig::Trigger *trigger) {
  if (trigger == nullptr) {
    return false;
  }
  std::string upper;
  upper.reserve(text.size());
  for (char ch : text) {
    upper.push_back(
        static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
  }
  if (upper == "HAZARD_RISING") {
    *trigger = VirtualSceneRuntimeConfig::Trigger::HAZARD_RISING;
    return true;
  }
  if (upper == "ON_TIME") {
    *trigger = VirtualSceneRuntimeConfig::Trigger::ON_TIME;
    return true;
  }
  return false;
}

void SetError(std::size_t line_num, const std::string &message,
              std::string *error_message) {
  if (error_message == nullptr) {
    return;
  }
  std::ostringstream oss;
  oss << "line " << line_num << ": " << message;
  *error_message = oss.str();
}

bool ApplyDouble(const std::string &key, const std::string &value,
                 double *target, std::size_t line_num,
                 std::string *error_message) {
  if (!ParseDouble(value, target)) {
    SetError(line_num, "invalid double for " + key, error_message);
    return false;
  }
  return true;
}

bool ApplySize(const std::string &key, const std::string &value,
               std::size_t *target, std::size_t line_num,
               std::string *error_message) {
  if (!ParseSize(value, target)) {
    SetError(line_num, "invalid unsigned integer for " + key, error_message);
    return false;
  }
  return true;
}

bool ApplyBool(const std::string &key, const std::string &value, bool *target,
               std::size_t line_num, std::string *error_message) {
  if (!ParseBool(value, target)) {
    SetError(line_num, "invalid bool for " + key, error_message);
    return false;
  }
  return true;
}

bool ApplyDoubleList(const std::string &key, const std::string &value,
                     std::vector<double> *target, std::size_t line_num,
                     std::string *error_message) {
  if (target == nullptr) {
    SetError(line_num, "null double list target for " + key, error_message);
    return false;
  }
  std::string text = Trim(value);
  if (!text.empty() && text.front() == '[' && text.back() == ']') {
    text = Trim(text.substr(1, text.size() - 2));
  }
  target->clear();
  if (text.empty()) {
    return true;
  }
  std::stringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ',')) {
    item = Trim(item);
    if (item.empty()) {
      continue;
    }
    double parsed = 0.0;
    if (!ParseDouble(item, &parsed)) {
      SetError(line_num, "invalid double list for " + key, error_message);
      return false;
    }
    target->push_back(parsed);
  }
  return true;
}

bool ApplyString(const std::string &key, const std::string &value,
                 std::string *target, std::size_t line_num,
                 std::string *error_message) {
  if (target == nullptr) {
    SetError(line_num, "null string target for " + key, error_message);
    return false;
  }
  *target = value;
  return true;
}

bool ApplyConfigValue(const std::string &key, const std::string &value,
                      SafetyGuardianConfig *config, std::size_t line_num,
                      std::string *error_message) {
  if (config == nullptr) {
    SetError(line_num, "config is null", error_message);
    return false;
  }

  if (key == "debug.target_lateral_buffer_m") {
    return ApplyDouble(key, value, &config->debug.target_lateral_buffer_m,
                       line_num, error_message);
  }

  // Runtime / gate
  if (key == "require_hnp_ready_to_run") {
    return ApplyBool(key, value, &config->require_hnp_ready_to_run, line_num,
                     error_message);
  }
  if (key == "stage.context_build.enabled") {
    return ApplyBool(key, value, &config->stage.context_build_enabled,
                     line_num, error_message);
  }
  if (key == "stage.risk_assessment.enabled") {
    return ApplyBool(key, value, &config->stage.risk_assessment_enabled,
                     line_num, error_message);
  }
  if (key == "stage.response_action.enabled") {
    return ApplyBool(key, value, &config->stage.response_action_enabled,
                     line_num, error_message);
  }
  if (key == "control_permission.configured_level" ||
      key == "control_authority.configured_level") {
    if (!ParseControlPermissionLevel(
            value, &config->control_permission.configured_level)) {
      SetError(line_num, "invalid control permission level for " + key,
               error_message);
      return false;
    }
    return true;
  }
  if (key == "control_permission.recovery_stable_sec" ||
      key == "control_authority.recovery_stable_sec") {
    return ApplyDouble(key, value,
                       &config->control_permission.recovery_stable_sec,
                       line_num, error_message);
  }
  if (key == "risk.min_alarm_hold_sec") {
    return ApplyDouble(key, value, &config->risk.min_alarm_hold_sec, line_num,
                       error_message);
  }

  // Context build
  if (key == "input.topic_timeout_sec") {
    return ApplyDouble(key, value, &config->input.topic_timeout_sec, line_num,
                       error_message);
  }
  if (key == "world_model.topic_timeout_sec") {
    return ApplyDouble(key, value, &config->world_model.topic_timeout_sec,
                       line_num, error_message);
  }
  if (key == "world_model.enable_lane_topology") {
    return ApplyBool(key, value, &config->world_model.enable_lane_topology,
                     line_num, error_message);
  }
  if (key == "world_model.lane_topology_hold_sec") {
    return ApplyDouble(key, value,
                       &config->world_model.lane_topology_hold_sec, line_num,
                       error_message);
  }
  if (key == "world_model.history_retain_length_m") {
    return ApplyDouble(key, value,
                       &config->world_model.history_retain_length_m, line_num,
                       error_message);
  }
  if (key == "world_model.history_min_point_spacing_m") {
    return ApplyDouble(key, value,
                       &config->world_model.history_min_point_spacing_m,
                       line_num, error_message);
  }
  if (key == "scene_recognition.enabled") {
    return ApplyBool(key, value, &config->scene_recognition.enabled, line_num,
                     error_message);
  }
  if (key == "scene_recognition.topic_timeout_sec") {
    return ApplyDouble(key, value,
                       &config->scene_recognition.topic_timeout_sec,
                       line_num, error_message);
  }

  auto& ego_predicted_trajectory = config->ego_predicted_trajectory;
  if (key == "ego_predicted_trajectory.enabled") {
    return ApplyBool(key, value, &ego_predicted_trajectory.enabled, line_num,
                     error_message);
  }
  if (key == "ego_predicted_trajectory.sample_dt_sec") {
    return ApplyDouble(key, value, &ego_predicted_trajectory.sample_dt_sec,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.coarse_window_sec") {
    return ApplyDouble(key, value, &ego_predicted_trajectory.coarse_window_sec,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.max_horizon_sec") {
    return ApplyDouble(key, value, &ego_predicted_trajectory.max_horizon_sec,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.speed_filter_time_constant_sec") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.speed_filter_time_constant_sec,
                       line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.acceleration_filter_time_constant_sec") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.acceleration_filter_time_constant_sec,
        line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_filter_time_constant_sec") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_filter_time_constant_sec,
        line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.acceleration_deadband_mps2") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.acceleration_deadband_mps2,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.max_filter_gap_sec") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.max_filter_gap_sec, line_num,
                       error_message);
  }

  auto &ego_capability_limits = config->ego_capability_limits;
  if (key == "ego_capability_limits.max_brake_deceleration_mps2" ||
      key == "safety_envelope.max_brake_deceleration_mps2") {
    return ApplyDouble(key, value,
                       &ego_capability_limits.max_brake_deceleration_mps2,
                       line_num, error_message);
  }
  if (key == "ego_capability_limits.max_lateral_acceleration_mps2" ||
      key == "safety_envelope.max_lateral_acceleration_mps2") {
    return ApplyDouble(key, value,
                       &ego_capability_limits.max_lateral_acceleration_mps2,
                       line_num, error_message);
  }
  if (key == "ego_capability_limits.max_abs_steering_deg" ||
      key == "safety_envelope.max_abs_steering_deg") {
    return ApplyDouble(key, value, &ego_capability_limits.max_abs_steering_deg,
                       line_num, error_message);
  }
  if (key == "ego_capability_limits.max_abs_steering_rate_degps" ||
      key == "safety_envelope.max_abs_steering_rate_degps") {
    return ApplyDouble(key, value,
                       &ego_capability_limits.max_abs_steering_rate_degps,
                       line_num, error_message);
  }
  if (key == "ego_capability_limits.brake_reaction_time_sec" ||
      key == "safety_envelope.brake_reaction_time_sec") {
    return ApplyDouble(key, value,
                       &ego_capability_limits.brake_reaction_time_sec, line_num,
                       error_message);
  }
  if (key == "ego_capability_limits.minimum_stop_distance_m" ||
      key == "safety_envelope.minimum_stop_distance_m") {
    return ApplyDouble(key, value,
                       &ego_capability_limits.minimum_stop_distance_m, line_num,
                       error_message);
  }

  auto &ego_region_map = config->ego_region_map;
  if (key == "ego_region_map.enabled") {
    return ApplyBool(key, value, &ego_region_map.enabled, line_num,
                     error_message);
  }
  if (key == "ego_region_map.ego_half_width_m") {
    return ApplyDouble(key, value, &ego_region_map.ego_half_width_m, line_num,
                       error_message);
  }
  if (key == "ego_region_map.ego_front_offset_m") {
    return ApplyDouble(key, value, &ego_region_map.ego_front_offset_m, line_num,
                       error_message);
  }
  if (key == "ego_region_map.ego_rear_offset_m") {
    return ApplyDouble(key, value, &ego_region_map.ego_rear_offset_m, line_num,
                       error_message);
  }
  if (key == "ego_region_map.trailer_freshness_sec") {
    return ApplyDouble(key, value, &ego_region_map.trailer_freshness_sec,
                       line_num, error_message);
  }
  if (key == "ego_region_map.front_blind_length_m") {
    return ApplyDouble(key, value, &ego_region_map.front_blind_length_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.front_driving_lateral_offset_m") {
    return ApplyDouble(key, value,
                       &ego_region_map.front_driving_lateral_offset_m, line_num,
                       error_message);
  }
  if (key == "ego_region_map.front_driving_max_s_m") {
    return ApplyDouble(key, value, &ego_region_map.front_driving_max_s_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.front_driving_stop_speed_mps") {
    return ApplyDouble(key, value, &ego_region_map.front_driving_stop_speed_mps,
                       line_num, error_message);
  }
  if (key == "ego_region_map.front_driving_clamp_to_lead") {
    return ApplyBool(key, value, &ego_region_map.front_driving_clamp_to_lead,
                     line_num, error_message);
  }
  if (key == "ego_region_map.front_driving_lead_bound_margin_m") {
    return ApplyDouble(key, value,
                       &ego_region_map.front_driving_lead_bound_margin_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.default_lane_width_m") {
    return ApplyDouble(key, value, &ego_region_map.default_lane_width_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.max_lane_width_m") {
    return ApplyDouble(key, value, &ego_region_map.max_lane_width_m, line_num,
                       error_message);
  }
  if (key == "ego_region_map.rear_lane_count") {
    return ApplyDouble(key, value, &ego_region_map.rear_lane_count, line_num,
                       error_message);
  }
  if (key == "ego_region_map.side_longitudinal_extend_m") {
    return ApplyDouble(key, value, &ego_region_map.side_longitudinal_extend_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.side_adjacent_lane_count") {
    return ApplyDouble(key, value, &ego_region_map.side_adjacent_lane_count,
                       line_num, error_message);
  }
  if (key == "ego_region_map.high_risk_lateral_m") {
    return ApplyDouble(key, value, &ego_region_map.high_risk_lateral_m, line_num,
                       error_message);
  }
  if (key == "ego_region_map.high_risk_front_extend_m") {
    return ApplyDouble(key, value, &ego_region_map.high_risk_front_extend_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.high_risk_rear_extend_m") {
    return ApplyDouble(key, value, &ego_region_map.high_risk_rear_extend_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.crossing_ttc_sec") {
    return ApplyDouble(key, value, &ego_region_map.crossing_ttc_sec, line_num,
                       error_message);
  }
  if (key == "ego_region_map.crossing_max_speed_kph") {
    return ApplyDouble(key, value, &ego_region_map.crossing_max_speed_kph,
                       line_num, error_message);
  }
  if (key == "ego_region_map.cut_in_adjacent_lane_count") {
    return ApplyDouble(key, value, &ego_region_map.cut_in_adjacent_lane_count,
                       line_num, error_message);
  }

  auto &prediction_processing = config->prediction_obstacle_processing;
  if (key == "prediction_obstacle_processing.static_speed_threshold_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.static_speed_threshold_mps,
                       line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing."
      "static_prediction_displacement_threshold_m") {
    return ApplyDouble(
        key, value,
        &prediction_processing.static_prediction_displacement_threshold_m,
        line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.drop_radar_only") {
    return ApplyBool(key, value, &prediction_processing.drop_radar_only,
                     line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing.crossing_min_lat_closing_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.crossing_min_lat_closing_mps,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.ttc_safety_margin_m") {
    return ApplyDouble(key, value, &prediction_processing.ttc_safety_margin_m,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_min_dt_sec") {
    return ApplyDouble(key, value, &prediction_processing.kinematic_min_dt_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_max_dt_sec") {
    return ApplyDouble(key, value, &prediction_processing.kinematic_max_dt_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lon_jerk_std") {
    return ApplyDouble(key, value, &prediction_processing.kinematic_lon_jerk_std,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lat_jerk_std") {
    return ApplyDouble(key, value, &prediction_processing.kinematic_lat_jerk_std,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lon_pos_std_m") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lon_pos_std_m, line_num,
                       error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lat_pos_std_m") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lat_pos_std_m, line_num,
                       error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lon_vel_std_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lon_vel_std_mps,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lat_vel_std_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lat_vel_std_mps,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lon_vel_gate_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lon_vel_gate_mps,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_lat_vel_gate_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lat_vel_gate_mps,
                       line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing.kinematic_lon_accel_limit_mps2") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lon_accel_limit_mps2,
                       line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing.kinematic_lat_accel_limit_mps2") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_lat_accel_limit_mps2,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.kinematic_zero_ay_abs_l_m") {
    return ApplyDouble(key, value,
                       &prediction_processing.kinematic_zero_ay_abs_l_m,
                       line_num, error_message);
  }

  auto &free_space = config->free_space;
  if (key == "freespace.enabled") {
    return ApplyBool(key, value, &free_space.enabled, line_num, error_message);
  }
  if (key == "freespace.max_consider_path_s_m") {
    return ApplyDouble(key, value, &free_space.max_consider_path_s_m, line_num,
                       error_message);
  }
  if (key == "freespace.sample_step_m") {
    return ApplyDouble(key, value, &free_space.sample_step_m, line_num,
                       error_message);
  }
  if (key == "freespace.road_boundary_search_s_window_m") {
    return ApplyDouble(key, value, &free_space.road_boundary_search_s_window_m,
                       line_num, error_message);
  }
  if (key == "freespace.use_default_boundary_when_missing") {
    return ApplyBool(key, value, &free_space.use_default_boundary_when_missing,
                     line_num, error_message);
  }
  if (key == "freespace.default_left_boundary_l_m") {
    return ApplyDouble(key, value, &free_space.default_left_boundary_l_m,
                       line_num, error_message);
  }
  if (key == "freespace.default_right_boundary_l_m") {
    return ApplyDouble(key, value, &free_space.default_right_boundary_l_m,
                       line_num, error_message);
  }
  if (key == "freespace.static_obstacle_speed_threshold_mps") {
    return ApplyDouble(key, value,
                       &free_space.static_obstacle_speed_threshold_mps,
                       line_num, error_message);
  }
  if (key == "freespace.obstacle_longitudinal_margin_m") {
    return ApplyDouble(key, value, &free_space.obstacle_longitudinal_margin_m,
                       line_num, error_message);
  }
  if (key == "freespace.obstacle_lateral_margin_m") {
    return ApplyDouble(key, value, &free_space.obstacle_lateral_margin_m,
                       line_num, error_message);
  }
  if (key == "freespace.min_free_interval_width_m") {
    return ApplyDouble(key, value, &free_space.min_free_interval_width_m,
                       line_num, error_message);
  }

  auto &trailer = config->trailer_collision;
  if (key == "trailer.enabled") {
    return ApplyBool(key, value, &trailer.enabled, line_num, error_message);
  }
  if (key == "trailer.tractor_rear_axle_to_hitch_m") {
    return ApplyDouble(key, value, &trailer.tractor_rear_axle_to_hitch_m,
                       line_num, error_message);
  }
  if (key == "trailer.hitch_to_trailer_axle_m") {
    return ApplyDouble(key, value, &trailer.hitch_to_trailer_axle_m, line_num,
                       error_message);
  }
  if (key == "trailer.trailer_front_offset_m") {
    return ApplyDouble(key, value, &trailer.trailer_front_offset_m, line_num,
                       error_message);
  }
  if (key == "trailer.trailer_rear_offset_m") {
    return ApplyDouble(key, value, &trailer.trailer_rear_offset_m, line_num,
                       error_message);
  }
  if (key == "trailer.trailer_half_width_m") {
    return ApplyDouble(key, value, &trailer.trailer_half_width_m, line_num,
                       error_message);
  }

  // Risk assessment
  auto &planning = config->planning_trajectory_sanity;
  if (key == "planning.topic_timeout_sec") {
    return ApplyDouble(key, value, &planning.topic_timeout_sec, line_num,
                       error_message);
  }
  if (key == "planning.min_trajectory_point_count") {
    return ApplySize(key, value, &planning.min_trajectory_point_count, line_num,
                     error_message);
  }
  if (key == "planning.min_trajectory_horizon_sec") {
    return ApplyDouble(key, value, &planning.min_trajectory_horizon_sec,
                       line_num, error_message);
  }
  if (key == "planning.max_time_gap_sec") {
    return ApplyDouble(key, value, &planning.max_time_gap_sec, line_num,
                       error_message);
  }
  if (key == "planning.max_distance_gap_m") {
    return ApplyDouble(key, value, &planning.max_distance_gap_m, line_num,
                       error_message);
  }
  if (key == "planning.max_speed_mps") {
    return ApplyDouble(key, value, &planning.max_speed_mps, line_num,
                       error_message);
  }
  if (key == "planning.min_speed_mps") {
    return ApplyDouble(key, value, &planning.min_speed_mps, line_num,
                       error_message);
  }
  if (key == "planning.max_abs_accel_mps2") {
    return ApplyDouble(key, value, &planning.max_abs_accel_mps2, line_num,
                       error_message);
  }
  if (key == "planning.max_abs_kappa") {
    return ApplyDouble(key, value, &planning.max_abs_kappa, line_num,
                       error_message);
  }
  if (key == "planning.min_delta_s") {
    return ApplyDouble(key, value, &planning.min_delta_s, line_num,
                       error_message);
  }
  if (key == "planning.min_delta_time_sec") {
    return ApplyDouble(key, value, &planning.min_delta_time_sec, line_num,
                       error_message);
  }

  auto &planning_monitor = config->planning_monitor;
  if (key == "planning_monitor.enabled") {
    return ApplyBool(key, value, &planning_monitor.enabled, line_num,
                     error_message);
  }
  if (key == "planning_monitor.planner_sway_enabled") {
    return ApplyBool(key, value, &planning_monitor.planner_sway_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.planner_crosslane_enabled") {
    return ApplyBool(key, value, &planning_monitor.planner_crosslane_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.skip_crosslane_in_follow_mode") {
    return ApplyBool(key, value, &planning_monitor.skip_crosslane_in_follow_mode,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_angle_threshold_deg") {
    return ApplyDouble(key, value, &planning_monitor.sway_angle_threshold_deg,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_lat_acc_threshold_mps2") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_lat_acc_threshold_mps2, line_num,
                       error_message);
  }
  if (key == "planning_monitor.sway_pair_window_sec") {
    return ApplyDouble(key, value, &planning_monitor.sway_pair_window_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_total_window_sec") {
    return ApplyDouble(key, value, &planning_monitor.sway_total_window_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_min_count") {
    return ApplySize(key, value, &planning_monitor.sway_min_count, line_num,
                     error_message);
  }
  if (key == "planning_monitor.sway_brake_min_count") {
    return ApplySize(key, value, &planning_monitor.sway_brake_min_count,
                     line_num, error_message);
  }
  if (key == "planning_monitor.crosslane_ego_half_width_m") {
    return ApplyDouble(key, value, &planning_monitor.crosslane_ego_half_width_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.crosslane_boundary_margin_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.crosslane_boundary_margin_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.crosslane_continuous_sec") {
    return ApplyDouble(key, value, &planning_monitor.crosslane_continuous_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.crosslane_window_sec") {
    return ApplyDouble(key, value, &planning_monitor.crosslane_window_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.crosslane_duration_threshold_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.crosslane_duration_threshold_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.crosslane_nominal_period_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.crosslane_nominal_period_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.crosslane_max_delta_time_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.crosslane_max_delta_time_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.crosslane_max_abs_sample_x_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.crosslane_max_abs_sample_x_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.crosslane_max_abs_lane_l_m") {
    return ApplyDouble(key, value, &planning_monitor.crosslane_max_abs_lane_l_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_enabled") {
    return ApplyBool(key, value, &planning_monitor.road_departure_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_ego_half_width_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.road_departure_ego_half_width_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_margin_m") {
    return ApplyDouble(key, value, &planning_monitor.road_departure_margin_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_consecutive_frames") {
    return ApplySize(key, value,
                     &planning_monitor.road_departure_consecutive_frames,
                     line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_max_abs_sample_x_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.road_departure_max_abs_sample_x_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_max_abs_boundary_l_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.road_departure_max_abs_boundary_l_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_max_freespace_s_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.road_departure_max_freespace_s_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_toll_buffer_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.road_departure_toll_buffer_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_enabled") {
    return ApplyBool(key, value, &planning_monitor.hard_steering_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_speed_threshold_kph") {
    return ApplyDouble(key, value,
                       &planning_monitor.hard_steering_speed_threshold_kph,
                       line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_timer_sec") {
    return ApplyDouble(key, value, &planning_monitor.hard_steering_timer_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_nominal_period_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.hard_steering_nominal_period_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_max_delta_time_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.hard_steering_max_delta_time_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_speed_steer_rate_limit_x") {
    return ApplyDoubleList(
        key, value, &planning_monitor.hard_steering_speed_steer_rate_limit_x,
        line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_speed_steer_rate_limit_y") {
    return ApplyDoubleList(
        key, value, &planning_monitor.hard_steering_speed_steer_rate_limit_y,
        line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_kappa_steer_angle_limit_x") {
    return ApplyDoubleList(
        key, value, &planning_monitor.hard_steering_kappa_steer_angle_limit_x,
        line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_kappa_steer_angle_limit_y") {
    return ApplyDoubleList(
        key, value, &planning_monitor.hard_steering_kappa_steer_angle_limit_y,
        line_num, error_message);
  }

  auto &dynamics_monitor = config->dynamics_monitor;
  if (key == "dynamics_monitor.enabled") {
    return ApplyBool(key, value, &dynamics_monitor.enabled, line_num,
                     error_message);
  }
  if (key == "dynamics_monitor.slippery_road_enabled") {
    return ApplyBool(key, value, &dynamics_monitor.slippery_road_enabled,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.vehicle_rollover_enabled") {
    return ApplyBool(key, value, &dynamics_monitor.vehicle_rollover_enabled,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.vehicle_drifting_enabled") {
    return ApplyBool(key, value, &dynamics_monitor.vehicle_drifting_enabled,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.insufficient_braking_enabled") {
    return ApplyBool(key, value, &dynamics_monitor.insufficient_braking_enabled,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.vehicle_mass_diff_threshold_kg") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.vehicle_mass_diff_threshold_kg,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.vehicle_mass_estimated_skip_timer_sec") {
    return ApplyDouble(
        key, value, &dynamics_monitor.vehicle_mass_estimated_skip_timer_sec,
        line_num, error_message);
  }
  if (key == "dynamics_monitor.insufficient_braking_skip_timer_sec") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.insufficient_braking_skip_timer_sec,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.control_mass_min_kg") {
    return ApplyDouble(key, value, &dynamics_monitor.control_mass_min_kg,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.control_mass_max_kg") {
    return ApplyDouble(key, value, &dynamics_monitor.control_mass_max_kg,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.dynamics_nominal_period_sec") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.dynamics_nominal_period_sec, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.dynamics_max_delta_time_sec") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.dynamics_max_delta_time_sec, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.slip_rate_speed_threshold_kph") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.slip_rate_speed_threshold_kph,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.front_left_slip_rate_threshold") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.front_left_slip_rate_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.front_right_slip_rate_threshold") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.front_right_slip_rate_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rear_left_slip_rate_threshold") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.rear_left_slip_rate_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rear_right_slip_rate_threshold") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.rear_right_slip_rate_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.front_left_slip_count_threshold") {
    return ApplySize(key, value,
                     &dynamics_monitor.front_left_slip_count_threshold,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.front_right_slip_count_threshold") {
    return ApplySize(key, value,
                     &dynamics_monitor.front_right_slip_count_threshold,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.rear_left_slip_count_threshold") {
    return ApplySize(key, value,
                     &dynamics_monitor.rear_left_slip_count_threshold, line_num,
                     error_message);
  }
  if (key == "dynamics_monitor.rear_right_slip_count_threshold") {
    return ApplySize(key, value,
                     &dynamics_monitor.rear_right_slip_count_threshold,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.vehicle_ltr_threshold") {
    return ApplyDouble(key, value, &dynamics_monitor.vehicle_ltr_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.vehicle_rollover_timer_sec") {
    return ApplyDouble(key, value, &dynamics_monitor.vehicle_rollover_timer_sec,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rollover_center_of_mass_height_m") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.rollover_center_of_mass_height_m,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rollover_track_width_m") {
    return ApplyDouble(key, value, &dynamics_monitor.rollover_track_width_m,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.gravity_mps2") {
    return ApplyDouble(key, value, &dynamics_monitor.gravity_mps2, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.rollover_consecutive_frames" ||
      key == "dynamics_monitor.rollover_warning_consecutive_frames") {
    return ApplySize(key, value, &dynamics_monitor.rollover_consecutive_frames,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.rollover_min_speed_mps" ||
      key == "dynamics_monitor.rollover_warning_min_speed_mps") {
    return ApplyDouble(key, value, &dynamics_monitor.rollover_min_speed_mps,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rollover_min_yaw_rate_radps" ||
      key == "dynamics_monitor.rollover_warning_min_yaw_rate_radps") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.rollover_min_yaw_rate_radps, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.rollover_warning_enabled" ||
      key == "dynamics_monitor.rollover_warning_lat_accel_mps2") {
    return true;
  }
  if (key == "dynamics_monitor.drifting_speed_threshold_kph") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.drifting_speed_threshold_kph, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.drifting_lat_accel_gate_mps2") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.drifting_lat_accel_gate_mps2, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.drifting_max_steer_rate_degps") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.drifting_max_steer_rate_degps,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.drifting_wheel_base_m") {
    return ApplyDouble(key, value, &dynamics_monitor.drifting_wheel_base_m,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.drifting_steer_ratio") {
    return ApplyDouble(key, value, &dynamics_monitor.drifting_steer_ratio,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.drifting_understeer_coefficient") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.drifting_understeer_coefficient,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.drifting_yaw_rate_threshold") {
    return ApplyDouble(key, value, &dynamics_monitor.drifting_yaw_rate_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.drifting_timer_sec") {
    return ApplyDouble(key, value, &dynamics_monitor.drifting_timer_sec,
                       line_num, error_message);
  }

  auto &collision = config->prediction_obstacle_collision;
  if (key == "collision.collision_enabled") {
    return ApplyBool(key, value, &collision.collision_enabled, line_num,
                     error_message);
  }
  if (key == "collision.ego_half_width_m") {
    return ApplyDouble(key, value, &collision.ego_half_width_m, line_num,
                       error_message);
  }
  if (key == "collision.ego_front_offset_m") {
    return ApplyDouble(key, value, &collision.ego_front_offset_m, line_num,
                       error_message);
  }
  if (key == "collision.ego_rear_offset_m") {
    return ApplyDouble(key, value, &collision.ego_rear_offset_m, line_num,
                       error_message);
  }
  if (key == "collision.lateral_buffer_m") {
    return ApplyDouble(key, value, &collision.lateral_buffer_m, line_num,
                       error_message);
  }
  if (key == "collision.max_consider_distance_m") {
    return ApplyDouble(key, value, &collision.max_consider_distance_m, line_num,
                       error_message);
  }
  if (key == "collision.ignore_behind_trailer_rear_m") {
    return ApplyDouble(key, value, &collision.ignore_behind_trailer_rear_m,
                       line_num, error_message);
  }
  if (key == "collision.warning_ttc_sec") {
    return ApplyDouble(key, value, &collision.warning_ttc_sec, line_num,
                       error_message);
  }
  if (key == "collision.future_trajectory_horizon_sec") {
    return ApplyDouble(key, value, &collision.future_trajectory_horizon_sec,
                       line_num, error_message);
  }
  if (key == "collision.min_future_trajectory_probability") {
    return ApplyDouble(key, value, &collision.min_future_trajectory_probability,
                       line_num, error_message);
  }
  if (key == "collision.use_kinematic_trajectory" ||
      key == "collision.use_constant_velocity_trajectory") {
    return ApplyBool(key, value, &collision.use_kinematic_trajectory,
                     line_num, error_message);
  }

  auto &occ_collision = config->occ_collision;
  if (key == "occ.collision_enabled") {
    return ApplyBool(key, value, &occ_collision.collision_enabled, line_num,
                     error_message);
  }
  if (key == "occ.topic_timeout_sec") {
    return ApplyDouble(key, value, &occ_collision.topic_timeout_sec, line_num,
                       error_message);
  }
  if (key == "occ.max_consider_path_s_m") {
    return ApplyDouble(key, value, &occ_collision.max_consider_path_s_m,
                       line_num, error_message);
  }
  if (key == "occ.warning_ttc_sec") {
    return ApplyDouble(key, value, &occ_collision.warning_ttc_sec, line_num,
                       error_message);
  }
  if (key == "occ.future_trajectory_horizon_sec") {
    return ApplyDouble(key, value, &occ_collision.future_trajectory_horizon_sec,
                       line_num, error_message);
  }
  if (key == "occ.ignore_behind_trailer_rear_m") {
    return ApplyDouble(key, value,
                       &occ_collision.ignore_behind_trailer_rear_m, line_num,
                       error_message);
  }
  if (key == "occ.ego_half_width_m") {
    return ApplyDouble(key, value, &occ_collision.ego_half_width_m, line_num,
                       error_message);
  }
  if (key == "occ.ego_front_offset_m") {
    return ApplyDouble(key, value, &occ_collision.ego_front_offset_m, line_num,
                       error_message);
  }
  if (key == "occ.ego_rear_offset_m") {
    return ApplyDouble(key, value, &occ_collision.ego_rear_offset_m, line_num,
                       error_message);
  }
  if (key == "occ.lateral_buffer_m") {
    return ApplyDouble(key, value, &occ_collision.lateral_buffer_m, line_num,
                       error_message);
  }

  auto &front_vehicle =
      config->classified_risk.front_vehicle_collision;
  if (key == "classified_risk.front_vehicle_collision.enabled") {
    return ApplyBool(key, value, &front_vehicle.enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.min_ego_speed_mps") {
    return ApplyDouble(key, value, &front_vehicle.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.ttc_sec") {
    return ApplyDouble(key, value, &front_vehicle.ttc_sec, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.warning_longitudinal_distance_m") {
    return ApplyDouble(key, value,
                       &front_vehicle.warning_longitudinal_distance_m, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.hard_brake_decel_mps2") {
    return ApplyDouble(key, value, &front_vehicle.hard_brake_decel_mps2,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.critical_decel_mps2") {
    return ApplyDouble(key, value, &front_vehicle.critical_decel_mps2, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.hard_brake_distance_m") {
    return ApplyDouble(key, value, &front_vehicle.hard_brake_distance_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.imminent_ttc_sec") {
    return ApplyDouble(key, value, &front_vehicle.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.critical_ttc_sec") {
    return ApplyDouble(key, value, &front_vehicle.critical_ttc_sec, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.same_direction_heading_deg") {
    return ApplyDouble(key, value, &front_vehicle.same_direction_heading_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.consecutive_frames") {
    return ApplySize(key, value, &front_vehicle.consecutive_frames, line_num,
                     error_message);
  }

  auto &front_vru = config->classified_risk.front_vru_collision;
  if (key == "classified_risk.front_vru_collision.enabled") {
    return ApplyBool(key, value, &front_vru.enabled, line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.min_ego_speed_mps") {
    return ApplyDouble(key, value, &front_vru.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.ttc_sec") {
    return ApplyDouble(key, value, &front_vru.ttc_sec, line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.hard_brake_decel_mps2") {
    return ApplyDouble(key, value, &front_vru.hard_brake_decel_mps2, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.critical_decel_mps2") {
    return ApplyDouble(key, value, &front_vru.critical_decel_mps2, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.hard_brake_distance_m") {
    return ApplyDouble(key, value, &front_vru.hard_brake_distance_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.imminent_ttc_sec") {
    return ApplyDouble(key, value, &front_vru.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.critical_ttc_sec") {
    return ApplyDouble(key, value, &front_vru.critical_ttc_sec, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.front_vru_collision.same_direction_heading_deg") {
    return ApplyDouble(key, value, &front_vru.same_direction_heading_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.consecutive_frames") {
    return ApplySize(key, value, &front_vru.consecutive_frames, line_num,
                     error_message);
  }

  auto &front_blind = config->classified_risk.front_blind_zone;
  if (key == "classified_risk.front_blind_zone.enabled") {
    return ApplyBool(key, value, &front_blind.enabled, line_num, error_message);
  }
  if (key == "classified_risk.front_blind_zone.consecutive_frames") {
    return ApplySize(key, value, &front_blind.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.front_blind_zone.max_ego_speed_kph") {
    return ApplyDouble(key, value, &front_blind.max_ego_speed_kph, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_blind_zone.allow_unknown") {
    return ApplyBool(key, value, &front_blind.allow_unknown, line_num,
                     error_message);
  }
  if (key == "classified_risk.front_blind_zone.suppress_when_front_collision") {
    return ApplyBool(key, value, &front_blind.suppress_when_front_collision,
                     line_num, error_message);
  }

  auto &side_squeeze = config->classified_risk.side_squeeze;
  if (key == "classified_risk.side_squeeze.enabled") {
    return ApplyBool(key, value, &side_squeeze.enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_squeeze.suppress_when_potential_cut_in") {
    return ApplyBool(key, value, &side_squeeze.suppress_when_potential_cut_in,
                     line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.consecutive_frames") {
    return ApplySize(key, value, &side_squeeze.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_squeeze.min_ego_speed_mps") {
    return ApplyDouble(key, value, &side_squeeze.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.min_lat_closing_mps") {
    return ApplyDouble(key, value, &side_squeeze.min_lat_closing_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.lat_ttc_safety_margin_m") {
    return ApplyDouble(key, value, &side_squeeze.lat_ttc_safety_margin_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.use_frenet_lat_ttc") {
    return ApplyBool(key, value, &side_squeeze.use_frenet_lat_ttc, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_squeeze.min_inward_heading_deg") {
    return ApplyDouble(key, value, &side_squeeze.min_inward_heading_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.weak_closing_mps") {
    return ApplyDouble(key, value, &side_squeeze.weak_closing_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.warning_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_squeeze.warning_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.imminent_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_squeeze.imminent_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.critical_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_squeeze.critical_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.warning_gap_m") {
    return ApplyDouble(key, value, &side_squeeze.warning_gap_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.warning_max_lat_departing_mps") {
    return ApplyDouble(key, value, &side_squeeze.warning_max_lat_departing_mps,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.imminent_gap_m") {
    return ApplyDouble(key, value, &side_squeeze.imminent_gap_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.critical_gap_m") {
    return ApplyDouble(key, value, &side_squeeze.critical_gap_m, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.side_squeeze.occupancy_require_high_risk_area") {
    return ApplyBool(key, value,
                     &side_squeeze.occupancy_require_high_risk_area, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_squeeze.crossing_heading_min_deg") {
    return ApplyDouble(key, value, &side_squeeze.crossing_heading_min_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.crossing_heading_max_deg") {
    return ApplyDouble(key, value, &side_squeeze.crossing_heading_max_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.min_lon_departing_mps") {
    return ApplyDouble(key, value, &side_squeeze.min_lon_departing_mps,
                       line_num, error_message);
  }

  auto &side_merging = config->classified_risk.side_merging;
  if (key == "classified_risk.side_merging.enabled") {
    return ApplyBool(key, value, &side_merging.enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_merging.suppress_when_potential_cut_in") {
    return ApplyBool(key, value, &side_merging.suppress_when_potential_cut_in,
                     line_num, error_message);
  }
  if (key == "classified_risk.side_merging.require_lane_merge_context") {
    return ApplyBool(key, value, &side_merging.require_lane_merge_context,
                     line_num, error_message);
  }
  if (key == "classified_risk.side_merging.min_lat_closing_mps") {
    return ApplyDouble(key, value, &side_merging.min_lat_closing_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_merging.lat_ttc_safety_margin_m") {
    return ApplyDouble(key, value, &side_merging.lat_ttc_safety_margin_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_merging.min_inward_heading_deg") {
    return ApplyDouble(key, value, &side_merging.min_inward_heading_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_merging.use_frenet_lat_ttc") {
    return ApplyBool(key, value, &side_merging.use_frenet_lat_ttc, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_merging.min_speed_mps") {
    return ApplyDouble(key, value, &side_merging.min_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_merging.same_direction_heading_deg") {
    return ApplyDouble(key, value, &side_merging.same_direction_heading_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_merging.consecutive_frames") {
    return ApplySize(key, value, &side_merging.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_merging.warning_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_merging.warning_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_merging.imminent_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_merging.imminent_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_merging.critical_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_merging.critical_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_merging.imminent_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_merging.imminent_ttc_coll_sec,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_merging.critical_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_merging.critical_ttc_coll_sec,
                       line_num, error_message);
  }

  auto &side_vru = config->classified_risk.side_vru;
  if (key == "classified_risk.side_vru.enabled") {
    return ApplyBool(key, value, &side_vru.enabled, line_num, error_message);
  }
  if (key == "classified_risk.side_vru.consecutive_frames") {
    return ApplySize(key, value, &side_vru.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_vru.min_ego_speed_mps") {
    return ApplyDouble(key, value, &side_vru.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.weak_closing_mps") {
    return ApplyDouble(key, value, &side_vru.weak_closing_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.imminent_gap_m") {
    return ApplyDouble(key, value, &side_vru.imminent_gap_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.critical_gap_m") {
    return ApplyDouble(key, value, &side_vru.critical_gap_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.imminent_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_vru.imminent_ttc_coll_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.critical_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_vru.critical_ttc_coll_sec, line_num,
                       error_message);
  }

  auto &rear_fast = config->classified_risk.rear_fast_approaching;
  if (key == "classified_risk.rear_fast_approaching.enabled") {
    return ApplyBool(key, value, &rear_fast.enabled, line_num, error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.min_closing_speed_mps") {
    return ApplyDouble(key, value, &rear_fast.min_closing_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.ttc_sec") {
    return ApplyDouble(key, value, &rear_fast.ttc_sec, line_num, error_message);
  }
  if (key ==
      "classified_risk.rear_fast_approaching.same_direction_heading_deg") {
    return ApplyDouble(key, value, &rear_fast.same_direction_heading_deg,
                       line_num, error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.consecutive_frames") {
    return ApplySize(key, value, &rear_fast.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.path_lateral_eps_m") {
    return ApplyDouble(key, value, &rear_fast.path_lateral_eps_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.deviation_source_mask") {
    std::size_t parsed = 0;
    if (!ApplySize(key, value, &parsed, line_num, error_message)) {
      return false;
    }
    if (parsed > 0xffffffffu) {
      SetError(line_num, "deviation_source_mask out of uint32 range",
               error_message);
      return false;
    }
    rear_fast.deviation_source_mask = static_cast<uint32_t>(parsed);
    return true;
  }

  auto &multiple_vru = config->classified_risk.multiple_vru;
  if (key == "classified_risk.multiple_vru.enabled") {
    return ApplyBool(key, value, &multiple_vru.enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.multiple_vru.min_count") {
    return ApplySize(key, value, &multiple_vru.min_count, line_num,
                     error_message);
  }
  if (key == "classified_risk.multiple_vru.consecutive_frames") {
    return ApplySize(key, value, &multiple_vru.consecutive_frames, line_num,
                     error_message);
  }

  auto &vru_abnormal = config->classified_risk.vru_abnormal_behavior;
  if (key == "classified_risk.vru_abnormal_behavior.enabled") {
    return ApplyBool(key, value, &vru_abnormal.enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.vru_abnormal_behavior.min_lat_speed_mps") {
    return ApplyDouble(key, value, &vru_abnormal.min_lat_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.vru_abnormal_behavior.opposite_heading_deg") {
    return ApplyDouble(key, value, &vru_abnormal.opposite_heading_deg, line_num,
                       error_message);
  }
  if (key == "classified_risk.vru_abnormal_behavior.consecutive_frames") {
    return ApplySize(key, value, &vru_abnormal.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.vru_abnormal_behavior.suppress_when_front_vru") {
    return ApplyBool(key, value, &vru_abnormal.suppress_when_front_vru,
                     line_num, error_message);
  }

  auto &cut_in = config->classified_risk.potential_cut_in;
  if (key == "classified_risk.potential_cut_in.enabled") {
    return ApplyBool(key, value, &cut_in.enabled, line_num, error_message);
  }
  if (key == "classified_risk.potential_cut_in.min_lat_closing_mps") {
    return ApplyDouble(key, value, &cut_in.min_lat_closing_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.lat_ttc_safety_margin_m") {
    return ApplyDouble(key, value, &cut_in.lat_ttc_safety_margin_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.use_frenet_lat_ttc") {
    return ApplyBool(key, value, &cut_in.use_frenet_lat_ttc, line_num,
                     error_message);
  }
  if (key == "classified_risk.potential_cut_in.min_inward_heading_deg") {
    return ApplyDouble(key, value, &cut_in.min_inward_heading_deg, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.min_speed_mps") {
    return ApplyDouble(key, value, &cut_in.min_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.same_direction_heading_deg") {
    return ApplyDouble(key, value, &cut_in.same_direction_heading_deg, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.consecutive_frames") {
    return ApplySize(key, value, &cut_in.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.potential_cut_in.warning_ttc_lat_sec") {
    return ApplyDouble(key, value, &cut_in.warning_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.warning_arrival_thw_sec") {
    return ApplyDouble(key, value, &cut_in.warning_arrival_thw_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.warning_gap_m") {
    return ApplyDouble(key, value, &cut_in.warning_gap_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.imminent_ttc_lat_sec") {
    return ApplyDouble(key, value, &cut_in.imminent_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.critical_ttc_lat_sec") {
    return ApplyDouble(key, value, &cut_in.critical_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.imminent_ttc_coll_sec") {
    return ApplyDouble(key, value, &cut_in.imminent_ttc_coll_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.potential_cut_in.critical_ttc_coll_sec") {
    return ApplyDouble(key, value, &cut_in.critical_ttc_coll_sec, line_num,
                       error_message);
  }

  auto &wrong_way = config->classified_risk.wrong_way_vehicle;
  if (key == "classified_risk.wrong_way_vehicle.enabled") {
    return ApplyBool(key, value, &wrong_way.enabled, line_num, error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.min_heading_diff_deg") {
    return ApplyDouble(key, value, &wrong_way.min_heading_diff_deg, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.min_speed_mps") {
    return ApplyDouble(key, value, &wrong_way.min_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.ttc_sec") {
    return ApplyDouble(key, value, &wrong_way.ttc_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.hard_brake_decel_mps2") {
    return ApplyDouble(key, value, &wrong_way.hard_brake_decel_mps2, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.critical_decel_mps2") {
    return ApplyDouble(key, value, &wrong_way.critical_decel_mps2, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.hard_brake_distance_m") {
    return ApplyDouble(key, value, &wrong_way.hard_brake_distance_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.imminent_ttc_sec") {
    return ApplyDouble(key, value, &wrong_way.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.critical_ttc_sec") {
    return ApplyDouble(key, value, &wrong_way.critical_ttc_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.consecutive_frames") {
    return ApplySize(key, value, &wrong_way.consecutive_frames, line_num,
                     error_message);
  }

  auto &platoon_safety = config->platoon_safety;
  if (key == "platoon.enabled") {
    return ApplyBool(key, value, &platoon_safety.enabled, line_num,
                     error_message);
  }
  if (key == "platoon.min_ego_speed_mps") {
    return ApplyDouble(key, value, &platoon_safety.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "platoon.require_follow_ipts_mode") {
    return ApplyBool(key, value, &platoon_safety.require_follow_ipts_mode,
                     line_num, error_message);
  }
  if (key == "platoon.warning_ttc_sec" || key == "platoon.ttc_sec") {
    return ApplyDouble(key, value, &platoon_safety.warning_ttc_sec, line_num,
                       error_message);
  }
  if (key == "platoon.hard_brake_decel_mps2") {
    return ApplyDouble(key, value, &platoon_safety.hard_brake_decel_mps2,
                       line_num, error_message);
  }
  if (key == "platoon.critical_decel_mps2") {
    return ApplyDouble(key, value, &platoon_safety.critical_decel_mps2,
                       line_num, error_message);
  }
  if (key == "platoon.hard_brake_distance_m") {
    return ApplyDouble(key, value, &platoon_safety.hard_brake_distance_m,
                       line_num, error_message);
  }
  if (key == "platoon.imminent_ttc_sec") {
    return ApplyDouble(key, value, &platoon_safety.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key == "platoon.critical_ttc_sec") {
    return ApplyDouble(key, value, &platoon_safety.critical_ttc_sec, line_num,
                       error_message);
  }
  if (key == "platoon.same_direction_heading_deg") {
    return ApplyDouble(key, value, &platoon_safety.same_direction_heading_deg,
                       line_num, error_message);
  }
  if (key == "platoon.consecutive_frames") {
    return ApplySize(key, value, &platoon_safety.consecutive_frames, line_num,
                     error_message);
  }

  // Response action
  auto &lateral_escape = config->lateral_escape;
  if (key == "lateral_escape.enabled") {
    return ApplyBool(key, value, &lateral_escape.enabled, line_num,
                     error_message);
  }
  if (key == "lateral_escape.max_consider_path_s_m") {
    return ApplyDouble(key, value, &lateral_escape.max_consider_path_s_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.lateral_shift_m") {
    return ApplyDouble(key, value, &lateral_escape.lateral_shift_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.required_clearance_m") {
    return ApplyDouble(key, value, &lateral_escape.required_clearance_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.minimum_side_clearance_delta_m") {
    return ApplyDouble(key, value,
                       &lateral_escape.minimum_side_clearance_delta_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.lateral_buffer_m") {
    return ApplyDouble(key, value, &lateral_escape.lateral_buffer_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.steering_cmd_deg") {
    return ApplyDouble(key, value, &lateral_escape.steering_cmd_deg, line_num,
                       error_message);
  }
  if (key == "lateral_escape.steering_rate_degps") {
    return ApplyDouble(key, value, &lateral_escape.steering_rate_degps,
                       line_num, error_message);
  }
  if (key == "lateral_escape.decelerate_mps2") {
    return ApplyDouble(key, value, &lateral_escape.decelerate_mps2, line_num,
                       error_message);
  }
  if (key == "lateral_escape.dynamics_validation_enabled") {
    return ApplyBool(key, value, &lateral_escape.dynamics_validation_enabled,
                     line_num, error_message);
  }
  if (key == "lateral_escape.tractor_wheel_base_m") {
    return ApplyDouble(key, value, &lateral_escape.tractor_wheel_base_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.steering_ratio") {
    return ApplyDouble(key, value, &lateral_escape.steering_ratio, line_num,
                       error_message);
  }
  if (key == "lateral_escape.max_abs_articulation_angle_deg") {
    return ApplyDouble(key, value,
                       &lateral_escape.max_abs_articulation_angle_deg, line_num,
                       error_message);
  }
  if (key == "lateral_escape.max_abs_articulation_rate_degps") {
    return ApplyDouble(key, value,
                       &lateral_escape.max_abs_articulation_rate_degps,
                       line_num, error_message);
  }
  if (key == "lateral_escape.trailer_required_clearance_m") {
    return ApplyDouble(key, value, &lateral_escape.trailer_required_clearance_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.controller_lookahead_time_sec") {
    return ApplyDouble(key, value,
                       &lateral_escape.controller_lookahead_time_sec, line_num,
                       error_message);
  }
  if (key == "lateral_escape.controller_min_lookahead_m") {
    return ApplyDouble(key, value, &lateral_escape.controller_min_lookahead_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.controller_max_lookahead_m") {
    return ApplyDouble(key, value, &lateral_escape.controller_max_lookahead_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.controller_tracking_feedback_gain") {
    return ApplyDouble(key, value,
                       &lateral_escape.controller_tracking_feedback_gain,
                       line_num, error_message);
  }
  if (key == "lateral_escape.controller_max_cross_track_error_m") {
    return ApplyDouble(key, value,
                       &lateral_escape.controller_max_cross_track_error_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.controller_max_heading_error_deg") {
    return ApplyDouble(key, value,
                       &lateral_escape.controller_max_heading_error_deg,
                       line_num, error_message);
  }
  if (key == "lateral_escape.tracking_test_use_planning_path") {
    return ApplyBool(key, value,
                     &lateral_escape.tracking_test_use_planning_path, line_num,
                     error_message);
  }
  if (key == "lateral_escape.stanley_controller_conf_file") {
    return ApplyString(key, value, &lateral_escape.stanley_controller_conf_file,
                       line_num, error_message);
  }
  if (key == "lateral_escape.require_dashed_marking") {
    return ApplyBool(key, value, &lateral_escape.require_dashed_marking,
                     line_num, error_message);
  }
  if (key == "lateral_escape.max_stitch_err_m") {
    return ApplyDouble(key, value, &lateral_escape.max_stitch_err_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.lat_search_buffer_m") {
    return ApplyDouble(key, value, &lateral_escape.lat_search_buffer_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.lat_search_min_width_m") {
    return ApplyDouble(key, value, &lateral_escape.lat_search_min_width_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.in_lane_max_offset_m") {
    return ApplyDouble(key, value, &lateral_escape.in_lane_max_offset_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.neighbor_min_abs_l_m") {
    return ApplyDouble(key, value, &lateral_escape.neighbor_min_abs_l_m,
                       line_num, error_message);
  }
  auto& neighbor = lateral_escape.neighbor;
  if (key == "lateral_escape.neighbor.enabled") {
    return ApplyBool(key, value, &neighbor.enabled, line_num, error_message);
  }
  if (key == "lateral_escape.neighbor.obj_enable") {
    return ApplyBool(key, value, &neighbor.obj_enable, line_num, error_message);
  }
  if (key == "lateral_escape.neighbor.obj_ttc_thr_sec") {
    return ApplyDouble(key, value, &neighbor.obj_ttc_thr_sec, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.obj_approach_vel_thr_mps") {
    return ApplyDouble(key, value, &neighbor.obj_approach_vel_thr_mps, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.obj_long_front_m") {
    return ApplyDouble(key, value, &neighbor.obj_long_front_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.obj_long_rear_m") {
    return ApplyDouble(key, value, &neighbor.obj_long_rear_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.obj_lat_thr_m") {
    return ApplyDouble(key, value, &neighbor.obj_lat_thr_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.obj_far_front_m") {
    return ApplyDouble(key, value, &neighbor.obj_far_front_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.obj_far_rear_m") {
    return ApplyDouble(key, value, &neighbor.obj_far_rear_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.occ_enable") {
    return ApplyBool(key, value, &neighbor.occ_enable, line_num, error_message);
  }
  if (key == "lateral_escape.neighbor.occ_long_front_m") {
    return ApplyDouble(key, value, &neighbor.occ_long_front_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.occ_long_rear_m") {
    return ApplyDouble(key, value, &neighbor.occ_long_rear_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.occ_lat_range_m") {
    return ApplyDouble(key, value, &neighbor.occ_lat_range_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.occ_preview_time_sec") {
    return ApplyDouble(key, value, &neighbor.occ_preview_time_sec, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.occ_preview_dt_sec") {
    return ApplyDouble(key, value, &neighbor.occ_preview_dt_sec, line_num,
                       error_message);
  }
  if (key == "lateral_escape.neighbor.occ_point_min_dist_m") {
    return ApplyDouble(key, value, &neighbor.occ_point_min_dist_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.coverage_min_m") {
    return ApplyDouble(key, value, &lateral_escape.coverage_min_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.coverage_decel_mps2") {
    return ApplyDouble(key, value, &lateral_escape.coverage_decel_mps2,
                       line_num, error_message);
  }
  if (key == "lateral_escape.coverage_v_min_kph") {
    return ApplyDouble(key, value, &lateral_escape.coverage_v_min_kph, line_num,
                       error_message);
  }
  if (key == "lateral_escape.coverage_v_max_kph") {
    return ApplyDouble(key, value, &lateral_escape.coverage_v_max_kph, line_num,
                       error_message);
  }
  if (key == "lateral_escape.coverage_start_max_m") {
    return ApplyDouble(key, value, &lateral_escape.coverage_start_max_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.lateral_open_frames") {
    return ApplySize(key, value, &lateral_escape.lateral_open_frames, line_num,
                     error_message);
  }
  if (key == "lateral_escape.lateral_close_frames") {
    return ApplySize(key, value, &lateral_escape.lateral_close_frames, line_num,
                     error_message);
  }
  if (key == "virtual_scene.enabled") {
    return ApplyBool(key, value, &config->virtual_scene.enabled, line_num,
                     error_message);
  }
  if (key == "virtual_scene.active_scenario_id") {
    std::size_t scenario_id = 0;
    if (!ApplySize(key, value, &scenario_id, line_num, error_message)) {
      return false;
    }
    config->virtual_scene.active_scenario_id = static_cast<int32_t>(scenario_id);
    return true;
  }
  if (key == "virtual_scene.trigger") {
    if (!ParseVirtualSceneTrigger(value, &config->virtual_scene.trigger)) {
      SetError(line_num, "invalid virtual scene trigger for " + key,
               error_message);
      return false;
    }
    return true;
  }
  if (key == "virtual_scene.on_time_delay_sec") {
    if (!ApplyDouble(key, value, &config->virtual_scene.on_time_delay_sec,
                     line_num, error_message)) {
      return false;
    }
    if (config->virtual_scene.on_time_delay_sec < 0.0) {
      SetError(line_num, "virtual_scene.on_time_delay_sec must be >= 0",
               error_message);
      return false;
    }
    return true;
  }
  if (key == "virtual_scene.library_file") {
    return ApplyString(key, value, &config->virtual_scene.library_file,
                       line_num, error_message);
  }
  if (key == "virtual_scene.offset.enabled") {
    return ApplyBool(key, value, &config->virtual_scene.offset.enabled,
                     line_num, error_message);
  }
  if (key == "virtual_scene.roi_offset.x_min") {
    return ApplyDouble(key, value, &config->virtual_scene.roi_offset.x_min,
                       line_num, error_message);
  }
  if (key == "virtual_scene.roi_offset.x_max") {
    return ApplyDouble(key, value, &config->virtual_scene.roi_offset.x_max,
                       line_num, error_message);
  }
  if (key == "virtual_scene.roi_offset.y_min") {
    return ApplyDouble(key, value, &config->virtual_scene.roi_offset.y_min,
                       line_num, error_message);
  }
  if (key == "virtual_scene.roi_offset.y_max") {
    return ApplyDouble(key, value, &config->virtual_scene.roi_offset.y_max,
                       line_num, error_message);
  }
  if (key == "virtual_scene.offset.y_offset") {
    return ApplyDouble(key, value, &config->virtual_scene.offset.y_offset,
                       line_num, error_message);
  }
  SetError(line_num, "unknown config key " + key, error_message);
  return false;
}

}  // namespace

namespace {

bool TractorBodyFromTruckConfig(double* front_m, double* rear_m,
                                double* half_width_m) {
  const auto& tractor =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (front_m == nullptr || rear_m == nullptr || half_width_m == nullptr) {
    return false;
  }
  if (tractor.has_rear_axle_to_center() && tractor.has_front_edge_to_center()) {
    *front_m = tractor.rear_axle_to_center() + tractor.front_edge_to_center();
  } else if (tractor.has_wheel_base() && tractor.has_front_overhang_length()) {
    *front_m = tractor.wheel_base() + tractor.front_overhang_length();
  } else {
    return false;
  }
  if (tractor.has_back_overhang_length()) {
    *rear_m = tractor.back_overhang_length();
  } else if (tractor.has_back_edge_to_center() &&
             tractor.has_rear_axle_to_center()) {
    *rear_m = tractor.back_edge_to_center() - tractor.rear_axle_to_center();
  } else {
    return false;
  }
  if (tractor.has_width() && tractor.width() > 0.0) {
    *half_width_m = 0.5 * tractor.width();
  } else if (tractor.has_left_edge_to_center() &&
             tractor.left_edge_to_center() > 0.0) {
    *half_width_m = tractor.left_edge_to_center();
  } else {
    return false;
  }
  return *front_m > 0.0 && *rear_m >= 0.0 && *half_width_m > 0.0;
}

bool TrailerBodyFromTruckConfig(double* hitch_to_axle_m, double* front_m,
                                double* rear_m, double* half_width_m) {
  const auto& trailer =
      pnc::TruckConfigProvider::GetConfig().trailer_config();
  if (hitch_to_axle_m == nullptr || front_m == nullptr || rear_m == nullptr ||
      half_width_m == nullptr) {
    return false;
  }
  if (!trailer.has_wheel_base() || trailer.wheel_base() <= 0.0) {
    return false;
  }
  *hitch_to_axle_m = trailer.wheel_base();
  if (trailer.has_rear_axle_to_center() && trailer.has_front_edge_to_center()) {
    *front_m = trailer.rear_axle_to_center() + trailer.front_edge_to_center();
  } else if (trailer.has_front_overhang_length()) {
    *front_m = trailer.wheel_base() + trailer.front_overhang_length();
  } else {
    return false;
  }
  if (trailer.has_back_overhang_length()) {
    *rear_m = trailer.back_overhang_length();
  } else if (trailer.has_back_edge_to_center() &&
             trailer.has_rear_axle_to_center()) {
    *rear_m = trailer.back_edge_to_center() - trailer.rear_axle_to_center();
  } else {
    return false;
  }
  if (trailer.has_width() && trailer.width() > 0.0) {
    *half_width_m = 0.5 * trailer.width();
  } else if (trailer.has_left_edge_to_center() &&
             trailer.left_edge_to_center() > 0.0) {
    *half_width_m = trailer.left_edge_to_center();
  } else {
    return false;
  }
  return *front_m > 0.0 && *rear_m >= 0.0 && *half_width_m > 0.0;
}

}  // namespace

void ApplyTruckConfigGeometry(SafetyGuardianConfig* config) {
  if (config == nullptr) {
    return;
  }

  double front_m = 0.0;
  double rear_m = 0.0;
  double half_width_m = 0.0;
  if (TractorBodyFromTruckConfig(&front_m, &rear_m, &half_width_m)) {
    config->ego_region_map.ego_front_offset_m = front_m;
    config->ego_region_map.ego_rear_offset_m = rear_m;
    config->ego_region_map.ego_half_width_m = half_width_m;
    config->prediction_obstacle_collision.ego_front_offset_m = front_m;
    config->prediction_obstacle_collision.ego_rear_offset_m = rear_m;
    config->prediction_obstacle_collision.ego_half_width_m = half_width_m;
    config->occ_collision.ego_front_offset_m = front_m;
    config->occ_collision.ego_rear_offset_m = rear_m;
    config->occ_collision.ego_half_width_m = half_width_m;
    config->planning_monitor.crosslane_ego_half_width_m = half_width_m;
    config->planning_monitor.road_departure_ego_half_width_m = half_width_m;
  } else {
    AWARN << "truck_config tractor geometry unavailable, using conf fallback";
  }

  const auto& truck = pnc::TruckConfigProvider::GetConfig();
  if (truck.has_tractor_rear_axle_to_hitch()) {
    config->trailer_collision.tractor_rear_axle_to_hitch_m =
        truck.tractor_rear_axle_to_hitch();
  }
  double hitch_to_axle_m = 0.0;
  if (TrailerBodyFromTruckConfig(&hitch_to_axle_m, &front_m, &rear_m,
                                 &half_width_m)) {
    config->trailer_collision.hitch_to_trailer_axle_m = hitch_to_axle_m;
    config->trailer_collision.trailer_front_offset_m = front_m;
    config->trailer_collision.trailer_rear_offset_m = rear_m;
    config->trailer_collision.trailer_half_width_m = half_width_m;
  } else {
    AWARN << "truck_config trailer geometry unavailable, using conf fallback";
  }
  if (truck.tractor_config().has_wheel_base() &&
      truck.tractor_config().wheel_base() > 0.0) {
    config->dynamics_monitor.drifting_wheel_base_m =
        truck.tractor_config().wheel_base();
  }

  AINFO << "truck_config geometry tractor front="
        << config->ego_region_map.ego_front_offset_m
        << " rear=" << config->ego_region_map.ego_rear_offset_m
        << " half_w=" << config->ego_region_map.ego_half_width_m
        << " trailer hitch="
        << config->trailer_collision.tractor_rear_axle_to_hitch_m
        << " axle=" << config->trailer_collision.hitch_to_trailer_axle_m
        << " front=" << config->trailer_collision.trailer_front_offset_m
        << " rear=" << config->trailer_collision.trailer_rear_offset_m
        << " half_w=" << config->trailer_collision.trailer_half_width_m;
}

bool LoadSafetyGuardianConfig(const std::string &file_path,
                              SafetyGuardianConfig *config,
                              std::string *error_message) {
  if (config == nullptr) {
    if (error_message != nullptr) {
      *error_message = "config is null";
    }
    return false;
  }
  if (file_path.empty()) {
    ApplyTruckConfigGeometry(config);
    return true;
  }

  std::ifstream input(file_path);
  if (!input.is_open()) {
    if (error_message != nullptr) {
      *error_message = "failed to open config file: " + file_path;
    }
    return false;
  }

  struct ConfigEntry {
    std::string key;
    std::string value;
    std::size_t line_num = 0;
  };
  std::vector<ConfigEntry> entries;
  std::string line;
  std::size_t line_num = 0;
  while (std::getline(input, line)) {
    ++line_num;
    const std::size_t comment_pos = line.find('#');
    if (comment_pos != std::string::npos) {
      line = line.substr(0, comment_pos);
    }
    line = Trim(line);
    if (line.empty()) {
      continue;
    }

    std::size_t delimiter_pos = line.find('=');
    if (delimiter_pos == std::string::npos) {
      delimiter_pos = line.find(':');
    }
    if (delimiter_pos == std::string::npos) {
      SetError(line_num, "missing key/value delimiter", error_message);
      return false;
    }

    const std::string key = Trim(line.substr(0, delimiter_pos));
    const std::string value = Trim(line.substr(delimiter_pos + 1));
    if (key.empty() || value.empty()) {
      SetError(line_num, "empty key or value", error_message);
      return false;
    }
    entries.push_back(ConfigEntry{key, value, line_num});
  }

  const auto has_key = [&entries](const std::string &target) {
    return std::any_of(
        entries.begin(), entries.end(),
        [&target](const ConfigEntry &entry) { return entry.key == target; });
  };
  const bool has_new_configured_level =
      has_key("control_permission.configured_level");
  const bool has_new_recovery_stable_sec =
      has_key("control_permission.recovery_stable_sec");
  for (const auto &entry : entries) {
    if (entry.key == "control_authority.configured_level" &&
        has_new_configured_level) {
      continue;
    }
    if (entry.key == "control_authority.recovery_stable_sec" &&
        has_new_recovery_stable_sec) {
      continue;
    }
    if (!ApplyConfigValue(entry.key, entry.value, config, entry.line_num,
                          error_message)) {
      return false;
    }
  }
  ApplyTruckConfigGeometry(config);
  return true;
}

bool LoadStanleyControllerConf(
    const std::string &guardian_conf_path, const std::string &stanley_file,
    deepway::control::StanleyControllerConf *conf, std::string *error_message) {
  if (conf == nullptr) {
    if (error_message != nullptr) {
      *error_message = "stanley conf is null";
    }
    return false;
  }
  std::string path = stanley_file;
  if (path.empty()) {
    path = "stanley_controller_conf.pb.txt";
  }
  const bool absolute = !path.empty() && path.front() == '/';
  if (!absolute) {
    std::string dir;
    if (!guardian_conf_path.empty()) {
      const auto slash = guardian_conf_path.find_last_of('/');
      if (slash != std::string::npos) {
        dir = guardian_conf_path.substr(0, slash + 1);
      }
    }
#ifdef SAFETY_GUARDIAN_STANLEY_CONF_DIR
    if (dir.empty()) {
      dir = std::string(SAFETY_GUARDIAN_STANLEY_CONF_DIR) + "/";
    }
#endif
    path = dir + path;
  }
  if (!pnc::File::GetProtoConfig(path, conf)) {
    if (error_message != nullptr) {
      *error_message = "failed to load stanley controller conf: " + path;
    }
    return false;
  }
  return true;
}

namespace {

std::string ResolveGuardianSiblingFile(const std::string& guardian_conf_path,
                                       const std::string& file_name) {
  std::string path = file_name;
  if (path.empty()) {
    return path;
  }
  const bool absolute = path.front() == '/';
  if (absolute) {
    return path;
  }
  std::string dir;
  if (!guardian_conf_path.empty()) {
    const auto slash = guardian_conf_path.find_last_of('/');
    if (slash != std::string::npos) {
      dir = guardian_conf_path.substr(0, slash + 1);
    }
  }
#ifdef SAFETY_GUARDIAN_STANLEY_CONF_DIR
  if (dir.empty()) {
    dir = std::string(SAFETY_GUARDIAN_STANLEY_CONF_DIR) + "/";
  }
#endif
  return dir + path;
}

}  // namespace

bool LoadVirtualSceneLibrary(const std::string& guardian_conf_path,
                             const std::string& library_file,
                             VirtualSceneLibrary* library,
                             std::string* error_message) {
  if (library == nullptr) {
    if (error_message != nullptr) {
      *error_message = "virtual scene library is null";
    }
    return false;
  }
  std::string path = library_file;
  if (path.empty()) {
    path = "virtual_scene_library.pb.txt";
  }
  path = ResolveGuardianSiblingFile(guardian_conf_path, path);
  if (!pnc::File::GetProtoConfig(path, library)) {
    if (error_message != nullptr) {
      *error_message = "failed to load virtual scene library: " + path;
    }
    return false;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
