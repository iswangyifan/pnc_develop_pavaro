/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/config/safety_guardian_config_loader.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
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

bool ParseRiskSeverity(const std::string &text, RiskSeverity *severity) {
  if (severity == nullptr) {
    return false;
  }
  std::string upper;
  upper.reserve(text.size());
  for (char ch : text) {
    upper.push_back(
        static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
  }
  if (upper == "NONE") {
    *severity = RiskSeverity::NONE;
    return true;
  }
  if (upper == "WARNING") {
    *severity = RiskSeverity::WARNING;
    return true;
  }
  if (upper == "IMMINENT") {
    *severity = RiskSeverity::IMMINENT;
    return true;
  }
  if (upper == "CRITICAL") {
    *severity = RiskSeverity::CRITICAL;
    return true;
  }
  return false;
}

bool ParseObstacleDirectionSource(const std::string &text,
                                 ObstacleDirectionSource *source) {
  if (source == nullptr) {
    return false;
  }
  std::string lower;
  lower.reserve(text.size());
  for (char ch : text) {
    lower.push_back(
        static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
  }
  if (lower == "native") {
    *source = ObstacleDirectionSource::kNative;
    return true;
  }
  if (lower == "kalman") {
    *source = ObstacleDirectionSource::kKalman;
    return true;
  }
  if (lower == "fitted") {
    *source = ObstacleDirectionSource::kFitted;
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

  // Runtime / gate
  if (key == "require_hnp_ready_to_run") {
    return ApplyBool(key, value, &config->require_hnp_ready_to_run, line_num,
                     error_message);
  }
  // Compat: removed alert-only control gate; accept and ignore.
  if (key == "hnp_not_ready_control_permission") {
    bool ignored = false;
    return ApplyBool(key, value, &ignored, line_num, error_message);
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
  if (key == "risk.confirmation_max_gap_sec") {
    return ApplyDouble(key, value, &config->risk.confirmation_max_gap_sec,
                       line_num, error_message);
  }
  if (key == "risk.min_obstacle_tracking_times_for_upgrade") {
    return ApplySize(
        key, value, &config->risk.min_obstacle_tracking_times_for_upgrade,
        line_num, error_message);
  }
  if (key == "risk.allow_non_primary_imminent_control") {
    return ApplyBool(key, value,
                     &config->risk.allow_non_primary_imminent_control, line_num,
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
  if (key == "world_model.prediction_future_tolerance_sec") {
    return ApplyDouble(key, value,
                       &config->world_model.prediction_future_tolerance_sec,
                       line_num, error_message);
  }
  if (key == "world_model.debug_road_boundary_offset_enabled") {
    return ApplyBool(key, value,
                     &config->world_model.debug_road_boundary_offset_enabled,
                     line_num, error_message);
  }
  if (key == "world_model.debug_road_boundary_left_offset_m") {
    return ApplyDouble(key, value,
                       &config->world_model.debug_road_boundary_left_offset_m,
                       line_num, error_message);
  }
  if (key == "world_model.debug_road_boundary_right_offset_m") {
    return ApplyDouble(key, value,
                       &config->world_model.debug_road_boundary_right_offset_m,
                       line_num, error_message);
  }
  if (key == "world_model.debug_lead_backward_offset_enabled") {
    return ApplyBool(key, value,
                     &config->world_model.debug_lead_backward_offset_enabled,
                     line_num, error_message);
  }
  if (key == "world_model.debug_lead_backward_offset_m") {
    return ApplyDouble(key, value,
                       &config->world_model.debug_lead_backward_offset_m,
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
  if (key == "ego_predicted_trajectory.yaw_rate_kappa_blend_enable") {
    return ApplyBool(key, value,
                     &ego_predicted_trajectory.yaw_rate_kappa_blend_enable,
                     line_num, error_message);
  }
  // Deprecated aliases → kappa_blend_enable.
  if (key == "ego_predicted_trajectory.yaw_rate_lead_history_blend_enable" ||
      key == "ego_predicted_trajectory.yaw_rate_plan_blend_enable") {
    return ApplyBool(key, value,
                     &ego_predicted_trajectory.yaw_rate_kappa_blend_enable,
                     line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_profile_mode") {
    std::size_t mode = 0;
    if (!ApplySize(key, value, &mode, line_num, error_message)) {
      return false;
    }
    ego_predicted_trajectory.yaw_rate_kappa_blend_enable = (mode != 0);
    return true;
  }
  if (key == "ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_blend_time_sec") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.yaw_rate_blend_time_sec,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight, line_num,
        error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_curve_enter_radps") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.yaw_rate_curve_enter_radps,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_curve_full_radps") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.yaw_rate_curve_full_radps,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec_curve") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_kappa_blend_hold_sec_curve, line_num,
        error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_blend_time_sec_curve") {
    return ApplyDouble(
        key, value, &ego_predicted_trajectory.yaw_rate_blend_time_sec_curve,
        line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight_curve") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_kappa_blend_max_weight_curve,
        line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_curve_u_filter_time_constant_sec") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_curve_u_filter_time_constant_sec,
        line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory."
      "yaw_rate_curve_u_filter_time_constant_sec_down") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory
             .yaw_rate_curve_u_filter_time_constant_sec_down,
        line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_curve_u_max_step") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.yaw_rate_curve_u_max_step,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_curve_u_max_step_down") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.yaw_rate_curve_u_max_step_down,
                       line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_kappa_path_filter_time_constant_sec") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_kappa_path_filter_time_constant_sec,
        line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_kappa_path_sample_ds_m") {
    return ApplyDouble(
        key, value, &ego_predicted_trajectory.yaw_rate_kappa_path_sample_ds_m,
        line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_rollout_filter_time_constant_sec") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_rollout_filter_time_constant_sec,
        line_num, error_message);
  }
  // Deprecated bicycle δ̇ params: ignored.
  if (key == "ego_predicted_trajectory.yaw_rate_steer_angle_abs_max_rad" ||
      key == "ego_predicted_trajectory.yaw_rate_steer_rate_horizon_sec" ||
      key == "ego_predicted_trajectory.yaw_rate_max_abs_yaw_accel_radps2") {
    double ignored = 0.0;
    return ApplyDouble(key, value, &ignored, line_num, error_message);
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
  // Deprecated: ignored (use delta_table / bicycle_band switches).
  if (key == "ego_predicted_trajectory.yaw_rate_steer_validate_enabled") {
    bool ignored = false;
    return ApplyBool(key, value, &ignored, line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_steer_delta_table_enabled") {
    return ApplyBool(
        key, value,
        &ego_predicted_trajectory.yaw_rate_steer_delta_table_enabled, line_num,
        error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_steer_bicycle_band_enabled") {
    return ApplyBool(
        key, value,
        &ego_predicted_trajectory.yaw_rate_steer_bicycle_band_enabled, line_num,
        error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_steer_bicycle_abs_tol_radps") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_steer_bicycle_abs_tol_radps,
        line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_steer_validate_min_speed_mps") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_steer_validate_min_speed_mps,
        line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_steer_delta_deadzone_radps") {
    return ApplyDouble(
        key, value,
        &ego_predicted_trajectory.yaw_rate_steer_delta_deadzone_radps,
        line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_steer_delta_eps_deg") {
    return ApplyDouble(key, value,
                       &ego_predicted_trajectory.yaw_rate_steer_delta_eps_deg,
                       line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_steer_delta_speed_mps") {
    return ApplyDoubleList(
        key, value, &ego_predicted_trajectory.yaw_rate_steer_delta_speed_mps,
        line_num, error_message);
  }
  if (key == "ego_predicted_trajectory.yaw_rate_steer_delta_abs_deg") {
    return ApplyDoubleList(
        key, value, &ego_predicted_trajectory.yaw_rate_steer_delta_abs_deg,
        line_num, error_message);
  }
  if (key ==
      "ego_predicted_trajectory.yaw_rate_steer_delta_max_dw_radps") {
    return ApplyDoubleList(
        key, value,
        &ego_predicted_trajectory.yaw_rate_steer_delta_max_dw_radps, line_num,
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

  auto &ego_geometry = config->ego_geometry;
  if (key == "ego_geometry.ego_half_width_m") {
    return ApplyDouble(key, value, &ego_geometry.ego_half_width_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.ego_front_offset_m") {
    return ApplyDouble(key, value, &ego_geometry.ego_front_offset_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.ego_rear_offset_m") {
    return ApplyDouble(key, value, &ego_geometry.ego_rear_offset_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.collision_buffer_m") {
    return ApplyDouble(key, value, &ego_geometry.collision_buffer_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.enable_side_mirrors") {
    return ApplyBool(key, value, &ego_geometry.enable_side_mirrors, line_num,
                     error_message);
  }
  if (key == "ego_geometry.mirror_protrusion_m") {
    return ApplyDouble(key, value, &ego_geometry.mirror_protrusion_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.mirror_length_m") {
    return ApplyDouble(key, value, &ego_geometry.mirror_length_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.mirror_rear_of_front_m") {
    return ApplyDouble(key, value, &ego_geometry.mirror_rear_of_front_m,
                       line_num, error_message);
  }
  if (key == "ego_geometry.mirror_collision_buffer_m") {
    return ApplyDouble(key, value, &ego_geometry.mirror_collision_buffer_m,
                       line_num, error_message);
  }
  auto &trailer = ego_geometry.trailer;
  if (key == "ego_geometry.trailer.enabled") {
    return ApplyBool(key, value, &trailer.enabled, line_num, error_message);
  }
  if (key == "ego_geometry.trailer.tractor_rear_axle_to_hitch_m") {
    return ApplyDouble(key, value, &trailer.tractor_rear_axle_to_hitch_m,
                       line_num, error_message);
  }
  if (key == "ego_geometry.trailer.hitch_to_trailer_axle_m") {
    return ApplyDouble(key, value, &trailer.hitch_to_trailer_axle_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.trailer.trailer_front_offset_m") {
    return ApplyDouble(key, value, &trailer.trailer_front_offset_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.trailer.trailer_rear_offset_m") {
    return ApplyDouble(key, value, &trailer.trailer_rear_offset_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.trailer.trailer_half_width_m") {
    return ApplyDouble(key, value, &trailer.trailer_half_width_m, line_num,
                       error_message);
  }
  if (key == "ego_geometry.trailer.angle_source") {
    std::string mode;
    mode.reserve(value.size());
    for (char ch : value) {
      mode.push_back(
          static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    if (mode == "auto") {
      trailer.angle_source = TrailerAngleSourceMode::kAuto;
      return true;
    }
    if (mode == "detection") {
      trailer.angle_source = TrailerAngleSourceMode::kDetection;
      return true;
    }
    if (mode == "history") {
      trailer.angle_source = TrailerAngleSourceMode::kHistory;
      return true;
    }
    SetError(line_num,
             "ego_geometry.trailer.angle_source must be auto|detection|history",
             error_message);
    return false;
  }

  auto &ego_region_map = config->ego_region_map;
  if (key == "ego_region_map.enabled") {
    return ApplyBool(key, value, &ego_region_map.enabled, line_num,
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
  if (key == "ego_region_map.front_driving_clamp_to_lead") {
    return ApplyBool(key, value, &ego_region_map.front_driving_clamp_to_lead,
                     line_num, error_message);
  }
  if (key == "ego_region_map.front_driving_lead_bound_margin_m") {
    return ApplyDouble(key, value,
                       &ego_region_map.front_driving_lead_bound_margin_m,
                       line_num, error_message);
  }
  if (key == "ego_region_map.front_driving_past_lead_decel_mps2") {
    // Removed: past-lead IMM raise lives on front_vehicle / front_vru.
    return true;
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
  if (key == "ego_region_map.crossing_lane_count") {
    return ApplyDouble(key, value, &ego_region_map.crossing_lane_count, line_num,
                       error_message);
  }

  auto &prediction_processing = config->prediction_obstacle_processing;
  auto& speed_accel = prediction_processing.speed_accel;
  const std::pair<const char*, double*> speed_accel_parameters[] = {
      {"jerk_std_mps3", &speed_accel.jerk_std_mps3},
      {"measurement_std_mps", &speed_accel.measurement_std_mps},
      {"initial_accel_std_mps2", &speed_accel.initial_accel_std_mps2},
      {"accel_limit_mps2", &speed_accel.accel_limit_mps2},
      {"min_dt_sec", &speed_accel.min_dt_sec},
      {"max_gap_sec", &speed_accel.max_gap_sec},
      {"innovation_gate_sigma", &speed_accel.innovation_gate_sigma},
      {"innovation_gate_mps", &speed_accel.innovation_gate_mps},
      {"innovation_soft_gate_sigma", &speed_accel.innovation_soft_gate_sigma}};
  for (const auto& parameter : speed_accel_parameters) {
    if (key == std::string("prediction_obstacle_processing.speed_accel.") + parameter.first) {
      return ApplyDouble(key, value, parameter.second, line_num, error_message);
    }
  }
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
  if (key == "prediction_obstacle_processing.time_alignment_enabled") {
    return ApplyBool(key, value, &prediction_processing.time_alignment_enabled,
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
  if (key == "prediction_obstacle_processing.history_window_sec") {
    return ApplyDouble(key, value, &prediction_processing.history_window_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_fit_debug_enabled") {
    return ApplyBool(key, value, &prediction_processing.frenet_fit_debug_enabled,
                     line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.fitted_min_points") {
    return ApplySize(key, value, &prediction_processing.fitted_min_points,
                     line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.fitted_min_dt_sec") {
    return ApplyDouble(key, value, &prediction_processing.fitted_min_dt_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.fitted_min_displacement_m") {
    return ApplyDouble(key, value,
                       &prediction_processing.fitted_min_displacement_m,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.fitted_min_speed_mps") {
    return ApplyDouble(key, value, &prediction_processing.fitted_min_speed_mps,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.risk_triggered_frenet_fit_enabled") {
    return ApplyBool(key, value,
                     &prediction_processing.risk_triggered_frenet_fit_enabled,
                     line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.risk_triggered_frenet_fit_hold_sec") {
    return ApplyDouble(key, value,
                       &prediction_processing.risk_triggered_frenet_fit_hold_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_fit_max_heading_diff_deg") {
    return ApplyDouble(key, value,
                       &prediction_processing.frenet_fit_max_heading_diff_deg,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_fit_heading_resume_deg") {
    return ApplyDouble(key, value,
                       &prediction_processing.frenet_fit_heading_resume_deg,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_fit_heading_resume_hold_sec") {
    return ApplyDouble(key, value,
                       &prediction_processing.frenet_fit_heading_resume_hold_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_lateral_decay.enabled") {
    return ApplyBool(key, value, &prediction_processing.frenet_lateral_decay.enabled,
                     line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_lateral_decay.hold_sec") {
    return ApplyDouble(key, value,
                       &prediction_processing.frenet_lateral_decay.hold_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_lateral_decay.tau_sec") {
    return ApplyDouble(key, value,
                       &prediction_processing.frenet_lateral_decay.tau_sec,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_lateral_decay.full_angle_deg") {
    return ApplyDouble(key, value,
                       &prediction_processing.frenet_lateral_decay.full_angle_deg,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.frenet_lateral_decay.zero_angle_deg") {
    return ApplyDouble(key, value,
                       &prediction_processing.frenet_lateral_decay.zero_angle_deg,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.yaw_rate_prediction_enabled") {
    return ApplyBool(key, value,
                     &prediction_processing.yaw_rate_prediction_enabled,
                     line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.yaw_rate_fit_residual_gate_deg") {
    return ApplyDouble(key, value,
                       &prediction_processing.yaw_rate_fit_residual_gate_deg,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.yaw_rate_min_abs_degps") {
    return ApplyDouble(key, value,
                       &prediction_processing.yaw_rate_min_abs_degps,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.yaw_rate_min_relative_heading_deg") {
    return ApplyDouble(key, value,
                       &prediction_processing.yaw_rate_min_relative_heading_deg,
                       line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing.yaw_rate_max_heading_motion_diff_deg") {
    return ApplyDouble(
        key, value, &prediction_processing.yaw_rate_max_heading_motion_diff_deg,
        line_num, error_message);
  }

  if (key == "prediction_obstacle_processing.history_static_speed_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.history_static_speed_mps,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.history_moving_speed_mps") {
    return ApplyDouble(key, value,
                       &prediction_processing.history_moving_speed_mps,
                       line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing.history_static_max_displacement_m") {
    return ApplyDouble(key, value,
                       &prediction_processing.history_static_max_displacement_m,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.history_fit_residual_gate_m") {
    return ApplyDouble(key, value,
                       &prediction_processing.history_fit_residual_gate_m,
                       line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.history_max_sample_gap_sec") {
    return ApplyDouble(key, value,
                       &prediction_processing.history_max_sample_gap_sec,
                       line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing.history_pose_max_extrapolation_sec") {
    return ApplyDouble(
        key, value, &prediction_processing.history_pose_max_extrapolation_sec,
        line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.history_static_confirm_samples") {
    return ApplySize(key, value,
                     &prediction_processing.history_static_confirm_samples,
                     line_num, error_message);
  }
  if (key == "prediction_obstacle_processing.history_moving_confirm_samples") {
    return ApplySize(key, value,
                     &prediction_processing.history_moving_confirm_samples,
                     line_num, error_message);
  }

  if (key == "prediction_obstacle_processing.history_max_dimension_change_m") {
    return ApplyDouble(key, value,
                       &prediction_processing.history_max_dimension_change_m,
                       line_num, error_message);
  }
  if (key ==
      "prediction_obstacle_processing.history_max_dimension_change_ratio") {
    return ApplyDouble(
        key, value, &prediction_processing.history_max_dimension_change_ratio,
        line_num, error_message);
  }

  auto &free_space = config->free_space;
  if (key == "freespace.enabled") {
    return ApplyBool(key, value, &free_space.enabled, line_num, error_message);
  }
  if (key == "freespace.occ_enabled") {
    return ApplyBool(key, value, &free_space.occ_enabled, line_num,
                     error_message);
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

  // Risk assessment
  auto &planning = config->planning_trajectory_sanity;
  if (key == "planning.enabled") {
    return ApplyBool(key, value, &planning.enabled, line_num, error_message);
  }
  if (key == "planning.topic_timeout_sec") {
    return ApplyDouble(key, value, &planning.topic_timeout_sec, line_num,
                       error_message);
  }
  if (key == "planning.input_hnp_control_grace_sec") {
    return ApplyDouble(key, value, &planning.input_hnp_control_grace_sec,
                       line_num, error_message);
  }
  if (key == "planning.input_missing_consecutive_frames") {
    return ApplySize(key, value, &planning.input_missing_consecutive_frames,
                     line_num, error_message);
  }
  if (key == "planning.min_trajectory_point_count") {
    return ApplySize(key, value, &planning.min_trajectory_point_count, line_num,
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
  if (key == "planning.max_time_gap_sec") {
    return ApplyDouble(key, value, &planning.max_time_gap_sec, line_num,
                       error_message);
  }
  if (key == "planning.lead_follow_consistency_enabled") {
    return ApplyBool(key, value, &planning.lead_follow_consistency_enabled,
                     line_num, error_message);
  }
  if (key == "planning.lead_follow_max_lateral_offset_m") {
    return ApplyDouble(key, value, &planning.lead_follow_max_lateral_offset_m,
                       line_num, error_message);
  }
  if (key == "planning.lead_follow_sample_s_min_m") {
    return ApplyDouble(key, value, &planning.lead_follow_sample_s_min_m,
                       line_num, error_message);
  }
  if (key == "planning.lead_follow_sample_s_max_m") {
    return ApplyDouble(key, value, &planning.lead_follow_sample_s_max_m,
                       line_num, error_message);
  }
  if (key == "planning.lead_follow_deviation_suppress_hold_sec") {
    return ApplyDouble(
        key, value, &planning.lead_follow_deviation_suppress_hold_sec, line_num,
        error_message);
  }
  if (key == "planning.lead_follow_deviation_source_mask") {
    std::size_t parsed = 0;
    if (!ApplySize(key, value, &parsed, line_num, error_message)) {
      return false;
    }
    if (parsed > 0xffffffffu) {
      SetError(line_num, "lead_follow_deviation_source_mask out of uint32 range",
               error_message);
      return false;
    }
    planning.lead_follow_deviation_source_mask = static_cast<uint32_t>(parsed);
    return true;
  }
  if (key == "planning.safety_steering_suppress_hold_sec") {
    return ApplyDouble(key, value, &planning.safety_steering_suppress_hold_sec,
                       line_num, error_message);
  }
  if (key == "planning.lead_follow_consecutive_frames") {
    return ApplySize(key, value, &planning.lead_follow_consecutive_frames,
                     line_num, error_message);
  }

  auto &lane_deviation = config->lane_deviation;
  if (key == "lane_deviation.path_lateral_eps_m" ||
      key == "planning_monitor.path_lateral_eps_m") {
    return ApplyDouble(key, value, &lane_deviation.path_lateral_eps_m, line_num,
                       error_message);
  }
  if (key == "lane_deviation.path_sample_s_min_m" ||
      key == "planning_monitor.path_sample_s_min_m") {
    return ApplyDouble(key, value, &lane_deviation.path_sample_s_min_m,
                       line_num, error_message);
  }
  if (key == "lane_deviation.path_sample_s_max_m" ||
      key == "planning_monitor.path_sample_s_max_m") {
    return ApplyDouble(key, value, &lane_deviation.path_sample_s_max_m,
                       line_num, error_message);
  }
  // Deprecated always-on intent suppress switches (ignored).
  if (key == "lane_deviation.sway_suppress_on_path_lateral" ||
      key == "planning_monitor.sway_suppress_on_path_lateral" ||
      key == "planning_monitor.sway_suppress_on_lane_change" ||
      key == "planning_monitor.sway_suppress_on_turn_signal") {
    return true;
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
  if (key == "planning_monitor.sway_pair_window_sec") {
    return ApplyDouble(key, value, &planning_monitor.sway_pair_window_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_total_window_sec") {
    return ApplyDouble(key, value, &planning_monitor.sway_total_window_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_upgrade_enabled") {
    return ApplyBool(key, value, &planning_monitor.sway_upgrade_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_min_half_cycle_sec") {
    return ApplyDouble(key, value, &planning_monitor.sway_min_half_cycle_sec,
                       line_num, error_message);
  }
  // Compat: Type A HNP gate removed; accept and ignore.
  if (key == "planning_monitor.sway_type_a_hnp_control_only") {
    bool ignored = false;
    return ApplyBool(key, value, &ignored, line_num, error_message);
  }
  if (key == "planning_monitor.sway_heading_thresh_deg") {
    return ApplyDouble(key, value, &planning_monitor.sway_heading.thresh,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_heading_warn_count") {
    return ApplySize(key, value, &planning_monitor.sway_heading.warn_count,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_heading_brake_count") {
    return ApplySize(key, value, &planning_monitor.sway_heading.brake_count,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_heading_warn_ptp_deg") {
    return ApplyDouble(key, value, &planning_monitor.sway_heading.warn_ptp,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_heading_filter_alpha") {
    return ApplyDouble(key, value, &planning_monitor.sway_heading.filter_alpha,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_lat_thresh_m") {
    return ApplyDouble(key, value, &planning_monitor.sway_lat.thresh, line_num,
                       error_message);
  }
  if (key == "planning_monitor.sway_lat_warn_count") {
    return ApplySize(key, value, &planning_monitor.sway_lat.warn_count,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_lat_brake_count") {
    return ApplySize(key, value, &planning_monitor.sway_lat.brake_count,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_lat_warn_ptp_m") {
    return ApplyDouble(key, value, &planning_monitor.sway_lat.warn_ptp,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_lat_filter_alpha") {
    return ApplyDouble(key, value, &planning_monitor.sway_lat.filter_alpha,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_thresh_m") {
    return ApplyDouble(key, value, &planning_monitor.sway_corner.thresh,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_warn_count") {
    return ApplySize(key, value, &planning_monitor.sway_corner.warn_count,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_brake_count") {
    return ApplySize(key, value, &planning_monitor.sway_corner.brake_count,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_warn_ptp_m") {
    return ApplyDouble(key, value, &planning_monitor.sway_corner.warn_ptp,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_filter_alpha") {
    return ApplyDouble(key, value, &planning_monitor.sway_corner.filter_alpha,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_warn_dev_m") {
    return ApplyDouble(key, value, &planning_monitor.sway_corner_warn_dev_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_brake_dev_m") {
    return ApplyDouble(key, value, &planning_monitor.sway_corner_brake_dev_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_corner_dev_hold_frames") {
    return ApplySize(key, value, &planning_monitor.sway_corner_dev_hold_frames,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_yaw_warn_abs_dps") {
    return ApplyDouble(key, value, &planning_monitor.sway_yaw_warn_abs_dps,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_yaw_brake_abs_dps") {
    return ApplyDouble(key, value, &planning_monitor.sway_yaw_brake_abs_dps,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_yaw_abs_hold_frames") {
    return ApplySize(key, value, &planning_monitor.sway_yaw_abs_hold_frames,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_mag_max_same_sign_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_mag_max_same_sign_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.sway_type_b_curve_kappa_on") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_type_b_curve_kappa_on, line_num,
                       error_message);
  }
  if (key == "planning_monitor.sway_curve_suppress_hold_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_curve_suppress_hold_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.sway_curve_kappa_look_ahead_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_curve_kappa_look_ahead_sec,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_single_swing_enabled") {
    return ApplyBool(key, value, &planning_monitor.sway_single_swing_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.sway_single_swing_min_events") {
    return ApplySize(key, value,
                     &planning_monitor.sway_single_swing_min_events, line_num,
                     error_message);
  }
  if (key == "planning_monitor.sway_single_swing_excess_m") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_single_swing_excess_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.sway_single_swing_yaw_peak_dps") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_single_swing_yaw_peak_dps,
                       line_num, error_message);
  }
  if (key == "planning_monitor.sway_single_swing_yaw_window_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.sway_single_swing_yaw_window_sec,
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
  if (key == "planning_monitor.road_departure_upgrade_enabled") {
    return ApplyBool(key, value, &planning_monitor.road_departure_upgrade_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.min_ego_speed_mps") {
    return ApplyDouble(key, value, &planning_monitor.min_ego_speed_mps,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_margin_m") {
    return ApplyDouble(key, value, &planning_monitor.road_departure_margin_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_occ_guardrail_margin_m") {
    return ApplyDouble(
        key, value, &planning_monitor.road_departure_occ_guardrail_margin_m,
        line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_upgrade_margin_m") {
    return ApplyDouble(key, value, &planning_monitor.road_departure_upgrade_margin_m,
                       line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_occ_guardrail_upgrade_margin_m") {
    return ApplyDouble(
        key, value, &planning_monitor.road_departure_occ_guardrail_upgrade_margin_m,
        line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_predicted_occ_guardrail_enabled") {
    return ApplyBool(
        key, value,
        &planning_monitor.road_departure_predicted_occ_guardrail_enabled,
        line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_predicted_deduct_body_buffer") {
    return ApplyBool(
        key, value,
        &planning_monitor.road_departure_predicted_deduct_body_buffer,
        line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_prediction_report_ttc_sec") {
    return ApplyDouble(
        key, value,
        &planning_monitor.road_departure_prediction_report_ttc_sec, line_num,
        error_message);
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
  if (key ==
      "planning_monitor.road_departure_suppress_in_toll_scenario_enabled") {
    return ApplyBool(
        key, value,
        &planning_monitor.road_departure_suppress_in_toll_scenario_enabled,
        line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_plan_cross_check_enabled") {
    return ApplyBool(key, value,
                     &planning_monitor.road_departure_plan_cross_check_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_plan_clear_ttc_sec") {
    return ApplyDouble(key, value,
                       &planning_monitor.road_departure_plan_clear_ttc_sec,
                       line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_plan_trust_max_tracking_error_m") {
    return ApplyDouble(
        key, value,
        &planning_monitor.road_departure_plan_trust_max_tracking_error_m,
        line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_plan_max_abs_sample_x_m") {
    return ApplyDouble(
        key, value,
        &planning_monitor.road_departure_plan_max_abs_sample_x_m,
        line_num, error_message);
  }
  auto& curve_gate = planning_monitor.road_departure_curve_gate;
  if (key == "planning_monitor.road_departure_curve_gate.enabled") {
    return ApplyBool(key, value, &curve_gate.enabled, line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.enter_radius_m") {
    return ApplyDouble(key, value, &curve_gate.enter_radius_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.exit_radius_m") {
    return ApplyDouble(key, value, &curve_gate.exit_radius_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.lookahead_sec") {
    return ApplyDouble(key, value, &curve_gate.lookahead_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.min_lookahead_m") {
    return ApplyDouble(key, value, &curve_gate.min_lookahead_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.max_lookahead_m") {
    return ApplyDouble(key, value, &curve_gate.max_lookahead_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.sub_window_m") {
    return ApplyDouble(key, value, &curve_gate.sub_window_m, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.enter_hold_sec") {
    return ApplyDouble(key, value, &curve_gate.enter_hold_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.exit_hold_sec") {
    return ApplyDouble(key, value, &curve_gate.exit_hold_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.lane_id_settle_sec") {
    return ApplyDouble(key, value, &curve_gate.lane_id_settle_sec, line_num,
                       error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.invalid_hold_sec") {
    return ApplyDouble(key, value, &curve_gate.invalid_hold_sec, line_num,
                       error_message);
  }
  if (key ==
      "planning_monitor.road_departure_curve_gate.max_predicted_exceed_m") {
    return ApplyDouble(key, value, &curve_gate.max_predicted_exceed_m,
                       line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_curve_gate.use_planning_path_radius") {
    return ApplyBool(key, value, &curve_gate.use_planning_path_radius,
                     line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_curve_gate.use_motion_radius") {
    return ApplyBool(key, value, &curve_gate.use_motion_radius, line_num,
                     error_message);
  }
  if (key ==
      "planning_monitor.road_departure_curve_gate.motion_min_speed_mps") {
    return ApplyDouble(key, value, &curve_gate.motion_min_speed_mps, line_num,
                       error_message);
  }
  if (key ==
      "planning_monitor.road_departure_curve_gate.extra_confirm_frames") {
    return ApplySize(key, value, &curve_gate.extra_confirm_frames, line_num,
                     error_message);
  }
  if (key == "planning_monitor.road_departure_leader_untrust_enabled") {
    return ApplyBool(
        key, value, &planning_monitor.road_departure_leader_untrust_enabled,
        line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_leader_untrust_min_beyond_m") {
    return ApplyDouble(
        key, value,
        &planning_monitor.road_departure_leader_untrust_min_beyond_m,
        line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_leader_untrust_forward_m") {
    return ApplyDouble(
        key, value,
        &planning_monitor.road_departure_leader_untrust_forward_m, line_num,
        error_message);
  }
  if (key == "planning_monitor.road_departure_leader_untrust_back_m") {
    return ApplyDouble(
        key, value, &planning_monitor.road_departure_leader_untrust_back_m,
        line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_leader_untrust_max_lead_range_m") {
    return ApplyDouble(
        key, value,
        &planning_monitor.road_departure_leader_untrust_max_lead_range_m,
        line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_leader_untrust_platoon_enabled") {
    return ApplyBool(
        key, value,
        &planning_monitor.road_departure_leader_untrust_platoon_enabled,
        line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_leader_untrust_platoon_max_speed_mps") {
    return ApplyDouble(
        key, value,
        &planning_monitor.road_departure_leader_untrust_platoon_max_speed_mps,
        line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_leader_untrust_platoon_max_lead_distance_m") {
    return ApplyDouble(
        key, value,
        &planning_monitor
             .road_departure_leader_untrust_platoon_max_lead_distance_m,
        line_num, error_message);
  }
  if (key == "planning_monitor.road_departure_narrow_corridor_enabled") {
    return ApplyBool(key, value,
                     &planning_monitor.road_departure_narrow_corridor_enabled,
                     line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_narrow_corridor_max_side_clearance_m") {
    return ApplyDouble(
        key, value,
        &planning_monitor
             .road_departure_narrow_corridor_max_side_clearance_m,
        line_num, error_message);
  }
  if (key ==
      "planning_monitor.road_departure_lane_quality_untrust_enabled") {
    return ApplyBool(
        key, value,
        &planning_monitor.road_departure_lane_quality_untrust_enabled,
        line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_enabled") {
    return ApplyBool(key, value, &planning_monitor.hard_steering_enabled,
                     line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_min_ego_speed_mps") {
    return ApplyDouble(key, value,
                       &planning_monitor.hard_steering_min_ego_speed_mps,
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
  if (key == "planning_monitor.hard_steering_ff_kappa_look_ahead_sec") {
    return ApplyDouble(
        key, value, &planning_monitor.hard_steering_ff_kappa_look_ahead_sec,
        line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_limit_margin") {
    return ApplyDouble(key, value, &planning_monitor.hard_steering_limit_margin,
                       line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_kappa_limit_scale_x") {
    return ApplyDoubleList(
        key, value, &planning_monitor.hard_steering_kappa_limit_scale_x,
        line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_kappa_rate_scale_y") {
    return ApplyDoubleList(
        key, value, &planning_monitor.hard_steering_kappa_rate_scale_y,
        line_num, error_message);
  }
  if (key == "planning_monitor.hard_steering_kappa_residual_scale_y") {
    return ApplyDoubleList(
        key, value, &planning_monitor.hard_steering_kappa_residual_scale_y,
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
  if (key == "planning_monitor.hard_steering_speed_steer_residual_limit_x") {
    return ApplyDoubleList(
        key, value,
        &planning_monitor.hard_steering_speed_steer_residual_limit_x, line_num,
        error_message);
  }
  if (key == "planning_monitor.hard_steering_speed_steer_residual_limit_y") {
    return ApplyDoubleList(
        key, value,
        &planning_monitor.hard_steering_speed_steer_residual_limit_y, line_num,
        error_message);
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
  if (key == "dynamics_monitor.insufficient_braking_min_speed_mps") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.insufficient_braking_min_speed_mps,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.braking_tracking_intent_mps2") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.braking_tracking_intent_mps2,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.braking_tracking_margin_mps2") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.braking_tracking_margin_mps2,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.braking_tracking_hold_sec") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.braking_tracking_hold_sec, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.braking_tracking_grace_sec") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.braking_tracking_grace_sec, line_num,
                       error_message);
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
  if (key == "dynamics_monitor.slip_rate_min_speed_mps") {
    return ApplyDouble(key, value, &dynamics_monitor.slip_rate_min_speed_mps,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.slip_rate_threshold" ||
      key == "dynamics_monitor.front_left_slip_rate_threshold" ||
      key == "dynamics_monitor.front_right_slip_rate_threshold" ||
      key == "dynamics_monitor.rear_left_slip_rate_threshold" ||
      key == "dynamics_monitor.rear_right_slip_rate_threshold") {
    // Legacy per-corner rate keys map to the shared threshold.
    return ApplyDouble(key, value, &dynamics_monitor.slip_rate_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.slip_count_threshold" ||
      key == "dynamics_monitor.front_left_slip_count_threshold" ||
      key == "dynamics_monitor.front_right_slip_count_threshold" ||
      key == "dynamics_monitor.rear_left_slip_count_threshold" ||
      key == "dynamics_monitor.rear_right_slip_count_threshold") {
    // Legacy per-corner count keys map to the shared threshold.
    return ApplySize(key, value, &dynamics_monitor.slip_count_threshold,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.slippery_boost_slip_rate_threshold") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.slippery_boost_slip_rate_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.slippery_boost_slip_count_threshold") {
    return ApplySize(key, value,
                     &dynamics_monitor.slippery_boost_slip_count_threshold,
                     line_num, error_message);
  }
  if (key == "dynamics_monitor.slippery_wiper_boost_hold_sec") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.slippery_wiper_boost_hold_sec,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.slippery_wiper_status_code") {
    std::size_t code = 0;
    if (!ApplySize(key, value, &code, line_num, error_message)) {
      return false;
    }
    dynamics_monitor.slippery_wiper_status_code = static_cast<uint32_t>(code);
    return true;
  }
  if (key == "dynamics_monitor.vehicle_ltr_threshold") {
    return ApplyDouble(key, value, &dynamics_monitor.vehicle_ltr_threshold,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rollover_center_of_mass_height_m") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.rollover_center_of_mass_height_m,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rollover_com_height_full_m") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.rollover_com_height_full_m, line_num,
                       error_message);
  }
  if (key == "dynamics_monitor.rollover_mass_empty_kg") {
    return ApplyDouble(key, value, &dynamics_monitor.rollover_mass_empty_kg,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.rollover_mass_full_kg") {
    return ApplyDouble(key, value, &dynamics_monitor.rollover_mass_full_kg,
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
  if (key == "dynamics_monitor.drifting_max_steer_rate_radps") {
    return ApplyDouble(key, value,
                       &dynamics_monitor.drifting_max_steer_rate_radps,
                       line_num, error_message);
  }
  if (key == "dynamics_monitor.drifting_max_steer_rate_degps") {
    // Legacy key: convert deg/s → rad/s once.
    double degps = 0.0;
    if (!ApplyDouble(key, value, &degps, line_num, error_message)) {
      return false;
    }
    dynamics_monitor.drifting_max_steer_rate_radps = degps * M_PI / 180.0;
    return true;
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
  if (key == "collision.obstacle_buffer_m") {
    return ApplyDouble(key, value, &collision.obstacle_buffer_m, line_num,
                       error_message);
  }
  if (key == "collision.vru_obstacle_buffer_m") {
    return ApplyDouble(key, value, &collision.vru_obstacle_buffer_m, line_num,
                       error_message);
  }
  if (key == "collision.truck_obstacle_buffer_m") {
    return ApplyDouble(key, value, &collision.truck_obstacle_buffer_m, line_num,
                       error_message);
  }
  if (key == "collision.buffer_speed_kph") {
    return ApplyDoubleList(key, value, &collision.buffer_speed_kph, line_num,
                           error_message);
  }
  if (key == "collision.ego_buffer_m_by_speed") {
    return ApplyDoubleList(key, value, &collision.ego_buffer_m_by_speed,
                           line_num, error_message);
  }
  if (key == "collision.obstacle_buffer_m_by_speed") {
    return ApplyDoubleList(key, value, &collision.obstacle_buffer_m_by_speed,
                           line_num, error_message);
  }
  if (key == "collision.truck_obstacle_buffer_m_by_speed") {
    return ApplyDoubleList(key, value,
                           &collision.truck_obstacle_buffer_m_by_speed, line_num,
                           error_message);
  }
  if (key == "collision.vru_obstacle_buffer_m_by_speed") {
    return ApplyDoubleList(key, value, &collision.vru_obstacle_buffer_m_by_speed,
                           line_num, error_message);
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
  if (key == "collision.yaw_rate_collision_horizon_sec") {
    return ApplyDouble(key, value, &collision.yaw_rate_collision_horizon_sec,
                       line_num, error_message);
  }
  if (key == "collision.yaw_rate_no_kappa_upgrade_horizon_sec") {
    return ApplyDouble(key, value,
                       &collision.yaw_rate_no_kappa_upgrade_horizon_sec,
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
  if (key == "collision.obstacle_trajectory_source") {
    if (value != "legacy" && value != "history_fit") {
      if (error_message != nullptr) *error_message = "invalid collision.obstacle_trajectory_source";
      return false;
    }
    collision.obstacle_trajectory_source = value;
    return true;
  }
  if (key == "collision.obstacle_direction_source") {
    if (!ParseObstacleDirectionSource(value,
                                     &collision.obstacle_direction_source)) {
      SetError(line_num, "invalid obstacle direction source for " + key,
               error_message);
      return false;
    }
    return true;
  }
  if (key == "collision.lon_ca_enabled") {
    return ApplyBool(key, value, &collision.lon_ca_enabled, line_num,
                     error_message);
  }
  if (key == "collision.lon_ca_a_enter_mps2") {
    return ApplyDouble(key, value, &collision.lon_ca_a_enter_mps2, line_num,
                       error_message);
  }
  if (key == "collision.lon_ca_a_exit_mps2") {
    return ApplyDouble(key, value, &collision.lon_ca_a_exit_mps2, line_num,
                       error_message);
  }
  if (key == "collision.lon_ca_enter_confirm_frames") {
    return ApplySize(key, value, &collision.lon_ca_enter_confirm_frames,
                     line_num, error_message);
  }
  if (key == "collision.lon_ca_exit_confirm_frames") {
    return ApplySize(key, value, &collision.lon_ca_exit_confirm_frames,
                     line_num, error_message);
  }
  if (key == "collision.lon_ca_lat_gate_m") {
    return ApplyDouble(key, value, &collision.lon_ca_lat_gate_m, line_num,
                       error_message);
  }
  if (key == "collision.lon_ca_require_ego_lane") {
    return ApplyBool(key, value, &collision.lon_ca_require_ego_lane, line_num,
                     error_message);
  }
  if (key == "collision.lon_ca_sample_dt_sec") {
    return ApplyDouble(key, value, &collision.lon_ca_sample_dt_sec, line_num,
                       error_message);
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
  if (key == "occ.yaw_rate_collision_horizon_sec") {
    return ApplyDouble(key, value,
                       &occ_collision.yaw_rate_collision_horizon_sec, line_num,
                       error_message);
  }
  if (key == "occ.ignore_behind_trailer_rear_m") {
    return ApplyDouble(key, value,
                       &occ_collision.ignore_behind_trailer_rear_m, line_num,
                       error_message);
  }
  if (key == "occ.collision_buffer_m") {
    return ApplyDouble(key, value, &occ_collision.collision_buffer_m, line_num,
                       error_message);
  }
  if (key == "occ.min_ego_speed_mps") {
    return ApplyDouble(key, value, &occ_collision.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "occ.consecutive_frames") {
    return ApplySize(key, value, &occ_collision.consecutive_frames, line_num,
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
    // Removed: OD front-vehicle no longer has a fixed bumper-near gate.
    return true;
  }
  if (key ==
      "classified_risk.front_vehicle_collision.hard_brake_decel_mps2") {
    return ApplyDouble(key, value, &front_vehicle.hard_brake_decel_mps2,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.past_lead_decel_mps2") {
    return ApplyDouble(key, value, &front_vehicle.past_lead_decel_mps2,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vehicle_collision.imminent_ttc_sec") {
    return ApplyDouble(key, value, &front_vehicle.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.side_upgrade_max_ttc_sec") {
    return ApplyDouble(key, value, &front_vehicle.side_upgrade_max_ttc_sec,
                       line_num, error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.hard_brake_distance_m") {
    // Removed: soft_near no longer uses a fixed SL_s / path_s distance gate.
    return true;
  }
  if (key == "classified_risk.front_vehicle_collision.consecutive_frames") {
    return ApplySize(key, value, &front_vehicle.consecutive_frames, line_num,
                     error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.crossing_heading_min_deg") {
    return ApplyDouble(key, value, &front_vehicle.crossing_heading_min_deg,
                       line_num, error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.crossing_heading_max_deg") {
    return ApplyDouble(key, value, &front_vehicle.crossing_heading_max_deg,
                       line_num, error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision."
      "required_decel_use_current_lateral_overlap") {
    return ApplyBool(
        key, value, &front_vehicle.required_decel_use_current_lateral_overlap,
        line_num, error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.corridor_ds_opening_speed_mps") {
    return ApplyDouble(key, value, &front_vehicle.corridor_ds_opening_speed_mps,
                       line_num, error_message);
  }
  if (key ==
      "classified_risk.front_vehicle_collision.corridor_ds_opening_gap_m") {
    return ApplyDouble(key, value, &front_vehicle.corridor_ds_opening_gap_m,
                       line_num, error_message);
  }

  auto &front_vru = config->classified_risk.front_vru_collision;
  if (key == "classified_risk.front_vru_collision.enabled") {
    return ApplyBool(key, value, &front_vru.enabled, line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.upgrade_enabled") {
    return ApplyBool(key, value, &front_vru.upgrade_enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.front_vru_collision.min_ego_speed_mps") {
    return ApplyDouble(key, value, &front_vru.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.ttc_sec") {
    return ApplyDouble(key, value, &front_vru.ttc_sec, line_num, error_message);
  }
  if (key ==
      "classified_risk.front_vru_collision.warning_longitudinal_distance_m") {
    // Removed: front VRU no longer has a fixed bumper-near gate.
    return true;
  }
  if (key == "classified_risk.front_vru_collision.hard_brake_decel_mps2") {
    return ApplyDouble(key, value, &front_vru.hard_brake_decel_mps2, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.past_lead_decel_mps2") {
    return ApplyDouble(key, value, &front_vru.past_lead_decel_mps2, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.side_upgrade_max_ttc_sec") {
    return ApplyDouble(key, value, &front_vru.side_upgrade_max_ttc_sec,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.opening_exempt_min_rel_speed_mps") {
    return ApplyDouble(key, value, &front_vru.opening_exempt_min_rel_speed_mps,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.opening_exempt_exit_rel_speed_mps") {
    return ApplyDouble(key, value, &front_vru.opening_exempt_exit_rel_speed_mps,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.opening_exempt_max_ego_speed_kph") {
    return ApplyDouble(key, value, &front_vru.opening_exempt_max_ego_speed_kph,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.opening_exempt_max_target_decel_mps2") {
    return ApplyDouble(key, value, &front_vru.opening_exempt_max_target_decel_mps2,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.opening_exempt_min_gap_m") {
    return ApplyDouble(key, value, &front_vru.opening_exempt_min_gap_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.opening_exempt_obs_max_decel_mps2") {
    return ApplyDouble(key, value, &front_vru.opening_exempt_obs_max_decel_mps2,
                       line_num, error_message);
  }
  if (key == "classified_risk.front_vru_collision.hard_brake_distance_m") {
    // Removed: soft_near no longer uses a fixed SL_s / path_s distance gate.
    return true;
  }
  if (key == "classified_risk.front_vru_collision.imminent_ttc_sec") {
    return ApplyDouble(key, value, &front_vru.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.front_vru_collision.consecutive_frames") {
    return ApplySize(key, value, &front_vru.consecutive_frames, line_num,
                     error_message);
  }
  if (key ==
      "classified_risk.front_vru_collision."
      "required_decel_use_current_lateral_overlap") {
    return ApplyBool(key, value,
                     &front_vru.required_decel_use_current_lateral_overlap,
                     line_num, error_message);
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
  if (key == "classified_risk.front_blind_zone.suppress_when_front_collision") {
    return ApplyBool(key, value, &front_blind.suppress_when_front_collision,
                     line_num, error_message);
  }

  auto &side_squeeze = config->classified_risk.side_squeeze;
  if (key == "classified_risk.side_squeeze.enabled") {
    return ApplyBool(key, value, &side_squeeze.enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_squeeze.consecutive_frames") {
    return ApplySize(key, value, &side_squeeze.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_squeeze.min_ego_speed_mps") {
    return ApplyDouble(key, value, &side_squeeze.min_ego_speed_mps, line_num,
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
  if (key == "classified_risk.side_squeeze.imm_min_rel_lon_speed_mps") {
    return ApplyDouble(key, value, &side_squeeze.imm_min_rel_lon_speed_mps,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.high_risk_dwell_sec") {
    return ApplyDouble(key, value, &side_squeeze.high_risk_dwell_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.presence_max_gap_m") {
    return ApplyDouble(key, value, &side_squeeze.presence_max_gap_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.presence_intent_or_enabled" ||
      key == "classified_risk.side_squeeze.turn_intent_alarm_enabled") {
    bool ignored = false;
    return ApplyBool(key, value, &ignored, line_num, error_message);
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
  if (key == "classified_risk.side_squeeze.imminent_closing_mps") {
    double ignored = 0.0;
    return ApplyDouble(key, value, &ignored, line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.warning_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_squeeze.warning_ttc_lat_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.imminent_ttc_lat_sec") {
    return ApplyDouble(key, value, &side_squeeze.imminent_ttc_lat_sec, line_num,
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
  if (key == "classified_risk.side_squeeze.imminent_gap_speed_kph") {
    return ApplyDoubleList(key, value, &side_squeeze.imminent_gap_speed_kph,
                           line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.imminent_gap_m_by_speed") {
    return ApplyDoubleList(key, value, &side_squeeze.imminent_gap_m_by_speed,
                           line_num, error_message);
  }
  if (key ==
      "classified_risk.side_squeeze.path_e_body_confirm_max_speed_kph") {
    return ApplyDouble(key, value,
                       &side_squeeze.path_e_body_confirm_max_speed_kph,
                       line_num, error_message);
  }
  if (key ==
      "classified_risk.side_squeeze.occupancy_require_high_risk_area") {
    bool ignored = false;
    return ApplyBool(key, value, &ignored, line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.cutout_side_coll_confirm_gap_m") {
    return ApplyDouble(key, value, &side_squeeze.cutout_side_coll_confirm_gap_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.cutout_min_rel_lon_speed_mps") {
    return ApplyDouble(key, value, &side_squeeze.cutout_min_rel_lon_speed_mps,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.cutout_max_obs_lat_speed_mps") {
    return ApplyDouble(key, value, &side_squeeze.cutout_max_obs_lat_speed_mps,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.cutout_exit_hold_sec") {
    return ApplyDouble(key, value, &side_squeeze.cutout_exit_hold_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.side_coll_max_gap_m") {
    // Removed: Path E SideGapM gate uses fit_closing_max_gap_m. Keep parsing
    // so older conf files still load.
    double ignored = 0.0;
    return ApplyDouble(key, value, &ignored, line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.imminent_ttc_coll_sec" ||
      key == "classified_risk.side_squeeze.side_coll_ttc_sec") {
    return ApplyDouble(key, value, &side_squeeze.imminent_ttc_coll_sec, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_squeeze.not_past_front_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_squeeze.not_past_front_ttc_coll_sec,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.intruding_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_squeeze.intruding_ttc_coll_sec,
                       line_num, error_message);
  }
  // Legacy keys ignored: fit_closing_enabled (always on),
  // fit_closing_consecutive_frames (uses global consecutive_frames).
  if (key == "classified_risk.side_squeeze.fit_closing_enabled" ||
      key == "classified_risk.side_squeeze.fit_closing_consecutive_frames") {
    return true;
  }
  if (key == "classified_risk.side_squeeze.fit_closing_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_squeeze.fit_closing_ttc_coll_sec,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.fit_closing_max_gap_m") {
    return ApplyDouble(key, value, &side_squeeze.fit_closing_max_gap_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.side_squeeze.fit_closing_min_lat_mps") {
    return ApplyDouble(key, value, &side_squeeze.fit_closing_min_lat_mps,
                       line_num, error_message);
  }

  auto &side_vru = config->classified_risk.side_vru;
  if (key == "classified_risk.side_vru.enabled") {
    return ApplyBool(key, value, &side_vru.enabled, line_num, error_message);
  }
  if (key == "classified_risk.side_vru.upgrade_enabled") {
    return ApplyBool(key, value, &side_vru.upgrade_enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_vru.consecutive_frames") {
    return ApplySize(key, value, &side_vru.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "classified_risk.side_vru.min_ego_speed_mps") {
    return ApplyDouble(key, value, &side_vru.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.imminent_closing_mps") {
    double ignored = 0.0;
    return ApplyDouble(key, value, &ignored, line_num, error_message);
  }
  if (key == "classified_risk.side_vru.imminent_gap_m") {
    return ApplyDouble(key, value, &side_vru.imminent_gap_m, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.imminent_gap_speed_kph") {
    return ApplyDoubleList(key, value, &side_vru.imminent_gap_speed_kph,
                           line_num, error_message);
  }
  if (key == "classified_risk.side_vru.imminent_gap_m_by_speed") {
    return ApplyDoubleList(key, value, &side_vru.imminent_gap_m_by_speed,
                           line_num, error_message);
  }
  if (key == "classified_risk.side_vru.imminent_gap_max_lat_departing_mps") {
    return ApplyDouble(key, value,
                       &side_vru.imminent_gap_max_lat_departing_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.side_vru.imminent_ttc_coll_sec") {
    return ApplyDouble(key, value, &side_vru.imminent_ttc_coll_sec, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.side_vru.imminent_ttc_coll_before_tractor_rear_sec") {
    return ApplyDouble(
        key, value, &side_vru.imminent_ttc_coll_before_tractor_rear_sec,
        line_num, error_message);
  }
  if (key == "classified_risk.side_vru.critical_ttc_coll_sec") {
    double ignored = 0.0;
    return ApplyDouble(key, value, &ignored, line_num, error_message);
  }
  if (key == "classified_risk.side_vru.min_lon_departing_mps") {
    return ApplyDouble(key, value, &side_vru.min_lon_departing_mps, line_num,
                       error_message);
  }

  auto &rear_fast = config->classified_risk.rear_fast_approaching;
  if (key == "classified_risk.rear_fast_approaching.enabled") {
    return ApplyBool(key, value, &rear_fast.enabled, line_num, error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.min_ego_speed_mps") {
    return ApplyDouble(key, value, &rear_fast.min_ego_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.min_closing_speed_mps") {
    return ApplyDouble(key, value, &rear_fast.min_closing_speed_mps, line_num,
                       error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.ttc_sec") {
    return ApplyDouble(key, value, &rear_fast.ttc_sec, line_num, error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.upgrade_enabled") {
    return ApplyBool(key, value, &rear_fast.upgrade_enabled, line_num,
                     error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.imminent_ttc_coll_sec") {
    return ApplyDouble(key, value, &rear_fast.imminent_ttc_coll_sec, line_num,
                       error_message);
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
  // Legacy aliases → shared lane_deviation.
  if (key == "classified_risk.rear_fast_approaching.path_lateral_eps_m") {
    return ApplyDouble(key, value, &config->lane_deviation.path_lateral_eps_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.path_sample_s_min_m") {
    return ApplyDouble(key, value, &config->lane_deviation.path_sample_s_min_m,
                       line_num, error_message);
  }
  if (key == "classified_risk.rear_fast_approaching.path_sample_s_max_m") {
    return ApplyDouble(key, value, &config->lane_deviation.path_sample_s_max_m,
                       line_num, error_message);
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

  auto &wrong_way = config->classified_risk.wrong_way_vehicle;
  if (key == "classified_risk.wrong_way_vehicle.enabled") {
    return ApplyBool(key, value, &wrong_way.enabled, line_num, error_message);
  }
  if (key == "classified_risk.wrong_way_vehicle.upgrade_enabled") {
    return ApplyBool(key, value, &wrong_way.upgrade_enabled, line_num,
                     error_message);
  }
  // Removed: upgrade no longer caps target speed. Ignore older conf keys.
  if (key == "classified_risk.wrong_way_vehicle.upgrade_max_speed_mps") {
    return true;
  }
  if (key == "classified_risk.wrong_way_vehicle.min_ego_speed_mps") {
    return ApplyDouble(key, value, &wrong_way.min_ego_speed_mps, line_num,
                       error_message);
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
  if (key == "classified_risk.wrong_way_vehicle.imminent_ttc_sec") {
    return ApplyDouble(key, value, &wrong_way.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key ==
      "classified_risk.wrong_way_vehicle.min_imminent_overlap_ratio") {
    return ApplyDouble(key, value, &wrong_way.min_imminent_overlap_ratio,
                       line_num, error_message);
  }
  // Removed: wrong-way WARNING already requires body-overlap; soft_near never
  // arms. Accept and ignore so older conf files still load.
  if (key == "classified_risk.wrong_way_vehicle.hard_brake_distance_m") {
    return true;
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
  if (key == "platoon.warning_longitudinal_distance_m") {
    // Removed: platoon lead no longer has a fixed bumper-near gate.
    return true;
  }
  if (key == "platoon.hard_brake_decel_mps2") {
    return ApplyDouble(key, value, &platoon_safety.hard_brake_decel_mps2,
                       line_num, error_message);
  }
  if (key == "platoon.imminent_ttc_sec") {
    return ApplyDouble(key, value, &platoon_safety.imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key == "platoon.hard_brake_distance_m") {
    // Removed: soft_near no longer uses a fixed SL_s / path_s distance gate.
    return true;
  }
  if (key == "platoon.same_direction_heading_deg") {
    return ApplyDouble(key, value, &platoon_safety.same_direction_heading_deg,
                       line_num, error_message);
  }
  if (key == "platoon.consecutive_frames") {
    return ApplySize(key, value, &platoon_safety.consecutive_frames, line_num,
                     error_message);
  }
  if (key == "platoon.observer_emergency_confirm_enabled") {
    return ApplyBool(key, value,
                     &platoon_safety.observer_emergency_confirm_enabled,
                     line_num, error_message);
  }
  if (key == "platoon.observer_emergency_warning_hold_sec") {
    return ApplyDouble(key, value,
                       &platoon_safety.observer_emergency_warning_hold_sec,
                       line_num, error_message);
  }
  if (key == "platoon.observer_emergency_upgrade_hold_frames") {
    return ApplySize(key, value,
                     &platoon_safety.observer_emergency_upgrade_hold_frames,
                     line_num, error_message);
  }

  // Response action
  auto &lon_brake = config->lon_brake;
  if (key == "lon_brake.strong_brake.enabled") {
    return ApplyBool(key, value, &lon_brake.strong_brake.enabled,
                     line_num, error_message);
  }
  if (key == "lon_brake.strong_brake.max_decel_mps2") {
    return ApplyDouble(key, value, &lon_brake.strong_brake.max_decel_mps2,
                       line_num, error_message);
  }
  if (key == "lon_brake.strong_brake.min_overlap_m") {
    return ApplyDouble(key, value, &lon_brake.strong_brake.min_overlap_m,
                       line_num, error_message);
  }
  if (key == "lon_brake.strong_brake.curvature_lookahead_m") {
    return ApplyDouble(key, value, &lon_brake.strong_brake.curvature_lookahead_m,
                       line_num, error_message);
  }
  if (key == "lon_brake.strong_brake.min_average_radius_m") {
    return ApplyDouble(key, value, &lon_brake.strong_brake.min_average_radius_m,
                       line_num, error_message);
  }
  if (key == "lon_brake.strong_brake.rear_horizon_sec") {
    return ApplyDouble(key, value, &lon_brake.strong_brake.rear_horizon_sec,
                       line_num, error_message);
  }
  if (key == "lon_brake.mild_brake_speed_advantage_mps") {
    return ApplyDouble(key, value, &lon_brake.mild_brake_speed_advantage_mps,
                       line_num, error_message);
  }
  if (key == "lon_brake.mild_brake_preview_time_sec") {
    return ApplyDouble(key, value, &lon_brake.mild_brake_preview_time_sec,
                       line_num, error_message);
  }
  if (key == "lon_brake.inside_safety_dist_min_decel_mps2") {
    return ApplyDouble(key, value, &lon_brake.inside_safety_dist_min_decel_mps2,
                       line_num, error_message);
  }
  if (key == "lon_brake.stop_hold_enter_speed_mps") {
    return ApplyDouble(key, value, &lon_brake.stop_hold_enter_speed_mps,
                       line_num, error_message);
  }
  if (key == "lon_brake.stop_hold_decel_mps2") {
    return ApplyDouble(key, value, &lon_brake.stop_hold_decel_mps2,
                       line_num, error_message);
  }
  if (key == "lon_brake.stop_hold_release_margin_m") {
    return ApplyDouble(key, value, &lon_brake.stop_hold_release_margin_m,
                       line_num, error_message);
  }
  if (key == "lon_brake.release_jerk_mps3") {
    return ApplyDouble(key, value, &lon_brake.release_jerk_mps3, line_num,
                       error_message);
  }
  if (key == "lon_brake.release_hold_frames") {
    return ApplySize(key, value, &lon_brake.release_hold_frames, line_num,
                     error_message);
  }
  if (key == "lon_brake.release_max_req_decel_mps2") {
    return ApplyDouble(key, value, &lon_brake.release_max_req_decel_mps2,
                       line_num, error_message);
  }
  if (key == "lon_brake.safety_dist_speed_kph") {
    return ApplyDoubleList(key, value, &lon_brake.safety_dist_speed_kph,
                           line_num, error_message);
  }
  if (key == "lon_brake.safety_dist_m") {
    return ApplyDoubleList(key, value, &lon_brake.safety_dist_m, line_num,
                           error_message);
  }
  if (key == "lon_brake.decel_gain") {
    return ApplyDouble(key, value, &lon_brake.decel_gain, line_num,
                       error_message);
  }
  if (key == "lon_brake.response_decel_credit_cap_mps2") {
    return ApplyDouble(key, value, &lon_brake.response_decel_credit_cap_mps2,
                       line_num, error_message);
  }
  if (key == "lon_brake.response_time_sec") {
    return ApplyDouble(key, value, &lon_brake.response_time_sec, line_num,
                       error_message);
  }

  auto &lateral_escape = config->lateral_escape;
  if (key == "lateral_escape.enabled") {
    return ApplyBool(key, value, &lateral_escape.enabled, line_num,
                     error_message);
  }
  if (key == "lateral_escape.max_consider_path_s_m") {
    return ApplyDouble(key, value, &lateral_escape.max_consider_path_s_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.candidate_collision_horizon_sec") {
    return ApplyDouble(key, value,
                       &lateral_escape.candidate_collision_horizon_sec,
                       line_num, error_message);
  }
  if (key == "lateral_escape.search_candidate_occ_enabled") {
    return ApplyBool(key, value, &lateral_escape.search_candidate_occ_enabled,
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
  if (key == "lateral_escape.dynamics_validation_enabled") {
    return ApplyBool(key, value, &lateral_escape.dynamics_validation_enabled,
                     line_num, error_message);
  }
  if (key == "lateral_escape.tractor_wheel_base_m") {
    return ApplyDouble(key, value, &lateral_escape.tractor_wheel_base_m,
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
  if (key == "lateral_escape.lateral_domain_m") {
    return ApplyDouble(key, value, &lateral_escape.lateral_domain_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.no_boundary_side_domain_m") {
    double meters = 0.0;
    if (!ApplyDouble(key, value, &meters, line_num, error_message)) {
      return false;
    }
    if (!std::isfinite(meters) || meters <= 0.0) {
      if (error_message != nullptr) {
        *error_message = key + " must be finite and positive";
      }
      return false;
    }
    lateral_escape.no_boundary_side_domain_m = meters;
    return true;
  }
  if (key == "lateral_escape.occupied_obstacle_buffer_m") {
    return ApplyDouble(key, value, &lateral_escape.occupied_obstacle_buffer_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.occupied_vru_obstacle_buffer_m") {
    return ApplyDouble(key, value,
                       &lateral_escape.occupied_vru_obstacle_buffer_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.occupied_dynamic_horizon_sec") {
    return ApplyDouble(key, value,
                       &lateral_escape.occupied_dynamic_horizon_sec, line_num,
                       error_message);
  }
  if (key == "lateral_escape.occupied_vru_dynamic_horizon_sec") {
    return ApplyDouble(key, value,
                       &lateral_escape.occupied_vru_dynamic_horizon_sec,
                       line_num, error_message);
  }
  if (key == "lateral_escape.occupied_lateral_horizon_sec") {
    return ApplyDouble(key, value,
                       &lateral_escape.occupied_lateral_horizon_sec, line_num,
                       error_message);
  }
  if (key == "lateral_escape.occupied_vru_lateral_horizon_sec") {
    return ApplyDouble(key, value,
                       &lateral_escape.occupied_vru_lateral_horizon_sec,
                       line_num, error_message);
  }
  if (key == "lateral_escape.occupied_crossing_heading_deg") {
    return ApplyDouble(key, value,
                       &lateral_escape.occupied_crossing_heading_deg, line_num,
                       error_message);
  }
  if (key == "lateral_escape.occupied_boundary_buffer_m") {
    return ApplyDouble(key, value, &lateral_escape.occupied_boundary_buffer_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.occupied_boundary_closing_time_sec") {
    double seconds = 0.0;
    if (!ApplyDouble(key, value, &seconds, line_num, error_message)) {
      return false;
    }
    if (!std::isfinite(seconds) || seconds < 0.0) {
      if (error_message != nullptr) {
        *error_message = key + " must be finite and nonnegative";
      }
      return false;
    }
    lateral_escape.occupied_boundary_closing_time_sec = seconds;
    return true;
  }
  if (key == "lateral_escape.virtual_boundary_extension_m") {
    double meters = 0.0;
    if (!ApplyDouble(key, value, &meters, line_num, error_message)) {
      return false;
    }
    if (!std::isfinite(meters) || meters < 0.0) {
      if (error_message != nullptr) {
        *error_message = key + " must be finite and nonnegative";
      }
      return false;
    }
    lateral_escape.virtual_boundary_extension_m = meters;
    return true;
  }
  if (key == "lateral_escape.front_window_min_m") {
    double meters = 0.0;
    if (!ApplyDouble(key, value, &meters, line_num, error_message)) {
      return false;
    }
    if (!std::isfinite(meters) || meters < 0.0) {
      if (error_message != nullptr) {
        *error_message = key + " must be finite and nonnegative";
      }
      return false;
    }
    lateral_escape.front_window_min_m = meters;
    return true;
  }
  if (key == "lateral_escape.tight_curve_brake_only.enabled") {
    return ApplyBool(key, value, &lateral_escape.tight_curve_brake_only_enabled,
                     line_num, error_message);
  }
  if (key == "lateral_escape.tight_curve_brake_only.enter_radius_m") {
    return ApplyDouble(key, value, &lateral_escape.tight_curve_enter_radius_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.tight_curve_brake_only.exit_radius_m") {
    return ApplyDouble(key, value, &lateral_escape.tight_curve_exit_radius_m,
                       line_num, error_message);
  }
  if (key == "lateral_escape.tight_curve_brake_only.lookahead_sec") {
    return ApplyDouble(key, value, &lateral_escape.tight_curve_lookahead_sec,
                       line_num, error_message);
  }
  if (key == "lateral_escape.tight_curve_brake_only.min_curve_duration_sec") {
    return ApplyDouble(key, value, &lateral_escape.tight_curve_min_duration_sec,
                       line_num, error_message);
  }
  if (key == "lateral_escape.tight_curve_brake_only.exit_hold_sec") {
    return ApplyDouble(key, value, &lateral_escape.tight_curve_exit_hold_sec,
                       line_num, error_message);
  }
  if (key == "lateral_escape.planning_clear_confirm_frames") {
    return ApplySize(key, value,
                     &lateral_escape.planning_clear_confirm_frames, line_num,
                     error_message);
  }
  if (key == "lateral_escape.target_l_slew_mps") {
    return ApplyDouble(key, value, &lateral_escape.target_l_slew_mps, line_num,
                       error_message);
  }
  if (key == "lateral_escape.target_l_slew_escape_mps") {
    return ApplyDouble(key, value, &lateral_escape.target_l_slew_escape_mps,
                       line_num, error_message);
  }
  if (key == "lateral_escape.planning_collision_ttc_sec") {
    return ApplyDouble(key, value, &lateral_escape.planning_collision_ttc_sec,
                       line_num, error_message);
  }
  if (key == "lateral_escape.planning_path_occ_enabled") {
    return ApplyBool(key, value, &lateral_escape.planning_path_occ_enabled,
                     line_num, error_message);
  }
  if (key == "lateral_escape.current_escape_occ_enabled") {
    return ApplyBool(key, value, &lateral_escape.current_escape_occ_enabled,
                     line_num, error_message);
  }
  if (key == "lateral_escape.planning_buffer_add_speed_kph") {
    return ApplyDoubleList(key, value,
                           &lateral_escape.planning_buffer_add_speed_kph,
                           line_num, error_message);
  }
  if (key == "lateral_escape.planning_ego_buffer_add_m") {
    return ApplyDoubleList(key, value,
                           &lateral_escape.planning_ego_buffer_add_m, line_num,
                           error_message);
  }
  if (key == "lateral_escape.planning_obstacle_buffer_add_m") {
    return ApplyDoubleList(key, value,
                           &lateral_escape.planning_obstacle_buffer_add_m,
                           line_num, error_message);
  }
  if (key == "lateral_escape.planning_truck_obstacle_buffer_add_m") {
    return ApplyDoubleList(key, value,
                           &lateral_escape.planning_truck_obstacle_buffer_add_m,
                           line_num, error_message);
  }
  if (key == "lateral_escape.planning_vru_obstacle_buffer_add_m") {
    return ApplyDoubleList(key, value,
                           &lateral_escape.planning_vru_obstacle_buffer_add_m,
                           line_num, error_message);
  }
  if (key == "lateral_escape.low_speed_front_brake_only_kph") {
    return ApplyDouble(key, value,
                       &lateral_escape.low_speed_front_brake_only_kph, line_num,
                       error_message);
  }
  if (key == "lateral_escape.front_critical_overlap_brake_m") {
    return ApplyDouble(key, value,
                       &lateral_escape.front_critical_overlap_brake_m, line_num,
                       error_message);
  }
  if (key == "lateral_escape.future_front_overlap_brake_m") {
    return ApplyDouble(key, value,
                       &lateral_escape.future_front_overlap_brake_m, line_num,
                       error_message);
  }

  auto &elka = config->elka;
  if (key == "elka.enabled") {
    return ApplyBool(key, value, &elka.enabled, line_num, error_message);
  }
  if (key == "elka.min_severity") {
    if (!ParseRiskSeverity(value, &elka.min_severity)) {
      SetError(line_num,
               "invalid risk severity for " + key +
                   " (expected NONE/WARNING/IMMINENT/CRITICAL)",
               error_message);
      return false;
    }
    return true;
  }
  // NOTE: no elka.min_speed_mps / elka.max_speed_mps — ELKA has no speed gate.
  if (key == "elka.target_l_offset_m") {
    return ApplyDouble(key, value, &elka.target_l_offset_m, line_num,
                       error_message);
  }
  if (key == "elka.target_l_slew_mps") {
    return ApplyDouble(key, value, &elka.target_l_slew_mps, line_num,
                       error_message);
  }
  if (key == "elka.max_lateral_accel_mps2") {
    return ApplyDouble(key, value, &elka.max_lateral_accel_mps2, line_num,
                       error_message);
  }
  if (key == "elka.completion_l_threshold_m") {
    return ApplyDouble(key, value, &elka.completion_l_threshold_m, line_num,
                       error_message);
  }
  if (key == "elka.max_active_sec") {
    // Accepted for existing deployments; there is no elapsed-time control gate.
    return ApplyDouble(key, value, &elka.max_active_sec, line_num,
                       error_message);
  }
  if (key == "elka.prediction_imminent_ttc_sec") {
    return ApplyDouble(key, value, &elka.prediction_imminent_ttc_sec, line_num,
                       error_message);
  }
  if (key == "elka.prediction_critical_ttc_sec") {
    return ApplyDouble(key, value, &elka.prediction_critical_ttc_sec, line_num,
                       error_message);
  }
  if (key == "elka.centerline_fallback") {
    return ApplyBool(key, value, &elka.centerline_fallback, line_num,
                     error_message);
  }
  if (key == "elka.exit_on_completion") {
    return ApplyBool(key, value, &elka.exit_on_completion, line_num,
                     error_message);
  }
  if (key == "elka.evidence_hold_sec") {
    return ApplyDouble(key, value, &elka.evidence_hold_sec, line_num,
                       error_message);
  }
  if (key == "elka.pursuit_lookahead_sec") {
    return ApplyDouble(key, value, &elka.pursuit_lookahead_sec, line_num,
                       error_message);
  }
  if (key == "elka.max_pursuit_lookahead_m") {
    return ApplyDouble(key, value, &elka.max_pursuit_lookahead_m, line_num,
                       error_message);
  }
  if (key == "elka.clamp_start_to_target") {
    return ApplyBool(key, value, &elka.clamp_start_to_target, line_num,
                     error_message);
  }
  if (key == "elka.max_target_delta_l_m") {
    return ApplyDouble(key, value, &elka.max_target_delta_l_m, line_num,
                       error_message);
  }
  if (key == "elka.heading_err_gain_scale") {
    return ApplyDouble(key, value, &elka.heading_err_gain_scale, line_num,
                       error_message);
  }
  if (key == "elka.min_confirm_frames") {
    return ApplySize(key, value, &elka.min_confirm_frames, line_num,
                     error_message);
  }
  if (key == "elka.handback_confirm_frames") {
    return ApplySize(key, value, &elka.handback_confirm_frames, line_num,
                     error_message);
  }
  if (key == "elka.brake_enabled") {
    return ApplyBool(key, value, &elka.brake_enabled, line_num, error_message);
  }
  if (key == "elka.brake_deceleration_mps2") {
    return ApplyDouble(key, value, &elka.brake_deceleration_mps2, line_num,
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
    config->ego_geometry.ego_front_offset_m = front_m;
    config->ego_geometry.ego_rear_offset_m = rear_m;
    config->ego_geometry.ego_half_width_m = half_width_m;
  } else {
    AWARN << "truck_config tractor geometry unavailable, using conf fallback";
  }

  const auto& truck = pnc::TruckConfigProvider::GetConfig();
  auto& trailer = config->ego_geometry.trailer;
  if (truck.has_tractor_rear_axle_to_hitch()) {
    trailer.tractor_rear_axle_to_hitch_m = truck.tractor_rear_axle_to_hitch();
  }
  double hitch_to_axle_m = 0.0;
  if (TrailerBodyFromTruckConfig(&hitch_to_axle_m, &front_m, &rear_m,
                                 &half_width_m)) {
    trailer.hitch_to_trailer_axle_m = hitch_to_axle_m;
    trailer.trailer_front_offset_m = front_m;
    trailer.trailer_rear_offset_m = rear_m;
    trailer.trailer_half_width_m = half_width_m;
  } else {
    AWARN << "truck_config trailer geometry unavailable, using conf fallback";
  }
  if (truck.tractor_config().has_wheel_base() &&
      truck.tractor_config().wheel_base() > 0.0) {
    config->dynamics_monitor.drifting_wheel_base_m =
        truck.tractor_config().wheel_base();
  }
  if (truck.tractor_config().has_steer_ratio() &&
      truck.tractor_config().steer_ratio() > 0.0) {
    config->dynamics_monitor.drifting_steer_ratio =
        truck.tractor_config().steer_ratio();
  }

  AINFO << "truck_config geometry tractor front="
        << config->ego_geometry.ego_front_offset_m
        << " rear=" << config->ego_geometry.ego_rear_offset_m
        << " half_w=" << config->ego_geometry.ego_half_width_m
        << " mirrors=" << (config->ego_geometry.enable_side_mirrors ? "Y" : "N")
        << " trailer hitch=" << trailer.tractor_rear_axle_to_hitch_m
        << " axle=" << trailer.hitch_to_trailer_axle_m
        << " front=" << trailer.trailer_front_offset_m
        << " rear=" << trailer.trailer_rear_offset_m
        << " half_w=" << trailer.trailer_half_width_m;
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
  const auto valid_history_config =
      [](const PredictionObstacleProcessingConfig &p) {
        return ValidateNativeSpeedKalmanOptions(p.speed_accel) &&
               ValidateFrenetLateralDecayOptions(p.frenet_lateral_decay) &&
               std::isfinite(p.history_window_sec) &&
               p.history_window_sec > 0.0 && p.fitted_min_points >= 2 &&
               p.fitted_min_points <= 128 &&
               std::isfinite(p.fitted_min_dt_sec) &&
               p.fitted_min_dt_sec > 0.0 &&
               p.fitted_min_dt_sec <= p.history_window_sec &&
               std::isfinite(p.fitted_min_displacement_m) &&
               p.fitted_min_displacement_m >= 0.0 &&
               std::isfinite(p.fitted_min_speed_mps) &&
               p.fitted_min_speed_mps >= 0.0 &&
               std::isfinite(p.risk_triggered_frenet_fit_hold_sec) &&
               p.risk_triggered_frenet_fit_hold_sec >= 0.0 &&
               std::isfinite(p.frenet_fit_max_heading_diff_deg) &&
               std::isfinite(p.frenet_fit_heading_resume_deg) &&
               std::isfinite(p.frenet_fit_heading_resume_hold_sec) &&
               p.frenet_fit_heading_resume_hold_sec >= 0.0 &&
               std::isfinite(p.history_static_speed_mps) &&
               p.history_static_speed_mps >= 0.0 &&
               std::isfinite(p.history_moving_speed_mps) &&
               p.history_moving_speed_mps > p.history_static_speed_mps &&
               std::isfinite(p.history_static_max_displacement_m) &&
               p.history_static_max_displacement_m > 0.0 &&
               std::isfinite(p.history_fit_residual_gate_m) &&
               p.history_fit_residual_gate_m > 0.0 &&
               std::isfinite(p.history_max_sample_gap_sec) &&
               p.history_max_sample_gap_sec > 0.0 &&
               p.history_max_sample_gap_sec <= p.history_window_sec &&
               std::isfinite(p.history_max_dimension_change_m) &&
               p.history_max_dimension_change_m >= 0.0 &&
               std::isfinite(p.history_max_dimension_change_ratio) &&
               p.history_max_dimension_change_ratio >= 0.0 &&
               (p.history_max_dimension_change_m > 0.0 ||
                p.history_max_dimension_change_ratio > 0.0) &&
               std::isfinite(p.history_pose_max_extrapolation_sec) &&
               p.history_pose_max_extrapolation_sec >= 0.0 &&
               p.history_pose_max_extrapolation_sec <= 0.5 &&
               p.history_static_confirm_samples > 0 &&
               p.history_moving_confirm_samples > 0 &&
               std::isfinite(p.yaw_rate_fit_residual_gate_deg) &&
               p.yaw_rate_fit_residual_gate_deg > 0.0 &&
               std::isfinite(p.yaw_rate_min_abs_degps) &&
               p.yaw_rate_min_abs_degps >= 0.0 &&
               std::isfinite(p.yaw_rate_min_relative_heading_deg) &&
               p.yaw_rate_min_relative_heading_deg >= 0.0 &&
               p.yaw_rate_min_relative_heading_deg < 90.0 &&
               std::isfinite(p.yaw_rate_max_heading_motion_diff_deg) &&
               p.yaw_rate_max_heading_motion_diff_deg > 0.0 &&
               p.yaw_rate_max_heading_motion_diff_deg < 90.0;
      };
  const auto valid_yaw_rate_upgrade =
      [](const PredictionObstacleCollisionConfig &c) {
        return std::isfinite(c.yaw_rate_no_kappa_upgrade_horizon_sec) &&
               c.yaw_rate_no_kappa_upgrade_horizon_sec >= 0.0;
      };
  if (file_path.empty()) {
    const auto valid_imminent_forward_thresholds = [](const auto &forward) {
      return std::isfinite(forward.imminent_ttc_sec) &&
             std::isfinite(forward.hard_brake_decel_mps2) &&
             forward.hard_brake_decel_mps2 > 0.0;
    };
    if (!valid_imminent_forward_thresholds(
            config->classified_risk.front_vehicle_collision) ||
        !valid_imminent_forward_thresholds(
            config->classified_risk.front_vru_collision) ||
        !valid_imminent_forward_thresholds(
            config->classified_risk.wrong_way_vehicle) ||
        !valid_imminent_forward_thresholds(config->platoon_safety) ||
        !std::isfinite(config->classified_risk.front_vehicle_collision
                           .past_lead_decel_mps2) ||
        config->classified_risk.front_vehicle_collision.past_lead_decel_mps2 <=
            0.0 ||
        !std::isfinite(
            config->classified_risk.front_vru_collision.past_lead_decel_mps2) ||
        config->classified_risk.front_vru_collision.past_lead_decel_mps2 <=
            0.0) {
      SetError(0, "invalid IMMINENT forward thresholds", error_message);
      return false;
    }
    if (!valid_history_config(config->prediction_obstacle_processing)) {
      SetError(0, "invalid obstacle history/motion configuration",
               error_message);
      return false;
    }
    if (!valid_yaw_rate_upgrade(config->prediction_obstacle_collision)) {
      SetError(0, "invalid collision.yaw_rate_no_kappa_upgrade_horizon_sec",
               error_message);
      return false;
    }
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
  const auto& strong = config->lon_brake.strong_brake;
  if (!std::isfinite(strong.max_decel_mps2) || strong.max_decel_mps2 <= 0.0 ||
      strong.max_decel_mps2 > 5.5 ||
      !std::isfinite(strong.min_overlap_m) || strong.min_overlap_m < 0.0 ||
      !std::isfinite(strong.curvature_lookahead_m) ||
      strong.curvature_lookahead_m <= 0.0 ||
      !std::isfinite(strong.min_average_radius_m) ||
      strong.min_average_radius_m <= 0.0 ||
      !std::isfinite(strong.rear_horizon_sec) || strong.rear_horizon_sec < 4.0 ||
      strong.rear_horizon_sec > 10.0) {
    if (error_message) *error_message = "invalid lon_brake.strong_brake options";
    return false;
  }
  if (!std::isfinite(config->lon_brake.response_decel_credit_cap_mps2) ||
      config->lon_brake.response_decel_credit_cap_mps2 <= 0.0) {
    SetError(0, "invalid response deceleration credit cap", error_message);
    return false;
  }
  const auto& risk = config->risk;
  if (!std::isfinite(config->lon_brake.mild_brake_speed_advantage_mps) ||
      config->lon_brake.mild_brake_speed_advantage_mps < 0.0 ||
      !std::isfinite(config->lon_brake.mild_brake_preview_time_sec) ||
      config->lon_brake.mild_brake_preview_time_sec <= 0.0) {
    SetError(0, "invalid mild-brake speed advantage configuration", error_message);
    return false;
  }
  if (!std::isfinite(config->lon_brake.inside_safety_dist_min_decel_mps2) ||
      config->lon_brake.inside_safety_dist_min_decel_mps2 <= 0.0) {
    SetError(0, "invalid inside-safety-distance brake floor", error_message);
    return false;
  }
  if (!std::isfinite(config->lon_brake.stop_hold_enter_speed_mps) ||
      config->lon_brake.stop_hold_enter_speed_mps < 0.0 ||
      !std::isfinite(config->lon_brake.stop_hold_decel_mps2) ||
      config->lon_brake.stop_hold_decel_mps2 <= 0.0 ||
      !std::isfinite(config->lon_brake.stop_hold_release_margin_m) ||
      config->lon_brake.stop_hold_release_margin_m < 0.0) {
    SetError(0, "invalid forward stop-hold configuration", error_message);
    return false;
  }
  {
    const auto& escape = config->lateral_escape;
    const auto& speeds = escape.planning_buffer_add_speed_kph;
    bool valid_axis = !speeds.empty();
    for (std::size_t i = 0; valid_axis && i < speeds.size(); ++i) {
      valid_axis = std::isfinite(speeds[i]) &&
                   (i == 0 || speeds[i] >= speeds[i - 1]);
    }
    const auto valid_add = [&speeds](const std::vector<double>& add_m) {
      if (add_m.size() != speeds.size()) return false;
      for (double add : add_m) {
        if (!std::isfinite(add) || add < 0.0) return false;
      }
      return true;
    };
    if (!valid_axis || !valid_add(escape.planning_ego_buffer_add_m) ||
        !valid_add(escape.planning_obstacle_buffer_add_m) ||
        !valid_add(escape.planning_truck_obstacle_buffer_add_m) ||
        !valid_add(escape.planning_vru_obstacle_buffer_add_m)) {
      SetError(0, "invalid planning-clear buffer add tables", error_message);
      return false;
    }
  }
  {
    const auto& collision = config->prediction_obstacle_collision;
    const auto& speeds = collision.buffer_speed_kph;
    const bool tables_empty =
        speeds.empty() && collision.ego_buffer_m_by_speed.empty() &&
        collision.obstacle_buffer_m_by_speed.empty() &&
        collision.truck_obstacle_buffer_m_by_speed.empty() &&
        collision.vru_obstacle_buffer_m_by_speed.empty();
    if (!tables_empty) {
      bool valid_axis = !speeds.empty();
      for (std::size_t i = 0; valid_axis && i < speeds.size(); ++i) {
        valid_axis = std::isfinite(speeds[i]) &&
                     (i == 0 || speeds[i] >= speeds[i - 1]);
      }
      const auto valid_buf = [&speeds](const std::vector<double>& values,
                                       bool allow_negative) {
        if (values.size() != speeds.size()) return false;
        for (double value : values) {
          if (!std::isfinite(value)) return false;
          if (!allow_negative && value < 0.0) return false;
        }
        return true;
      };
      if (!valid_axis || !valid_buf(collision.ego_buffer_m_by_speed, false) ||
          !valid_buf(collision.obstacle_buffer_m_by_speed, false) ||
          !valid_buf(collision.truck_obstacle_buffer_m_by_speed, true) ||
          !valid_buf(collision.vru_obstacle_buffer_m_by_speed, true)) {
        SetError(0, "invalid risk collision buffer-by-speed tables",
                 error_message);
        return false;
      }
    }
  }
  {
    const auto& side_squeeze = config->classified_risk.side_squeeze;
    const auto& speeds = side_squeeze.imminent_gap_speed_kph;
    const bool tables_empty =
        speeds.empty() && side_squeeze.imminent_gap_m_by_speed.empty();
    if (!tables_empty) {
      bool valid_axis = !speeds.empty();
      for (std::size_t i = 0; valid_axis && i < speeds.size(); ++i) {
        valid_axis = std::isfinite(speeds[i]) &&
                     (i == 0 || speeds[i] >= speeds[i - 1]);
      }
      bool valid_gaps =
          side_squeeze.imminent_gap_m_by_speed.size() == speeds.size();
      for (double gap : side_squeeze.imminent_gap_m_by_speed) {
        if (!std::isfinite(gap) || gap < 0.0) {
          valid_gaps = false;
          break;
        }
      }
      if (!valid_axis || !valid_gaps) {
        SetError(0, "invalid side-squeeze imminent_gap-by-speed tables",
                 error_message);
        return false;
      }
    }
    if (!std::isfinite(side_squeeze.path_e_body_confirm_max_speed_kph)) {
      SetError(0, "invalid side-squeeze path_e_body_confirm_max_speed_kph",
               error_message);
      return false;
    }
    if (!std::isfinite(side_squeeze.imm_min_rel_lon_speed_mps)) {
      SetError(0, "invalid side-squeeze imm_min_rel_lon_speed_mps",
               error_message);
      return false;
    }
  }
  {
    const auto& side_vru = config->classified_risk.side_vru;
    const auto& speeds = side_vru.imminent_gap_speed_kph;
    const bool tables_empty =
        speeds.empty() && side_vru.imminent_gap_m_by_speed.empty();
    if (!tables_empty) {
      bool valid_axis = !speeds.empty();
      for (std::size_t i = 0; valid_axis && i < speeds.size(); ++i) {
        valid_axis = std::isfinite(speeds[i]) &&
                     (i == 0 || speeds[i] >= speeds[i - 1]);
      }
      bool valid_gaps =
          side_vru.imminent_gap_m_by_speed.size() == speeds.size();
      for (double gap : side_vru.imminent_gap_m_by_speed) {
        if (!std::isfinite(gap) || gap < 0.0) {
          valid_gaps = false;
          break;
        }
      }
      if (!valid_axis || !valid_gaps) {
        SetError(0, "invalid side-vru imminent_gap-by-speed tables",
                 error_message);
        return false;
      }
    }
  }
  {
    // The plan cross-check delays an escalation to
    // road_departure_plan_clear_ttc_sec. Two misconfigurations turn the feature
    // into a silent no-op: a non-positive value (delay disabled) and a value at
    // or above the ELKA IMMINENT threshold (the yaw-rate channel escalates at
    // the same TTC, so nothing is delayed). road_departure_plan_imminent_ttc_sec
    // is only filled at runtime, so compare against the ELKA config directly.
    const auto& planning = config->planning_monitor;
    const double clear_ttc = planning.road_departure_plan_clear_ttc_sec;
    if (!std::isfinite(clear_ttc) || clear_ttc < 0.0) {
      SetError(0, "invalid road_departure_plan_clear_ttc_sec", error_message);
      return false;
    }
    if (!std::isfinite(planning.road_departure_plan_max_abs_sample_x_m) ||
        planning.road_departure_plan_max_abs_sample_x_m < 0.0) {
      SetError(0, "invalid road_departure_plan_max_abs_sample_x_m",
               error_message);
      return false;
    }
    if (planning.road_departure_plan_cross_check_enabled && clear_ttc > 0.0 &&
        std::isfinite(config->elka.prediction_imminent_ttc_sec) &&
        clear_ttc >= config->elka.prediction_imminent_ttc_sec) {
      SetError(0,
               "road_departure_plan_clear_ttc_sec must stay below "
               "elka.prediction_imminent_ttc_sec",
               error_message);
      return false;
    }
  }
  if (!std::isfinite(risk.confirmation_max_gap_sec) ||
      risk.confirmation_max_gap_sec <= 0.0) {
    SetError(0, "invalid risk confirmation or grade thresholds", error_message);
    return false;
  }
  const auto valid_imminent_forward_thresholds = [](const auto& forward) {
    return std::isfinite(forward.imminent_ttc_sec) &&
           std::isfinite(forward.hard_brake_decel_mps2) &&
           forward.hard_brake_decel_mps2 > 0.0;
  };
  if (!valid_imminent_forward_thresholds(
          config->classified_risk.front_vehicle_collision) ||
      !valid_imminent_forward_thresholds(
          config->classified_risk.front_vru_collision) ||
      !valid_imminent_forward_thresholds(
          config->classified_risk.wrong_way_vehicle) ||
      !valid_imminent_forward_thresholds(config->platoon_safety) ||
      !std::isfinite(config->classified_risk.front_vehicle_collision
                         .past_lead_decel_mps2) ||
      config->classified_risk.front_vehicle_collision.past_lead_decel_mps2 <=
          0.0 ||
      !std::isfinite(
          config->classified_risk.front_vru_collision.past_lead_decel_mps2) ||
      config->classified_risk.front_vru_collision.past_lead_decel_mps2 <= 0.0) {
    SetError(0, "invalid IMMINENT forward thresholds", error_message);
    return false;
  }
  if (!valid_history_config(config->prediction_obstacle_processing)) {
    SetError(0, "invalid obstacle history/motion configuration", error_message);
    return false;
  }
  if (!valid_yaw_rate_upgrade(config->prediction_obstacle_collision)) {
    SetError(0, "invalid collision.yaw_rate_no_kappa_upgrade_horizon_sec",
             error_message);
    return false;
  }
  {
    const auto& traj = config->ego_predicted_trajectory;
    if (!std::isfinite(traj.yaw_rate_steer_delta_deadzone_radps) ||
        traj.yaw_rate_steer_delta_deadzone_radps < 0.0 ||
        !std::isfinite(traj.yaw_rate_steer_delta_eps_deg) ||
        traj.yaw_rate_steer_delta_eps_deg < 0.0 ||
        !std::isfinite(traj.yaw_rate_steer_bicycle_abs_tol_radps) ||
        traj.yaw_rate_steer_bicycle_abs_tol_radps < 0.0) {
      SetError(0, "invalid yaw_rate_steer_delta deadzone/eps/bicycle tol",
               error_message);
      return false;
    }
    const auto nondecreasing = [](const std::vector<double>& xs) {
      for (std::size_t i = 1; i < xs.size(); ++i) {
        if (!std::isfinite(xs[i - 1]) || !std::isfinite(xs[i]) ||
            xs[i] + 1.0e-12 < xs[i - 1]) {
          return false;
        }
      }
      return !xs.empty();
    };
    const std::size_t n_speed = traj.yaw_rate_steer_delta_speed_mps.size();
    const std::size_t n_delta = traj.yaw_rate_steer_delta_abs_deg.size();
    if (!nondecreasing(traj.yaw_rate_steer_delta_speed_mps) ||
        !nondecreasing(traj.yaw_rate_steer_delta_abs_deg) ||
        traj.yaw_rate_steer_delta_max_dw_radps.size() != n_speed * n_delta) {
      SetError(0, "invalid yaw_rate_steer_delta 2D table axes/values",
               error_message);
      return false;
    }
    for (double v : traj.yaw_rate_steer_delta_max_dw_radps) {
      if (!std::isfinite(v) || v < 0.0) {
        SetError(0, "yaw_rate_steer_delta_max_dw_radps must be >= 0",
                 error_message);
        return false;
      }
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

#ifdef SAFETY_GUARDIAN_ENABLE_TEST_HOOKS
namespace config_loader_test_hooks {

bool ParseDoubleForTest(const std::string& text, double* value) {
  return ParseDouble(text, value);
}
bool ParseSizeForTest(const std::string& text, std::size_t* value) {
  return ParseSize(text, value);
}
bool ParseBoolForTest(const std::string& text, bool* value) {
  return ParseBool(text, value);
}
bool ParseControlPermissionForTest(const std::string& text, int* value) {
  if (value == nullptr) {
    return ParseControlPermissionLevel(text, nullptr);
  }
  ControlPermissionLevel level = ControlPermissionLevel::MONITOR_ONLY;
  const bool ok = ParseControlPermissionLevel(text, &level);
  if (value != nullptr) {
    *value = static_cast<int>(level);
  }
  return ok;
}
bool ParseRiskSeverityForTest(const std::string& text, int* value) {
  if (value == nullptr) {
    return ParseRiskSeverity(text, nullptr);
  }
  RiskSeverity severity = RiskSeverity::NONE;
  const bool ok = ParseRiskSeverity(text, &severity);
  if (value != nullptr) {
    *value = static_cast<int>(severity);
  }
  return ok;
}
bool ParseObstacleDirectionForTest(const std::string& text, int* value) {
  if (value == nullptr) {
    return ParseObstacleDirectionSource(text, nullptr);
  }
  ObstacleDirectionSource source = ObstacleDirectionSource::kKalman;
  const bool ok = ParseObstacleDirectionSource(text, &source);
  if (value != nullptr) {
    *value = static_cast<int>(source);
  }
  return ok;
}
bool ParseVirtualSceneTriggerForTest(const std::string& text, int* value) {
  if (value == nullptr) {
    return ParseVirtualSceneTrigger(text, nullptr);
  }
  VirtualSceneRuntimeConfig::Trigger trigger = VirtualSceneRuntimeConfig::Trigger::ON_TIME;
  const bool ok = ParseVirtualSceneTrigger(text, &trigger);
  if (value != nullptr) {
    *value = static_cast<int>(trigger);
  }
  return ok;
}

}  // namespace config_loader_test_hooks
#endif

}  // namespace safety_guardian
}  // namespace deepway
