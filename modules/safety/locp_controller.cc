/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

#include "locp_controller.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/lookup_table_1d.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace safety {

bool LocpController::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lat obstacle collision prevention init error. ";
    return false;
  }

  side_attention_confirm_cycles_ = std::max<uint32_t>(
      1, config_.locp_side_attention_confirm_cycles());
  side_risk_fall_confirm_cycles_ = std::max<uint32_t>(
      1, config_.locp_side_risk_fall_confirm_cycles());
  const double steering_min_kph =
      config_.locp_steering_min_vehicle_speed();
  const double steering_max_kph =
      config_.locp_steering_max_vehicle_speed();
  steering_speed_config_valid_ =
      std::isfinite(steering_min_kph) && std::isfinite(steering_max_kph) &&
      steering_min_kph >= 0.0 && steering_max_kph > steering_min_kph;
  if (steering_speed_config_valid_) {
    const double steering_speed_range = steering_max_kph - steering_min_kph;
    steering_speed_hysteresis_kph_ = std::max(
        0.0, std::min(config_.locp_speed_hysteresis_kph(),
                      steering_speed_range * 0.5));
  } else {
    steering_speed_hysteresis_kph_ = 0.0;
    AERROR << "invalid locp steering speed window: min_kph="
           << steering_min_kph << " max_kph=" << steering_max_kph
           << "; steering intervention disabled";
  }
  steering_speed_available_ = false;
  steering_intervention_allowed_ = false;

  // LTCP warn speed gate: use locp_min/max_vehicle_speed (10-80 kph).
  {
    const double warn_min_kph = config_.locp_min_vehicle_speed();
    const double warn_max_kph = config_.locp_max_vehicle_speed();
    const bool warn_config_valid =
        std::isfinite(warn_min_kph) && std::isfinite(warn_max_kph) &&
        warn_min_kph >= 0.0 && warn_max_kph > warn_min_kph;
    if (warn_config_valid) {
      const double warn_speed_range = warn_max_kph - warn_min_kph;
      ltcp_warn_speed_hysteresis_kph_ = std::max(
          0.0, std::min(config_.locp_speed_hysteresis_kph(),
                        warn_speed_range * 0.5));
    } else {
      ltcp_warn_speed_hysteresis_kph_ = 0.0;
    }
    ltcp_warn_speed_available_ = false;
  }

  ResetSideRiskFilters();
  state_machine_.Init(config_);

  AINFO << "locp state machine init success. ";
  AINFO << "locp config: ego_max_acc_limit =" << config_.ego_max_acc_limit();
  AINFO << "ego_soft_brake_decel = " << config_.ego_soft_brake_decel();
  AINFO << "ego_max_brake_decel = " << config_.ego_max_brake_decel();
  AINFO << "lead_max_brake_decel = " << config_.lead_max_brake_decel();
  AINFO << "system_response_time = " << config_.system_response_time();
  AINFO << "vehicle_length = " << config_.vehicle_length();
  AINFO << "safe_distance_buffer = " << config_.safe_distance_buffer();
  AINFO << "warning_time_threshold = " << config_.warning_time_threshold();
  AINFO << "warning_ttc = " << config_.warning_ttc();
  AINFO << "occ_point_x_threshold = " << config_.occ_point_x_threshold();
  AINFO << "occ_point_y_threshold = " << config_.occ_point_y_threshold();
  AINFO << "occ_speed_threshold = " << config_.occ_speed_threshold();
  AINFO << "occ_warning_seq = " << config_.occ_warning_seq();
  AINFO << "occ_control_seq = " << config_.occ_control_seq();
  AINFO << "enable_check_obs_safety = " << config_.enable_check_obs_safety();
  AINFO << "enable_check_occ_safety = " << config_.enable_check_occ_safety();
  AINFO << "imminent_brake_cmd = " << config_.imminent_brake_cmd();
  AINFO << "decelerate_isvalid = " << config_.decelerate_isvalid();
  AINFO << "emergency_brake_required = " << config_.emergency_brake_required();
  AINFO << "enable_locp_function = " << config_.enable_locp_function();
  AINFO << "emergency_steering_required = "
        << config_.emergency_steering_required();
  AINFO << "steering = " << config_.steering();
  AINFO << "steering_isvalid = " << config_.steering_isvalid();
  AINFO << "steering_rate = " << config_.steering_rate();
  AINFO << "active_max_base_sec = " << config_.active_max_base_sec();
  AINFO << "locp_steering_return_duration_factor = "
        << config_.locp_steering_return_duration_factor();
  AINFO << "locp_steering_overlay_enabled = "
        << config_.locp_steering_overlay_enabled();
  AINFO << "locp_steering_overlay_ramp_in_sec = "
        << config_.locp_steering_overlay_ramp_in_sec();
  AINFO << "locp_steering_overlay_ramp_out_sec = "
        << config_.locp_steering_overlay_ramp_out_sec();
  AINFO << "locp_steering_overlay_max_delta_deg = "
        << config_.locp_steering_overlay_max_delta_deg();
  AINFO << "locp_steering_soft_ramp_out_rate_factor = "
        << config_.locp_steering_soft_ramp_out_rate_factor();
  AINFO << "locp_min_vehicle_speed = " << config_.locp_min_vehicle_speed();
  AINFO << "locp_max_vehicle_speed = " << config_.locp_max_vehicle_speed();
  AINFO << "locp_steering_min_vehicle_speed = "
        << config_.locp_steering_min_vehicle_speed();
  AINFO << "locp_steering_max_vehicle_speed = "
        << config_.locp_steering_max_vehicle_speed();
  AINFO << "locp_steering_speed_hysteresis_kph = "
        << steering_speed_hysteresis_kph_;
  AINFO << "locp_speed_hysteresis_kph = "
        << config_.locp_speed_hysteresis_kph();
  AINFO << "locp_enable_confirm_cycles = "
        << config_.locp_enable_confirm_cycles();
  AINFO << "locp_disable_confirm_cycles = "
        << config_.locp_disable_confirm_cycles();
  AINFO << "locp_warning_on_confirm_cycles = "
        << config_.locp_warning_on_confirm_cycles();
  AINFO << "locp_warning_off_confirm_cycles = "
        << config_.locp_warning_off_confirm_cycles();
  AINFO << "locp_side_attention_confirm_cycles = "
        << side_attention_confirm_cycles_;
  AINFO << "locp_side_risk_fall_confirm_cycles = "
        << side_risk_fall_confirm_cycles_;
  AINFO << "hold_duration_sec = " << config_.hold_duration_sec();
  AINFO << "recover_max_sec = " << config_.recover_max_sec();
  AINFO << "max_offset_with_boundary = " << config_.max_offset_with_boundary();
  AINFO << "max_offset_no_boundary = " << config_.max_offset_no_boundary();
  AINFO << "duration_base = " << config_.duration_base();
  AINFO << "duration_speed_factor = " << config_.duration_speed_factor();
  AINFO << "lat_ttc_enter_assit_ready = "
        << config_.lat_ttc_enter_assit_ready();
  AINFO << "lat_distance_enter_assit_ready = "
        << config_.lat_distance_enter_assit_ready();
  AINFO << "lat_distance_exit_hold = " << config_.lat_distance_exit_hold();
  AINFO << "attention_lat_dis = " << config_.attention_lat_dis();
  AINFO << "immient_lat_dis = " << config_.immient_lat_dis();
  AINFO << "locp_platoon_hard_boundary_mask = "
        << config_.locp_platoon_hard_boundary_mask();

  const double max_offset_with_boundary = config_.max_offset_with_boundary();
  const double max_offset_no_boundary = config_.max_offset_no_boundary();
  const double duration_base = config_.duration_base();
  const double duration_speed_factor = config_.duration_speed_factor();
  std::vector<double> duration_speed_bp(
      config_.locp_trajectory_duration_speed_bp().begin(),
      config_.locp_trajectory_duration_speed_bp().end());
  std::vector<double> duration_values(
      config_.locp_trajectory_duration_value().begin(),
      config_.locp_trajectory_duration_value().end());

  quintic_polynomial_planner_ =
      TrajectoryPlanner(max_offset_with_boundary, max_offset_no_boundary,
                        duration_base, duration_speed_factor,
                        std::move(duration_speed_bp),
                        std::move(duration_values));

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  wheel_base_tractor_ = truck_config.tractor_config().wheel_base();
  if (!std::isfinite(wheel_base_tractor_) || wheel_base_tractor_ < 1.0) {
    AERROR << "wheel_base_tractor_ is invalid: " << wheel_base_tractor_
          << ", using default 5.9m";
    wheel_base_tractor_ = 5.9;
  }
  vehicle_width_ = truck_config.tractor_config().width();
  if (!std::isfinite(vehicle_width_) || vehicle_width_ < 1.0) {
    AERROR << "vehicle_width_ is invalid: " << vehicle_width_
          << ", using default 2.5m";
    vehicle_width_ = 2.5;
  }
  vehicle_length_ = truck_config.tractor_config().length();
  if (!std::isfinite(vehicle_length_) || vehicle_length_ < 1.0) {
    AERROR << "vehicle_length_ is invalid: " << vehicle_length_
           << ", using default 7.975m";
    vehicle_length_ = 7.975;
  }
  rear_axle_to_center_ =
      truck_config.tractor_config().rear_axle_to_center();
  if (!std::isfinite(rear_axle_to_center_)) {
    AERROR << "rear_axle_to_center_ is invalid: "
           << rear_axle_to_center_ << ", using default 2.5335m";
    rear_axle_to_center_ = 2.5335;
  }
  AINFO << "locp wheel_base_tractor_ = " << wheel_base_tractor_;
  EgoCurvatureEstimatorConfig curvature_estimator_config =
      ego_curvature_estimator_.Config();
  curvature_estimator_config.wheelbase_m = wheel_base_tractor_;
  curvature_estimator_config.steering_ratio =
      config_.locp_steering_ratio();
  curvature_estimator_config.steering_offset_deg =
      config_.locp_steering_offset_deg();
  curvature_estimator_config.backlash_deg =
      config_.locp_backlash_deg();
  curvature_estimator_config.steering_scale =
      config_.locp_steering_scale();
  curvature_estimator_config.understeer_coefficient_s2_per_m =
      config_.locp_understeer_coefficient_s2_per_m();
  curvature_estimator_config.sample_time_sec =
      1.0 / FLAGS_safety_loop_rate;
  curvature_estimator_config.steering_filter_cutoff_hz =
      config_.locp_steering_filter_cutoff_hz();
  curvature_estimator_config.steering_filter_prefill_samples =
      config_.locp_steering_filter_prefill_samples();
  curvature_estimator_config.curvature_rate_filter_cutoff_hz =
      config_.locp_curvature_rate_filter_cutoff_hz();
  curvature_estimator_config.maximum_curvature_rate_1pmps =
      config_.locp_maximum_curvature_rate_1pmps();
  curvature_estimator_config.curvature_disagreement_full_scale_1pm =
      config_.locp_curvature_disagreement_full_scale_1pm();

  EgoMotionPredictionConfig motion_prediction_config;
  motion_prediction_config.horizon_sec = std::max(
      config_.locp_prediction_horizon_sec(),
      config_.locp_collision_ttc_threshold_sec());
  motion_prediction_config.time_step_sec =
      config_.locp_prediction_time_step_sec();
  motion_prediction_config.yaw_rate_time_constant_sec =
      config_.locp_yaw_rate_time_constant_sec();
  motion_prediction_config.curvature_rate_decay_time_sec =
      config_.locp_curvature_rate_decay_time_sec();
      
  EgoEnvelopeConfig envelope_config;
  envelope_config.vehicle_length_m = vehicle_length_;
  envelope_config.vehicle_width_m = vehicle_width_;
  envelope_config.rear_axle_to_center_m = rear_axle_to_center_;
  envelope_config.longitudinal_margin_m =
      config_.locp_envelope_longitudinal_margin_m();
  envelope_config.lateral_margin_m =
      config_.locp_envelope_lateral_margin_m();
  collision_ttc_threshold_sec_ =
      config_.locp_collision_ttc_threshold_sec();
  no_collision_ttc_sec_ = config_.locp_no_collision_ttc_sec();
  ego_envelope_collision_enabled_ =
      config_.enable_locp_ego_envelope_collision();
  if (!ego_curvature_estimator_.SetConfig(curvature_estimator_config)) {
    AERROR << "failed to configure ego curvature estimator; "
              "envelope collision disabled";
    ego_envelope_collision_enabled_ = false;
  }
  if (!ego_motion_predictor_.SetConfig(motion_prediction_config)) {
    AERROR << "failed to configure ego motion predictor; "
              "envelope collision disabled";
    ego_envelope_collision_enabled_ = false;
  }
  if (!ego_envelope_collision_checker_.SetConfig(envelope_config) ||
      !std::isfinite(collision_ttc_threshold_sec_) ||
      collision_ttc_threshold_sec_ <= 0.0 ||
      !std::isfinite(no_collision_ttc_sec_) ||
      no_collision_ttc_sec_ <= collision_ttc_threshold_sec_) {
    AERROR << "failed to configure ego envelope collision checker; "
              "envelope collision disabled";
    ego_envelope_collision_enabled_ = false;
  }
  AINFO << "locp ego envelope collision enabled="
        << ego_envelope_collision_enabled_
        << " ttc_threshold_sec=" << collision_ttc_threshold_sec_
        << " no_collision_ttc_sec=" << no_collision_ttc_sec_;
  AINFO << "locp vehicle_width_ = " << vehicle_width_;
  const double dt = 1.0 / FLAGS_safety_loop_rate;
  const double kp_y = config_.has_locp_cascade_kp_y()
                          ? config_.locp_cascade_kp_y()
                          : 0.0;
  const double kp_psi = config_.has_locp_cascade_kp_psi()
                            ? config_.locp_cascade_kp_psi()
                            : 0.0;
  const double kd_psi = config_.has_locp_cascade_kd_psi()
                            ? config_.locp_cascade_kd_psi()
                            : 0.0;
  cascade_pid_ =
      CascadePid(wheel_base_tractor_, dt, kp_y, kp_psi, kd_psi);

  locp_cascade_kp_y_ = kp_y;
  locp_cascade_kp_psi_ = kp_psi;
  locp_cascade_kd_psi_ = kd_psi;

  // Initialize lane manager
  locp_lane_manager_.Init(config_, vehicle_width_);

  // Initialize desired lateral offset LUT from config.
  {
    std::vector<double> desired_d_speed_bp(
        config_.locp_desired_d_speed_bp().begin(),
        config_.locp_desired_d_speed_bp().end());
    std::vector<double> desired_d_values(
        config_.locp_desired_d_value().begin(),
        config_.locp_desired_d_value().end());
    if (!desired_d_speed_bp.empty() &&
        desired_d_speed_bp.size() == desired_d_values.size()) {
      std::vector<std::pair<double, double>> points;
      points.reserve(desired_d_speed_bp.size());
      for (size_t i = 0; i < desired_d_speed_bp.size(); ++i) {
        points.emplace_back(desired_d_speed_bp[i], desired_d_values[i]);
      }
      desired_d_lut_.Init(points, LookupTable1D::ExtrapolationMode::kClamp);
      AINFO << "locp desired_d LUT initialized from config: "
            << points.size() << " points";
    } else {
      // Fallback to hardcoded defaults.
      static const std::vector<std::pair<double, double>> kDefaultDesiredD = {
          {10.0, 0.45}, {20.0, 0.38}, {30.0, 0.30}, {40.0, 0.27},
          {50.0, 0.25}, {60.0, 0.23}, {70.0, 0.21}, {80.0, 0.20}};
      desired_d_lut_.Init(kDefaultDesiredD,
                          LookupTable1D::ExtrapolationMode::kClamp);
      AWARN << "locp desired_d LUT config invalid or empty, using defaults";
    }
  }

  // ---- Phase 1: Occupancy Grid config ----
  occupancy_grid_enabled_ = config_.enable_locp_occupancy_grid();
  grid_rear_range_m_ = config_.has_locp_grid_rear_range_m()
      ? config_.locp_grid_rear_range_m() : -20.0;
  grid_forward_speed_factor_ = config_.has_locp_grid_forward_speed_factor()
      ? config_.locp_grid_forward_speed_factor() : 1.5;
  grid_forward_min_m_ = config_.has_locp_grid_forward_min_m()
      ? config_.locp_grid_forward_min_m() : 10.0;
  grid_mid_point_speed_factor_ = config_.has_locp_grid_mid_point_speed_factor()
      ? config_.locp_grid_mid_point_speed_factor() : 0.5;
  AINFO << "locp occupancy grid: enabled=" << occupancy_grid_enabled_
        << " rear_range=" << grid_rear_range_m_
        << " forward_speed_factor=" << grid_forward_speed_factor_
        << " forward_min=" << grid_forward_min_m_
        << " mid_point_factor=" << grid_mid_point_speed_factor_;

  // ---- Phase 2: Lead Funnel (from /pnc/ref_lines) ----
  lead_funnel_enabled_ = config_.has_enable_locp_lead_funnel()
      ? config_.enable_locp_lead_funnel() : true;
  AINFO << "locp lead funnel: enabled=" << lead_funnel_enabled_
        << " (source: /pnc/ref_lines, type=LEAD_VEHICLE)";

  // ---- Phase 3: Obstacle Prediction config ----
  {
    ObstaclePredictorConfig pred_config;
    pred_config.prediction_horizon_sec =
        config_.has_locp_obstacle_prediction_horizon_sec()
            ? config_.locp_obstacle_prediction_horizon_sec() : 2.0;
    pred_config.time_step_sec =
        config_.has_locp_obstacle_prediction_time_step_sec()
            ? config_.locp_obstacle_prediction_time_step_sec() : 0.1;
    pred_config.use_prediction_module =
        config_.has_locp_use_prediction_module_trajectory()
            ? config_.locp_use_prediction_module_trajectory() : true;
    obstacle_predictor_.SetConfig(pred_config);
    obstacle_prediction_enabled_ =
        config_.has_enable_locp_obstacle_prediction()
            ? config_.enable_locp_obstacle_prediction() : true;
    obstacle_prediction_horizon_sec_ = pred_config.prediction_horizon_sec;
    obstacle_prediction_time_step_sec_ = pred_config.time_step_sec;
    pred_obs_ttc_max_sec_ = config_.has_locp_pred_obs_ttc_max_sec()
        ? config_.locp_pred_obs_ttc_max_sec() : 3.0;
    front_ltcp_trigger_enabled_ = config_.has_enable_locp_front_ltcp_trigger()
        ? config_.enable_locp_front_ltcp_trigger() : false;
    front_ltcp_ttc_max_sec_ = config_.has_locp_front_ltcp_ttc_max_sec()
        ? config_.locp_front_ltcp_ttc_max_sec() : 3.0;
    pred_obs_envelope_collision_enabled_ =
        config_.has_enable_locp_pred_obs_envelope_collision()
            ? config_.enable_locp_pred_obs_envelope_collision() : false;
    occ_detection_enabled_ = config_.has_enable_locp_occ_detection()
        ? config_.enable_locp_occ_detection() : true;
  }
  AINFO << "locp obstacle prediction: enabled="
        << obstacle_prediction_enabled_
        << " horizon=" << obstacle_prediction_horizon_sec_
        << " time_step=" << obstacle_prediction_time_step_sec_
        << " pred_obs_ttc_max_sec=" << pred_obs_ttc_max_sec_
        << " pred_obs_envelope_collision=" << pred_obs_envelope_collision_enabled_
        << " front_ltcp_trigger=" << front_ltcp_trigger_enabled_
        << " front_ltcp_ttc_max_sec=" << front_ltcp_ttc_max_sec_
        << " occ_detection=" << occ_detection_enabled_;

  // ---- Intrusion Filter config ----
  intrusion_filter_enabled_ = config_.has_enable_locp_intrusion_filter()
      ? config_.enable_locp_intrusion_filter() : true;
  intrusion_threshold_m_ = config_.has_locp_intrusion_threshold_m()
      ? config_.locp_intrusion_threshold_m() : 0.5;
  intrusion_filter_ttc_enabled_ = config_.has_locp_intrusion_filter_ttc()
      ? config_.locp_intrusion_filter_ttc() : true;
  intrusion_ttc_max_sec_ = config_.has_locp_intrusion_ttc_max_sec()
      ? config_.locp_intrusion_ttc_max_sec() : 3.0;
  planner_collision_ttc_threshold_sec_ = config_.has_locp_planner_collision_ttc_threshold_sec()
      ? config_.locp_planner_collision_ttc_threshold_sec()
      : 1.8;
  planner_collision_horizon_sec_ = config_.has_locp_planner_collision_horizon_sec()
      ? config_.locp_planner_collision_horizon_sec()
      : 3.0;
  if (intrusion_threshold_m_ < 0.0) {
    AWARN << "locp intrusion filter threshold " << intrusion_threshold_m_
          << "m < 0, clamping to 0.0";
    intrusion_threshold_m_ = 0.0;
  }
  AINFO << "locp intrusion filter: enabled=" << intrusion_filter_enabled_
        << " threshold=" << intrusion_threshold_m_ << "m"
        << " ttc_filter=" << intrusion_filter_ttc_enabled_
        << " ttc_max_sec=" << intrusion_ttc_max_sec_;

  AINFO << "locp init success. ";
  return true;
}

void LocpController::ResetSideRiskFilters() {
  left_risk_filter_ = RiskDebounceState{};
  right_risk_filter_ = RiskDebounceState{};
}

RiskLevel LocpController::UpdateSideRisk(
    RiskLevel raw_risk, RiskDebounceState* filter_state) {
  if (raw_risk == filter_state->stable) {
    filter_state->pending = raw_risk;
    filter_state->count = 0;
    return filter_state->stable;
  }

  if (raw_risk >= RiskLevel::IMMINENT &&
      raw_risk > filter_state->stable) {
    filter_state->stable = raw_risk;
    filter_state->pending = raw_risk;
    filter_state->count = 0;
    return filter_state->stable;
  }

  if (raw_risk != filter_state->pending) {
    filter_state->pending = raw_risk;
    filter_state->count = 1;
  } else {
    ++filter_state->count;
  }

  const uint32_t required_cycles =
      raw_risk > filter_state->stable
          ? side_attention_confirm_cycles_
          : side_risk_fall_confirm_cycles_;
  if (filter_state->count >= required_cycles) {
    filter_state->stable = raw_risk;
    filter_state->count = 0;
  }
  return filter_state->stable;
}

double LocpController::ApplySteeringReturnSaturation(
    double steer_cmd_deg, bool active_steering_control,
    double delta_timer, double trajectory_duration,
    double intervention_direction, RiskLevel left_risk, RiskLevel right_risk,
    bool* saturated, double y_local, double desired_d) const {
  if (saturated != nullptr) {
    *saturated = false;
  }

  constexpr double kSteeringReturnSaturationEpsilon = 1e-6;
  const double trajectory_return_gate_sec = 0.25 * trajectory_duration;
  const bool trajectory_return_gate =
      delta_timer >= trajectory_return_gate_sec;
  const bool avoid_left =
      intervention_direction > kSteeringReturnSaturationEpsilon;
  const bool avoid_right =
      intervention_direction < -kSteeringReturnSaturationEpsilon;
  const bool steer_left =
      steer_cmd_deg > kSteeringReturnSaturationEpsilon;
  const bool steer_right =
      steer_cmd_deg < -kSteeringReturnSaturationEpsilon;
  const bool right_risk_blocks_return = true;
  // const bool right_risk_blocks_return =
  //     right_risk >= RiskLevel::ATTENTION;
  const bool left_risk_blocks_return = true;
  // const bool left_risk_blocks_return =
  //     left_risk >= RiskLevel::ATTENTION;
  
  const double abs_y_local = std::fabs(y_local);
  const double abs_desired_d = std::max(1e-3, std::fabs(desired_d));
  
  const double evasion_threshold_ratio = config_.has_locp_evasion_threshold_ratio()
    ? config_.locp_evasion_threshold_ratio() : 0.5;
  const bool has_evaded_enough = abs_y_local > abs_desired_d * evasion_threshold_ratio;
  
  // 
  if (!has_evaded_enough) {
    if (saturated != nullptr) *saturated = false;
    steering_return_filter_output_deg_ = 0.0;
    steering_return_filter_initialized_ = false;
    AINFO << "locp steering return: evasion insufficient (y_local=" << y_local
          << ", desired_d=" << desired_d
          << ", threshold=" << abs_desired_d * evasion_threshold_ratio
          << "), skipping return saturation";
    return steer_cmd_deg;
  }

  const bool same_steering_sign =
      has_last_steering_cmd_ &&
      steer_cmd_deg * last_steering_cmd_deg_ >
          kSteeringReturnSaturationEpsilon;
  const bool moving_toward_zero =
      same_steering_sign &&
      std::fabs(steer_cmd_deg) + kSteeringReturnSaturationEpsilon <
          std::fabs(last_steering_cmd_deg_);  
  const bool moving_toward_zero_from_avoid_direction =
      moving_toward_zero &&
      ((avoid_left && steer_left) || (avoid_right && steer_right))&&
      has_evaded_enough;
  const bool reversing_toward_blocked_side =
      (avoid_left && steer_right && right_risk_blocks_return) ||
      (avoid_right && steer_left && left_risk_blocks_return);
  if (!(active_steering_control && trajectory_return_gate &&
        (moving_toward_zero_from_avoid_direction ||
         reversing_toward_blocked_side))) {
    steering_return_filter_output_deg_ = 0.0;
    steering_return_filter_initialized_ = false;
    return steer_cmd_deg;
  }

  if (saturated != nullptr) {
    *saturated = true;
  }
  // overshoot protect 
  const bool blocked_on_left = avoid_right;
  const RiskLevel blocked_side_risk =
      blocked_on_left ? left_risk : right_risk;
  const char* return_trigger_reason =
      moving_toward_zero_from_avoid_direction ? "toward_zero"
                                              : "reverse_steer";
  // When the blocked side (the side we are returning toward) has risk,
  // slow down the return rate to avoid steering into the obstacle on that side.
  const double risk_slowdown =
    (blocked_side_risk >= RiskLevel::IMMINENT) ? 1.2 :
    (blocked_side_risk >= RiskLevel::ATTENTION) ? 1.0 : 1.0;
  
  const double return_duration_sec =
      std::max(trajectory_duration * risk_slowdown,
               1.0 / static_cast<double>(FLAGS_safety_loop_rate));
  //const double abs_y_local = std::fabs(y_local);
  //const double abs_desired_d = std::max(1e-3, std::fabs(desired_d));
  const double kOvershootStartRatio =
      std::max(0.0, std::min(1.0, config_.locp_overshoot_start_ratio()));
  const double kOvershootMinDurationRatio =
      std::max(0.0, std::min(1.0, config_.locp_overshoot_min_duration_ratio()));
  if (abs_y_local > abs_desired_d * kOvershootStartRatio) {
    const double overshoot_ratio = std::clamp(
        (abs_y_local - abs_desired_d * kOvershootStartRatio) /
            (abs_desired_d * (1.0 - kOvershootStartRatio)),
        0.0, 1.0);
    const double duration_scale =
        1.0 - overshoot_ratio * (1.0 - kOvershootMinDurationRatio);
    const double accelerated_return_duration_sec =
        return_duration_sec * duration_scale;
    AINFO << "locp steering return: overshoot protection active, "
          << "y_local=" << y_local << " desired_d=" << desired_d
          << " overshoot_ratio=" << overshoot_ratio
          << " duration_scale=" << duration_scale
          << " return_duration=" << return_duration_sec
          << " -> " << accelerated_return_duration_sec;
    const double previous_steer_cmd_deg =
        has_last_steering_cmd_ ? last_steering_cmd_deg_ : steer_cmd_deg;
    if (!steering_return_filter_initialized_) {
      steering_return_initial_abs_deg_ = std::fabs(previous_steer_cmd_deg);
    }
    const double base_rate_deg_per_s =
        std::fabs(steering_return_initial_abs_deg_) /
        accelerated_return_duration_sec;
    const double remaining_ratio2 = std::fabs(previous_steer_cmd_deg) /
        std::max(1.0, steering_return_initial_abs_deg_);
    const double smooth_factor2 = std::min(1.0, remaining_ratio2 * remaining_ratio2);
    
    const double rate_limit_deg_per_s =
        base_rate_deg_per_s * std::max(
           config_.locp_steering_return_quadratic_floor(), smooth_factor2);

    const double max_delta_deg =
        rate_limit_deg_per_s / static_cast<double>(FLAGS_safety_loop_rate);
    double saturated_steer_cmd_deg = 0.0;
    if (previous_steer_cmd_deg > kSteeringReturnSaturationEpsilon) {
      saturated_steer_cmd_deg =
          std::max(0.0, previous_steer_cmd_deg - max_delta_deg);
    } else if (previous_steer_cmd_deg < -kSteeringReturnSaturationEpsilon) {
      saturated_steer_cmd_deg =
          std::min(0.0, previous_steer_cmd_deg + max_delta_deg);
    }
    constexpr double kReturnFilterAlpha = 0.35;
    if (!steering_return_filter_initialized_) {
      steering_return_filter_output_deg_ = previous_steer_cmd_deg;
      steering_return_filter_initialized_ = true;
    }
    steering_return_filter_output_deg_ +=
        kReturnFilterAlpha *
        (saturated_steer_cmd_deg - steering_return_filter_output_deg_);
    AINFO << "locp steering return saturation: raw_steer_cmd_deg="
          << steer_cmd_deg
          << " saturated_steer_cmd_deg=" << steering_return_filter_output_deg_
          << " rate_limited_steer_cmd_deg=" << saturated_steer_cmd_deg
          << " filtered_steer_cmd_deg=" << steering_return_filter_output_deg_
          << " previous_steer_cmd_deg=" << previous_steer_cmd_deg
          << " delta_timer=" << delta_timer
          << " duration=" << trajectory_duration
          << " trajectory_return_gate_sec=" << trajectory_return_gate_sec
          << " return_duration_sec=" << accelerated_return_duration_sec
          << " rate_limit_deg_per_s=" << rate_limit_deg_per_s
          << " return_filter_alpha=" << kReturnFilterAlpha
          << " return_trigger_reason=" << return_trigger_reason
          << " moving_toward_zero=" << moving_toward_zero
          << " last_steering_cmd_deg=" << last_steering_cmd_deg_
          << " intervention_direction="
          << (avoid_left ? "left" : "right")
          << " blocked_risk_side="
          << (blocked_on_left ? "left" : "right")
          << " blocked_side_risk=" << RiskLevelName(blocked_side_risk)
          << " overshoot_protection=true";
    return steering_return_filter_output_deg_;
  }

  const double previous_steer_cmd_deg =
      has_last_steering_cmd_ ? last_steering_cmd_deg_ : steer_cmd_deg;
  if (!steering_return_filter_initialized_) {
    steering_return_initial_abs_deg_ = std::fabs(previous_steer_cmd_deg);
  }
  const double base_rate_limit_deg_per_s =
      std::fabs(steering_return_initial_abs_deg_) / return_duration_sec;
  const double remaining_ratio = std::fabs(previous_steer_cmd_deg) /
      std::max(1.0, steering_return_initial_abs_deg_);
  const double smooth_factor = std::min(1.0, remaining_ratio * remaining_ratio);
  const double rate_limit_deg_per_s =
      base_rate_limit_deg_per_s * std::max(
         config_.locp_steering_return_quadratic_floor(), smooth_factor);
  const double max_delta_deg =
      rate_limit_deg_per_s / static_cast<double>(FLAGS_safety_loop_rate);
  double saturated_steer_cmd_deg = 0.0;
  if (previous_steer_cmd_deg > kSteeringReturnSaturationEpsilon) {
    saturated_steer_cmd_deg =
        std::max(0.0, previous_steer_cmd_deg - max_delta_deg);
  } else if (previous_steer_cmd_deg < -kSteeringReturnSaturationEpsilon) {
    saturated_steer_cmd_deg =
        std::min(0.0, previous_steer_cmd_deg + max_delta_deg);
  }
  constexpr double kReturnFilterAlpha = 0.35;
  if (!steering_return_filter_initialized_) {
    steering_return_filter_output_deg_ = previous_steer_cmd_deg;
    steering_return_filter_initialized_ = true;
  }
  steering_return_filter_output_deg_ +=
      kReturnFilterAlpha *
      (saturated_steer_cmd_deg - steering_return_filter_output_deg_);
  AINFO << "locp steering return saturation: raw_steer_cmd_deg="
        << steer_cmd_deg
        << " saturated_steer_cmd_deg=" << steering_return_filter_output_deg_
        << " rate_limited_steer_cmd_deg=" << saturated_steer_cmd_deg
        << " filtered_steer_cmd_deg=" << steering_return_filter_output_deg_
        << " previous_steer_cmd_deg=" << previous_steer_cmd_deg
        << " delta_timer=" << delta_timer
        << " duration=" << trajectory_duration
        << " trajectory_return_gate_sec=" << trajectory_return_gate_sec
        << " return_duration_sec=" << return_duration_sec
        << " rate_limit_deg_per_s=" << rate_limit_deg_per_s
        << " return_filter_alpha=" << kReturnFilterAlpha
        << " return_trigger_reason=" << return_trigger_reason
        << " moving_toward_zero=" << moving_toward_zero
        << " last_steering_cmd_deg=" << last_steering_cmd_deg_
        << " intervention_direction="
        << (avoid_left ? "left" : "right")
        << " blocked_risk_side="
        << (blocked_on_left ? "left" : "right")
        << " blocked_side_risk=" << RiskLevelName(blocked_side_risk);
  return steering_return_filter_output_deg_;
}

bool LocpController::UpdateSteeringSpeedAvailability(
    double vehicle_speed_kph) {
  const bool previous_available = steering_speed_available_;
  if (!steering_speed_config_valid_ || !std::isfinite(vehicle_speed_kph)) {
    steering_speed_available_ = false;
  } else {
    const double min_kph = config_.locp_steering_min_vehicle_speed();
    const double max_kph = config_.locp_steering_max_vehicle_speed();
    if (steering_speed_available_) {
      const double disable_min = min_kph - steering_speed_hysteresis_kph_;
      const double disable_max = max_kph + steering_speed_hysteresis_kph_;
      if (vehicle_speed_kph < disable_min || vehicle_speed_kph > disable_max) {
        steering_speed_available_ = false;
      }
    } else {
      const double enable_min = min_kph + steering_speed_hysteresis_kph_;
      const double enable_max = max_kph - steering_speed_hysteresis_kph_;
      if (vehicle_speed_kph >= enable_min && vehicle_speed_kph <= enable_max) {
        steering_speed_available_ = true;
      }
    }
  }

  if (steering_speed_available_ != previous_available) {
    AINFO << "locp steering speed availability changed: available="
          << steering_speed_available_ << " vehicle_speed_kph="
          << vehicle_speed_kph << " min_kph="
          << config_.locp_steering_min_vehicle_speed() << " max_kph="
          << config_.locp_steering_max_vehicle_speed() << " hysteresis_kph="
          << steering_speed_hysteresis_kph_;
  }
  return steering_speed_available_;
}

void LocpController::ResetSteeringReturnState() {
  last_steering_cmd_deg_ = 0.0;
  has_last_steering_cmd_ = false;
  steering_return_filter_output_deg_ = 0.0;
  steering_return_filter_initialized_ = false;
  steering_return_initial_abs_deg_ = 0.0;
}

void LocpController::ResetSteeringOverlayState() {
  steering_overlay_ratio_ = 0.0;
  steering_overlay_last_time_ms_ = 0.0;
  steering_overlay_last_delta_cmd_deg_ = 0.0;
  steering_overlay_active_ = false;
  main_steering_overlay_ratio_ = 1.0;
  main_steering_overlay_start_time_ms_ = 0.0;
  main_steering_overlay_active_ = false;
  hard_boundary_squeezed_ = false;
  steering_overlay_initialized_ = false;
  steering_overlay_initial_value_deg_ = 0.0;
}

bool LocpController::ApplySteeringOverlayBlend(
    pnc::SafetyOutput* safety, double intervention_direction,
    RiskLevel left_risk, RiskLevel right_risk) {
  if (safety == nullptr) {
    return false;
  }

  if (!config_.locp_steering_overlay_enabled()) {
    ResetSteeringOverlayState();
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
    return false;
  }

  constexpr double kSteeringOverlayEpsilon = 1e-6;
  const bool obstacle_on_right_side =
      intervention_direction > kSteeringOverlayEpsilon;
  const bool obstacle_on_left_side =
      intervention_direction < -kSteeringOverlayEpsilon;
  const double upstream_steering_rate_deg_per_s =
      std::isfinite(safety->steering_rate()) ? safety->steering_rate() : 0.0;
  const bool locp_output_valid =
      safety->emergency_steering_required() && safety->steering_isvalid() &&
      std::isfinite(safety->steering());
  const double raw_locp_delta_cmd_deg =
      locp_output_valid ? safety->steering() : 0.0;
  const double max_overlay_delta_deg =
      std::max(0.0, config_.locp_steering_overlay_max_delta_deg());
  const double locp_delta_cmd_deg =
      pnc::Clamp(raw_locp_delta_cmd_deg, -max_overlay_delta_deg,
                 max_overlay_delta_deg);
  const bool has_current_delta =
      locp_output_valid &&
      std::fabs(locp_delta_cmd_deg) > kSteeringOverlayEpsilon;

  const double now_ms = pnc::Time::NowInMilliSeconds();
  double dt_sec = 1.0 / static_cast<double>(FLAGS_safety_loop_rate);
  if (steering_overlay_last_time_ms_ > 0.0) {
    const double measured_dt_sec =
        (now_ms - steering_overlay_last_time_ms_) / 1000.0;
    if (measured_dt_sec > 0.0 && measured_dt_sec < 1.0) {
      dt_sec = measured_dt_sec;
    }
  }
  steering_overlay_last_time_ms_ = now_ms;

  if (has_current_delta && !steering_overlay_active_) {
     double main_steering_cmd_deg =
        (local_view_.control_command &&
         local_view_.control_command->steering_isvalid() &&
         std::isfinite(local_view_.control_command->steering()))
            ? local_view_.control_command->steering()
            : 0.0;
    
    steering_overlay_last_delta_cmd_deg_ = main_steering_cmd_deg;
    steering_overlay_active_ = true;
    steering_overlay_initialized_ = true;
    steering_overlay_initial_value_deg_ = main_steering_cmd_deg;
    
    AINFO << "locp overlay: first frame, initializing from main steering, "
          << "main_steering_cmd_deg=" << main_steering_cmd_deg;
  }
  if (has_current_delta) {
    constexpr double kDeltaSmoothingAlpha = 0.3;
    if (steering_overlay_active_ && steering_overlay_ratio_ > 0.5) {
      steering_overlay_last_delta_cmd_deg_ +=
          kDeltaSmoothingAlpha *
          (locp_delta_cmd_deg - steering_overlay_last_delta_cmd_deg_);
    } else {
      steering_overlay_last_delta_cmd_deg_ = locp_delta_cmd_deg;
    }
    steering_overlay_active_ = true;
    const double ramp_in_sec =
        std::max(0.0, config_.locp_steering_overlay_ramp_in_sec());
    if (ramp_in_sec <= kSteeringOverlayEpsilon) {
      steering_overlay_ratio_ = 1.0;
    } else {
      steering_overlay_ratio_ =
          std::min(1.0, steering_overlay_ratio_ + dt_sec / ramp_in_sec);
    }
  } else {
    steering_overlay_ratio_ = 0.0;
    steering_overlay_last_time_ms_ = 0.0;
    steering_overlay_last_delta_cmd_deg_ = 0.0;
    steering_overlay_active_ = false;
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
    return false;
  }

  const double main_steering_cmd_deg =
      (local_view_.control_command &&
       local_view_.control_command->steering_isvalid() &&
       std::isfinite(local_view_.control_command->steering()))
          ? local_view_.control_command->steering()
          : 0.0;
  const bool main_steering_valid =
      local_view_.control_command &&
      local_view_.control_command->steering_isvalid() &&
      std::isfinite(local_view_.control_command->steering());
  double main_blend_elapsed_sec = 0.0;
  const double main_blend_duration_sec =
      config_.has_locp_main_steering_overlay_ramp_in_sec() &&
      config_.locp_main_steering_overlay_ramp_in_sec() > 0.0
          ? std::max(config_.locp_main_steering_overlay_ramp_in_sec(),
                     1.0 / static_cast<double>(FLAGS_safety_loop_rate))
          : std::max(config_.active_max_base_sec(),
                     1.0 / static_cast<double>(FLAGS_safety_loop_rate));
  if (main_steering_overlay_active_ &&
      main_steering_overlay_start_time_ms_ > 0.0) {
    main_blend_elapsed_sec =
        std::max(0.0, (now_ms - main_steering_overlay_start_time_ms_) /
                          1000.0);
    main_steering_overlay_ratio_ = std::clamp(
        main_blend_elapsed_sec / main_blend_duration_sec, 0.0, 1.0);

    const double kHardBoundaryAcceleratedRampSec =
        std::max(0.1, config_.locp_hard_boundary_accelerated_ramp_sec());
    const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
    const bool near_left_boundary =
        lane_bounds.valid && !lane_bounds.disable_limit &&
        lane_bounds.max_left_allowed_m <
            config_.locp_hard_boundary_critical_clearance_m();
    const bool near_right_boundary =
        lane_bounds.valid && !lane_bounds.disable_limit &&
        lane_bounds.max_right_allowed_m <
            config_.locp_hard_boundary_critical_clearance_m();
    hard_boundary_squeezed_ =
        (obstacle_on_right_side && near_left_boundary) ||
        (obstacle_on_left_side && near_right_boundary);
    if (hard_boundary_squeezed_) {
      main_steering_overlay_ratio_ = std::max(
          main_steering_overlay_ratio_,
          std::clamp(main_blend_elapsed_sec / kHardBoundaryAcceleratedRampSec,
                     0.0, 1.0));
      AWARN << "locp overlay blend: hard boundary proximity, "
            << "accelerating main controller ramp-in"
            << " max_left=" << lane_bounds.max_left_allowed_m
            << " max_right=" << lane_bounds.max_right_allowed_m
            << " ratio=" << main_steering_overlay_ratio_;
    }

    if (main_steering_overlay_ratio_ >= 1.0 - kSteeringOverlayEpsilon) {
      main_steering_overlay_ratio_ = 1.0;
      main_steering_overlay_active_ = false;
    }
  } else {
    main_steering_overlay_ratio_ = 1.0;
    hard_boundary_squeezed_ = false;
  }

  const double blended_main_steering_cmd_deg =
      main_steering_overlay_ratio_ * main_steering_cmd_deg;
  const double locp_weight = 1.0 - main_steering_overlay_ratio_;
  const double blended_delta_cmd_deg =
      locp_weight * steering_overlay_last_delta_cmd_deg_;
  double final_steering_cmd_deg =
      blended_main_steering_cmd_deg + blended_delta_cmd_deg;

  const double max_frame_delta_deg = config_.has_locp_max_frame_delta_deg()
      ? config_.locp_max_frame_delta_deg()
      : 100.0;
  
  if (steering_overlay_initialized_ && 
      std::fabs(final_steering_cmd_deg - last_output_steer_cmd_deg_) > max_frame_delta_deg) {
    const double clamped_steer = pnc::Clamp(
        final_steering_cmd_deg,
        last_output_steer_cmd_deg_ - max_frame_delta_deg,
        last_output_steer_cmd_deg_ + max_frame_delta_deg);
    
    AWARN << "locp overlay: frame delta exceeded " << max_frame_delta_deg << " deg, "
          << "steer=" << final_steering_cmd_deg
          << " last=" << last_output_steer_cmd_deg_
          << " clamped=" << clamped_steer;
    
    final_steering_cmd_deg = clamped_steer;
  }


  safety->set_emergency_steering_required(true);
  safety->set_steering(final_steering_cmd_deg);
  safety->set_steering_rate(upstream_steering_rate_deg_per_s);
  safety->set_steering_isvalid(true);

  AINFO << "locp steering overlay blend: main_steering_cmd_deg="
        << main_steering_cmd_deg
        << " main_steering_valid=" << main_steering_valid
        << " main_steering_overlay_ratio="
        << main_steering_overlay_ratio_
        << " main_blend_duration_sec=" << main_blend_duration_sec
        << " main_blend_elapsed_sec=" << main_blend_elapsed_sec
        << " blended_main_steering_cmd_deg="
        << blended_main_steering_cmd_deg
        << " raw_locp_delta_cmd_deg=" << raw_locp_delta_cmd_deg
        << " locp_delta_cmd_deg=" << locp_delta_cmd_deg
        << " overlay_last_delta_cmd_deg="
        << steering_overlay_last_delta_cmd_deg_
        << " locp_weight=" << locp_weight
        << " blended_delta_cmd_deg=" << blended_delta_cmd_deg
        << " final_steering_cmd_deg=" << safety->steering()
        << " upstream_steering_rate_deg_per_s="
        << upstream_steering_rate_deg_per_s
        << " locp_output_valid=" << locp_output_valid
        << " dt_sec=" << dt_sec;
  return true;
}

void LocpController::WriteLocpEnvelopeDebug(
    pnc::SafetyOutput* safety,
    const std::vector<EgoPredictedState>& predicted_states) const {
  if (safety == nullptr || predicted_states.empty()) {
    return;
  }

  auto* locp_debug = safety->mutable_locp_debug();
  locp_debug->clear_left_swath_points();
  locp_debug->clear_right_swath_points();
  locp_debug->clear_fill_left_swath_points();
  locp_debug->clear_fill_right_swath_points();
  locp_debug->clear_overlap_points();
  locp_debug->clear_swath_candidate_polygon_points();
  locp_debug->clear_collision_circle5_points();
  locp_debug->clear_polygon_forward_boundary_point();

  const double lateral_offset =
      0.5 * vehicle_width_ + config_.locp_envelope_lateral_margin_m();
  const double half_vehicle_length = 0.5 * vehicle_length_;
  constexpr double kMinimumFrontExtensionM = 1.0;
  const auto& first_state = predicted_states.front();
  const double first_cosine = std::cos(first_state.heading_rad);
  const double first_sine = std::sin(first_state.heading_rad);
  const double first_center_x =
      first_state.rear_axle_x + rear_axle_to_center_ * first_cosine;
  const double first_center_y =
      first_state.rear_axle_y + rear_axle_to_center_ * first_sine;
  const double start_rear_center_x =
      first_center_x - half_vehicle_length * first_cosine;
  const double start_rear_center_y =
      first_center_y - half_vehicle_length * first_sine;

  auto add_swath_points = [lateral_offset](
      double center_x, double center_y, double sine, double cosine,
      auto* left_points, auto* right_points) {
    auto* left_point = left_points->Add();
    left_point->set_x(center_x - lateral_offset * sine);
    left_point->set_y(center_y + lateral_offset * cosine);

    auto* right_point = right_points->Add();
    right_point->set_x(center_x + lateral_offset * sine);
    right_point->set_y(center_y - lateral_offset * cosine);
  };

  auto add_full_front_points = [&](const EgoPredictedState& state) {
    const double cosine = std::cos(state.heading_rad);
    const double sine = std::sin(state.heading_rad);
    const double center_x =
        state.rear_axle_x + rear_axle_to_center_ * cosine;
    const double center_y =
        state.rear_axle_y + rear_axle_to_center_ * sine;
    const double front_center_x = center_x + half_vehicle_length * cosine;
    const double front_center_y = center_y + half_vehicle_length * sine;
    add_swath_points(front_center_x, front_center_y, sine, cosine,
                     locp_debug->mutable_left_swath_points(),
                     locp_debug->mutable_right_swath_points());
    return std::pair<double, double>(front_center_x, front_center_y);
  };

  auto add_fill_front_points = [&](const EgoPredictedState& state) {
    const double cosine = std::cos(state.heading_rad);
    const double sine = std::sin(state.heading_rad);
    const double center_x =
        state.rear_axle_x + rear_axle_to_center_ * cosine;
    const double center_y =
        state.rear_axle_y + rear_axle_to_center_ * sine;
    const double front_center_x = center_x + half_vehicle_length * cosine;
    const double front_center_y = center_y + half_vehicle_length * sine;
    add_swath_points(front_center_x, front_center_y, sine, cosine,
                     locp_debug->mutable_fill_left_swath_points(),
                     locp_debug->mutable_fill_right_swath_points());
    return std::pair<double, double>(front_center_x, front_center_y);
  };

  add_swath_points(start_rear_center_x, start_rear_center_y,
                   first_sine, first_cosine,
                   locp_debug->mutable_left_swath_points(),
                   locp_debug->mutable_right_swath_points());

  double last_full_front_center_x = start_rear_center_x;
  double last_full_front_center_y = start_rear_center_y;
  for (const auto& state : predicted_states) {
    const auto front_center = add_full_front_points(state);
    last_full_front_center_x = front_center.first;
    last_full_front_center_y = front_center.second;
  }

  const double minimum_swath_length_m =
      vehicle_length_ + kMinimumFrontExtensionM;
  const double current_full_swath_length_m =
      (last_full_front_center_x - start_rear_center_x) * first_cosine +
      (last_full_front_center_y - start_rear_center_y) * first_sine;
  if (current_full_swath_length_m < minimum_swath_length_m) {
    const double extended_front_center_x =
        start_rear_center_x + minimum_swath_length_m * first_cosine;
    const double extended_front_center_y =
        start_rear_center_y + minimum_swath_length_m * first_sine;
    add_swath_points(extended_front_center_x, extended_front_center_y,
                     first_sine, first_cosine,
                     locp_debug->mutable_left_swath_points(),
                     locp_debug->mutable_right_swath_points());
  }

  const double ttc_threshold_sec = collision_ttc_threshold_sec_;
  add_fill_front_points(first_state);
  bool added_ttc_terminal = first_state.relative_time_sec >= ttc_threshold_sec;
  for (size_t index = 1; index < predicted_states.size(); ++index) {
    const auto& previous = predicted_states[index - 1];
    const auto& current = predicted_states[index];
    if (current.relative_time_sec < ttc_threshold_sec) {
      add_fill_front_points(current);
      continue;
    }

    EgoPredictedState terminal_state = current;
    const double time_span = current.relative_time_sec - previous.relative_time_sec;
    if (time_span > 1e-6 && previous.relative_time_sec < ttc_threshold_sec) {
      const double ratio =
          (ttc_threshold_sec - previous.relative_time_sec) / time_span;
      terminal_state.relative_time_sec = ttc_threshold_sec;
      terminal_state.rear_axle_x =
          previous.rear_axle_x + ratio * (current.rear_axle_x - previous.rear_axle_x);
      terminal_state.rear_axle_y =
          previous.rear_axle_y + ratio * (current.rear_axle_y - previous.rear_axle_y);
      terminal_state.heading_rad = pnc::NormalizeAngle(
          previous.heading_rad + ratio * pnc::NormalizeAngle(
              current.heading_rad - previous.heading_rad));
    }
    add_fill_front_points(terminal_state);
    added_ttc_terminal = true;
    break;
  }
  if (!added_ttc_terminal && predicted_states.size() > 1U) {
    add_fill_front_points(predicted_states.back());
  }

  const auto& fill_left_points = locp_debug->fill_left_swath_points();
  const double fill_end_x = fill_left_points.empty()
                                ? start_rear_center_x
                                : fill_left_points.Get(fill_left_points.size() - 1).x();
  const double fill_end_y = fill_left_points.empty()
                                ? start_rear_center_y
                                : fill_left_points.Get(fill_left_points.size() - 1).y();
  const double minimum_fill_front_x =
      first_center_x + (half_vehicle_length + kMinimumFrontExtensionM) * first_cosine;
  const double minimum_fill_front_y =
      first_center_y + (half_vehicle_length + kMinimumFrontExtensionM) * first_sine;
  const double fill_length_from_rear_m =
      (fill_end_x - start_rear_center_x) * first_cosine +
      (fill_end_y - start_rear_center_y) * first_sine;
  if (fill_length_from_rear_m < minimum_swath_length_m) {
    add_swath_points(minimum_fill_front_x, minimum_fill_front_y,
                     first_sine, first_cosine,
                     locp_debug->mutable_fill_left_swath_points(),
                     locp_debug->mutable_fill_right_swath_points());
  }

  locp_debug->set_envelope_valid(
      locp_debug->left_swath_points_size() >= 2 &&
      locp_debug->right_swath_points_size() >= 2);
  locp_debug->set_fill_valid(
      locp_debug->fill_left_swath_points_size() >= 2 &&
      locp_debug->fill_right_swath_points_size() >= 2);
}

void LocpController::WriteLocpDebug(
    pnc::SafetyOutput* safety, const LocpDebugData& data) const {
  auto* debug = safety->mutable_safety_control_debug();
  int direction_code = 0;
  if (output_.intervention_direction > 0.0) {
    direction_code = 1;
  } else if (output_.intervention_direction < 0.0) {
    direction_code = 2;
  }
  const int legacy5 =
      data.zero_reason_code * 10000 + static_cast<int>(output_.state) * 1000 +
      static_cast<int>(data.safety_level) * 10 + direction_code;
  const int lat_bucket = static_cast<int>(std::round(
      (pnc::Clamp(data.lat_dist, -9.99, 9.99) + 10.0) * 100.0));
  const int speed_bucket = static_cast<int>(
      std::round(pnc::Clamp(data.vehicle_speed_kph, 0.0, 99.0) * 10.0));
  const long long packed_reserved_10 =
      static_cast<long long>(lat_bucket) * 100000000LL +
      static_cast<long long>(speed_bucket) * 100000LL + legacy5;

  // Keep delta timer readable to legacy tools while encoding curvature in
  // lower decimal digits: 1 ms timer and 1e-6 1/m curvature resolution.
  const long long delta_ms = static_cast<long long>(std::llround(
      pnc::Clamp(data.delta_timer, 0.0, 3.0) * 1000.0));
  const long long curvature_code = static_cast<long long>(std::llround(
      pnc::Clamp(data.curvature_output.curvature_1pm, -1.0, 1.0) *
      1000000.0)) + 1000000LL;
  const double encoded_timer_curvature =
      static_cast<double>(delta_ms) / 1000.0 +
      static_cast<double>(curvature_code) / 10000000000.0;

  if (FLAGS_enable_locp_curvature_calibration_debug) {
    debug->set_reserved_1(data.predicted_ttc_sec);
    debug->set_reserved_2(data.curvature_output.curvature_1pm);
    debug->set_reserved_3(data.ego_speed_mps);
    debug->set_reserved_4(data.localization_x);
    debug->set_reserved_5(data.localization_y);
    debug->set_reserved_6(data.localization_heading);
    debug->set_reserved_7(data.steering_angle_deg);
    debug->set_reserved_8(data.yaw_rate_rad_per_s);
    debug->set_reserved_9(data.curvature_output.steering_curvature_1pm);
    debug->set_reserved_10(
        data.curvature_output.filtered_yaw_rate_curvature_1pm);
    return;
  }

  debug->set_reserved_1(data.predicted_ttc_sec);
  debug->set_reserved_2(encoded_timer_curvature);
  debug->set_reserved_3(data.y_local);
  debug->set_reserved_4(data.steering_angle_deg);
  debug->set_reserved_5(data.yaw_rate_rad_per_s);
  debug->set_reserved_6(data.ay_ref);
  debug->set_reserved_7(data.ego_lateral_acceleration);
  debug->set_reserved_8(data.target_obstacle_x);
  debug->set_reserved_9(data.target_obstacle_y);
  debug->set_reserved_10(static_cast<double>(packed_reserved_10));
}

void LocpController::ResetTrajectoryState() {
  timer_ = 0.0;
  exe_start_time_ = 0.0;
  trajectory_generated_ = false;
  last_valid_locp_steer_cmd_deg_ = 0.0;
  origin_localization_x_ = 0.0;
  origin_localization_y_ = 0.0;
  origin_localization_heading_ = 0.0;
  trajectory_tracking_x_local_ = 0.0;
  trajectory_tracking_y_local_ = 0.0;
  trajectory_tracking_heading_local_ = 0.0;
  trajectory_tracking_last_time_ms_ = 0.0;
  ResetSteeringReturnState();
  cascade_pid_.Reset();
  last_intervention_direction_for_traj_ = 0.0;
}

bool LocpController::Process(const LocalView& local_view,
                             pnc::SafetyOutput* const safety) {
  local_view_ = local_view;
  AINFO << "locp_sequence number: " << safety->header().sequence_num();

  LocpDebugData debug_data;
  debug_data.predicted_ttc_sec = no_collision_ttc_sec_;
  
  // Update lane manager with current sensor data.
  // In platoon following mode, lane centerlines are not used;
  // only hard boundaries (curb/guardrail/solid) are kept as safety limits.
  const bool is_platoon_following =
      local_view_.platoon_state &&
      local_view_.platoon_state->state() ==
          pnc::PlatoonState::FOLLOW_PLATOONING;
  if (is_platoon_following) {
    locp_lane_manager_.UpdateRoadBoundaryOnly(local_view_);
    AINFO << "locp lane manager: platoon following mode, "
             "using road boundaries only";
  } else {
    locp_lane_manager_.Update(local_view_);
  }

  // ---- Phase 1: Occupancy Grid ----
  locp_lane_manager_.UpdateLaneLines(local_view_);
  locp_lane_manager_.ComputeDrivableCorridor();

  // ---- Phase 2: Lead Funnel (from /pnc/ref_lines) ----
  // When lane lines are unavailable, use lead vehicle reference lines for corridor.
  const auto& corridor_grid = locp_lane_manager_.occupancy_grid();
  if (!corridor_grid.valid && lead_funnel_enabled_) {
    UpdateLeadFunnel();
    if (!lead_funnel_.valid) {
      AINFO << "locp lead funnel: no LEAD_VEHICLE ref_lines, "
            << "keeping default corridor";
    }
  }

  // Compute OCC road filter boundaries.
  // Priority: road edges (curb) > lead funnel + 0.3m margin > default (no filter).
  {
    const auto& lane_lines = locp_lane_manager_.lane_lines();
    if (lane_lines.left_edge.valid && lane_lines.right_edge.valid) {
      occ_filter_left_y_ = lane_lines.left_edge.c0;
      occ_filter_right_y_ = lane_lines.right_edge.c0;
    } else if (lead_funnel_.valid) {
      occ_filter_left_y_ = lead_funnel_.left_boundary_m + 0.3;
      occ_filter_right_y_ = lead_funnel_.right_boundary_m - 0.3;
    } else {
      occ_filter_left_y_ = 10.0;
      occ_filter_right_y_ = -10.0;
    }
    AINFO << "locp occ road filter: left_y=" << occ_filter_left_y_
          << " right_y=" << occ_filter_right_y_;
  }

  const auto current_localize_pose = pnc::TruckStateProvider::localize_pose();

  if (!local_view_.chassis_info || !local_view_.localization) {
    AERROR << "locp missing chassis_info or localization";
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    WriteLocpDebug(safety, debug_data);
    return true;
  }

  const double steer =
      local_view_.chassis_info->steer_info().steer_angle_actual();
  const double ego_yaw_rate = local_view_.localization->angular_velocity().z();
  const double ego_lateral_acceleration =
      local_view_.localization->linear_acceleration().y();
  const double ego_lateral_speed =
      local_view_.localization->linear_velocity().y();
  constexpr double kRadiansToDegrees = 57.29577951308232;
  const double curvature_speed_mps =
      std::fabs(pnc::TruckStateProvider::speed());
  EgoCurvatureEstimatorInput curvature_input;
  curvature_input.steering_angle_deg = steer * kRadiansToDegrees;
  curvature_input.yaw_rate_rad_per_s = ego_yaw_rate;
  curvature_input.speed_mps = curvature_speed_mps;

  debug_data.steering_angle_deg = curvature_input.steering_angle_deg;
  debug_data.yaw_rate_rad_per_s = curvature_input.yaw_rate_rad_per_s;
  debug_data.ego_speed_mps = curvature_speed_mps;
  debug_data.vehicle_speed_kph = curvature_speed_mps * 3.6;
  debug_data.localization_x = current_localize_pose.x;
  debug_data.localization_y = current_localize_pose.y;
  debug_data.localization_heading = current_localize_pose.heading;
  debug_data.ego_lateral_acceleration = ego_lateral_acceleration;
  debug_data.curvature_output = ego_curvature_estimator_.Update(curvature_input);
  if (FLAGS_locp_debug_mode) {
    std::vector<EgoPredictedState> predicted_states;
    if (debug_data.curvature_output.Valid()) {
      EgoMotionPredictionInput prediction_input;
      prediction_input.speed_mps = curvature_speed_mps;
      prediction_input.yaw_rate_rad_per_s = ego_yaw_rate;
      prediction_input.curvature_1pm =
          debug_data.curvature_output.curvature_1pm;
      prediction_input.curvature_rate_1pmps =
          debug_data.curvature_output.curvature_rate_1pmps;
      predicted_states = ego_motion_predictor_.Predict(prediction_input);
    }
    WriteLocpEnvelopeDebug(safety, predicted_states);
  }
  auto& locp_safety_level = debug_data.safety_level;

  if (!config_.enable_locp_function()) {
    AINFO << "skip LocpController by config.";
    WriteLocpDebug(safety, debug_data);
    return true;
  }
  AINFO << "steer angle : " << steer * 57.3 << " degree";
  AINFO << "ego speed : " << pnc::TruckStateProvider::speed() * 3.6 << " kph";
  AINFO << "ego yaw rate : " << ego_yaw_rate;
  AINFO << "ego heading : "
        << current_localize_pose.heading << " rad, " <<  current_localize_pose.heading  * 57.3 << " degree";
  AINFO << "ego lateral acceleration : " << ego_lateral_acceleration;
  AINFO << "ego lateral speed : " << ego_lateral_speed;

  if (!local_view_.occ_obstacles) {
    AERROR << "occ obstacles is nullptr!";
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    WriteLocpDebug(safety, debug_data);
    return true;
  }
  if (!local_view_.occ_obstacles->has_header()) {
    AERROR << "occ obstacles is not ready!";
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    if (!FLAGS_locp_test) {
      WriteLocpDebug(safety, debug_data);
      return true;
    }
  }

  const double kEgoSpeed = std::fabs(pnc::TruckStateProvider::speed());
  const double ego_accel_mpss = local_view_.localization
      ? local_view_.localization->linear_acceleration().x()
      : 0.0;

  double lead_vehicle_distance_m = 10.0;
  if (local_view_.lead_vehicles) {
    for (const auto& lead_vehicle :
         local_view_.lead_vehicles->lead_vehicles()) {
      if (!lead_vehicle.has_position()) {
        continue;
      }
      const double lead_x = lead_vehicle.position().x();
      const double lead_y = lead_vehicle.position().y();
      if (!std::isfinite(lead_x) || !std::isfinite(lead_y) ||
          lead_x <= 0.0) {
        continue;
      }
      const double lead_manhattan_distance =
          std::fabs(lead_x) + std::fabs(lead_y);
      lead_vehicle_distance_m =
          std::min(lead_vehicle_distance_m, lead_manhattan_distance);
    }
  }
  const double polygon_center_forward_boundary_m =
      std::max(std::max(kEgoSpeed * 1.2 + vehicle_length_, 10.0), lead_vehicle_distance_m - 1.0);
  const double polygon_center_rear_boundary_m =
      rear_axle_to_center_ - 0.5 * vehicle_length_;
  AINFO << "locp polygon center boundary: rear="
        << polygon_center_rear_boundary_m
        << " forward=" << polygon_center_forward_boundary_m
        << " lead_vehicle_distance_m=" << lead_vehicle_distance_m;

  // ---- Phase 1: Build occupancy grid with actual speed and lead dist ----
  if (occupancy_grid_enabled_) {
    locp_lane_manager_.BuildOccupancyGrid(
        kEgoSpeed, ego_accel_mpss, lead_vehicle_distance_m,
        grid_rear_range_m_, grid_forward_speed_factor_,
        grid_forward_min_m_, grid_mid_point_speed_factor_);
  }

  if (FLAGS_locp_debug_mode) {
    auto* forward_boundary_point =
        safety->mutable_locp_debug()->mutable_polygon_forward_boundary_point();
    forward_boundary_point->set_x(polygon_center_forward_boundary_m);
    forward_boundary_point->set_y(0.0);
  }
  std::vector<EgoEnvelopeOccPolygon> envelope_candidate_polygons;

  // ---- Build separate OCC and LTCP obstacle lists ----
  // OCC targets come from occupancy grid perception.
  // LTCP targets come from safety_related_obstacles indices 8-15.
  // All go through the same 5-circle + envelope pipeline, but:
  //   - warn targets [8,10,12,14] → alarm only (5-1)
  //   - brake targets [9,11,13,15] → steering avoidance (5-2)
  pnc::EmOccObstacles occ_obstacles;
  pnc::EmOccObstacles ltcp_warn_obstacles;
  pnc::EmOccObstacles ltcp_brake_obstacles;

  if (occ_detection_enabled_) {
    auto occ_obstacles_raw = local_view_.occ_obstacles->occ_obstacles();
    for (const auto& obs : occ_obstacles_raw) {
      *occ_obstacles.add_occ_obstacles() = obs;
    }
  }

  // Helper to populate an EmOccObstacles list from a set of LTCP indices.
  auto populate_ltcp = [&](pnc::EmOccObstacles* dst,
                           const std::vector<int>& indices) {
    if (!front_ltcp_trigger_enabled_ || !local_view_.safety_related_obstacles) {
      return;
    }
    const auto& sro = *local_view_.safety_related_obstacles;
    for (int idx : indices) {
      if (idx < 0 || idx >= sro.perception_obstacle_size()) continue;
      const auto& perc = sro.perception_obstacle(idx);
      if (perc.id() == 0) continue;

      if (perc.type() != pnc::PerceptionObstacle::VEHICLE) {
        continue;
      }

      auto* occ = dst->add_occ_obstacles();
      occ->set_id(perc.id());
      for (const auto& pt : perc.polygon_point()) {
        auto* point = occ->add_points();
        point->set_x(pt.x());
        point->set_y(pt.y());
      }
      if (perc.has_velocity()) *occ->mutable_velocity() = perc.velocity();
      if (perc.has_acceleration()) *occ->mutable_acceleration() = perc.acceleration();
      occ->set_type(perc.type());
      occ->set_sub_type(perc.sub_type());
      occ->set_tracking_time(0.0);
    }
  };

  populate_ltcp(&ltcp_warn_obstacles, {9, 11, 13, 15}); // used control targets
  populate_ltcp(&ltcp_brake_obstacles, {9, 11, 13, 15});

  // ---- 5-circle near-field: OCC targets ----
  ProcessOccObstacles(kEgoSpeed, lead_vehicle_distance_m,
                      occ_obstacles.occ_obstacles(),
                      &envelope_candidate_polygons,
                      /*add_envelope_polygons=*/true,
                      &left_occ_lat_distance_, &left_occ_lon_distance_,
                      &right_occ_lat_distance_, &right_occ_lon_distance_,
                      /*skip_road_filter=*/false);

  // ---- 5-circle near-field: LTCP warn targets (alarm only, 5-1) ----
  // These do NOT trigger steering; results are logged for HMI alarm.
  // Static polygons are NOT added to envelope_candidate_polygons to
  // prevent warn targets from bypassing the ATTENTION cap via the
  // envelope collision check (which sets input_.risk = IMMINENT).
  ProcessOccObstacles(kEgoSpeed, lead_vehicle_distance_m,
                      ltcp_warn_obstacles.occ_obstacles(),
                      &envelope_candidate_polygons,
                      /*add_envelope_polygons=*/false,
                      &ltcp_warn_left_lat_distance_, &ltcp_warn_left_lon_distance_,
                      &ltcp_warn_right_lat_distance_, &ltcp_warn_right_lon_distance_,
                      /*skip_road_filter=*/true);

  // ---- 5-circle near-field: LTCP brake targets (steering avoidance, 5-2) ----
  // These CAN override input_ and trigger the state machine into ACTIVE.
  ProcessOccObstacles(kEgoSpeed, lead_vehicle_distance_m,
                      ltcp_brake_obstacles.occ_obstacles(),
                      &envelope_candidate_polygons,
                      /*add_envelope_polygons=*/true,
                      &ltcp_brake_left_lat_distance_, &ltcp_brake_left_lon_distance_,
                      &ltcp_brake_right_lat_distance_, &ltcp_brake_right_lon_distance_,
                      /*skip_road_filter=*/true);

  // ---- Add predicted obstacle polygons for envelope collision check ----
  // Predict future positions of tracked obstacles so the envelope check
  // can detect collisions with moving targets (not just static OCC).
  // Controlled by enable_locp_pred_obs_envelope_collision; independent
  // of obstacle_prediction_enabled_ which also gates grid prediction.
  if (obstacle_prediction_enabled_ && pred_obs_envelope_collision_enabled_
      && local_view_.prediction_obstacles) {
    const auto& pose = pnc::TruckStateProvider::localize_pose();
    int pred_obs_count = 0;
    int pred_obs_skipped_by_ttc = 0;
    const double kPredObsTtcMaxSec = pred_obs_ttc_max_sec_;
    const double ego_front_offset = vehicle_length_ - rear_axle_to_center_;
    for (const auto& obs :
         local_view_.prediction_obstacles->prediction_obstacle()) {
      // Longitudinal TTC filter: compute TTC from current velocity/accel
      // and skip the obstacle entirely if it is too far away longitudinally.
      if (obs.has_perception_obstacle()) {
        const auto& perc = obs.perception_obstacle();
        const double occ_x = perc.position().x();
        const double occ_vx = perc.velocity().x();
        const double occ_ax = perc.has_acceleration()
            ? perc.acceleration().x() : 0.0;
        const double occ_y = perc.position().y();
        const double lon_ttc = ComputeLongitudinalTtc(
            kEgoSpeed, ego_accel_mpss, occ_x, occ_vx, occ_ax,
            ego_front_offset);
        if (lon_ttc > kPredObsTtcMaxSec) {
          AINFO << "locp pred obs ttc filter: skipped obs id=" << perc.id()
                << " ttc=" << lon_ttc << "s > " << kPredObsTtcMaxSec << "s"
                << " x=" << occ_x << " y=" << occ_y
                << " vx=" << occ_vx << " vy=" << perc.velocity().y()
                << " ax=" << occ_ax << " ego_vx=" << kEgoSpeed
                << " ego_ax=" << ego_accel_mpss
                << " front_ofs=" << ego_front_offset;
          ++pred_obs_skipped_by_ttc;
          continue;
        }

        // TTC-time intrusion filter: lon_ttc × lat_ttc decision matrix.
        //
        //  │               │ lat_ttc ≤ 3s          │ lat_ttc > 3s           │
        //  ├───────────────┼───────────────────────┼────────────────────────┤
        //  │ lon_ttc ≤ 3s  │ pred at min(lon,lat)  │ pred at lon_ttc        │
        //  │ lon_ttc > 3s  │ pred at lat_ttc       │ FILTER (skip obstacle) │
        //  │               │ (requires |vy|>0.2)   │                        │
        //
        // lat_ttc = time until obstacle edge reaches ego edge laterally.
        if (intrusion_filter_enabled_ && intrusion_filter_ttc_enabled_) {
          const double occ_y_signed = perc.position().y();
          const double occ_vy = perc.velocity().y();
          const double occ_ay = perc.has_acceleration()
              ? perc.acceleration().y() : 0.0;
          const double hw = std::max(0.5, perc.width() * 0.5);
          const double ego_half_w = vehicle_width_ * 0.5;

          // Compute lateral TTC: gap from obstacle edge to ego edge / |vy|
          constexpr double kMinLatSpeed = 0.2;  // m/s
          double lat_ttc = std::numeric_limits<double>::infinity();
          {
            double lat_gap = 0.0;
            bool moving_toward = false;
            if (occ_y_signed > 0.0) {
              lat_gap = occ_y_signed - hw - ego_half_w;
              moving_toward = (occ_vy < -kMinLatSpeed);
            } else if (occ_y_signed < 0.0) {
              lat_gap = -(occ_y_signed + hw) - ego_half_w;
              moving_toward = (occ_vy > kMinLatSpeed);
            } else {
              lat_gap = -std::max(hw, ego_half_w);  // centered, overlapping
            }
            if (lat_gap > 0.0 && moving_toward) {
              lat_ttc = lat_gap / std::fabs(occ_vy);
            } else if (lat_gap <= 0.0) {
              lat_ttc = 0.0;  // already overlapping
            }
          }

          const bool lon_close = std::isfinite(lon_ttc) &&
              lon_ttc <= intrusion_ttc_max_sec_;
          const bool lat_close = std::isfinite(lat_ttc) &&
              lat_ttc <= intrusion_ttc_max_sec_;

          if (lon_close && lat_close) {
            // Case 1: both close → predict at sooner time
            const double pred_ttc = std::min(lon_ttc, lat_ttc);
            const double pred_y = occ_y_signed + occ_vy * pred_ttc +
                                  0.5 * occ_ay * pred_ttc * pred_ttc;
            const double overlap =
                std::min(ego_half_w, pred_y + hw) -
                std::max(-ego_half_w, pred_y - hw);
            if (overlap > intrusion_threshold_m_) {
              AINFO << "locp intrusion ttc filter: skipped pred obs id="
                    << perc.id() << " overlap=" << overlap << "m"
                    << " lon_ttc=" << lon_ttc << "s lat_ttc=" << lat_ttc
                    << "s pred_at=" << pred_ttc << "s (both_close)"
                    << " > threshold=" << intrusion_threshold_m_ << "m";
              ++pred_obs_skipped_by_ttc;
              continue;
            }
          } else if (lon_close && !lat_close) {
            // Case 2: longitudinal close, lateral far → predict at lon_ttc
            const double pred_y = occ_y_signed + occ_vy * lon_ttc +
                                  0.5 * occ_ay * lon_ttc * lon_ttc;
            const double overlap =
                std::min(ego_half_w, pred_y + hw) -
                std::max(-ego_half_w, pred_y - hw);
            if (overlap > intrusion_threshold_m_) {
              AINFO << "locp intrusion ttc filter: skipped pred obs id="
                    << perc.id() << " overlap=" << overlap << "m"
                    << " lon_ttc=" << lon_ttc << "s lat_ttc=" << lat_ttc
                    << "s (lon_close)"
                    << " > threshold=" << intrusion_threshold_m_ << "m";
              ++pred_obs_skipped_by_ttc;
              continue;
            }
          } else if (!lon_close && lat_close &&
                     std::fabs(occ_vy) > kMinLatSpeed) {
            // Case 3: longitudinal far, lateral close → predict at lat_ttc
            const double pred_y = occ_y_signed + occ_vy * lat_ttc +
                                  0.5 * occ_ay * lat_ttc * lat_ttc;
            const double overlap =
                std::min(ego_half_w, pred_y + hw) -
                std::max(-ego_half_w, pred_y - hw);
            if (overlap > intrusion_threshold_m_) {
              AINFO << "locp intrusion ttc filter: skipped pred obs id="
                    << perc.id() << " overlap=" << overlap << "m"
                    << " lon_ttc=" << lon_ttc << "s lat_ttc=" << lat_ttc
                    << "s (lat_close)"
                    << " > threshold=" << intrusion_threshold_m_ << "m";
              ++pred_obs_skipped_by_ttc;
              continue;
            }
          } else {
            // Case 4: both far → filter (no near-term threat, skip)
            AINFO << "locp intrusion ttc filter: skipped pred obs id="
                  << perc.id()
                  << " lon_ttc=" << lon_ttc << "s lat_ttc=" << lat_ttc
                  << "s (both_far) > max=" << intrusion_ttc_max_sec_ << "s";
            ++pred_obs_skipped_by_ttc;
            continue;
          }
        }
      }

      auto obs_states = obstacle_predictor_.Predict(
          obs, pose.x, pose.y, pose.heading);
      if (obs_states.empty()) continue;
      ++pred_obs_count;
      for (const auto& state : obs_states) {
        if (state.relative_time_sec > collision_ttc_threshold_sec_) break;
        EgoEnvelopeOccPolygon pred_polygon;
        pred_polygon.relative_time_sec = state.relative_time_sec;
        pred_polygon.original_index = -1;
        // Build 4-corner polygon from predicted bounding box.
        const double cos_h = std::cos(state.heading_rad);
        const double sin_h = std::sin(state.heading_rad);
        const double hl = state.half_length;
        const double hw = state.half_width;
        pred_polygon.points = {
            pnc::Vec2d(state.x + hl * cos_h - hw * sin_h,
                       state.y + hl * sin_h + hw * cos_h),
            pnc::Vec2d(state.x + hl * cos_h + hw * sin_h,
                       state.y + hl * sin_h - hw * cos_h),
            pnc::Vec2d(state.x - hl * cos_h + hw * sin_h,
                       state.y - hl * sin_h - hw * cos_h),
            pnc::Vec2d(state.x - hl * cos_h - hw * sin_h,
                       state.y - hl * sin_h + hw * cos_h),
        };

        envelope_candidate_polygons.push_back(std::move(pred_polygon));
      }
    }
    AINFO << "locp envelope: added predicted polygons from "
          << pred_obs_count << " obstacles"
          << " (skipped " << pred_obs_skipped_by_ttc << " by TTC filter)";
  }

  // ---- Phase 1: Mark occupancy grid cells ----
  // Only OCC obstacles participate in grid occupancy; LTCP targets are
  // handled separately through 5-circle and envelope collision.
  {
    if (occupancy_grid_enabled_ && occ_detection_enabled_) {
      MarkOccupiedCells(occ_obstacles.occ_obstacles());
    }
  }

  // ---- Phase 3: Obstacle prediction for grid cells ----
  if (occupancy_grid_enabled_ && obstacle_prediction_enabled_) {
    EvaluateGridPrediction();
  }

  if (FLAGS_locp_debug_mode) {
    int swath_candidate_polygon_debug_points = 0;
    for (const auto& envelope_polygon : envelope_candidate_polygons) {
      for (const auto& polygon_point : envelope_polygon.points) {
        auto* debug_point =
            safety->mutable_locp_debug()->add_swath_candidate_polygon_points();
        debug_point->set_x(polygon_point.x());
        debug_point->set_y(polygon_point.y());
        ++swath_candidate_polygon_debug_points;
      }
    }
    AINFO << "locp swath candidate polygon debug points: polygons="
          << envelope_candidate_polygons.size()
          << " points=" << swath_candidate_polygon_debug_points;
  }


  AINFO << "occ summary: left(lat=" << left_occ_lat_distance_
         << ", lon=" << left_occ_lon_distance_ << ") right(lat="
         << right_occ_lat_distance_ << ", lon=" << right_occ_lon_distance_
         << ")";
  AINFO << "ltcp warn summary: left(lat=" << ltcp_warn_left_lat_distance_
         << ", lon=" << ltcp_warn_left_lon_distance_ << ") right(lat="
         << ltcp_warn_right_lat_distance_ << ", lon=" << ltcp_warn_right_lon_distance_
         << ")";
  AINFO << "ltcp brake summary: left(lat=" << ltcp_brake_left_lat_distance_
         << ", lon=" << ltcp_brake_left_lon_distance_ << ") right(lat="
         << ltcp_brake_right_lat_distance_ << ", lon=" << ltcp_brake_right_lon_distance_
         << ")";

  double ego_speed = pnc::TruckStateProvider::speed();
  AINFO << "ego_speed_mps: " << ego_speed;
  
  int ltcp_selected_obs_id = 0; 

  input_.risk = safety::RiskLevel::NONE;
  input_.v_kph = ego_speed * 3.6;
  input_.turn_signal = false;
  input_.brake_pedal = false;
  input_.lane_boundary_valid = true;
  input_.system_health = true;
  input_.lat_ttc = 5.0;
  input_.right_lat_ttc = 5.0;
  input_.right_lat_dist = right_occ_lat_distance_;
  input_.triggered_by_trajectory_collision = false;

  const auto evaluate_lat_risk = [this](double lateral_clearance) {
    if (lateral_clearance < config_.immient_lat_dis()) {
      AINFO << "lateral_clearance=" << lateral_clearance
             << " < imminent_lat_dis=" << config_.immient_lat_dis();
      return safety::RiskLevel::IMMINENT;
    }
    if (lateral_clearance < config_.attention_lat_dis()) {
      AINFO << "lateral_clearance=" << lateral_clearance
             << " < attention_lat_dis=" << config_.attention_lat_dis();
      return safety::RiskLevel::ATTENTION;
    }
    return safety::RiskLevel::NONE;
  };

  EgoEnvelopeCollisionResult envelope_collision;
  if (ego_envelope_collision_enabled_ &&
      !envelope_candidate_polygons.empty() &&
      debug_data.curvature_output.Valid()) {
    EgoMotionPredictionInput prediction_input;
    prediction_input.speed_mps = curvature_speed_mps;
    prediction_input.yaw_rate_rad_per_s = ego_yaw_rate;
    prediction_input.curvature_1pm =
        debug_data.curvature_output.curvature_1pm;
    prediction_input.curvature_rate_1pmps =
        debug_data.curvature_output.curvature_rate_1pmps;
    const auto predicted_states =
        ego_motion_predictor_.Predict(prediction_input);
    envelope_collision = ego_envelope_collision_checker_.Check(
        predicted_states, envelope_candidate_polygons);
  }
  if (envelope_collision.collision &&
      envelope_collision.ttc_sec <= collision_ttc_threshold_sec_) {
    const bool collision_on_left =
        envelope_collision.side == CollisionSide::kLeft;
    const double minimum_signed_lateral_distance =
        vehicle_width_ * 0.5 + 0.01;
    const double collision_lateral_magnitude =
        std::max(std::fabs(envelope_collision
                               .collision_lateral_distance_to_trajectory_m),
                 minimum_signed_lateral_distance);
    input_.risk = safety::RiskLevel::IMMINENT;
    input_.lat_dist =
        collision_on_left ? collision_lateral_magnitude
                          : -collision_lateral_magnitude;
    input_.lat_ttc = envelope_collision.ttc_sec;
    input_.right_lat_ttc =
        collision_on_left ? no_collision_ttc_sec_
                          : envelope_collision.ttc_sec;
    input_.triggered_by_trajectory_collision = true;
    debug_data.target_obstacle_x = envelope_collision.collision_x;
    debug_data.target_obstacle_y = envelope_collision.collision_y;
    debug_data.lat_dist = input_.lat_dist;
    debug_data.predicted_ttc_sec = envelope_collision.ttc_sec;

    if (trajectory_generated_) {
      const double now_ms = pnc::Time::NowInMilliSeconds();
      const double traj_elapsed_ms = now_ms - exe_start_time_;
      const double traj_return_gate_ms = std::min(
          0.25 * quintic_polynomial_planner_.GetDuration() * 1000.0,
          200.0);
      
      const double intervention_dir = output_.intervention_direction;
      const bool collision_on_obstacle_side =
          (collision_on_left && intervention_dir < -1e-6) ||
          (!collision_on_left && intervention_dir > 1e-6);
      const bool is_false_positive =
          collision_on_obstacle_side &&
          envelope_collision.ttc_sec < 0.05;

      if (traj_elapsed_ms > traj_return_gate_ms && !is_false_positive) {
        AWARN << "locp trajectory collision detected at ttc_sec="
              << envelope_collision.ttc_sec
              << " side=" << static_cast<int>(envelope_collision.side)
              << " collision_x=" << envelope_collision.collision_x
              << " collision_y=" << envelope_collision.collision_y
              << "; forcing trajectory re-planning "
                 "(trajectory_generated_ reset to false, "
                 "traj_elapsed_ms=" << traj_elapsed_ms << ")"
              << " traj_return_gate_ms=" << traj_return_gate_ms;
        trajectory_generated_ = false;
      } else if (is_false_positive) {
        AINFO << "locp trajectory collision is false positive"
              << " (collision on obstacle side at ttc≈0,"
              << " vehicle is already moving away):"
              << " skipping re-planning,"
              << " traj_elapsed_ms=" << traj_elapsed_ms
              << " collision_on_obstacle_side=" << collision_on_obstacle_side
              << " intervention_dir=" << intervention_dir;
      }
    }

    // Inject envelope collision info into OCC, LTCP warn, and LTCP brake
    // lat distances so that the clearance-based risk assessment can see them.
    // Must happen before input_.right_lat_dist uses right_occ_lat_distance_.
    const double collision_y = envelope_collision.collision_y;
    const double collision_x = envelope_collision.collision_x;
    if (collision_on_left) {
      if (std::isfinite(collision_y) && collision_y < left_occ_lat_distance_) {
        left_occ_lat_distance_ = collision_y;
        left_occ_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y < ltcp_warn_left_lat_distance_) {
        ltcp_warn_left_lat_distance_ = collision_y;
        ltcp_warn_left_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y < ltcp_brake_left_lat_distance_) {
        ltcp_brake_left_lat_distance_ = collision_y;
        ltcp_brake_left_lon_distance_ = collision_x;
      }
    } else {
      if (std::isfinite(collision_y) && collision_y > right_occ_lat_distance_) {
        right_occ_lat_distance_ = collision_y;
        right_occ_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y > ltcp_warn_right_lat_distance_) {
        ltcp_warn_right_lat_distance_ = collision_y;
        ltcp_warn_right_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y > ltcp_brake_right_lat_distance_) {
        ltcp_brake_right_lat_distance_ = collision_y;
        ltcp_brake_right_lon_distance_ = collision_x;
      }
    }

    // Now set right_lat_dist using the injected value.
    input_.right_lat_dist =
        collision_on_left ? right_occ_lat_distance_ : input_.lat_dist;

    if (FLAGS_locp_debug_mode) {
      auto* overlap_point = safety->mutable_locp_debug()->add_overlap_points();
      overlap_point->set_x(envelope_collision.collision_x);
      overlap_point->set_y(envelope_collision.collision_y);
    }
  }
  AINFO << "locp envelope collision: enabled="
        << ego_envelope_collision_enabled_
        << " candidate_polygons=" << envelope_candidate_polygons.size()
        << " collision=" << envelope_collision.collision
        << " ttc_sec=" << debug_data.predicted_ttc_sec
        << " side=" << static_cast<int>(envelope_collision.side)
        << " polygon_index="
        << envelope_collision.collision_polygon_index
        << " collision_x=" << envelope_collision.collision_x
        << " collision_y=" << envelope_collision.collision_y
        << " collision_lateral_distance_to_trajectory_m="
        << envelope_collision.collision_lateral_distance_to_trajectory_m
        << " triggered_by_trajectory_collision="
        << input_.triggered_by_trajectory_collision
        << " minimum_clearance_m="
        << envelope_collision.minimum_clearance_m;

  const double left_lateral_clearance =
      left_occ_lat_distance_ - vehicle_width_ / 2.0;
  const double right_lateral_clearance =
      -right_occ_lat_distance_ - vehicle_width_ / 2.0;

  const auto left_raw_risk = evaluate_lat_risk(left_lateral_clearance);
  const auto right_raw_risk = evaluate_lat_risk(right_lateral_clearance);
  auto left_risk = UpdateSideRisk(left_raw_risk, &left_risk_filter_);
  auto right_risk = UpdateSideRisk(right_raw_risk, &right_risk_filter_);

  bool dominant_left_side = false;
  if (left_risk != right_risk) {
    dominant_left_side = left_risk > right_risk;
  } else {
    dominant_left_side = left_lateral_clearance <= right_lateral_clearance;
  }

  // Keep obstacle position and intervention direction aligned with the
  // debounced side risk - but only when envelope collision did NOT already
  // set these from a trajectory-based prediction (which is more accurate).
  const bool envelope_already_set_risk =
      envelope_collision.collision &&
      envelope_collision.ttc_sec <= collision_ttc_threshold_sec_;
  if (!envelope_already_set_risk) {
    input_.lat_dist = dominant_left_side ? left_occ_lat_distance_
                                         : right_occ_lat_distance_;
    if (left_risk == safety::RiskLevel::IMMINENT &&
        right_risk == safety::RiskLevel::IMMINENT) {
      input_.risk = safety::RiskLevel::ATTENTION;
      AWARN << "bilateral imminent lateral risk detected after debounce; "
               "downgrading controller input to ATTENTION";
    } else {
      input_.risk = (left_risk > right_risk) ? left_risk : right_risk;
    }
  }
  input_.ego_half_width_m = vehicle_width_ * 0.5;

  AINFO << "locp lateral summary: ego_speed_kph=" << input_.v_kph
        << " left_clearance=" << left_lateral_clearance
        << " right_clearance=" << right_lateral_clearance
        << " dominant_side=" << (dominant_left_side ? "left" : "right")
        << " lat_dist_to_obstacle=" << input_.lat_dist
        << " left_risk=" << RiskLevelName(left_risk)
        << " right_risk=" << RiskLevelName(right_risk)
        << " input_risk=" << RiskLevelName(input_.risk);

  AINFO << " left_pending=" << RiskLevelName(left_risk_filter_.pending)
        << " left_count=" << left_risk_filter_.count
        << " left_raw_risk=" << RiskLevelName(left_raw_risk)
        << " right_raw_risk=" << RiskLevelName(right_raw_risk)
        << " right_pending=" << RiskLevelName(right_risk_filter_.pending)
        << " right_count=" << right_risk_filter_.count;

  // ---- LTCP warn risk assessment (alarm only, 5-1) ----
  // Uses LTCP warn targets [8,10,12,14] via 5-circle + envelope.
  // These can override input_ into the state machine, but are capped at
  // ATTENTION so they can trigger WARNING but never ACTIVE (steering).
  const double ltcp_warn_left_clearance =
      ltcp_warn_left_lat_distance_ - vehicle_width_ / 2.0;
  const double ltcp_warn_right_clearance =
      -ltcp_warn_right_lat_distance_ - vehicle_width_ / 2.0;
  const auto ltcp_warn_left_raw_risk = evaluate_lat_risk(ltcp_warn_left_clearance);
  const auto ltcp_warn_right_raw_risk = evaluate_lat_risk(ltcp_warn_right_clearance);
  const auto ltcp_warn_risk = (ltcp_warn_left_raw_risk > ltcp_warn_right_raw_risk)
                                  ? ltcp_warn_left_raw_risk
                                  : ltcp_warn_right_raw_risk;
  const bool ltcp_warn_dominant_left =
      (ltcp_warn_left_raw_risk > ltcp_warn_right_raw_risk)
          ? true
          : (ltcp_warn_left_raw_risk < ltcp_warn_right_raw_risk)
                ? false
                : (ltcp_warn_left_clearance <= ltcp_warn_right_clearance);

  AINFO << "ltcp warn summary: left_clearance=" << ltcp_warn_left_clearance
        << " right_clearance=" << ltcp_warn_right_clearance
        << " left_risk=" << RiskLevelName(ltcp_warn_left_raw_risk)
        << " right_risk=" << RiskLevelName(ltcp_warn_right_raw_risk)
        << " overall_risk=" << RiskLevelName(ltcp_warn_risk)
        << " (capped at ATTENTION, no steering)";

  // ---- LTCP brake risk assessment (steering avoidance, 5-2) ----
  // Uses LTCP brake targets [9,11,13,15] via 5-circle + envelope.
  // These CAN override input_ and trigger the state machine into ACTIVE.
  const double ltcp_brake_left_clearance =
      ltcp_brake_left_lat_distance_ - vehicle_width_ / 2.0;
  const double ltcp_brake_right_clearance =
      -ltcp_brake_right_lat_distance_ - vehicle_width_ / 2.0;
  const auto ltcp_brake_left_raw_risk = evaluate_lat_risk(ltcp_brake_left_clearance);
  const auto ltcp_brake_right_raw_risk = evaluate_lat_risk(ltcp_brake_right_clearance);
  const auto ltcp_brake_risk = (ltcp_brake_left_raw_risk > ltcp_brake_right_raw_risk)
                                   ? ltcp_brake_left_raw_risk
                                   : ltcp_brake_right_raw_risk;

  // LTCP brake dominant side: based on LTCP brake distances, not OCC.
  const bool ltcp_brake_dominant_left =
      (ltcp_brake_left_raw_risk > ltcp_brake_right_raw_risk)
          ? true
          : (ltcp_brake_left_raw_risk < ltcp_brake_right_raw_risk)
                ? false
                : (ltcp_brake_left_clearance <= ltcp_brake_right_clearance);

  AINFO << "ltcp brake summary: left_clearance=" << ltcp_brake_left_clearance
        << " right_clearance=" << ltcp_brake_right_clearance
        << " left_risk=" << RiskLevelName(ltcp_brake_left_raw_risk)
        << " right_risk=" << RiskLevelName(ltcp_brake_right_raw_risk)
        << " overall_risk=" << RiskLevelName(ltcp_brake_risk)
        << " (can trigger steering)";

  // ---- LTCP override: feed into state machine ----
  // Brake targets [9,11,13,15]: full override, can trigger ACTIVE (steering).
  // Warn targets [8,10,12,14]: override capped at ATTENTION → WARNING only.
  // Priority: brake > warn > OCC.
  bool ltcp_brake_triggered = false;
  bool ltcp_warn_triggered = false;
  
  if (front_ltcp_trigger_enabled_) {
    if (ltcp_brake_risk > input_.risk) {
      ltcp_brake_triggered = true;
      input_.risk = ltcp_brake_risk;
      input_.lat_dist = ltcp_brake_dominant_left ? ltcp_brake_left_lat_distance_
                                                 : ltcp_brake_right_lat_distance_;
      dominant_left_side = ltcp_brake_dominant_left;
      AINFO << "locp ltcp brake override: risk=" << RiskLevelName(ltcp_brake_risk)
            << " lat_dist=" << input_.lat_dist
            << " dominant_side=" << (ltcp_brake_dominant_left ? "left" : "right");
            //
      if (ltcp_brake_dominant_left) {
          // 
          for (const auto& obs : ltcp_brake_obstacles.occ_obstacles()) {
              if (obs.id() > 0 && obs.points_size() > 0 && obs.points(0).y() > 0) {
                  ltcp_selected_obs_id = obs.id();
                  break;
              }
          }
      } else {
          for (const auto& obs : ltcp_brake_obstacles.occ_obstacles()) {
              if (obs.id() > 0 && obs.points_size() > 0 && obs.points(0).y() < 0) {
                  ltcp_selected_obs_id = obs.id();
                  break;
              }
          }
      }
      AINFO << "ltcp_selected_obs_id after brake assignment = " << ltcp_selected_obs_id;
    } else if (ltcp_warn_risk > input_.risk) {
      // Warn targets can participate in the state machine but are capped at
      // ATTENTION, so the state machine will transition to WARNING at most
      // (never ACTIVE, which requires IMMINENT).
      // Also require vehicle speed to be within the LTCP operating window
      // (same range as steering: locp_steering_min/max_vehicle_speed).
      const auto capped_warn_risk =
          (ltcp_warn_risk >= safety::RiskLevel::IMMINENT)
              ? safety::RiskLevel::ATTENTION
              : ltcp_warn_risk;
      if (capped_warn_risk > input_.risk &&
          CheckLtcpWarnEnabled(input_.v_kph)) {
        ltcp_warn_triggered = true;
        input_.risk = capped_warn_risk;
        input_.lat_dist = ltcp_warn_dominant_left ? ltcp_warn_left_lat_distance_
                                                  : ltcp_warn_right_lat_distance_;
        dominant_left_side = ltcp_warn_dominant_left;
        AINFO << "locp ltcp warn override: raw_risk=" << RiskLevelName(ltcp_warn_risk)
              << " capped_risk=" << RiskLevelName(capped_warn_risk)
              << " lat_dist=" << input_.lat_dist
              << " dominant_side=" << (ltcp_warn_dominant_left ? "left" : "right");
      }
    } else {
        // 
        const double kDefaultLat = 10.0;
        const double kTolerance = 0.1;
        bool has_left_threat = (std::fabs(ltcp_brake_left_lat_distance_ - kDefaultLat) > kTolerance);
        bool has_right_threat = (std::fabs(ltcp_brake_right_lat_distance_ + kDefaultLat) > kTolerance);

        if (has_left_threat || has_right_threat) {
            double old_lat_dist = input_.lat_dist;
            bool old_dominant_left = dominant_left_side;

            if (has_left_threat && has_right_threat) {
                if (std::fabs(ltcp_brake_left_lat_distance_) < std::fabs(ltcp_brake_right_lat_distance_)) {
                    input_.lat_dist = ltcp_brake_left_lat_distance_;
                    dominant_left_side = true;
                } else {
                    input_.lat_dist = ltcp_brake_right_lat_distance_;
                    dominant_left_side = false;
                }
            } else if (has_left_threat) {
                input_.lat_dist = ltcp_brake_left_lat_distance_;
                dominant_left_side = true;
            } else {
                input_.lat_dist = ltcp_brake_right_lat_distance_;
                dominant_left_side = false;
            }

            double predicted_direction = (input_.lat_dist < 0) ? 1.0 : -1.0;
            bool new_dir_left = (predicted_direction > 0);
            bool can_evade = new_dir_left ? CanEvadeLeft() : CanEvadeRight();

            if (!can_evade) {
                input_.lat_dist = old_lat_dist;
                dominant_left_side = old_dominant_left;
                AINFO << "Five-circle threat direction (" << (new_dir_left ? "left" : "right")
                      << ") blocked by occupancy grid, keeping previous lat_dist=" << old_lat_dist;
            } else {
                if (last_state_ == LocpState::ACTIVE || last_state_ == LocpState::ASSIST_READY) {
                    if (input_.risk < RiskLevel::ATTENTION) {
                        input_.risk = RiskLevel::ATTENTION;
                    }
                }
                AINFO << "LTCP risk dropped but five-circle still detects threat, "
                      << "using lat_dist=" << input_.lat_dist
                      << " dominant_side=" << (dominant_left_side ? "left" : "right");
            }
        }
    }
  }
  // Populate debug obstacle position from the actual trigger source.
  // envelope_already_set_risk: debug_data already set by envelope collision.
  if (!envelope_already_set_risk) {
    if (ltcp_brake_triggered && local_view_.safety_related_obstacles) {
      // LTCP brake: use perception_obstacle.position() directly (same as ltcp_manager dominant_x/y).
      const int idx = dominant_left_side ? 9 : 11;  // front-left-brake : front-right-brake
      const auto& sro = *local_view_.safety_related_obstacles;
      if (idx >= 0 && idx < sro.perception_obstacle_size()) {
        const auto& perc = sro.perception_obstacle(idx);
        debug_data.target_obstacle_x = perc.position().x();
        debug_data.target_obstacle_y = perc.position().y();
      }
    } else if (ltcp_warn_triggered && local_view_.safety_related_obstacles) {
      // LTCP warn: use perception_obstacle.position() directly.
      const int idx = dominant_left_side ? 8 : 10;  // front-left-warn : front-right-warn
      const auto& sro = *local_view_.safety_related_obstacles;
      if (idx >= 0 && idx < sro.perception_obstacle_size()) {
        const auto& perc = sro.perception_obstacle(idx);
        debug_data.target_obstacle_x = perc.position().x();
        debug_data.target_obstacle_y = perc.position().y();
      }
    } else {
      // OCC default: use 5-circle collision vertex (lat/lon).
      debug_data.target_obstacle_x =
          dominant_left_side ? left_occ_lon_distance_ : right_occ_lon_distance_;
      debug_data.target_obstacle_y =
          dominant_left_side ? left_occ_lat_distance_ : right_occ_lat_distance_;
    }
  }
  debug_data.vehicle_speed_kph = input_.v_kph;
  debug_data.lat_dist = input_.lat_dist;

  CheckLocpEnable(&input_, dominant_left_side);

  // if (local_view_.adc_trajectory && 
  //    local_view_.adc_trajectory->has_lateral_shift_status()) {
  //    const auto& status = local_view_.adc_trajectory->lateral_shift_status();
  //    if (status.type() != deepway::planning::LateralShiftStatus::NONE) {
  //       input_.locp_active_suppressed = true;
  //       AINFO << "LOCP activation suppressed by main planning, type=" 
  //             << static_cast<int>(status.type());
  //   }
  // } 
  if (!input_.locp_active_suppressed) {
    bool has_lateral_shift = false;
    if (local_view_.adc_trajectory && 
        local_view_.adc_trajectory->has_lateral_shift_status()) {
        const auto& status = local_view_.adc_trajectory->lateral_shift_status();
        if (status.type() != deepway::planning::LateralShiftStatus::NONE) {
            has_lateral_shift = true;
        }
    }

    if (has_lateral_shift) {
        int threat_obs_id = ltcp_selected_obs_id;
        bool should_suppress = true;

        if (threat_obs_id > 0 && local_view_.adc_trajectory) {
            PlannerTrajectoryRisk risk = EvaluatePlannerTrajectoryAgainstTarget(
                local_view_.adc_trajectory.get(), 
                threat_obs_id, 
                planner_collision_horizon_sec_);
            if (risk.collision_detected && 
                risk.min_ttc_sec < planner_collision_ttc_threshold_sec_) {
                should_suppress = false;
                AINFO << "LOCP allowed despite lateral shift, collision risk TTC=" 
                      << risk.min_ttc_sec;
            } else {
                AINFO << "LOCP suppressed: lateral shift without collision risk";
            }
        } else {
            AINFO << "LOCP suppressed: no LTCP brake target";
        }

        if (should_suppress) {
            input_.locp_active_suppressed = true;
        }
    }
  }

  // ============================================================
  AINFO << "Before planner collision check: adc_trajectory=" 
        << (local_view_.adc_trajectory ? "valid" : "null")
        << ", ltcp_selected_obs_id=" << ltcp_selected_obs_id;

  if (local_view_.adc_trajectory && ltcp_selected_obs_id > 0) {
      PlannerTrajectoryRisk target_risk = EvaluatePlannerTrajectoryAgainstTarget(
          local_view_.adc_trajectory.get(),
          ltcp_selected_obs_id,
          planner_collision_horizon_sec_);
      
      if (target_risk.collision_detected && 
          target_risk.min_ttc_sec < planner_collision_ttc_threshold_sec_) {
              
          input_.risk = RiskLevel::IMMINENT;
          
          // 
          double lat_dist_abs = std::fabs(target_risk.collision_y);
          double min_lat = vehicle_width_ * 0.5 + 0.1;
          if (lat_dist_abs < min_lat) lat_dist_abs = min_lat;
          
          if (target_risk.collision_side == CollisionSide::kLeft) {
              input_.lat_dist = lat_dist_abs;
              dominant_left_side = true;
          } else if (target_risk.collision_side == CollisionSide::kRight) {
              input_.lat_dist = -lat_dist_abs;
              dominant_left_side = false;
          } else {
              if (target_risk.collision_y > 0) {
                  input_.lat_dist = lat_dist_abs;
                  dominant_left_side = true;
              } else {
                  input_.lat_dist = -lat_dist_abs;
                  dominant_left_side = false;
              }
          }
          
          input_.lat_ttc = target_risk.min_ttc_sec;
          input_.right_lat_ttc = target_risk.min_ttc_sec;
          
          AINFO << "Planner trajectory collision injected into state machine: "
                << "selected_obs_id=" << ltcp_selected_obs_id
                << " TTC=" << target_risk.min_ttc_sec
                << " threshold=" << planner_collision_ttc_threshold_sec_
                << " side=" << static_cast<int>(target_risk.collision_side)
                << " lat_dist=" << input_.lat_dist
                << " risk=" << RiskLevelName(input_.risk);
      } else {
        AINFO << "Planner collision check condition not met: "
                << "collision_detected=" << target_risk.collision_detected
                << ", min_ttc=" << target_risk.min_ttc_sec;
      }
  }

  state_machine_.Update(input_, output_);

  // Run LTCP (rear lateral obstacle) manager and log its output for future use.
  if (local_view_.safety_related_obstacles) {
  ltcp_manager_.Update(*local_view_.safety_related_obstacles,
                       ego_speed, ego_accel_mpss,
                       vehicle_length_ - rear_axle_to_center_,
                       front_ltcp_ttc_max_sec_);
  ltcp_output_ = ltcp_manager_.output();
  } else {
    ltcp_output_ = LtcpOutput{};
  }
  const bool ltcp_bilateral_suppress =
      (ltcp_output_.state == LtcpState::BILATERAL_ACTIVE) ||
      ltcp_output_.both_sides_active;
  // Only suppress when LOCP steering direction points toward the
  // LTCP rear threat: intervention_direction signs are opposite.
  // e.g. LOCP wants -1 (steer right) but rear threat is on right
  //      (ltcp direction +1), steering toward the threat → suppress.
  // e.g. LOCP wants -1 (steer right) and rear threat is on left
  //      (ltcp direction -1), steering away from threat → allow.
  const bool ltcp_direction_conflict =
      ltcp_output_.ttc_based_suppression &&
      (output_.intervention_direction * ltcp_output_.intervention_direction <
       0.0);
  const bool ltcp_steering_suppress =
      ltcp_bilateral_suppress || ltcp_direction_conflict;
  if (ltcp_steering_suppress) {
    AWARN << "locp steering suppressed by ltcp rear threat"
          << " ltcp_state=" << static_cast<int>(ltcp_output_.state)
          << " bilateral_suppress=" << ltcp_bilateral_suppress
          << " ttc_based_suppression=" << ltcp_output_.ttc_based_suppression
          << " direction_conflict=" << ltcp_direction_conflict
          << " locp_dir=" << output_.intervention_direction
          << " ltcp_dir=" << ltcp_output_.intervention_direction
          << " min_rear_ttc_sec=" << ltcp_output_.min_rear_ttc_sec;
  }
  AINFO << "ltcp output: state=" << static_cast<int>(ltcp_output_.state)
        << " allow_steering=" << ltcp_output_.allow_steering
        << " intervention_direction=" << ltcp_output_.intervention_direction
        << " hmi_alert_type=" << ltcp_output_.hmi_alert_type
        << " both_sides_active=" << ltcp_output_.both_sides_active
        << " ttc_based_suppression=" << ltcp_output_.ttc_based_suppression
        << " min_rear_ttc_sec=" << ltcp_output_.min_rear_ttc_sec
        << " dominant_obs_id=" << ltcp_output_.dominant_obstacle.id
        << " dominant_obs_x=" << ltcp_output_.dominant_obstacle.x_m
        << " dominant_obs_y=" << ltcp_output_.dominant_obstacle.y_m;

  // Evaluate steering speed availability once, before the entering_active
  // gate, so it shares the same hysteresis state.
  const bool steering_speed_available =
      UpdateSteeringSpeedAvailability(input_.v_kph);

  // Negative lat_dist means obstacle on right side; positive means left side.
  const bool obstacle_on_right = (input_.lat_dist < 0.0);
  const double expected_intervention_direction = obstacle_on_right ? 1.0 : -1.0;

  if (output_.state == LocpState::ACTIVE) {
    if (std::fabs(output_.intervention_direction -
                  expected_intervention_direction) > 1e-6) {
      AWARN << "intervention_direction mismatch: state=ACTIVE"
            // input_.lat_dist is signed obstacle y from ego centerline.
            << " lat_dist=" << input_.lat_dist
            << " expected_direction=" << expected_intervention_direction
            << " actual_direction=" << output_.intervention_direction;
    } else {
      AINFO << "intervention_direction check passed: state=ACTIVE"
             << " obstacle_side=" << (obstacle_on_right ? "right" : "left")
             << " direction=" << output_.intervention_direction;
    }
  } else if (std::fabs(output_.intervention_direction) > 1e-6) {
    AWARN << "unexpected nonzero intervention_direction outside ACTIVE"
          << " state=" << static_cast<int>(output_.state)
          // input_.lat_dist is signed obstacle y from ego centerline.
          << " lat_dist=" << input_.lat_dist
          << " direction=" << output_.intervention_direction;
  }

  const bool entering_active =
      last_state_ != LocpState::ACTIVE && output_.state == LocpState::ACTIVE;
  if (entering_active) {
    // Side-switch cooldown: when the vehicle has just been pushed away
    // from one side by LOCP, the main controller needs time to
    // stabilize before an intervention toward the opposite side is
    // allowed.  This prevents the LEFT→RIGHT→LEFT ping-pong.
    //
    // Emergency override: if the clearance on the new side is
    // critically low (a genuine obstacle, not just main controller
    // overshoot), bypass the cooldown.
    constexpr double kSideSwitchCooldownSec = 3.0;
    constexpr double kSideSwitchEmergencyClearanceM = 0.3;
    if (last_active_exit_time_ms_ > 0.0) {
      const double elapsed_since_last_exit_sec =
          (pnc::Time::NowInMilliSeconds() - last_active_exit_time_ms_) /
          1000.0;
      const bool opposite_side =
          last_active_intervention_direction_ *
                  output_.intervention_direction <
              -0.5;
      const double clearance_on_intervention_side =
          std::fabs(input_.lat_dist) - input_.ego_half_width_m;
      const bool emergency_override =
          clearance_on_intervention_side <
          kSideSwitchEmergencyClearanceM;
      if (opposite_side &&
          elapsed_since_last_exit_sec < kSideSwitchCooldownSec &&
          !emergency_override) {
        AWARN << "locp side-switch cooldown: rejecting ACTIVE entry, "
              << "last_dir=" << last_active_intervention_direction_
              << " new_dir=" << output_.intervention_direction
              << " elapsed=" << elapsed_since_last_exit_sec
              << "s < cooldown=" << kSideSwitchCooldownSec << "s"
              << " clearance=" << clearance_on_intervention_side
              << "m >= emergency=" << kSideSwitchEmergencyClearanceM
              << "m";
        output_.state = LocpState::WARNING;
        output_.intervention_direction = 0.0;
        output_.allow_steering = false;
        output_.allow_braking = false;
      } else if (opposite_side && emergency_override) {
        AWARN << "locp side-switch cooldown: emergency override, "
              << "clearance=" << clearance_on_intervention_side
              << "m < emergency=" << kSideSwitchEmergencyClearanceM
              << "m, allowing ACTIVE entry";
      }
    }

    if (output_.state == LocpState::ACTIVE) {
      steering_intervention_allowed_ = steering_speed_available;
      main_steering_overlay_ratio_ = 0.0;
      main_steering_overlay_start_time_ms_ =
          pnc::Time::NowInMilliSeconds();
      main_steering_overlay_active_ = true;
      AINFO << "locp steering speed gate at ACTIVE entry: allowed="
            << steering_intervention_allowed_
            << " vehicle_speed_kph=" << input_.v_kph
            << " main_steering_overlay_start_time_ms="
            << main_steering_overlay_start_time_ms_;
    }
  } else if (output_.state == LocpState::ACTIVE &&
             steering_intervention_allowed_ &&
             !steering_speed_available) {
    steering_intervention_allowed_ = false;
    AWARN << "locp steering disabled for current ACTIVE episode by speed "
             "window: vehicle_speed_kph="
          << input_.v_kph;
    ResetTrajectoryState();
  } else if (output_.state != LocpState::ACTIVE) {
    steering_intervention_allowed_ = false;
  }
  if (output_.state != last_state_) {
    AINFO << "locp state transition: " << LocpStateName(last_state_) << " -> "
          << LocpStateName(output_.state);
    if (last_state_ == LocpState::ACTIVE &&
        output_.state != LocpState::ACTIVE) {
      AINFO << "locp leaving ACTIVE: resetting trajectory state";
      last_active_exit_time_ms_ = pnc::Time::NowInMilliSeconds();
      last_active_intervention_direction_ =
          output_.intervention_direction;
      ResetTrajectoryState();
    }
    last_state_ = output_.state;
  }

  AINFO << "locp output state: " << LocpStateName(output_.state)
        << " allow_steering=" << output_.allow_steering
        << " allow_braking=" << output_.allow_braking
        << " intervention_direction=" << output_.intervention_direction;

  const bool turn_light =
      local_view_.chassis_info->vehicle_body_info().left_turn_signal();
  AINFO << "turn_light=" << turn_light;

  const bool active_locp_control = output_.state == LocpState::ACTIVE;
  const bool active_steering_control =
      active_locp_control && steering_intervention_allowed_;
  double debug_desired_d = 0.0;
  double& debug_delta_timer = debug_data.delta_timer;
  double debug_duration = 0.0;
  double& debug_y_ref = debug_data.y_ref;
  double& debug_ay_ref = debug_data.ay_ref;
  double& debug_y_local = debug_data.y_local;
  double debug_heading_local = 0.0;
  double debug_pre_clamp_deg = 0.0;
  double debug_post_clamp_deg = 0.0;
  int& zero_reason_code = debug_data.zero_reason_code;

  if (active_locp_control || (turn_light && FLAGS_locp_test)) {
    const double y0 = 0.0;
    const double vy0 = 0.0;
    const double ay0 = 0.0;

    double desired_d = desired_d_lut_.Lookup(input_.v_kph);

    if (output_.intervention_direction < 0) {
      desired_d = -desired_d;
    }
    debug_desired_d = desired_d;
    AINFO << "locp trajectory request: desired_direction="
          << (output_.intervention_direction > 0 ? "left" : "right")
          << " desired_d=" << desired_d;
    const auto& v_kph = input_.v_kph;
    const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
    const bool boundary_valid = lane_bounds.valid && !lane_bounds.disable_limit;
    const double fallback_offset = std::isfinite(config_.max_offset_no_boundary()) &&
        config_.max_offset_no_boundary() > 0.0
        ? config_.max_offset_no_boundary() : 0.35;
    // add lateral buffer  
    const double hard_boundary_margin =
        config_.locp_hard_boundary_critical_clearance_m();
    const double max_left_allowed =
        boundary_valid
        ? std::max(0.0, lane_bounds.max_left_allowed_m - hard_boundary_margin)
        : fallback_offset;
    const double max_right_allowed =
        boundary_valid
        ? std::max(0.0, lane_bounds.max_right_allowed_m - hard_boundary_margin)
        : fallback_offset;
    if (lane_bounds.disable_limit) {
      AINFO << "locp trajectory bounds disabled: "
               "no valid lane/boundary constraints available";
    }
    AINFO << "locp planner bounds: boundary_valid=" << boundary_valid
        << " max_left_allowed=" << max_left_allowed
        << " max_right_allowed=" << max_right_allowed;
    const bool intervention_direction_changed =
        trajectory_generated_ && active_steering_control &&
        std::fabs(output_.intervention_direction -
                  last_intervention_direction_for_traj_) > 1e-6;
    if (output_.state == LocpState::ACTIVE) {
      last_intervention_direction_for_traj_ = output_.intervention_direction;
    }
    // Only generate a trajectory when entering ACTIVE or when the
    // intervention direction changes.  Do NOT regenerate just because
    // the previous trajectory expired — holdover decay will maintain
    // the last evasion direction while the state machine transitions
    // out of ACTIVE.  This prevents infinite re-planning loops where
    // each new trajectory faces a higher main_ratio and gets clamped.
    const bool should_generate_trajectory =
        (active_steering_control && (entering_active || intervention_direction_changed)) ||
        (turn_light && FLAGS_locp_test && !trajectory_generated_);
    if (should_generate_trajectory) {
      if (!quintic_polynomial_planner_.GenerateTrajectory(
              y0, vy0, ay0, desired_d, v_kph, boundary_valid, max_left_allowed,
              max_right_allowed)) {
        AWARN << "quintic_polynomial_planner failed, will retry next cycle";
      } else {

      AINFO << "locp trajectory generated: duration="
            << quintic_polynomial_planner_.GetDuration() << " target_offset="
            << quintic_polynomial_planner_.GetTargetOffset();
      AINFO << "planned trajectory follows below";
      quintic_polynomial_planner_.TrajectoryDebug();
      trajectory_generated_ = true;
      exe_start_time_ = pnc::Time::NowInMilliSeconds();

      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      origin_localization_x_ = localize_pose.x;
      origin_localization_y_ = localize_pose.y;
      origin_localization_heading_ = localize_pose.heading;
      trajectory_tracking_x_local_ = 0.0;
      trajectory_tracking_y_local_ = 0.0;
      trajectory_tracking_heading_local_ = 0.0;
      trajectory_tracking_last_time_ms_ = exe_start_time_;
      AINFO << "locp trajectory origin localization: x=" << origin_localization_x_
             << " y=" << origin_localization_y_ << " heading="
             << origin_localization_heading_ * 57.3 << " degree";

      }
    }

    double steer_cmd_deg = 0.0;
    bool steer_cmd_degraded = false;
    if (!trajectory_generated_) {
      if (active_locp_control && !active_steering_control) {
        AINFO << "locp ACTIVE steering inhibited by speed window: "
                 "publishing invalid zero steering";
        zero_reason_code = 7;
      } else if (active_steering_control) {
        // When the trajectory is unavailable (expired or failed to generate),
        // maintain the last valid steering delta with exponential decay
        // instead of abruptly dropping to zero.  This prevents the overlay
        // blend from immediately exposing the full main-controller steering
        // toward the obstacle side before the state machine can react.
        constexpr double kHoldoverDecayPerFrame = 0.85;
        steer_cmd_deg = last_valid_locp_steer_cmd_deg_ * kHoldoverDecayPerFrame;
        last_valid_locp_steer_cmd_deg_ = steer_cmd_deg;
        AINFO << "locp ACTIVE without a fresh trajectory: holding over last "
                 "valid steering with decay, steer_cmd_deg=" << steer_cmd_deg
              << " (trajectory will be regenerated next frame)";
        zero_reason_code = 2;
      } else if (turn_light && FLAGS_locp_test) {
        AINFO << "locp test mode without trajectory: publishing zero steering";
        zero_reason_code = 2;
      }
      if (std::fabs(steer_cmd_deg) < 1e-6) {
        steer_cmd_degraded = true;
      }
    }

    double delta_timer = 0.0;
    if (trajectory_generated_) {
      const double now = pnc::Time::NowInMilliSeconds();
      delta_timer = (now - exe_start_time_) / 1000.0;
      debug_delta_timer = delta_timer;
      debug_duration = quintic_polynomial_planner_.GetDuration();
      AINFO << "locp trajectory timer: " << delta_timer << " s";
    }
    const double saved_holdover = last_valid_locp_steer_cmd_deg_;
    if (delta_timer > quintic_polynomial_planner_.GetDuration()) {
        AWARN << "locp trajectory expired after " << delta_timer
            << " s; resetting trajectory state for the rest of this ACTIVE "
               "episode (trajectory will be regenerated next frame)";
        ResetTrajectoryState();
        last_valid_locp_steer_cmd_deg_ = saved_holdover;
        steer_cmd_degraded = true;
        zero_reason_code = 3;
        // Hold the last valid steering command to avoid a jump to zero
        // while the trajectory is being regenerated.
        steer_cmd_deg = saved_holdover;
    }

    double y_ref = 0.0;
    double ay_ref = 0.0;
    double vy_ref = 0.0;
    if (!steer_cmd_degraded && trajectory_generated_ &&
        !quintic_polynomial_planner_.GetReference(delta_timer, y_ref, vy_ref,
                                                  ay_ref)) {
      AWARN << "locp failed to get trajectory reference at t=" << delta_timer
            << "; resetting trajectory state (will be regenerated next frame)";
      ResetTrajectoryState();
      last_valid_locp_steer_cmd_deg_ = saved_holdover;
      steer_cmd_degraded = true;
      zero_reason_code = 4;
      // Hold the last valid steering command to avoid a jump to zero
      // while the trajectory is being regenerated.
      steer_cmd_deg = saved_holdover;
    }

    if (!steer_cmd_degraded && trajectory_generated_) {
      debug_y_ref = y_ref;
      debug_ay_ref = ay_ref;
      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      double x_local = localize_pose.x;
      double y_local = localize_pose.y;
      AINFO << "current localization: x=" << localize_pose.x << " y=" << localize_pose.y
             << " heading=" << localize_pose.heading * 57.3 << " degree";
      const double heading_local = pnc::NormalizeAngle(
          localize_pose.heading - origin_localization_heading_);
      const double tracking_now_ms = pnc::Time::NowInMilliSeconds();
      double tracking_dt =
          (tracking_now_ms - trajectory_tracking_last_time_ms_) / 1000.0;
      if (tracking_dt <= 0.0 || tracking_dt > 1.0) {
        tracking_dt = 1.0 / static_cast<double>(FLAGS_safety_loop_rate);
      }
      const double heading_delta = pnc::NormalizeAngle(
          heading_local - trajectory_tracking_heading_local_);
      const double heading_mid = pnc::NormalizeAngle(
          trajectory_tracking_heading_local_ + 0.5 * heading_delta);
      trajectory_tracking_x_local_ +=
          ego_speed * tracking_dt * std::cos(heading_mid);
      trajectory_tracking_y_local_ +=
          ego_speed * tracking_dt * std::sin(heading_mid);
      trajectory_tracking_heading_local_ = heading_local;
      trajectory_tracking_last_time_ms_ = tracking_now_ms;
      x_local = trajectory_tracking_x_local_;
      y_local = trajectory_tracking_y_local_;
      AINFO << "locp integrated tracking state: x_local=" << x_local
             << " y_local=" << y_local
             << " heading_local=" << heading_local
             << " dt=" << tracking_dt
             << " ego_speed=" << ego_speed;
      AINFO << "trajectory tracking state: y_local=" << y_local
             << " heading_local=" << heading_local;
      debug_y_local = y_local;
      debug_heading_local = heading_local;

      const double actual_lateral_offset =
          (localize_pose.y - origin_localization_y_) *
              std::cos(origin_localization_heading_) -
          (localize_pose.x - origin_localization_x_) *
              std::sin(origin_localization_heading_);
      AINFO << "locp actual lateral offset from localization: "
            << actual_lateral_offset
            << " (vs tracking y_local=" << y_local << ")";

      // FF→FB blend: pure feedforward at trajectory start,
      // gradually engage PID feedback toward trajectory end.
      const double fb_ratio = std::max(0.0, std::min(1.0,
          config_.locp_pid_engage_time_ratio()));
      const double traj_dur = quintic_polynomial_planner_.GetDuration();
      double fb_scale = 1.0;
      if (traj_dur > 1e-6 && fb_ratio > 1e-6) {
        const double engage_t = fb_ratio * traj_dur;
        if (delta_timer < engage_t) {
          fb_scale = 0.0;
        } else {
          fb_scale = std::min(1.0, (delta_timer - engage_t) /
              std::max(1e-6, traj_dur - engage_t));
        }
      }
      cascade_pid_.SetGains(
          locp_cascade_kp_y_ * fb_scale,
          locp_cascade_kp_psi_ * fb_scale,
          locp_cascade_kd_psi_ * fb_scale);
      const double steer_cmd = cascade_pid_.Compute(y_ref, ay_ref, y_local,
                                                    heading_local, ego_speed);
      cascade_pid_.SetGains(
          locp_cascade_kp_y_, locp_cascade_kp_psi_, locp_cascade_kd_psi_);

      timer_ += (1.0 / static_cast<double>(FLAGS_safety_loop_rate));
      AINFO << "trajectory ref: timer=" << timer_ << " y_ref=" << y_ref
             << " ay_ref=" << ay_ref;

      steer_cmd_deg = steer_cmd * 1424.5;
      debug_pre_clamp_deg = steer_cmd_deg;
      bool steering_return_saturated = false;
      steer_cmd_deg = ApplySteeringReturnSaturation(
          steer_cmd_deg, active_steering_control, delta_timer,
          quintic_polynomial_planner_.GetDuration(),
          output_.intervention_direction, left_risk, right_risk,
          &steering_return_saturated, actual_lateral_offset, desired_d);
      steer_cmd_deg = pnc::Clamp(steer_cmd_deg,
                                 -config_.steering_rate() * 0.5,
                                 config_.steering_rate() * 0.5);
      last_steering_cmd_deg_ = steer_cmd_deg;
      has_last_steering_cmd_ = true;
      last_valid_locp_steer_cmd_deg_ = steer_cmd_deg;
      debug_post_clamp_deg = steer_cmd_deg;
      if (std::fabs(steer_cmd_deg) > 1e-6) {
        zero_reason_code = 0;
      } else if (steering_return_saturated) {
        zero_reason_code = 6;
      } else if (std::fabs(debug_pre_clamp_deg) > 1e-6) {
        zero_reason_code = 5;
      }
    }

    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    locp_safety_level = pnc::SafetyOutput::IMMINENT_BRAKE;

    // ---- Phase 1+3: Occupancy grid evasion check (double condition) ----
    // Before allowing steering, verify the target evasion direction's
    // rear + forward cells are not occupied now AND not predicted to be occupied.
    bool grid_blocks_evasion = false;
    if (occupancy_grid_enabled_ && active_steering_control &&
        output_.intervention_direction > 0.0) {
      // Evading left: check REAR_LEFT + FWD_LEFT cells (Phase 3 double condition)
      if (!CanEvadeLeft()) {
        AWARN << "locp occupancy grid: REAR_LEFT or FWD_LEFT occupied, "
              << "blocking left evasion";
        grid_blocks_evasion = true;
      }
    } else if (occupancy_grid_enabled_ && active_steering_control &&
               output_.intervention_direction < 0.0) {
      // Evading right: check REAR_RIGHT + FWD_RIGHT cells (Phase 3 double condition)
      if (!CanEvadeRight()) {
        AWARN << "locp occupancy grid: REAR_RIGHT or FWD_RIGHT occupied, "
              << "blocking right evasion";
        grid_blocks_evasion = true;
      }
    }

    if (FLAGS_locp_test == false) {
      if (active_steering_control && !grid_blocks_evasion) {
        safety->set_emergency_steering_required(true);
        safety->set_steering(steer_cmd_deg);
        safety->set_steering_rate(config_.steering_rate());
        safety->set_steering_isvalid(true);
      } else {
        safety->set_emergency_steering_required(false);
        safety->set_steering(0.0);
        safety->set_steering_rate(0.0);
        safety->set_steering_isvalid(false);
      }
    } else {
      safety->set_emergency_steering_required(true);
      safety->set_steering(config_.steering());
      safety->set_steering_rate(config_.steering_rate());
      safety->set_steering_isvalid(true);
    }

    if (output_.allow_braking) {
      locp_safety_level = pnc::SafetyOutput::CRITICAL;
      safety->set_risk_level(pnc::SafetyOutput::CRITICAL);
      safety->set_emergency_brake_required(config_.emergency_brake_required());
      safety->set_decelerate(config_.imminent_brake_cmd());
      safety->set_decelerate_isvalid(config_.decelerate_isvalid());
      AINFO << "locp combined command: steering plus braking enabled";
    }

  } else if (output_.warning_active) {
    AWARN << "locp lateral warning: steering inhibited, holding warning output";
    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    locp_safety_level = pnc::SafetyOutput::WARNING;
    ResetTrajectoryState();
    zero_reason_code = 1;
  } else {
    AINFO << "locp no lateral risk";
    locp_safety_level = pnc::SafetyOutput::NO_RISK;
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
    ResetTrajectoryState();
    zero_reason_code = 1;
  }

  // Non-ACTIVE branches: reset overlay state and clear steering output.
  if (!active_locp_control) {
    ResetSteeringOverlayState();
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
  }

  // ---- Steering overlay blend: LOCP + main controller (ACTIVE only) ----
  if (active_locp_control) {
    ApplySteeringOverlayBlend(safety, output_.intervention_direction,
                              left_risk, right_risk);
  }

  // ---- Frame-to-frame steering rate limit ----
  // Enforce steering_rate (180°/s) as a per-frame delta cap (18°/frame @ 10Hz).
  // Skip the limit when emergency_steering_required transitions from true
  // to false (ACTIVE exit) — allow direct drop to zero.
  {
    const bool current_emergency_valid =
        safety->emergency_steering_required() && safety->steering_isvalid();
    const bool emergency_just_dropped =
        last_emergency_steering_valid_ && !current_emergency_valid;

    if (!emergency_just_dropped && current_emergency_valid) {
      const double kMaxSteerDeltaDeg =
          std::max(0.1, config_.steering_rate() /
                             static_cast<double>(FLAGS_safety_loop_rate));
      const double clamped = pnc::Clamp(
          safety->steering(),
          last_output_steer_cmd_deg_ - kMaxSteerDeltaDeg,
          last_output_steer_cmd_deg_ + kMaxSteerDeltaDeg);
      if (std::fabs(clamped - safety->steering()) > 1e-6) {
        AINFO << "locp steering rate limit: clamped " << safety->steering()
              << " -> " << clamped << " (max_delta=" << kMaxSteerDeltaDeg
              << "deg, last_output=" << last_output_steer_cmd_deg_ << "deg)";
        safety->set_steering(clamped);
      }
    }
    last_emergency_steering_valid_ = current_emergency_valid;
    last_output_steer_cmd_deg_ = safety->steering();
  }

  debug_data.vehicle_speed_kph = input_.v_kph;
  debug_data.lat_dist = input_.lat_dist;
  WriteLocpDebug(safety, debug_data);

  AINFO << "locp steering command: steer_cmd_deg=" << safety->steering();
  AINFO << "locp risk_level: " << locp_safety_level
        << " ,emergency_steering_required: "
        << safety->emergency_steering_required();
  // ltcp_steering_suppress: forcibly zero steering if LTCP rear threat
  // conflicts with LOCP intervention direction.
  if (ltcp_steering_suppress) {
    ResetSteeringReturnState();
    ResetTrajectoryState();
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
  }
  AINFO << "locp final steering after ltcp check: steer_cmd_deg="
        << safety->steering() << " steering_isvalid="
        << safety->steering_isvalid();
  if (FLAGS_allow_steering == false) {
    ResetSteeringReturnState();
    safety->set_emergency_steering_required(false);
    safety->set_steering(0.0);
    safety->set_steering_rate(0.0);
    safety->set_steering_isvalid(false);
  }

  // Persistent obstacle-side safety clamp: prevent the final steering
  // from turning toward the obstacle side while the risk is still IMMINENT.
  {
    constexpr double kPersistentClampEpsilon = 1e-6;
    const double current_steer = safety->steering();
    if (right_risk >= RiskLevel::IMMINENT &&
        current_steer < -kPersistentClampEpsilon) {
      AWARN << "locp persistent clamp: blocking steer=" << current_steer
            << " toward right obstacle (right_risk=IMMINENT, state="
            << LocpStateName(output_.state) << ")";
      safety->set_steering(0.0);
    } else if (left_risk >= RiskLevel::IMMINENT &&
               current_steer > kPersistentClampEpsilon) {
      AWARN << "locp persistent clamp: blocking steer=" << current_steer
            << " toward left obstacle (left_risk=IMMINENT, state="
            << LocpStateName(output_.state) << ")";
      safety->set_steering(0.0);
    }
    const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
    if (lane_bounds.valid && !lane_bounds.disable_limit) {
      const double clamp_m =
          config_.locp_hard_boundary_steering_clamp_clearance_m();
      if (lane_bounds.max_left_allowed_m < clamp_m &&
          current_steer > kPersistentClampEpsilon) {
        AWARN << "locp hard boundary clamp: blocking steer="
              << current_steer
              << " toward left hard boundary (max_left_allowed="
              << lane_bounds.max_left_allowed_m << "m, state="
              << LocpStateName(output_.state) << ")";
        safety->set_steering(0.0);
      } else if (lane_bounds.max_right_allowed_m < clamp_m &&
                 current_steer < -kPersistentClampEpsilon) {
        AWARN << "locp hard boundary clamp: blocking steer="
              << current_steer
              << " toward right hard boundary (max_right_allowed="
              << lane_bounds.max_right_allowed_m << "m, state="
              << LocpStateName(output_.state) << ")";
        safety->set_steering(0.0);
      }
    }
  }

  return true;
}

pnc::SafetyOutput::RiskLevel LocpController::ComputeRisk() {
  return pnc::SafetyOutput::NO_RISK;
}

void LocpController::GenerateTrajectory() {}

void LocpController::Reset() {
  state_machine_.Reset();
  ResetSideRiskFilters();
  steering_speed_available_ = false;
  steering_intervention_allowed_ = false;
  ltcp_warn_speed_available_ = false;
  last_state_ = LocpState::OFF;
  last_active_exit_time_ms_ = 0.0;
  last_active_intervention_direction_ = 0.0;
  last_emergency_steering_valid_ = false;
  last_output_steer_cmd_deg_ = 0.0;
  ResetSteeringOverlayState();
  ResetTrajectoryState();
}

// Phase 1: Occupancy Grid

void LocpController::UpdateOccupancyGrid(double ego_speed_mps,
                                           double ego_accel_mpss,
                                           double lead_vehicle_distance_m) {
  if (!occupancy_grid_enabled_) return;
  locp_lane_manager_.BuildOccupancyGrid(
      ego_speed_mps, ego_accel_mpss, lead_vehicle_distance_m,
      grid_rear_range_m_, grid_forward_speed_factor_,
      grid_forward_min_m_, grid_mid_point_speed_factor_);
}

void LocpController::MarkOccupiedCells(
    const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles) {
  if (!occupancy_grid_enabled_) return;

  OccupancyGrid& grid = locp_lane_manager_.mutable_occupancy_grid();
  if (!grid.valid || grid.cells.empty()) return;

  // Reset all cells to unoccupied
  for (auto& cell : grid.cells) {
    cell.occupied = false;
  }

  // For each OCC obstacle, check which grid cells it overlaps
  for (const auto& obstacle : occ_obstacles) {
    // Filter out OCC targets outside road boundary.
    if (occ_road_filter_enabled_) {
      double poly_center_y = 0.0;
      for (const auto& pt : obstacle.points()) {
        poly_center_y += pt.y();
      }
      if (!obstacle.points().empty()) {
        poly_center_y /= static_cast<double>(obstacle.points().size());
      }
      if (poly_center_y > occ_filter_left_y_ ||
          poly_center_y < occ_filter_right_y_) {
        continue;
      }
    }

    // NOTE: Intrusion filter is intentionally NOT applied here.
    // In ProcessOccObstacles, the intrusion filter skips obstacles with
    // large lateral overlap (>0.5m) because those are head-on threats
    // that should be handled by AEB, not LOCP.  However, in the occupancy
    // grid, we must still mark cells that the obstacle's edges extend into
    // (e.g. a wide truck's left corner may occupy FWD_LEFT even though its
    // center is within the ego lane).  Skipping the entire obstacle here
    // would leave side cells falsely clear, and CanEvadeLeft/Right() would
    // incorrectly allow evasion toward the obstacle's edges.

    for (auto& cell : grid.cells) {
      if (cell.occupied) continue;  // already marked
      if (PolygonOverlapsCell(obstacle,
                               cell.x_min, cell.x_max,
                               cell.y_min, cell.y_max)) {
        cell.occupied = true;
        AINFO << "locp occupancy grid: cell " << static_cast<int>(cell.type)
              << " OCCUPIED by obs_id=" << obstacle.id()
              << " x=[" << cell.x_min << "," << cell.x_max << "]"
              << " y=[" << cell.y_min << "," << cell.y_max << "]";
      }
    }
  }
}

bool LocpController::CanEvadeLeft() const {
  const auto& grid = locp_lane_manager_.occupancy_grid();
  if (!grid.valid) return true;  // no grid → allow evasion (fallback safe)
  for (const auto& cell : grid.cells) {
    if (cell.type == OccupancyGridCell::Type::REAR_LEFT ||
        cell.type == OccupancyGridCell::Type::FWD_LEFT) {
      // Phase 3 double condition: current not occupied AND predicted not occupied
      if (cell.occupied || cell.predicted_occupied) {
        return false;
      }
    }
  }
  return true;
}

bool LocpController::CanEvadeRight() const {
  const auto& grid = locp_lane_manager_.occupancy_grid();
  if (!grid.valid) return true;  // no grid → allow evasion
  for (const auto& cell : grid.cells) {
    if (cell.type == OccupancyGridCell::Type::REAR_RIGHT ||
        cell.type == OccupancyGridCell::Type::FWD_RIGHT) {
      // Phase 3 double condition: current not occupied AND predicted not occupied
      if (cell.occupied || cell.predicted_occupied) {
        return false;
      }
    }
  }
  return true;
}

bool LocpController::PolygonOverlapsCell(
    const pnc::EmOccObstacle& obstacle,
    double cell_x_min, double cell_x_max,
    double cell_y_min, double cell_y_max) {
  if (obstacle.points().empty()) return false;

  // Compute polygon AABB
  double poly_x_min = std::numeric_limits<double>::max();
  double poly_x_max = -std::numeric_limits<double>::max();
  double poly_y_min = std::numeric_limits<double>::max();
  double poly_y_max = -std::numeric_limits<double>::max();

  for (const auto& pt : obstacle.points()) {
    poly_x_min = std::min(poly_x_min, pt.x());
    poly_x_max = std::max(poly_x_max, pt.x());
    poly_y_min = std::min(poly_y_min, pt.y());
    poly_y_max = std::max(poly_y_max, pt.y());
  }

  // AABB overlap test
  const bool x_overlap = poly_x_min < cell_x_max && poly_x_max > cell_x_min;
  const bool y_overlap = poly_y_min < cell_y_max && poly_y_max > cell_y_min;
  return x_overlap && y_overlap;
}

// Phase 2: Lead Funnel (from /pnc/ref_lines)
// Extract LEAD_VEHICLE type reference lines from planning to build
// drivable corridor when lane lines are unavailable.

void LocpController::UpdateLeadFunnel() {
  lead_funnel_.valid = false;

  if (!local_view_.reference_lines) {
    AINFO << "locp lead funnel: no reference_lines available";
    return;
  }

  const auto current_pose = pnc::TruckStateProvider::localize_pose();
  double ego_half_w = vehicle_width_ * 0.5;
  double lead_half_width = ego_half_w + 0.3;

  const double kLongitudinalMin = -10.0;  
  const double kLongitudinalMax = 30.0;   
  // Collect lead vehicle trajectory points from reference_lines
  std::vector<double> left_ys, right_ys;
  double max_left = -1e5, min_right = 1e5;
  double max_left_ey = 0, max_left_ex = 0;
  double min_right_ey = 0, min_right_ex = 0;

  for (const auto& ref_line : local_view_.reference_lines->reference_lines) {
    // Only use LEAD_VEHICLE type reference lines (planning is following lead vehicle)
    if (ref_line.type != ReferenceLine::kLEADVEHICLE) continue;

    for (const auto& pt : ref_line.reference_points) {
      double ex = pt.x();   
      double ey = pt.y();   
  
      if (ex < kLongitudinalMin || ex > kLongitudinalMax) continue;

      double left_candidate = ey + lead_half_width;
      double right_candidate = ey - lead_half_width;
      left_ys.push_back(left_candidate);
      right_ys.push_back(right_candidate);
      // // 
      // if (std::fabs(ey) > 0.5) {
      //   AINFO << "LeadFunnel point: ex=" << ex << " ey=" << ey
      //         << " left_cand=" << left_candidate
      //         << " right_cand=" << right_candidate;
      // }

      if (left_candidate > max_left) {
        max_left = left_candidate;
        max_left_ey = ey;
        max_left_ex = ex;
      }
      if (right_candidate < min_right) {
        min_right = right_candidate;
        min_right_ey = ey;
        min_right_ex = ex;
      }
    }
  }

  if (left_ys.empty()) {
    AINFO << "locp lead funnel: no LEAD_VEHICLE ref_lines found";
    return;
  }
  AINFO << "LeadFunnel result: max_left=" << max_left
        << " from ey=" << max_left_ey << " at ex=" << max_left_ex;
  AINFO << "LeadFunnel result: min_right=" << min_right
        << " from ey=" << min_right_ey << " at ex=" << min_right_ex;

  // Build funnel: max left y, min right y
  // double max_left = *std::max_element(left_ys.begin(), left_ys.end());
  // double min_right = *std::min_element(right_ys.begin(), right_ys.end());

  // Ensure ego is inside the funnel
  max_left = std::max(max_left, ego_half_w + 0.3);
  min_right = std::min(min_right, -ego_half_w - 0.3);

  // Ego lane boundaries = funnel from lead vehicle trail.
  // max_left and min_right already include 0.3m margin for ego.
  lead_funnel_.left_lane_boundary_m = max_left;
  lead_funnel_.right_lane_boundary_m = min_right;

  // OCC filter boundary: lane + 0.2 narrow margin
  constexpr double kOccFilterMargin = 0.2;
  lead_funnel_.left_boundary_m = max_left + kOccFilterMargin;
  lead_funnel_.right_boundary_m = min_right - kOccFilterMargin;

  // Virtualize left_left and right_right for grid (same pattern as ComputeDrivableCorridor):
  // left_left  = left_lane + 3.5
  // right_right = right_lane - 3.5
  constexpr double kVirtualLaneWidth = 3.5;
  lead_funnel_.left_left_m = max_left + kVirtualLaneWidth;
  lead_funnel_.right_right_m = min_right - kVirtualLaneWidth;

  lead_funnel_.valid = true;
  lead_funnel_.confidence = std::min(1.0,
      static_cast<double>(left_ys.size()) / 20.0);
  lead_funnel_.trail_count = 1;  // ref_lines from planning are already aggregated/denoised

  locp_lane_manager_.ComputeFunnelCorridor(lead_funnel_);

  AINFO << "locp lead funnel (ref_lines): applied to corridor, "
        << "left_bd=" << lead_funnel_.left_boundary_m
        << " left_lane=" << lead_funnel_.left_lane_boundary_m
        << " right_lane=" << lead_funnel_.right_lane_boundary_m
        << " right_bd=" << lead_funnel_.right_boundary_m
        << " left_left=" << lead_funnel_.left_left_m
        << " right_right=" << lead_funnel_.right_right_m
        << " confidence=" << lead_funnel_.confidence;
}

// Phase 3: Obstacle Prediction

void LocpController::EvaluateGridPrediction() {
  OccupancyGrid& grid = locp_lane_manager_.mutable_occupancy_grid();
  if (!grid.valid || grid.cells.empty()) return;

  // Reset predicted states
  for (auto& cell : grid.cells) {
    cell.predicted_occupied = false;
    cell.predicted_occupy_time_sec = 999.0;
  }

  if (!local_view_.prediction_obstacles) return;

  const auto current_pose = pnc::TruckStateProvider::localize_pose();
  double ego_x = current_pose.x;
  double ego_y = current_pose.y;
  double ego_heading = current_pose.heading;
  const double ego_speed_mps = std::fabs(pnc::TruckStateProvider::speed());
  const double ego_accel_mpss = local_view_.localization
      ? local_view_.localization->linear_acceleration().x()
      : 0.0;

  int pred_obstacle_count = 0;
  for (const auto& obs :
       local_view_.prediction_obstacles->prediction_obstacle()) {
    const int obs_id = obs.has_perception_obstacle()
        ? obs.perception_obstacle().id() : -1;
    
    if (obs.has_perception_obstacle()) {
      const auto& perc = obs.perception_obstacle();
      // if (obs_id == 5050) {
      //    AINFO << "[DEBUG_5050_T0] obs_id=" << obs_id
      //        << " pos=(" << perc.position().x() << ", " << perc.position().y() << ")"
      //        << " width=" << perc.width() << " length=" << perc.length();
      //  }
      const double hw = std::max(0.5, perc.width() * 0.5);
      const double hl = std::max(0.5, perc.length() * 0.5);
      ObstaclePredictedState t0_state;
      t0_state.relative_time_sec = 0.0;
      t0_state.x = perc.position().x();
      t0_state.y = perc.position().y();
      t0_state.half_width = hw;
      t0_state.half_length = hl;
      for (auto& cell : grid.cells) {
        if (cell.predicted_occupied) continue;
        if (ObstacleOverlapsCell(t0_state,
                                  cell.x_min, cell.x_max,
                                  cell.y_min, cell.y_max)) {
          cell.predicted_occupied = true;
          cell.predicted_occupy_time_sec = 0.0;
          AINFO << "locp grid prediction: cell " << static_cast<int>(cell.type)
                << " PREDICTED_OCCUPIED at t=0 by obs_id=" << obs_id
                << " (current position)"
                << " x=[" << cell.x_min << "," << cell.x_max << "]"
                << " y=[" << cell.y_min << "," << cell.y_max << "]";
          //break; checkout all cell 
        }
      }
    }

    auto states = obstacle_predictor_.Predict(obs, ego_x, ego_y, ego_heading);
    if (states.empty()) continue;
    ++pred_obstacle_count;

    for (auto& cell : grid.cells) {
      if (cell.predicted_occupied) continue;
      for (const auto& state : states) {
        if (state.relative_time_sec > obstacle_prediction_horizon_sec_)
          break;
        // Compensate for ego displacement: at time t, ego has moved
        // forward by v0*t + 0.5*a*t^2, so the obstacle's relative x
        // should be reduced by that amount to reflect the future
        // relative position.
        const double t = state.relative_time_sec;
        ObstaclePredictedState corrected_state = state;
        corrected_state.x -= ego_speed_mps * t + 0.5 * ego_accel_mpss * t * t;
        if (ObstacleOverlapsCell(corrected_state,
                                  cell.x_min, cell.x_max,
                                  cell.y_min, cell.y_max)) {
          cell.predicted_occupied = true;
          cell.predicted_occupy_time_sec = std::min(
              cell.predicted_occupy_time_sec, state.relative_time_sec);
          AINFO << "locp grid prediction: cell " << static_cast<int>(cell.type)
                << " PREDICTED_OCCUPIED by obs_id=" << obs_id
                << " at t=" << cell.predicted_occupy_time_sec << "s"
                << " x=[" << cell.x_min << "," << cell.x_max << "]"
                << " y=[" << cell.y_min << "," << cell.y_max << "]";
          break;
        }
      }
    }
  }

  AINFO << "locp grid prediction: evaluated " << pred_obstacle_count
        << " obstacles";
}

bool LocpController::ObstacleOverlapsCell(
    const ObstaclePredictedState& state,
    double cell_x_min, double cell_x_max,
    double cell_y_min, double cell_y_max) {
  // Simple AABB overlap test with obstacle bounding box
  double obs_x_min = state.x - state.half_length;
  double obs_x_max = state.x + state.half_length;
  double obs_y_min = state.y - state.half_width;
  double obs_y_max = state.y + state.half_width;

  const bool x_overlap = obs_x_min < cell_x_max && obs_x_max > cell_x_min;
  const bool y_overlap = obs_y_min < cell_y_max && obs_y_max > cell_y_min;
  // if (state.relative_time_sec == 0.0) {
  //   bool touches_right_cell = (obs_y_max > cell_y_min && obs_y_min < cell_y_max && cell_y_min < -1.0);
  //   if (touches_right_cell) {
  //     AINFO << "[DEBUG_Overlap] obs_box: y[" << obs_y_min << "," << obs_y_max << "]"
  //           << " | cell_y[" << cell_y_min << "," << cell_y_max << "]"
  //           << " | y_overlap=" << y_overlap
  //           << " | half_width=" << state.half_width
  //           << " | center_y=" << state.y;
  //   }
  // }
  return x_overlap && y_overlap;
}
// Unified pre-state-machine enable check

bool LocpController::CheckLtcpWarnEnabled(double vehicle_speed_kph) {
  // LTCP warn uses the wider speed range: locp_min/max_vehicle_speed (10-80).
  // Independent hysteresis from the steering window (10-40).
  const double min_kph = config_.locp_min_vehicle_speed();
  const double max_kph = config_.locp_max_vehicle_speed();
  const bool config_valid =
      std::isfinite(min_kph) && std::isfinite(max_kph) &&
      min_kph >= 0.0 && max_kph > min_kph;

  const bool previous = ltcp_warn_speed_available_;
  if (!config_valid || !std::isfinite(vehicle_speed_kph)) {
    ltcp_warn_speed_available_ = false;
  } else {
    if (ltcp_warn_speed_available_) {
      const double disable_min = min_kph - ltcp_warn_speed_hysteresis_kph_;
      const double disable_max = max_kph + ltcp_warn_speed_hysteresis_kph_;
      if (vehicle_speed_kph < disable_min || vehicle_speed_kph > disable_max) {
        ltcp_warn_speed_available_ = false;
      }
    } else {
      const double enable_min = min_kph + ltcp_warn_speed_hysteresis_kph_;
      const double enable_max = max_kph - ltcp_warn_speed_hysteresis_kph_;
      if (vehicle_speed_kph >= enable_min && vehicle_speed_kph <= enable_max) {
        ltcp_warn_speed_available_ = true;
      }
    }
  }

  if (ltcp_warn_speed_available_ != previous) {
    AINFO << "locp ltcp warn speed availability changed: available="
          << ltcp_warn_speed_available_ << " vehicle_speed_kph="
          << vehicle_speed_kph
          << " min_kph=" << min_kph << " max_kph=" << max_kph
          << " hysteresis_kph=" << ltcp_warn_speed_hysteresis_kph_;
  }
  return ltcp_warn_speed_available_;
}

void LocpController::CheckLocpEnable(LocpInput* input,
                                      bool dominant_left_side) {
  if (input == nullptr) return;

  // ---- Condition 1: speed outside steering window ----
  const bool speed_ok = UpdateSteeringSpeedAvailability(input->v_kph);

  // ---- Condition 2: evasion space available ----
  const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
  const bool bounds_valid = lane_bounds.valid && !lane_bounds.disable_limit;
  const double fallback = std::isfinite(config_.max_offset_no_boundary()) &&
      config_.max_offset_no_boundary() > 0.0
      ? config_.max_offset_no_boundary() : 0.35;
  const double hard_margin =
      config_.locp_hard_boundary_critical_clearance_m();
  constexpr double kMinEvasionClearanceM = 0.15;

  const double available_space = dominant_left_side
      ? (bounds_valid
             ? std::max(0.0, lane_bounds.max_right_allowed_m - hard_margin)
             : fallback)
      : (bounds_valid
             ? std::max(0.0, lane_bounds.max_left_allowed_m - hard_margin)
             : fallback);
  const bool space_ok = (available_space >= kMinEvasionClearanceM);

  // ---- Condition 3: grid not blocking evasion ----
  // Obstacle on left → evade right; obstacle on right → evade left.
  bool grid_ok = true;
  if (occupancy_grid_enabled_ && dominant_left_side) {
    grid_ok = CanEvadeRight();
  } else if (occupancy_grid_enabled_ && !dominant_left_side) {
    grid_ok = CanEvadeLeft();
  }
   // ---- Condition 4: sharp curve suppression ----
  bool curve_ok = true;
  if (local_view_.adc_trajectory) {
      const auto& adc_traj = *local_view_.adc_trajectory;
      double avg_kappa = 0.0;
      int count = 0;
      for (const auto& tp : adc_traj.trajectory_point()) {
          if (tp.relative_time() < 0.0) continue;
          if (tp.relative_time() > 1.0) break;
          if (tp.path_point().has_kappa()) {
              avg_kappa += std::fabs(tp.path_point().kappa());
              ++count;
          }
      }
      if (count > 0) {
          avg_kappa /= count;
          const double eps = 1e-9;
          if (avg_kappa > eps) {
              double radius = 1.0 / avg_kappa;
              // 
              const double kSharpCurveRadiusThreshold =
                  config_.has_locp_sharp_curve_radius_threshold()
                      ? config_.locp_sharp_curve_radius_threshold()
                      : 150.0;
              if (radius < kSharpCurveRadiusThreshold) {
                  curve_ok = false;
                  AWARN << "LOCP suppressed due to sharp curve: radius=" << radius
                        << "m < threshold=" << kSharpCurveRadiusThreshold << "m";
                }
            }
        }
    }

  if (!speed_ok || !space_ok || !grid_ok || !curve_ok) {
    AWARN << "locp enable check FAILED: "
          << "target_side=" << (dominant_left_side ? "left" : "right")
          << " speed_ok=" << speed_ok << "(" << input->v_kph << "kph)"
          << " space_ok=" << space_ok << "(" << available_space << "m)"
          << " grid_ok=" << grid_ok
          << " curve_ok=" << curve_ok
          << " risk=" << RiskLevelName(input->risk);
    input->locp_active_suppressed = true;
  } else {
    input->locp_active_suppressed = false;
  }
}

// Process OCC obstacles: 5-circle near-field + envelope construction

void LocpController::ProcessOccObstacles(
    double ego_speed_mps,
    double lead_vehicle_distance_m,
    const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
    std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
    bool add_envelope_polygons,
    double* left_lat, double* left_lon,
    double* right_lat, double* right_lon,
    bool skip_road_filter) {
  if (envelope_candidate_polygons == nullptr) return;
  if (left_lat == nullptr || left_lon == nullptr ||
      right_lat == nullptr || right_lon == nullptr) return;

  *left_lat  = 10.0;
  *left_lon  = 25.0;
  *right_lat = -10.0;
  *right_lon = 25.0;

  // ---- 5-circle near-field model ----
  const double kLoopDelay = 1.0 / FLAGS_safety_loop_rate;
  const double kEgoSpeed = ego_speed_mps;
  const double kSteeringActuationDelay = 0.1;
  const double kErrorToleranceTime = 0.1;
  const double kEgoDistanceInLoop = std::min(kEgoSpeed * 0.06, 1.0);
  const double kLongitudinalForwardPush =
      std::min(kEgoSpeed *
                   (kLoopDelay + kSteeringActuationDelay + kErrorToleranceTime),
               5.0);
  const double kCompensationStep = (kLongitudinalForwardPush - 0.0) / 4.0;

  const double kCycle1CenterX = 0.0, kCycle1CenterY = 0.0;
  const double kCycle1Radius = 2.5;
  const double kCycle2CenterX = 1.5 + kCompensationStep, kCycle2CenterY = 0.0;
  const double kCycle2Radius = 2.6;
  const double kCycle3CenterX = 3.0 + 2 * kCompensationStep, kCycle3CenterY = 0.0;
  const double kCycle3Radius = 2.7;
  const double kCycle4CenterX = 4.5 + 3 * kCompensationStep, kCycle4CenterY = 0.0;
  const double kCycle4Radius = 2.8;
  const double kCycle5CenterX = 6.0 + kLongitudinalForwardPush, kCycle5CenterY = 0.0;
  const double kCycle5Radius = 3.0;

  const double r1 = (kCycle1Radius + kEgoDistanceInLoop);
  const double r2 = (kCycle2Radius + kEgoDistanceInLoop);
  const double r3 = (kCycle3Radius + kEgoDistanceInLoop);
  const double r4 = (kCycle4Radius + kEgoDistanceInLoop);
  const double r5 = (kCycle5Radius + kEgoDistanceInLoop);

  auto in_circle = [](double px, double py, double cx, double cy, double r2) {
    double dx = px - cx, dy = py - cy;
    return dx * dx + dy * dy <= r2;
  };

  auto is_colliding = [&](double px, double py) {
    return in_circle(px, py, kCycle1CenterX, kCycle1CenterY, r1 * r1) ||
           in_circle(px, py, kCycle2CenterX, kCycle2CenterY, r2 * r2) ||
           in_circle(px, py, kCycle3CenterX, kCycle3CenterY, r3 * r3) ||
           in_circle(px, py, kCycle4CenterX, kCycle4CenterY, r4 * r4) ||
           in_circle(px, py, kCycle5CenterX, kCycle5CenterY, r5 * r5);
  };

  // ---- Polygon boundary ----
  const double kLateralBoundary = 6.0;
  const double polygon_center_forward_boundary_m =
      std::max(std::max(kEgoSpeed * 1.2 + vehicle_length_, 10.0),
               lead_vehicle_distance_m - 1.0);
  const double polygon_center_rear_boundary_m =
      rear_axle_to_center_ - 0.5 * vehicle_length_;

  if (occ_obstacles.empty()) {
    AINFO << "No OCC obstacles in road.";
    return;
  }

  for (const auto& occ_obstacle : occ_obstacles) {
    const auto& polygon_points = occ_obstacle.points();
    double polygon_center_x = 0.0;
    double polygon_center_y = 0.0;
    for (const auto& occ_point : polygon_points) {
      polygon_center_x += occ_point.x();
      polygon_center_y += occ_point.y();
    }
    if (!polygon_points.empty()) {
      const double inv = 1.0 / static_cast<double>(polygon_points.size());
      polygon_center_x *= inv;
      polygon_center_y *= inv;
    }
    if (polygon_points.empty() ||
        polygon_center_x > polygon_center_forward_boundary_m ||
        polygon_center_x < polygon_center_rear_boundary_m ||
        std::fabs(polygon_center_y) > kLateralBoundary) {
      continue;
    }

    // Road boundary filter.
    // LTCP targets skip this filter because they have already been
    // pre-selected as relevant by the perception fusion module.
    if (occ_road_filter_enabled_ && !skip_road_filter &&
        (polygon_center_y > occ_filter_left_y_ ||
         polygon_center_y < occ_filter_right_y_)) {
      AINFO << "locp occ road filter: skipped polygon center_y="
            << polygon_center_y << " (bounds: left=" << occ_filter_left_y_
            << " right=" << occ_filter_right_y_ << ")";
      continue;
    }

    // Intrusion filter: skip obstacles whose lateral overlap with ego
    // exceeds the threshold (large overlap → AEB/AES domain).
    if (intrusion_filter_enabled_) {
      double poly_min_y = polygon_points[0].y();
      double poly_max_y = polygon_points[0].y();
      for (const auto& pt : polygon_points) {
        poly_min_y = std::min(poly_min_y, pt.y());
        poly_max_y = std::max(poly_max_y, pt.y());
      }
      const double ego_half_w = vehicle_width_ * 0.5;
      const double overlap =
          std::min(ego_half_w, poly_max_y) -
          std::max(-ego_half_w, poly_min_y);
      if (overlap > intrusion_threshold_m_) {
        // Build a detailed dump of all polygon points to diagnose
        // where poly_max_y=0 comes from (e.g. perception clipping).
        std::ostringstream pts_dump;
        pts_dump << "[";
        for (size_t i = 0; i < polygon_points.size(); ++i) {
          if (i > 0) pts_dump << ",";
          pts_dump << "(" << polygon_points[i].x()
                   << "," << polygon_points[i].y() << ")";
        }
        pts_dump << "]";
        AINFO << "locp intrusion filter: skipped polygon, overlap="
              << overlap << "m > threshold=" << intrusion_threshold_m_
              << "m (ego_half_w=" << ego_half_w
              << " poly_y=[" << poly_min_y << "," << poly_max_y << "]"
              << " obs_id=" << occ_obstacle.id()
              << " n_pts=" << polygon_points.size()
              << " pts=" << pts_dump.str() << ")";
        continue;
      }
    }

    EgoEnvelopeOccPolygon envelope_polygon{};
    for (const auto& occ_point : polygon_points) {
      const double point_x = occ_point.x();
      const double point_y = occ_point.y();

      envelope_polygon.points.emplace_back(point_x, point_y);
      if (!is_colliding(point_x, point_y)) continue;

      // Use a reduced threshold so that obstacle vertices with slight
      // overlap into ego width (≤ intrusion_threshold_m) are still
      // assigned to the correct side.  The intrusion filter already
      // guarantees overlap ≤ threshold at this point.
      const double half_w = vehicle_width_ * 0.5;
      const double lat_threshold =
          std::max(0.0, half_w - intrusion_threshold_m_);

      if (point_y > lat_threshold) {
        if (point_y < *left_lat) {
          *left_lat = point_y;
          *left_lon = point_x;
        }
      } else if (point_y < -lat_threshold) {
        if (point_y > *right_lat) {
          *right_lat = point_y;
          *right_lon = point_x;
        }
      }
    }
    if (envelope_polygon.points.size() > 2U && add_envelope_polygons) {
      envelope_candidate_polygons->push_back(std::move(envelope_polygon));
    }
  }
}

// =============================================================================
// Compute longitudinal TTC with acceleration (quadratic solver)
// =============================================================================

double LocpController::ComputeLongitudinalTtc(
    double ego_speed_mps, double ego_accel_mpss,
    double target_x_m, double target_vx_mps, double target_ax_mpss,
    double ego_front_offset_m) {
  // In ego frame: ego at (0,0), target at (x, y).
  // Ego origin is rear axle; collision occurs at front bumper.
  // Effective distance = target_x - ego_front_offset.
  // Collision when:
  //   ego_front_offset + ego_speed·t + 0.5·ego_accel·t²
  //     = target_x + target_vx·t + 0.5·target_ax·t²
  //   → 0.5·Δa·t² + Δv·t + Δx = 0
  //   where Δx = target_x - ego_front_offset
  const double dx = target_x_m - ego_front_offset_m;
  const double dv = target_vx_mps - ego_speed_mps;
  const double da = target_ax_mpss - ego_accel_mpss;

  constexpr double kInf = std::numeric_limits<double>::infinity();

  // Target ahead (dx > 0) and pulling away (dv >= 0) → no threat
  if (dx > 0.0 && dv >= 0.0 && da >= 0.0) return kInf;

  // Target behind (dx < 0) and falling behind (dv <= 0) → no threat
  if (dx < 0.0 && dv <= 0.0 && da <= 0.0) return kInf;

  // Linear case: da ≈ 0
  if (std::fabs(da) < 1e-9) {
    // dv == 0 means constant distance, no collision
    if (std::fabs(dv) < 1e-9) return kInf;
    const double t = -dx / dv;
    // t must be positive (future collision)
    return (t > 0.0) ? t : kInf;
  }

  // Quadratic: 0.5·da·t² + dv·t + dx = 0
  const double disc = dv * dv - 2.0 * da * dx;
  if (disc < 0.0) return kInf;  // no real roots

  const double sqrt_disc = std::sqrt(disc);
  // Two roots: t = (-dv ± sqrt_disc) / da
  const double t1 = (-dv - sqrt_disc) / da;
  const double t2 = (-dv + sqrt_disc) / da;

  // Return the smallest positive root
  if (t1 > 0.0 && t2 > 0.0) return std::min(t1, t2);
  if (t1 > 0.0) return t1;
  if (t2 > 0.0) return t2;
  return kInf;  // no positive root → no future collision
}

// =============================================================================
// For LTCP selected obs id ，Evaluate adc trajectory collision with id
// =============================================================================
PlannerTrajectoryRisk LocpController::EvaluatePlannerTrajectoryAgainstTarget(
    const planning::ADCTrajectory* adc_trajectory,
    int target_obs_id,
    double max_horizon_sec) {
    
    PlannerTrajectoryRisk result;
    if (!adc_trajectory || adc_trajectory->trajectory_point_size() < 2 ||
        target_obs_id <= 0 || !ego_envelope_collision_enabled_) {
        return result;
    }

    if (!local_view_.prediction_obstacles) {
        return result;
    }

    // 
    const pnc::PredictionObstacle* target_pred_obs = nullptr;
    for (const auto& pred_obs : local_view_.prediction_obstacles->prediction_obstacle()) {
        if (pred_obs.has_perception_obstacle() &&
            pred_obs.perception_obstacle().id() == target_obs_id) {
            target_pred_obs = &pred_obs;
            break;
        }
    }
    if (!target_pred_obs) {
        return result;
    }

    // 
    double half_length = 1.0, half_width = 0.8;
    if (target_pred_obs->has_perception_obstacle()) {
        const auto& perc = target_pred_obs->perception_obstacle();
        half_length = std::max(0.5, perc.length() * 0.5);
        half_width = std::max(0.5, perc.width() * 0.5);
    }

    // 
    if (target_pred_obs->prediction_trajectory_size() == 0) {
        return result;
    }
    const auto& pred_traj = target_pred_obs->prediction_trajectory(0);
    const auto& traj = pred_traj.trajectory();

    // 
    std::vector<ObstaclePredictedState> predicted_states;
    for (int j = 0; j < traj.trajectory_point_size(); ++j) {
        const auto& tp = traj.trajectory_point(j);
        if (tp.relative_time() > max_horizon_sec) break;
        ObstaclePredictedState state;
        state.relative_time_sec = tp.relative_time();
        state.x = tp.path_point().x();
        state.y = tp.path_point().y();
        state.heading_rad = tp.path_point().theta();
        state.half_length = half_length;
        state.half_width = half_width;
        predicted_states.push_back(state);
    }

    if (predicted_states.empty()) {
        return result;
    }

    // 
    std::vector<EgoEnvelopeOccPolygon> target_polygons;
    for (const auto& state : predicted_states) {
        EgoEnvelopeOccPolygon polygon;
        polygon.relative_time_sec = state.relative_time_sec;
        polygon.original_index = -1;
        const double cos_h = std::cos(state.heading_rad);
        const double sin_h = std::sin(state.heading_rad);
        const double hl = state.half_length;
        const double hw = state.half_width;
        polygon.points = {
            pnc::Vec2d(state.x + hl * cos_h - hw * sin_h,
                       state.y + hl * sin_h + hw * cos_h),
            pnc::Vec2d(state.x + hl * cos_h + hw * sin_h,
                       state.y + hl * sin_h - hw * cos_h),
            pnc::Vec2d(state.x - hl * cos_h + hw * sin_h,
                       state.y - hl * sin_h - hw * cos_h),
            pnc::Vec2d(state.x - hl * cos_h - hw * sin_h,
                       state.y - hl * sin_h + hw * cos_h),
        };
        target_polygons.push_back(polygon);
    }

    // 
    std::vector<EgoPredictedState> planner_states;
    const auto& adc_traj = *adc_trajectory;
    for (const auto& tp : adc_traj.trajectory_point()) {
        if (tp.relative_time() > max_horizon_sec) break;
        EgoPredictedState state;
        state.relative_time_sec = tp.relative_time();
        state.rear_axle_x = tp.path_point().x();
        state.rear_axle_y = tp.path_point().y();
        state.heading_rad = tp.path_point().has_theta() ? tp.path_point().theta() : 0.0;
        planner_states.push_back(state);
    }
    if (planner_states.size() < 2) {
        return result;
    }

    // 
    EgoEnvelopeCollisionResult collision_result =
        ego_envelope_collision_checker_.Check(planner_states, target_polygons);

    // result.collision_detected = collision_result.collision &&
    //     collision_result.ttc_sec <= collision_ttc_threshold_sec_;
    // result.min_ttc_sec = collision_result.collision ? collision_result.ttc_sec : 999.0;
    double effective_ttc = collision_result.ttc_sec;
    if (!std::isfinite(effective_ttc) || std::signbit(effective_ttc)) {
        effective_ttc = 1e5;
    }
    result.collision_detected = collision_result.collision &&
                            effective_ttc <= collision_ttc_threshold_sec_;
    result.min_ttc_sec = effective_ttc;

    result.collision_x = collision_result.collision_x;
    result.collision_y = collision_result.collision_y;
    result.collision_side = collision_result.side;
    result.collision_polygon_index = collision_result.collision_polygon_index;

    if (result.collision_detected) {
        AWARN << "Planner trajectory collision with LTCP target ID=" << target_obs_id
              << " TTC=" << result.min_ttc_sec
              << " side=" << static_cast<int>(result.collision_side)
              << " collision_pos=(" << result.collision_x << "," << result.collision_y << ")";
    }

    return result;
}

}  // namespace safety
}  // namespace deepway