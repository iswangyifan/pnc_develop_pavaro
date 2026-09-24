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
  pred_obs_envelope_collision_enabled_ =
      config_.has_enable_locp_pred_obs_envelope_collision()
          ? config_.enable_locp_pred_obs_envelope_collision() : false;
  occ_detection_enabled_ = config_.has_enable_locp_occ_detection()
      ? config_.enable_locp_occ_detection() : true;
  ltcp_envelope_collision_enabled_ =
      config_.has_enable_locp_ltcp_envelope_collision()
          ? config_.enable_locp_ltcp_envelope_collision() : false;
  ltcp_envelope_collision_horizon_sec_ =
      config_.has_locp_ltcp_envelope_collision_horizon_sec()
          ? config_.locp_ltcp_envelope_collision_horizon_sec() : 3.0;
  AINFO << "locp obstacle prediction: enabled="
        << obstacle_prediction_enabled_
        << " horizon=" << obstacle_prediction_horizon_sec_
        << " time_step=" << obstacle_prediction_time_step_sec_
        << " pred_obs_ttc_max_sec=" << pred_obs_ttc_max_sec_
        << " pred_obs_envelope_collision=" << pred_obs_envelope_collision_enabled_
        << " front_ltcp_trigger=" << front_ltcp_trigger_enabled_
        << " occ_detection=" << occ_detection_enabled_
        << " ltcp_envelope_collision=" << ltcp_envelope_collision_enabled_
        << " ltcp_envelope_horizon=" << ltcp_envelope_collision_horizon_sec_;

  // ---- Intrusion Filter config ----
  intrusion_filter_enabled_ = config_.has_enable_locp_intrusion_filter()
      ? config_.enable_locp_intrusion_filter() : true;
  intrusion_threshold_m_ = config_.has_locp_intrusion_threshold_m()
      ? config_.locp_intrusion_threshold_m() : 0.5;
  intrusion_filter_ttc_enabled_ = config_.has_locp_intrusion_filter_ttc()
      ? config_.locp_intrusion_filter_ttc() : true;
  intrusion_ttc_max_sec_ = config_.has_locp_intrusion_ttc_max_sec()
      ? config_.locp_intrusion_ttc_max_sec() : 3.0;
  if (intrusion_threshold_m_ < 0.0) {
    AWARN << "locp intrusion filter threshold " << intrusion_threshold_m_
          << "m < 0, clamping to 0.0";
    intrusion_threshold_m_ = 0.0;
  }
  AINFO << "locp intrusion filter: enabled=" << intrusion_filter_enabled_
        << " threshold=" << intrusion_threshold_m_ << "m"
        << " ttc_filter=" << intrusion_filter_ttc_enabled_
        << " ttc_max_sec=" << intrusion_ttc_max_sec_;

  // ---- Trailer rear 5-circle model config ----
  trailer_rear_circle_enabled_ = config_.has_enable_locp_trailer_rear_circle()
      ? config_.enable_locp_trailer_rear_circle() : true;
  AINFO << "locp trailer rear 5-circle: enabled="
        << trailer_rear_circle_enabled_;

  // ---- Frenet planner config ----
  frenet_planner_.set_enable_debug_log(config_.enable_frenet_debug_log());
  AINFO << "locp use_frenet_planner = " << use_frenet_planner_;
  AINFO << "locp frenet_recovery_completion_l_threshold = "
        << frenet_recovery_completion_l_threshold_;
  AINFO << "locp frenet_recovery_timeout_sec = "
        << frenet_recovery_timeout_sec_;

  AINFO << "locp init success. ";
  return true;
}

bool LocpController::Process(const LocalView& local_view,
                             pnc::SafetyOutput* const safety) {
  local_view_ = local_view;
  AINFO << "locp_sequence number: " << safety->header().sequence_num();
  debug_data_ = LocpDebugData{};
  debug_data_.predicted_ttc_sec = no_collision_ttc_sec_;

  LocpSensorData sensor;
  LocpEnvironment env;
  LocpObstacleResult obstacles;
  LocpRiskAssessment risk;
  LocpStateDecision decision;
  LocpSteeringResult steering;

  if (PrepareInputData(sensor, *safety) !=
      LocpPrepareStatus::kReady) {
    return true;
  }
  UpdateEnvironment(sensor, env, safety);
  DetectObstacles(sensor, obstacles, safety);
  AssessRisk(sensor, obstacles, risk, safety);
  RunStateMachine(sensor, decision);
  GenerateSteeringCommand(sensor, risk, decision, steering, safety);
  PostProcessOutput(risk, steering, safety);
  WriteDebugOutput(safety);
  return true;
}

pnc::SafetyOutput::RiskLevel LocpController::ComputeRisk() {
  return pnc::SafetyOutput::NO_RISK;
}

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
  ResetTrajectoryState();
}

}  // namespace safety
}  // namespace deepway
