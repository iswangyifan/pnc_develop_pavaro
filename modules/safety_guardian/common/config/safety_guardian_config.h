/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_H_

#include <cstddef>
#include <cstdint>
#include <vector>

#include "common/permission/control_permission.h"
#include "common/risk/risk_common.h"
#include "common/world/native_speed_kalman.h"

namespace deepway {
namespace safety_guardian {

// ---------------------------------------------------------------------------
// Runtime / gate
// ---------------------------------------------------------------------------

struct StagePipelineConfig {
  // Disabled stages still Init(); flag only skips Execute.
  bool context_build_enabled = true;
  bool risk_assessment_enabled = true;
  bool response_action_enabled = true;
};

struct ControlPermissionConfig {
  ControlPermissionLevel configured_level =
      ControlPermissionLevel::LONGITUDINAL_BRAKE;
  double recovery_stable_sec = 1.0;
};

struct RiskConfig {
  // Hold after raw trigger drops (alarms + model issues).
  double min_alarm_hold_sec = 1.5;
  // Only source-qualified, evaluated collision evidence can use this fast path.
  std::size_t critical_confirm_frames = 1;
  double confirmation_max_gap_sec = 1.0;
  // Ordinary perception vehicles / VRUs must strictly exceed this track count
  // before their evidence may reach IMMINENT. OCC / barriers / leads exempt.
  std::size_t min_obstacle_tracking_times_for_upgrade = 2;
  // Forward gap thresholds relative to the speed-dependent safety distance.
  double imminent_safety_distance_ratio = 1.0;
  double critical_safety_distance_ratio = 0.5;
  // Oncoming collision grading uses TTC instead of the following-car model.
  double oncoming_imminent_ttc_sec = 2.5;
  double oncoming_critical_ttc_sec = 1.5;
};

// ---------------------------------------------------------------------------
// Context build
// ---------------------------------------------------------------------------

struct InputConfig {
  double topic_timeout_sec = 1.0;
};

struct WorldModelConfig {
  double topic_timeout_sec = 1.0;
  double prediction_future_tolerance_sec = 0.5;
  // Temporarily disable lane topology calculation by default.
  bool enable_lane_topology = false;
  // Keep the last valid lane topology for debug visualization after the
  // current frame temporarily loses all topology matches.
  double lane_topology_hold_sec = 1.0;
  double history_retain_length_m = 50.0;
  double history_min_point_spacing_m = 0.2;
  // Debug only (ELK tests): shift road-boundary lines (ROAD_BOUNDARY / CURB /
  // GUARDRAIL) along their normal in the SG world model. Positive moves the
  // boundary toward ego (narrower road). Planning and OCC are unaffected.
  bool debug_road_boundary_offset_enabled = false;
  double debug_road_boundary_left_offset_m = 0.0;
  double debug_road_boundary_right_offset_m = 0.0;
  // Debug only: shift the followed lead and its matched perception obstacle
  // backward along the lead heading in the SG input (positive = closer to
  // ego). Planning is unaffected; the shifted lead is also published on the
  // virtual-scene topic as obstacle 99990.
  bool debug_lead_backward_offset_enabled = false;
  double debug_lead_backward_offset_m = 0.0;
};

struct SceneRecognitionConfig {
  bool enabled = true;
  double topic_timeout_sec = 1.0;
};

struct EgoPredictedTrajectoryConfig {
  bool enabled = true;
  double sample_dt_sec = 0.2;
  double max_horizon_sec = 4.0;
  double coarse_window_sec = 1.0;
  double speed_filter_time_constant_sec = 0.3;
  double acceleration_filter_time_constant_sec = 1.0;
  // Yaw-rate EMA after optional sanitize (0 = pass-through).
  double yaw_rate_filter_time_constant_sec = 0.3;
  double acceleration_deadband_mps2 = 0.12;
  double max_filter_gap_sec = 1.0;
  // Sanitize before EMA. Independent switches; both default off.
  bool yaw_rate_steer_delta_table_enabled = false;
  bool yaw_rate_steer_bicycle_band_enabled = false;
  // Bicycle band half-width (rad/s) around steady-state ω.
  double yaw_rate_steer_bicycle_abs_tol_radps = 0.06;
  double yaw_rate_steer_validate_min_speed_mps = 1.0;
  // Symmetric |Δω| when |Δsteer| < eps (rad/s).
  double yaw_rate_steer_delta_deadzone_radps = 0.01;
  // |Δsteer| below this (deg) treated as no steer change.
  double yaw_rate_steer_delta_eps_deg = 0.3;
  // 2D table: (speed_mps, |Δsteer|_deg) → max |Δω| (rad/s), row-major.
  std::vector<double> yaw_rate_steer_delta_speed_mps = {1.0, 5.0, 10.0, 20.0};
  std::vector<double> yaw_rate_steer_delta_abs_deg = {0.0, 5.0, 10.0, 20.0,
                                                     40.0};
  std::vector<double> yaw_rate_steer_delta_max_dw_radps = {
      // |Δδ|:  0      5      10     20     40
      /* 1 */ 0.00, 0.01, 0.02, 0.04, 0.06,
      /* 5 */ 0.00, 0.015, 0.03, 0.06, 0.09,
      /*10 */ 0.00, 0.02, 0.04, 0.08, 0.12,
      /*20 */ 0.00, 0.025, 0.05, 0.10, 0.15};
};

struct EgoCapabilityLimitsConfig {
  // Signed max brake accel (m/s^2), typically negative. Legacy positive
  // magnitude is still accepted and negated in EgoCapabilityLimitsTask.
  double max_brake_deceleration_mps2 = -5.0;
  double max_lateral_acceleration_mps2 = 3.0;
  double max_abs_steering_deg = 900.0;
  double max_abs_steering_rate_degps = 550.0;
  double brake_reaction_time_sec = 0.3;
  double minimum_stop_distance_m = 1.0;
};

using SafetyEnvelopeConfig = EgoCapabilityLimitsConfig;

struct EgoRegionMapConfig {
  bool enabled = true;
  double trailer_freshness_sec = 1.0;

  // Front blind strip from the bumper: ego width, along path attitude.
  // Far-s is min(front_blind_length_m, along-trajectory gap from the bumper
  // to the first centerline entry into the lead box). Ego-heading min-x is
  // not used. A braking stop does not shorten it. Body overlap is excluded
  // later by ClassifyRegions (ego_body exclusive).
  double front_blind_length_m = 7.0;

  // Front driving corridor along planning path, starting at the bumper.
  // front_driving_max_s_m caps length ahead of the bumper. With timed ego
  // prediction samples, far length is also capped by horizon travel
  // (last.path_s - first.path_s); absolute end = bumper_s + that length.
  // Timed samples are axle-origin — do not treat last.path_s as the end.
  double front_driving_lateral_offset_m = 0.5;
  double front_driving_max_s_m = 80.0;
  double front_driving_stop_speed_mps = 0.2;
  // When the paved trajectory enters the lead box, cap the front driving
  // corridor at that path-s. Cut-in and the high-risk forward cap use this
  // same far-s. Crossing does not: bumper+horizon / planning stop only.
  // No intersection means no clamp.
  bool front_driving_clamp_to_lead = true;
  double front_driving_lead_bound_margin_m = 0.0;

  // Rear box lane width. The box is straight back from the tail along the
  // body heading for history_retain_length_m; it does not follow history.
  double default_lane_width_m = 3.75;
  double max_lane_width_m = 5.0;
  double rear_lane_count = 3.0;

  // Wide side bands: front and rear stay flush with the bumper and the
  // tractor/trailer tail. A positive value still extends ahead of the bumper.
  double side_longitudinal_extend_m = 0.0;
  double side_adjacent_lane_count = 1.0;
  double high_risk_lateral_m = 2.0;
  // High-risk strip: body rear is flush with the tail by default; forward
  // cap follows planning path up to this length, shortened by driving stop /
  // along-trajectory lead entry / corridor_end_s.
  double high_risk_front_extend_m = 8.0;
  double high_risk_rear_extend_m = 0.0;

  // Crossing funnel / cut-in corridor. Cut-in far-s follows front_driving
  // (including the along-trajectory lead entry). Crossing far-s is max_s /
  // planning stop only.
  double crossing_ttc_sec = 2.5;
  double crossing_max_speed_kph = 25.0;
  double cut_in_adjacent_lane_count = 1.0;
};

enum class ObstacleDirectionSource : uint8_t {
  kNative = 0,
  kKalman = 1,
  kFitted = 2,
};

inline const char* ObstacleDirectionSourceName(ObstacleDirectionSource source) {
  switch (source) {
    case ObstacleDirectionSource::kNative:
      return "native";
    case ObstacleDirectionSource::kKalman:
      return "kalman";
    case ObstacleDirectionSource::kFitted:
      return "fitted";
  }
  return "kalman";
}

struct PredictionObstacleProcessingConfig {
  NativeSpeedKalmanOptions speed_accel;
  // Display historical Frenet fit; history_fit collision mode also computes it.
  bool frenet_fit_debug_enabled = false;
  double static_speed_threshold_mps = 0.2;
  double static_prediction_displacement_threshold_m = 0.5;
  // Drop fusion_state==2 (radar-only) or 0 (unset) when is_debug_obstacle!=1.
  // Primary tracks (is_debug_obstacle==1) stay in processed even if radar-only
  // or unset.
  bool drop_radar_only = true;
  // After pose alignment, advance moving obstacles (>= 0.5 m/s, not static) by
  // their own velocity from measurement time to the current ego pose time
  // (0 < dt <= 0.5 s), shifting prediction times to match. Same as planning
  // enable_obstacle_time_alignment.
  bool time_alignment_enabled = false;  // TMP_BASELINE
  // Crossing ROI second gate: lateral closing toward ego (m/s).
  double crossing_min_lat_closing_mps = 0.3;
  // Soft (longitudinal) TTC safety buffer subtracted from bumper gap (m).
  double ttc_safety_margin_m = 0.8;
  // Timestamp-aligned, ego-motion-compensated history of observed positions.
  double history_window_sec = 1.0;
  std::size_t fitted_min_points = 4;
  double fitted_min_dt_sec = 0.6;
  double fitted_min_displacement_m = 0.5;
  // Historical direction / path is usable only above this fitted speed.
  // Prediction speed magnitude continues to come from the native velocity.
  double fitted_min_speed_mps = 1.0;
  bool risk_triggered_frenet_fit_enabled = true;
  double risk_triggered_frenet_fit_hold_sec = 0.5;
  // History classification is independent of fitted_min_displacement_m.
  double history_static_speed_mps = 0.2;
  double history_moving_speed_mps = 0.5;
  double history_static_max_displacement_m = 0.5;
  // Legacy configuration only; XY/Frenet residuals are diagnostic values.
  double history_fit_residual_gate_m = 0.3;
  double history_max_sample_gap_sec = 0.5;
  double history_max_dimension_change_m = 0.5;
  double history_max_dimension_change_ratio = 0.1;
  double history_pose_max_extrapolation_sec = 0.1;
  std::size_t history_static_confirm_samples = 3;
  std::size_t history_moving_confirm_samples = 3;
  // Ego-frame CA Kalman for obstacle lon/lat (p, v, a). Position is trusted;
  // radar velocity is down-weighted and innovation-gated.
  double kinematic_min_dt_sec = 1.0e-3;
  double kinematic_max_dt_sec = 0.5;
  double kinematic_lon_jerk_std = 5.0;
  double kinematic_lat_jerk_std = 2.0;
  double kinematic_lon_pos_std_m = 0.6;
  double kinematic_lat_pos_std_m = 0.4;
  double kinematic_lon_vel_std_mps = 1.0;
  double kinematic_lat_vel_std_mps = 5.0;
  double kinematic_lon_vel_gate_mps = 8.0;
  double kinematic_lat_vel_gate_mps = 4.0;
  double kinematic_lon_accel_limit_mps2 = 6.0;
  double kinematic_lat_accel_limit_mps2 = 4.0;
  // Suppress legacy normal acceleration when |SL_l| (or |y|) >= this, or
  // in side regions. Tangential acceleration is retained. <=0 disables |l|.
  double kinematic_zero_ay_abs_l_m = 2.5;
};

struct FreeSpaceConfig {
  bool enabled = false;
  // Static OCC polygons in SL occupancy. Independent of occ.collision_enabled.
  bool occ_enabled = false;
  double max_consider_path_s_m = 80.0;
  double sample_step_m = 1.0;
  double road_boundary_search_s_window_m = 5.0;
  bool use_default_boundary_when_missing = false;
  double default_left_boundary_l_m = 4.0;
  double default_right_boundary_l_m = -4.0;
  double static_obstacle_speed_threshold_mps = 0.2;
  double obstacle_longitudinal_margin_m = 0.0;
  double obstacle_lateral_margin_m = 0.0;
  double min_free_interval_width_m = 0.0;
};

struct TrailerCollisionConfig {
  bool enabled = true;
  // Fallback only. LoadSafetyGuardianConfig overwrites from TruckConfigProvider
  // when truck_config.pb.txt is present (hitch, wheel_base, overhangs, width).
  double tractor_rear_axle_to_hitch_m = 0.3;
  double hitch_to_trailer_axle_m = 9.0;
  double trailer_front_offset_m = 9.85;
  double trailer_rear_offset_m = 3.07;
  double trailer_half_width_m = 1.3;
};

// Tractor + trailer body box. Unique geometry source for region map,
// collision, OCC, planning monitor, and lateral escape.
struct EgoGeometryConfig {
  // Tractor box about the drive-axle origin. Fallback; overwritten from
  // TruckConfigProvider when truck_config.pb.txt is present.
  double ego_half_width_m = 1.3;
  double ego_front_offset_m = 6.521;
  double ego_rear_offset_m = 1.454;
  // Four-side inflate of predicted occupancy (tractor + trailer) used by
  // collision queries and occupancy visualization. Not region-map geometry.
  double collision_buffer_m = 0.2;
  TrailerCollisionConfig trailer;
};

// ---------------------------------------------------------------------------
// Risk assessment
// ---------------------------------------------------------------------------

struct PlanningTrajectorySanityConfig {
  bool enabled = true;
  double topic_timeout_sec = 1.0;
  std::size_t min_trajectory_point_count = 2;
  double min_trajectory_horizon_sec = 0.5;
  double max_time_gap_sec = 0.5;
  double max_distance_gap_m = 20.0;
  double max_speed_mps = 45.0;
  double min_speed_mps = -0.1;
  double max_abs_accel_mps2 = 8.0;
  double max_abs_kappa = 0.25;
  double min_delta_s = -0.2;
  double min_delta_time_sec = -1.0e-3;
};

// One sway OR-channel: signed scalar half-cycle + peak-to-peak gates.
struct SwayChannelConfig {
  // Half-cycle exceed gate (|x| > thresh). Units: deg / m / deg/s by channel.
  double thresh = 0.0;
  std::size_t warn_count = 3;
  std::size_t brake_count = 5;
  // Peak-to-peak over sway_total_window_sec for warn / brake.
  double warn_ptp = 0.0;
  double brake_ptp = 0.0;
  // EMA alpha per frame; <=0 disables filtering.
  double filter_alpha = 0.7;
};

inline SwayChannelConfig MakeSwayChannel(double thresh, double warn_ptp,
                                         double brake_ptp) {
  SwayChannelConfig channel;
  channel.thresh = thresh;
  channel.warn_ptp = warn_ptp;
  channel.brake_ptp = brake_ptp;
  return channel;
}

struct PlanningMonitorConfig {
  bool enabled = true;
  bool planner_sway_enabled = true;
  // False keeps sway at WARNING and disables the level-two brake alarm.
  bool sway_upgrade_enabled = true;
  bool planner_crosslane_enabled = true;
  // Align safety_monitor FLAGS_enable_planner_crosslane_follow_mode: skip
  // crosslane while chassis ipts_function_mode_req == TRAJ_FOLLOW (2).
  bool skip_crosslane_in_follow_mode = true;
  // Shared oscillation windows (heading / lat / corner / yaw_rate).
  double sway_pair_window_sec = 6.0;
  double sway_total_window_sec = 14.0;
  double sway_min_half_cycle_sec = 0.4;
  // Clear/suppress while planning LaneChangeStatus PREPARE(2)/CHANGE(3)
  // or emergency pull-over lane-change stage.
  bool sway_suppress_on_lane_change = true;
  // Clear/suppress while exclusive chassis blinker or planning turn_signal.
  bool sway_suppress_on_turn_signal = true;
  // Sway-only speed floor (m/s), strictly greater. Road-departure may use
  // planning_monitor.min_ego_speed_mps separately.
  double sway_min_ego_speed_mps = 3.0;
  // Ch1: path heading error ψ (deg).
  SwayChannelConfig sway_heading = MakeSwayChannel(2.0, 5.0, 10.0);
  // Ch2: path lateral error l (m).
  SwayChannelConfig sway_lat = MakeSwayChannel(0.15, 0.4, 0.8);
  // Ch3: signed FL/FR corner excess over half-width (m); also magnitude gates.
  SwayChannelConfig sway_corner = MakeSwayChannel(0.10, 0.25, 0.40);
  // Ch3 magnitude on excess = max(|d_FL|,|d_FR|) - ego_half_width.
  double sway_corner_warn_dev_m = 0.20;
  double sway_corner_brake_dev_m = 0.28;
  std::size_t sway_corner_dev_hold_frames = 2;
  // Ch4: ego yaw_rate (deg/s) oscillation + absolute magnitude gates.
  SwayChannelConfig sway_yaw = MakeSwayChannel(4.0, 10.0, 16.0);
  // Type B joint-mag: |yaw| warn/brake (deg/s).
  double sway_yaw_warn_abs_dps = 8.0;
  double sway_yaw_brake_abs_dps = 11.0;
  std::size_t sway_yaw_abs_hold_frames = 2;
  // Type B: block joint-mag after corner_signed same-sign longer than this
  // (sec). <=0 disables the gate.
  double sway_mag_max_same_sign_sec = 1.5;
  // Type C: single large half-cycle (1+ osc event + large excess/ptp + yaw).
  bool sway_single_swing_enabled = true;
  std::size_t sway_single_swing_min_events = 1;
  double sway_single_swing_excess_m = 0.35;
  double sway_single_swing_ptp_m = 0.0;
  double sway_single_swing_yaw_peak_dps = 4.0;
  double sway_single_swing_yaw_window_sec = 2.5;
  double crosslane_boundary_margin_m = 0.0;
  double crosslane_continuous_sec = 2.0;
  double crosslane_window_sec = 5.0;
  double crosslane_duration_threshold_sec = 3.0;
  double crosslane_nominal_period_sec = 0.1;
  double crosslane_max_delta_time_sec = 1.0;
  double crosslane_max_abs_sample_x_m = 2.0;
  double crosslane_max_abs_lane_l_m = 5.0;
  bool road_departure_enabled = true;
  // False keeps road departure at WARNING, including observer confirmation.
  bool road_departure_upgrade_enabled = true;
  // Road departure, sway, and crosslane require ego speed strictly above this.
  double min_ego_speed_mps = 1.0;
  // Current-body warning margins (lane/freespace and OCC guardrail respectively).
  double road_departure_margin_m = 0.15;
  double road_departure_occ_guardrail_margin_m = 0.6;
  // Predicted-body margins used for TTC escalation, independent of warning.
  double road_departure_upgrade_margin_m = 0.15;
  double road_departure_occ_guardrail_upgrade_margin_m = 0.15;
  // Prediction channel (ELKA): when false, the future-departure check only
  // uses physical road boundaries (ROAD_BOUNDARY / CURB / GUARDRAIL lane
  // lines) and ignores OCC guardrail (type=3/sub_type=28) polylines.
  bool road_departure_predicted_occ_guardrail_enabled = false;
  // Prediction report window (s): a future-departure hit is only reported when
  // its earliest TTC is at or below this.  The yaw-rate extrapolation runs to
  // the full ego horizon (4 s, sample_dt 0.2 s) while the predicted-body margin
  // is only road_departure_upgrade_margin_m (0.15 m): any persistent yaw rate
  // above ~1 deg/s -- ordinary curve following and the lane-keeping trim of a
  // straight road -- meets that margin seconds ahead, so far-ahead hits are
  // extrapolation noise rather than a departure.  Keeps the HMI warning and the
  // ledger evidence meaningful.  Must stay at or above
  // elka.prediction_imminent_ttc_sec or a future departure could never escalate
  // to IMMINENT and ELKA could never arm; PlanningMonitorTask clamps it up to
  // that value.  <=0 keeps the legacy ungated behavior (report any hit).
  double road_departure_prediction_report_ttc_sec = 2.0;
  std::size_t road_departure_consecutive_frames = 3;
  double road_departure_max_abs_sample_x_m = 5.0;
  double road_departure_max_abs_boundary_l_m = 8.0;
  double road_departure_max_freespace_s_m = 2.0;
  // Toll plaza: suppress while ON, and within this buffer on APPROACH/EXIT.
  double road_departure_toll_buffer_m = 50.0;
  bool hard_steering_enabled = true;
  // Ego speed must be strictly above this to fire.
  double hard_steering_min_ego_speed_mps = 1.0;
  double hard_steering_timer_sec = 0.2;
  double hard_steering_nominal_period_sec = 0.1;
  double hard_steering_max_delta_time_sec = 1.0;
  // Multiply speed-scheduled limits so tracking near the control cap does not alarm.
  double hard_steering_limit_margin = 1.15;
  // |path κ| above this doubles the steer-rate limit (SteerAngleOptimizer).
  double hard_steering_curve_kappa_on = 0.02;
  double hard_steering_curve_rate_scale = 2.0;
  // Handwheel deg/s vs speed (km/h). Matches STEER_ANGLE_OPTIMIZER
  // steer_rate_gain_scheduler.
  std::vector<double> hard_steering_speed_steer_rate_limit_x = {
      0.0, 1.8, 3.6, 9.0, 16.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0};
  std::vector<double> hard_steering_speed_steer_rate_limit_y = {
      30.0, 50.0, 350.0, 550.0, 550.0, 400.0, 200.0, 120.0, 80.0, 60.0, 60.0,
      60.0, 60.0};
  // Handwheel deg vs speed (km/h). Matches STEER_ANGLE_OPTIMIZER
  // steer_gain_scheduler.
  std::vector<double> hard_steering_speed_steer_angle_limit_x = {
      10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 72.0, 90.0};
  std::vector<double> hard_steering_speed_steer_angle_limit_y = {
      900.0, 900.0, 270.0, 160.0, 110.0, 60.0, 40.0, 30.0};
};

struct DynamicsMonitorConfig {
  bool enabled = true;
  bool slippery_road_enabled = true;
  bool vehicle_rollover_enabled = true;
  bool vehicle_drifting_enabled = true;
  bool insufficient_braking_enabled = true;
  // Ego speed must be strictly above this to fire.
  double insufficient_braking_min_speed_mps = 1.0;
  double vehicle_mass_diff_threshold_kg = 60000.0;
  double vehicle_mass_estimated_skip_timer_sec = 600.0;
  double insufficient_braking_skip_timer_sec = 300.0;
  double control_mass_min_kg = 11000.0;
  double control_mass_max_kg = 50000.0;
  double dynamics_nominal_period_sec = 0.1;
  double dynamics_max_delta_time_sec = 1.0;
  // Ego speed must be strictly above this to fire.
  double slip_rate_min_speed_mps = 1.0;
  double front_left_slip_rate_threshold = 0.15;
  double front_right_slip_rate_threshold = 0.15;
  double rear_left_slip_rate_threshold = 0.15;
  double rear_right_slip_rate_threshold = 0.15;
  std::size_t front_left_slip_count_threshold = 5;
  std::size_t front_right_slip_count_threshold = 5;
  std::size_t rear_left_slip_count_threshold = 5;
  std::size_t rear_right_slip_count_threshold = 5;
  double vehicle_ltr_threshold = 0.5;
  double vehicle_rollover_timer_sec = 0.2;
  double rollover_center_of_mass_height_m = 1.878;
  double rollover_track_width_m = 1.97;
  double gravity_mps2 = 9.8;
  // Ego speed must be strictly above this to fire.
  double rollover_min_speed_mps = 1.0;
  double rollover_min_yaw_rate_radps = 0.05;
  std::size_t rollover_consecutive_frames = 2;
  double drifting_speed_threshold_kph = 15.0;
  double drifting_lat_accel_gate_mps2 = 3.0;
  double drifting_max_steer_rate_degps = 200.0;
  double drifting_wheel_base_m = 5.0;
  double drifting_steer_ratio = 1423.9;
  double drifting_understeer_coefficient = 0.04;
  double drifting_yaw_rate_threshold = 0.4;
  double drifting_timer_sec = 0.8;
};

struct PredictionObstacleCollisionConfig {
  // legacy preserves use_kinematic_trajectory behavior; history_fit uses the
  // full history-fit XY trajectory with kinematic fallback.
  std::string obstacle_trajectory_source = "legacy";
  bool collision_enabled = true;
  // Four-side inflate of prediction-obstacle boxes at collision query.
  double obstacle_buffer_m = 0.2;
  // Truck subtypes override the generic buffer; negative disables override.
  double truck_obstacle_buffer_m = 0.3;
  // If >= 0, PEDESTRIAN/BICYCLE use this instead of obstacle_buffer_m.
  // < 0 means disabled (always obstacle_buffer_m).
  double vru_obstacle_buffer_m = 0.3;
  double max_consider_distance_m = 50.0;
  // Skip if entirely behind active rear by more than this; <=0 disables.
  double ignore_behind_trailer_rear_m = 10.0;
  // Body-overlap debug event cutoff; later overlap only fills collision_info.
  double warning_ttc_sec = 3.5;
  double future_trajectory_horizon_sec = 5.0;
  // YawRatePredictedTrajectory body-overlap horizon (s). Actual yaw-rate pass
  // uses min(future_trajectory_horizon_sec, this). <=0 disables that pass.
  double yaw_rate_collision_horizon_sec = 2.0;
  double min_future_trajectory_probability = 0.05;
  // Obstacle future motion for body-overlap:
  // true  = kinematic (v, a) from the current state
  // false = prediction_trajectories, kinematic fallback if empty
  bool use_kinematic_trajectory = true;
  // Direction source for processed obstacle.vx/vy; magnitude stays native.
  ObstacleDirectionSource obstacle_direction_source =
      ObstacleDirectionSource::kKalman;
  // Front-corridor gated deceleration along reliable History Fit geometry,
  // with straight longitudinal fallback. Legacy normal acceleration is unused.
  bool lon_ca_enabled = false;
  double lon_ca_a_enter_mps2 = 1.0;
  double lon_ca_a_exit_mps2 = 0.5;
  std::size_t lon_ca_enter_confirm_frames = 2;
  std::size_t lon_ca_exit_confirm_frames = 3;
  // |SL_l| gate uses max(ego_half_width_m, this), matching soft-TTC corridor.
  double lon_ca_lat_gate_m = 4.0;
  bool lon_ca_require_ego_lane = false;
  double lon_ca_sample_dt_sec = 0.2;
};

struct OccCollisionConfig {
  // OccCollisionTask only (ledger / lamps).
  bool collision_enabled = false;
  double topic_timeout_sec = 1.0;
  double max_consider_path_s_m = 50.0;
  // Body-overlap debug event cutoff and OCC warning latch TTC gate.
  double warning_ttc_sec = 3.5;
  double future_trajectory_horizon_sec = 5.0;
  // YawRatePredictedTrajectory body-overlap horizon (s). Actual yaw-rate pass
  // uses min(future_trajectory_horizon_sec, this). <=0 disables that pass.
  double yaw_rate_collision_horizon_sec = 2.0;
  double ignore_behind_trailer_rear_m = 10.0;
  // Four-side inflate of OCC polygons at collision query.
  double collision_buffer_m = 0.2;
  // Ego speed must be strictly above this to latch the OCC warning.
  double min_ego_speed_mps = 0.2;
  std::size_t consecutive_frames = 2;
};

struct FrontVehicleCollisionAlarmConfig {
  bool enabled = true;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Collision body-overlap TTC gate (s). Soft TTC (obstacle.ttc_sec) is unused.
  double ttc_sec = 3.5;
  // Corridor WARNING OR: bumper gap in [0, this) meters. 0 disables.
  double warning_longitudinal_distance_m = 2.0;
  // Positive required ego deceleration (m/s^2): hard-brake trigger + IMM
  // floor. Evaluated front collisions bypass the fixed distance gate.
  double hard_brake_decel_mps2 = 3.0;
  double critical_decel_mps2 = 5.0;
  double hard_brake_distance_m = 60.0;
  // Overlap TTC <= this also grades IMMINENT (OR with hard_brake_decel).
  // < 0 disables. Evaluated collisions still need TTC < ttc_sec.
  double imminent_ttc_sec = 2.5;
  double critical_ttc_sec = 1.5;
  // Crossing FCW requires min < |heading_diff| < max (deg). Filters parallel
  // / oncoming traffic that only clips the crossing polygon. Invalid range
  // (min >= max) disables the gate.
  double crossing_heading_min_deg = 30.0;
  double crossing_heading_max_deg = 150.0;
  // Target without buffered current lateral overlap: gap / required-decel
  // upgrades need collision TTC <= this (TTC upgrades unchanged). < 0 disables.
  double side_upgrade_max_ttc_sec = 2.5;
  // Non-corridor/non-crossing FRONT overlap also excludes oncoming via
  // wrong_way_vehicle.min_heading_diff_deg (see FrontVehicleCollisionAlarmTask).
  std::size_t consecutive_frames = 2;
};

struct FrontVruCollisionAlarmConfig {
  bool enabled = true;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Collision body-overlap TTC gate (s). Soft TTC (obstacle.ttc_sec) is unused.
  double ttc_sec = 3.5;
  // Corridor hit OR: bumper gap in [0, this) meters. 0 disables.
  double warning_longitudinal_distance_m = 2.0;
  // Both levels use gap OR required deceleration OR collision TTC.
  double hard_brake_decel_mps2 = 3.0;
  double critical_decel_mps2 = 4.0;
  double hard_brake_distance_m = 25.0;
  // Overlap TTC <= this also grades IMMINENT (OR with hard_brake_decel).
  // < 0 disables. Evaluated collisions still need TTC < ttc_sec.
  double imminent_ttc_sec = 2.5;
  double critical_ttc_sec = 1.5;
  // Same side-target gate as FrontVehicleCollisionAlarmConfig.
  double side_upgrade_max_ttc_sec = 2.5;
  std::size_t consecutive_frames = 2;
};

struct FrontBlindZoneAlarmConfig {
  bool enabled = true;
  std::size_t consecutive_frames = 2;
  // Presence alert only in [0, max) kph; above this, FCW covers front risk.
  double max_ego_speed_kph = 15.0;
  // Only VRU are considered. true also accepts UNKNOWN types.
  bool allow_unknown = false;
  // Same-target FRONT_VEHICLE / FRONT_VRU this frame → no HMI / no ledger.
  bool suppress_when_front_collision = true;
};

struct SideSqueezeAlarmConfig {
  bool enabled = true;
  std::size_t consecutive_frames = 2;
  // Ego speed must be strictly above this to fire. Parked / creeping ego
  // is not a squeeze scenario.
  double min_ego_speed_mps = 0.2;
  // WARNING: lateral TTC (needs min_lat_closing) or occupancy in
  // [0, warning_gap] with slow departing. IMMINENT / CRITICAL:
  //   side-body CollisionInfo TTC < imminent/critical_ttc_coll_sec, OR
  //   gap in [0, imminent/critical_gap], independent of closing speed.
  // Negative SideGapM is not occupancy.
  // is_static zeros lateral closing so residual vy cannot make TTC.
  // Suppress occupancy when lateral departing speed is too high (not a squeeze).
  double min_lat_closing_mps = 0.35;
  // Subtracted from SideGapM before ttc_lat = remaining / v_close.
  double lat_ttc_safety_margin_m = 0.1;
  // true: v_close from Frenet SL_l_dot (dl/dt). false: body-frame vel_y_rel.
  // Occupancy gap / departing still use vel_y_rel.
  bool use_frenet_lat_ttc = true;
  // TTC path (gap > warning_gap): same-direction body AND velocity inward
  // by at least this (deg). Oncoming: left  (180+this)~(180+crossing_min)
  // default 184°~225°; right crossing_min~(180-this) default 45°~176°.
  // Occupancy skips heading. 0 disables.
  double min_inward_heading_deg = 4.0;
  // Legacy conf compatibility; no longer gates gap-based upgrades.
  double imminent_closing_mps = 0.05;
  // Legacy conf compatibility; no longer gates gap-based upgrades.
  double critical_closing_mps = 0.1;
  double warning_ttc_lat_sec = 3.0;
  // Kept for conf compatibility; squeeze IMMINENT/CRITICAL no longer use lat TTC.
  double imminent_ttc_lat_sec = 1.5;
  double critical_ttc_lat_sec = 0.8;
  // Side-body collision requires gap strictly below this limit (meters).
  double side_coll_max_gap_m = 1.0;
  // TTC must also be strictly below the applicable ceiling.
  double imminent_ttc_coll_sec = 0.8;
  // Additional strict TTC ceiling when the obstacle front has not passed
  // the ego front bumper (including equality). Capped by imminent TTC.
  double not_past_front_ttc_coll_sec = 0.6;
  double critical_ttc_coll_sec = 0.8;
  double warning_gap_m = 0.90;
  double warning_max_lat_departing_mps = 1.0;
  double imminent_gap_m = 0.50;
  double critical_gap_m = 0.30;
  // Occupancy gap (stationary / slow) is "already hugging the body" with a
  // non-negative SideGapM. When true, occupancy uses only the 2 m high-risk
  // side band (no longitudinal extend) and does not require the wide
  // ego_left/right_area. Soft lateral TTC still requires the wide side band
  // so approaching traffic remains covered; is_static targets do not use TTC.
  // When false, occupancy falls back to the wide side band only.
  bool occupancy_require_high_risk_area = true;
  // Crossing / perpendicular traffic is not a squeeze partner. Skip when
  // min < |heading_diff| < max. Same-direction and oncoming stay eligible.
  double crossing_heading_min_deg = 45.0;
  double crossing_heading_max_deg = 135.0;
  // Bumper-to-bumper gap opening along ego-x. Skip when the gap is increasing
  // faster than this. Alongside overlap is never treated as departing.
  double min_lon_departing_mps = 0.5;
  // Same-target POTENTIAL_CUT_IN this frame → skip squeeze HMI / ledger.
  bool suppress_when_potential_cut_in = true;
  // History-fit closing upgrade: side body-collision TTC below
  // fit_closing_ttc_coll_sec, gap below fit_closing_max_gap_m, valid Frenet
  // fit and fitted |l_dot| toward ego at least fit_closing_min_lat_mps for
  // fit_closing_consecutive_frames → IMMINENT. Ignores heading gates.
  bool fit_closing_enabled = true;
  double fit_closing_ttc_coll_sec = 2.0;
  double fit_closing_max_gap_m = 1.5;
  double fit_closing_min_lat_mps = 0.35;
  std::size_t fit_closing_consecutive_frames = 3;
};

struct SideMergingAlarmConfig {
  bool enabled = false;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  std::size_t consecutive_frames = 2;
  // Only alarm when SceneRecognition ramp is APPROACH/ON.
  bool require_lane_merge_context = true;
  // Kinematics gate (required for WARNING / IMMINENT / CRITICAL).
  double min_lat_closing_mps = 0.35;
  // Subtracted from SideGapM before ttc_lat = remaining / v_close.
  double lat_ttc_safety_margin_m = 0.1;
  // true: kinematics + v_close from Frenet SL_l_dot (dl/dt).
  // false: body-frame vel_y_rel. Same switch as squeeze / cut-in.
  bool use_frenet_lat_ttc = true;
  // Body AND velocity must both point toward the path by at least this (deg)
  // on every severity. No occupancy skip (merging has no gap band). 0 disables.
  double min_inward_heading_deg = 4.0;
  double min_speed_mps = 1.0;
  double same_direction_heading_deg = 60.0;
  // Lateral TTC must be within warning_ttc_lat_sec. Under that,
  // collision TTC ≤ critical_ttc_coll_sec is CRITICAL, and
  // collision TTC ≤ imminent_ttc_coll_sec is IMMINENT. Otherwise WARNING.
  double warning_ttc_lat_sec = 3.0;
  double imminent_ttc_coll_sec = 2.0;
  double critical_ttc_coll_sec = 1.5;
  // Same-target POTENTIAL_CUT_IN this frame → skip merging HMI / ledger.
  bool suppress_when_potential_cut_in = true;
};

struct SideVruAlarmConfig {
  bool enabled = true;
  // False keeps side-VRU evidence at WARNING, including observer confirmation.
  bool upgrade_enabled = true;
  std::size_t consecutive_frames = 2;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Presence in ego_*_high_risk_area is WARNING. IMMINENT / CRITICAL upgrade
  // via gap alone or side/corner CollisionInfo TTC.
  // Legacy conf compatibility; no longer gates gap-based upgrades.
  double imminent_closing_mps = 0.05;
  // Legacy conf compatibility; no longer gates gap-based upgrades.
  double critical_closing_mps = 0.1;
  double imminent_gap_m = 0.50;
  double critical_gap_m = 0.30;
  double imminent_ttc_coll_sec = 2.0;
  double critical_ttc_coll_sec = 1.5;
  // VRU wholly ahead of the ego front (or behind the rear) with the bumper gap
  // opening faster than this stays WARNING. Negative disables.
  double min_lon_departing_mps = 0.5;
};

struct RearFastApproachingAlarmConfig {
  bool enabled = true;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Floor for gap-TTC closing speed. Not a standalone "fast enough" gate.
  double min_closing_speed_mps = 0.5;
  // Gap TTC is constant speed: gap / vel_x_rel. Relative acceleration is
  // not used. gap is the Frenet distance from the active rear bumper
  // (trailer rear when jointed) to the obstacle forward face. WARNING
  // latch requires gap TTC < ttc_sec (plus deviation + same side).
  double ttc_sec = 4.0;
  // Under WARNING premise: CollisionInfo TTC selects ledger severity.
  // CRITICAL ≤ critical_ttc_coll_sec; IMMINENT ≤ imminent_ttc_coll_sec;
  // otherwise WARNING. IMM+ can be Action primary; braking allowed.
  double imminent_ttc_coll_sec = 2.0;
  double critical_ttc_coll_sec = 1.5;
  double same_direction_heading_deg = 60.0;
  std::size_t consecutive_frames = 2;
  // Deviation side is the first enabled cue that has a side. Priority:
  // ego turn signal, lead LC (body turn or maneuver 3/5), path
  // [path_sample_s_min_m, path_sample_s_max_m] mean path-relative |y| >
  // path_lateral_eps_m (relative to path-start heading; prefers ego
  // predicted motion path in single-vehicle mode), pressing a LANE_MARK.
  // Then AND gap TTC < ttc_sec,
  // and the target SL_l/y side must equal that deviation side.
  // Lane press uses ego_geometry half-width. HMI left/right follows the
  // hit obstacle's SL_l (fallback y; + = left). |lateral| ≤ 0.2 m falls
  // back to the deviation side. Ledger forbids the deviation side.
  double path_lateral_eps_m = 0.6;
  // Planning-path sample window for mean vehicle-frame |y| (+y = left).
  // If max < min after load, the path cue returns no side.
  double path_sample_s_min_m = 5.0;
  double path_sample_s_max_m = 40.0;
  // Bitmask. Clear a bit to drop that cue.
  // bit0 (1) ego chassis turn signal, else planning turn_signal
  // bit1 (2) lead turn signal or maneuver 3/5
  // bit2 (4) path sample-window mean vehicle-frame |y| > path_lateral_eps_m
  // bit3 (8) pressing a LANE_MARK
  // 15 enables all four.
  uint32_t deviation_source_mask = 15;
};

struct MultipleVruAlarmConfig {
  bool enabled = false;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  std::size_t min_count = 2;
  std::size_t consecutive_frames = 2;
};

struct VruAbnormalBehaviorAlarmConfig {
  bool enabled = false;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Lateral darting gate. Only closing-toward-ego counts; outward motion
  // (leaving the ego centerline) is ignored even above this speed.
  double min_lat_speed_mps = 1.5;
  double opposite_heading_deg = 120.0;
  std::size_t consecutive_frames = 2;
  // Same-target FRONT_VRU this frame → skip all abnormal gates / HMI / ledger.
  bool suppress_when_front_vru = true;
};

struct PotentialCutInAlarmConfig {
  bool enabled = true;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // ROI is left/right_front_cut_in_area only (not front_driving_area).
  std::size_t consecutive_frames = 2;
  // Lateral closing toward ego. TTC and collision only.
  // Occupancy (0 ≤ SideGapM ≤ warning_gap_m) does not use this gate.
  double min_lat_closing_mps = 0.35;
  // Subtracted from SideGapM before ttc_lat = remaining / v_close.
  double lat_ttc_safety_margin_m = 0.1;
  // true: kinematics + v_close from Frenet SL_l_dot (dl/dt).
  // false: body-frame vel_y_rel.
  bool use_frenet_lat_ttc = true;
  // Body AND velocity must point toward the path by at least this (deg) on
  // the TTC path (gap > warning_gap_m). Occupancy in [0, warning_gap] skips
  // heading and min_lat_closing_mps. Same inward sign is implied by both
  // signed-inward ≥ threshold.
  // 0 disables.
  double min_inward_heading_deg = 4.0;
  double min_speed_mps = 1.0;
  double same_direction_heading_deg = 60.0;
  // WARNING = (lateral TTC AND arrival-time longitudinal window; needs
  //            min_lat_closing_mps)
  //          OR occupancy: 0 ≤ SideGapM ≤ warning_gap_m (no lat-closing gate).
  // s_at_lat = SL_s + vel_x_rel * ttc_lat must stay within
  // ego_front_offset + v_ego * warning_arrival_thw_sec (filters far overtakes).
  // IMMINENT / CRITICAL also require lateral TTC within warning_ttc_lat_sec,
  // then collision TTC selects the grade.
  double warning_ttc_lat_sec = 3.0;
  double warning_arrival_thw_sec = 3.0;
  double warning_gap_m = 0.5;
  double imminent_ttc_coll_sec = 2.0;
  double critical_ttc_coll_sec = 1.5;
};

struct WrongWayVehicleAlarmConfig {
  bool enabled = false;
  // False keeps wrong-way evidence at WARNING, including observer confirmation.
  bool upgrade_enabled = true;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  double min_heading_diff_deg = 150.0;
  double min_speed_mps = 1.0;
  // Collision body-overlap TTC gate (s). Soft TTC (obstacle.ttc_sec) is unused.
  // Required for every candidate that already passed speed + heading; is_static
  // does not skip intercept.
  double ttc_sec = 3.0;
  // Both levels use forward gap OR required decel OR collision TTC.
  // Evaluated collisions bypass hard-brake proximity.
  double hard_brake_decel_mps2 = 3.0;
  double critical_decel_mps2 = 5.0;
  // TTC branches use the same predicate with different level thresholds.
  double imminent_ttc_sec = 2.5;
  double critical_ttc_sec = 1.5;
  double hard_brake_distance_m = 40.0;
  std::size_t consecutive_frames = 2;
};

struct ClassifiedRiskConfig {
  FrontVehicleCollisionAlarmConfig front_vehicle_collision;
  FrontVruCollisionAlarmConfig front_vru_collision;
  FrontBlindZoneAlarmConfig front_blind_zone;
  SideSqueezeAlarmConfig side_squeeze;
  SideMergingAlarmConfig side_merging;
  SideVruAlarmConfig side_vru;
  RearFastApproachingAlarmConfig rear_fast_approaching;
  MultipleVruAlarmConfig multiple_vru;
  VruAbnormalBehaviorAlarmConfig vru_abnormal_behavior;
  PotentialCutInAlarmConfig potential_cut_in;
  WrongWayVehicleAlarmConfig wrong_way_vehicle;
};

// Lead FCW uses the ordinary vehicle collision and front-risk functions.
// Target selection and same-direction eligibility precede shared collision,
// proximity, safety-distance and required-deceleration entry gates.
struct PlatoonSafetyConfig {
  bool enabled = true;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Same-direction gate for WARNING / IMMINENT / CRITICAL, before path collision.
  double same_direction_heading_deg = 60.0;
  // Body-collision TTC gate (s), using the same measured-ego motion and
  // collision queries as ordinary vehicles.
  double warning_ttc_sec = 3.5;
  // WARNING hit OR (same as front FCW): bumper gap in [0, this) meters.
  // 0 disables the gap branch.
  double warning_longitudinal_distance_m = 2.0;
  // IMMINENT required-decel floor (m/s^2); same role as FCW hard_brake_decel.
  double hard_brake_decel_mps2 = 3.0;
  // CRITICAL required-decel floor (m/s^2).
  double critical_decel_mps2 = 5.0;
  // TTC branches use the same predicate with different level thresholds.
  double imminent_ttc_sec = 2.5;
  double critical_ttc_sec = 1.5;
  // Fixed distance for the soft-TTC fallback (same as FCW).
  double hard_brake_distance_m = 40.0;
  std::size_t consecutive_frames = 2;
  // When true: require IPTS follow modes (2/3) and exact follow_vehicle_id↔lead.id
  // match. When false: skip both; unmatched ID falls back to the sole lead.
  bool require_follow_ipts_mode = false;
  // Observer emergency confirm. Default off.
  // WARNING → Hold (TTL warning_hold_sec); confirm rising edge → IMMINENT for
  // upgrade_hold_frames then clear Hold.
  bool observer_emergency_confirm_enabled = false;
  double observer_emergency_warning_hold_sec = 1.5;
  std::size_t observer_emergency_upgrade_hold_frames = 3;
};

// ---------------------------------------------------------------------------
// Response action
// ---------------------------------------------------------------------------

// Intelligent lon brake and classified S-DECEL share this stop residual.
// Piecewise-linear clamp on relative speed (km/h). Ledger d_rss still uses
// the hardcoded RssSafeDistanceBufferM table.
struct LonBrakeConfig {
  std::vector<double> safety_dist_speed_kph = {0.0, 10.0, 20.0, 40.0, 60.0,
                                               80.0};
  std::vector<double> safety_dist_m = {2.0, 2.0, 2.0, 2.0, 3.5, 3.5};
  // Multiplies a_req after a_kin - a_lead. Compensates actuator lag.
  // <=0 or non-finite treated as 1.0 in ComputeLonBrakeKinematics.
  double decel_gain = 1.2;
  // Reaction delay in s_brake = gap - d_s - response_time * v_rel.
  // <0 or non-finite falls back to 0.4 in ComputeLonBrakeKinematics.
  double response_time_sec = 0.4;
  // Positive command floor once the current bumper gap is inside d_s(v_ego).
  // Applies to forward braking and stop hold, subject to ego capability.
  double inside_safety_dist_min_decel_mps2 = 3.0;
  // Cap a faster vehicle's brake request at the above magnitude while its
  // speed advantage survives the acceleration preview. Does not change a_req.
  double mild_brake_speed_advantage_mps = 1.5;
  double mild_brake_preview_time_sec = 2.0;
  // A previously released forward brake enters stop hold below this speed.
  double stop_hold_enter_speed_mps = 0.5;
  // Positive holding deceleration, still clamped by ego capability/output gates.
  double stop_hold_decel_mps2 = 2.0;
  // Extra longitudinal distance beyond the low-speed safety gap for release.
  double stop_hold_release_margin_m = 1.0;
  // While avoidance stays ACTIVE, a weaker brake command falls from the last
  // published command no faster than this (m/s^3). Stronger commands and
  // leaving ACTIVE apply immediately. <=0 disables.
  double release_jerk_mps3 = 10.0;
  // Before the slew, a brake demand that vanishes (zero) while ACTIVE keeps
  // the last published command for this many frames. 0 disables.
  std::size_t release_hold_frames = 2;
};

struct LateralEscapeConfig {
  bool enabled = true;
  bool tight_curve_brake_only_enabled = true;
  double tight_curve_enter_radius_m = 100.0;
  double tight_curve_exit_radius_m = 120.0;
  double tight_curve_lookahead_sec = 2.0;
  double tight_curve_min_duration_sec = 0.3;
  double tight_curve_exit_hold_sec = 0.5;
  double max_consider_path_s_m = 40.0;
  // Candidate-path collision horizon (s) for moving polygons. Independent of
  // planning_collision_ttc_sec and ego_predicted_trajectory.max_horizon_sec.
  // Static polygons (!has_velocity) use a 3s code constant instead. < 0
  // disables the time cap for both (path still clipped by max_consider_path_s_m).
  double candidate_collision_horizon_sec = 2.0;
  // SEARCH candidate LTCP vs OCC. lat_search occupancy never uses OCC.
  bool search_candidate_occ_enabled = false;
  double lateral_shift_m = 3.5;
  double required_clearance_m = 0.8;
  double minimum_side_clearance_delta_m = 0.2;
  bool dynamics_validation_enabled = true;
  double tractor_wheel_base_m = 5.0;
  // Debug/test: when true, TrajectoryTrackingTask follows upstream planning
  // (ego predicted path) instead of TrajectorySearchTask avoidance geometry.
  // Compute and output only while IsHnpStatusReady (function active).
  // Keep false in production; for tracker closed-loop tuning only.
  bool tracking_test_use_planning_path = false;
  // Stanley controller pb.txt. Relative paths are resolved against the
  // safety_guardian.conf directory.
  std::string stanley_controller_conf_file = "stanley_controller_conf.pb.txt";
  // Extra lateral margin when shrinking a selected passable gap to
  // vehicle-center lat_search_space:
  // [l_min + half_w + buffer, l_max - half_w - buffer].
  double lat_search_buffer_m = 0.2;
  // LTCP stitch: max |stitch_l - ego_l| to accept previous quintic start.
  double max_stitch_err_m = 1.2;
  // Drop lat_search intervals narrower than this (m).
  double lat_search_min_width_m = 0.2;
  // SearchSpaceTask free-l domain half-width (m): occupied/passable are
  // clipped to [-lateral_domain_m, +lateral_domain_m]. <=0 falls back to 12.
  double lateral_domain_m = 12.0;
  // Four-side inflate of moving-obstacle boxes when building occupied l.
  // Independent of collision.obstacle_buffer_m (prediction body-overlap).
  double occupied_obstacle_buffer_m = 0.6;
  // PEDESTRIAN / BICYCLE use this instead when >= 0; < 0 keeps the generic.
  double occupied_vru_obstacle_buffer_m = 1.0;
  // Moving-obstacle prediction horizon (s) when building occupied l; the
  // colliding obstacle still stops at TTC + 0.5 s. VRU uses its own horizon.
  // Non-positive falls back to 2.5 (VRU: to the vehicle horizon).
  double occupied_dynamic_horizon_sec = 2.5;
  double occupied_vru_dynamic_horizon_sec = 2.5;
  // Inward lateral inflation of road boundaries and OCC guardrails in occupied l.
  // Added before the vehicle half-width and lat_search_buffer_m inset.
  double occupied_boundary_buffer_m = 1.0;
  // Extra inward displacement: same-side front corner's closing speed
  // along the boundary normal times this horizon (s). Zero disables it.
  double occupied_boundary_closing_time_sec = 0.5;
  // Minimum forward s window (m) beyond the ego front bumper for occupied l:
  // movers use max(this, v * 0.5s), static/boundaries max(this, v * 3s).
  double front_window_min_m = 5.0;
  // Consecutive planning-path-clear frames before dropping a followed escape.
  // Matches LTCP locp_exit_active_confirm_cycles (default 3). Values < 1
  // are treated as 1 (cancel on the first clear frame).
  std::size_t planning_clear_confirm_frames = 3;
  // |dl/dt| of current_target_l toward searched sticky target_l when the
  // driving evidence is not CRITICAL. <=0 snaps current to target (legacy).
  double target_l_slew_mps = 0.6;
  // Used instead of target_l_slew_mps when evidence.severity is CRITICAL.
  // <=0 keeps target_l_slew_mps even on CRITICAL.
  double target_l_slew_escape_mps = 1.5;
  // PlanningPathHasImminentCollision only (TrajectorySearchTask / FSM clear
  // check). Independent of ego_geometry.collision_buffer_m and
  // collision.obstacle_buffer_m used by risk tasks.
  double planning_collision_ttc_sec = 4.0;
  // C2 PlanningPathHasImminentCollision OCC scan.
  bool planning_path_occ_enabled = false;
  // C5: current followed escape path vs OCC.
  bool current_escape_occ_enabled = false;
  // Planning-clear buffers = risk-task buffer + add-on (m) looked up by ego
  // speed in kph (piecewise linear on planning_buffer_add_speed_kph, clamped
  // at both ends; negative adds are treated as 0). Ego add goes on
  // ego_geometry.collision_buffer_m; obstacle adds go on the matching
  // collision.{obstacle,truck,vru}_obstacle_buffer_m (a disabled truck/VRU
  // risk buffer falls back to collision.obstacle_buffer_m as the base).
  // Defaults reproduce the former fixed 0.4 / 0.4 / truck 0.4 / VRU 0.8.
  std::vector<double> planning_buffer_add_speed_kph = {0.0,  10.0, 20.0,
                                                       40.0, 60.0, 80.0};
  std::vector<double> planning_ego_buffer_add_m = {0.2, 0.2, 0.2,
                                                   0.2, 0.2, 0.2};
  std::vector<double> planning_obstacle_buffer_add_m = {0.2, 0.2, 0.2,
                                                        0.2, 0.2, 0.2};
  std::vector<double> planning_truck_obstacle_buffer_add_m = {0.1, 0.1, 0.1,
                                                              0.1, 0.1, 0.1};
  std::vector<double> planning_vru_obstacle_buffer_add_m = {0.5, 0.5, 0.5,
                                                            0.5, 0.5, 0.5};
  // TrajectorySearchTask: ego speed <= this (kph) and ledger has
  // severity>=IMMINENT with EvidenceDirection==FRONT → lon brake only
  // (no lateral search / HOLD). Negative disables the gate.
  double low_speed_front_brake_only_kph = 15.0;
  // An obstacle with severity>=IMMINENT centered ahead of the front bumper:
  // current lateral body overlap >= this (m) → brake only, skip search/HOLD.
  // Uses current pose and oriented box, including SIDE_VRU near evidence.
  // Negative disables the gate.
  double front_critical_overlap_brake_m = 0.5;
  // Tractor FRONT/FRONT_LEFT/FRONT_RIGHT predicted collision with lateral
  // body projection overlap >= this (m) -> brake only, skip search/HOLD.
  // Uses synchronized collision poses without collision buffers.
  // Negative disables this gate independently of the current-overlap gate.
  double future_front_overlap_brake_m = 0.5;
};

// ── ELKA (Emergency Lane Keeping Assist) ──
// Consumes existing EGO_ROAD_DEPARTURE evidence (curb / freespace /
// guardrail) from the RiskLedger (produced by PlanningMonitorTask).
// No new RiskType or detection logic needed.
// EGO_CROSSLANE is deliberately NOT consumed: dashed lane changes must not
// trigger ELKA, and double-yellow / solid-line crossings are left to the
// main lane-keeping function.
struct ElkaConfig {
  bool enabled = false;

  // NOTE: no speed gate.  ELKA triggers regardless of vehicle speed.
  // The trigger is also independent of the turn signal.

  // Current-frame EGO_ROAD_DEPARTURE gate, with a hard IMMINENT floor.
  RiskSeverity min_severity = RiskSeverity::IMMINENT;

  // Preferred LEAD offset; projected into the existing lat_search space.
  double target_l_offset_m = 0.0;
  // Legacy config compatibility; pursuit uses the stitched start state.
  double target_l_slew_mps = 0.4;
  // Legacy config compatibility; pursuit uses the ego capability limit.
  double max_lateral_accel_mps2 = 0.8;
  // When |ego_l| drops below this, consider correction complete.
  double completion_l_threshold_m = 0.15;
  // Legacy config compatibility only. Handback is based on confirmed primary
  // planning safety, never elapsed ELKA time.
  double max_active_sec = 0.0;

  // Prediction TTC thresholds (seconds).
  // When the yaw-rate predicted trajectory's future body corners cross a
  // physical road boundary (ROAD_BOUNDARY / CURB / GUARDRAIL lane line, or
  // OCC guardrail polyline), the earliest TTC is compared against these
  // thresholds to set the EGO_ROAD_DEPARTURE severity.
  // NOTE: prediction does NOT use freespace.
  double prediction_imminent_ttc_sec = 2.0;   // TTC < this → IMMINENT
  double prediction_critical_ttc_sec = 1.0;   // TTC < this → CRITICAL

  // Legacy config compatibility. ELKA now requires LEAD, like lat_search.
  bool centerline_fallback = false;

  // Optional completion exit: offset and heading must both be corrected.
  bool exit_on_completion = true;

  // Legacy config compatibility. Historical evidence cannot trigger ELKA.
  double evidence_hold_sec = 1.0;

  // Brake coupling.
  bool brake_enabled = true;
  double brake_deceleration_mps2 = 1.5;
};

struct VirtualSceneRuntimeConfig {
  bool enabled = false;
  int32_t active_scenario_id = 1;
  std::string library_file = "virtual_scene_library.pb.txt";
  // HAZARD_RISING / ON_TIME. Not per-case in the scene library.
  enum class Trigger : int32_t {
    HAZARD_RISING = 0,
    ON_TIME = 2,
  };
  Trigger trigger = Trigger::HAZARD_RISING;
  // Used by ON_TIME: seconds after Safety Guardian starts ticking.
  double on_time_delay_sec = 0.0;
  struct OffsetConfig {
    bool enabled = false;
    double y_offset = 3.75;
  };
  OffsetConfig offset;
  struct RoiOffsetConfig {
    double x_min = 0.0;
    double x_max = 80.0;
    double y_min = -2.0;
    double y_max = 2.0;
  };
  RoiOffsetConfig roi_offset;
};

// ---------------------------------------------------------------------------
// Root
// ---------------------------------------------------------------------------

struct SafetyGuardianConfig {
  // Pipeline always runs.
  // true: suppress alarms+control until IsHnpStatusReady (CONTROL/MRM).
  // false: always allow alarms; control gated by hnp_not_ready_control_permission.
  bool require_hnp_ready_to_run = false;
  // Only when require_hnp_ready_to_run=false.
  // true: allow control publish; false: alarms only (no control).
  bool hnp_not_ready_control_permission = false;

  // Runtime / gate
  StagePipelineConfig stage;
  ControlPermissionConfig control_permission;
  RiskConfig risk;

  // Context build
  InputConfig input;
  WorldModelConfig world_model;
  SceneRecognitionConfig scene_recognition;
  EgoPredictedTrajectoryConfig ego_predicted_trajectory;
  EgoCapabilityLimitsConfig ego_capability_limits;
  EgoGeometryConfig ego_geometry;
  EgoRegionMapConfig ego_region_map;
  PredictionObstacleProcessingConfig prediction_obstacle_processing;
  FreeSpaceConfig free_space;

  // Risk assessment
  PlanningTrajectorySanityConfig planning_trajectory_sanity;
  PlanningMonitorConfig planning_monitor;
  DynamicsMonitorConfig dynamics_monitor;
  PredictionObstacleCollisionConfig prediction_obstacle_collision;
  OccCollisionConfig occ_collision;
  ClassifiedRiskConfig classified_risk;
  PlatoonSafetyConfig platoon_safety;

  // Response action
  LonBrakeConfig lon_brake;
  LateralEscapeConfig lateral_escape;
  ElkaConfig elka;

  VirtualSceneRuntimeConfig virtual_scene;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_H_
