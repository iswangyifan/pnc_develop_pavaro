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
#include "common/world/frenet_lateral_decay.h"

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
  double confirmation_max_gap_sec = 1.0;
  // Perception tracks need count > this for IMMINENT (OCC/barrier/lead exempt).
  std::size_t min_obstacle_tracking_times_for_upgrade = 2;
  // false: control evidence only primary tracks; true: allow non-primary/OCC.
  bool allow_non_primary_imminent_control = false;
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
  // Hold last lane topology for debug when matches drop this frame.
  double lane_topology_hold_sec = 1.0;
  double history_retain_length_m = 30.0;
  double history_min_point_spacing_m = 0.2;
  // Debug: shift road boundaries toward ego (narrower). Planning/OCC untouched.
  bool debug_road_boundary_offset_enabled = false;
  double debug_road_boundary_left_offset_m = 0.0;
  double debug_road_boundary_right_offset_m = 0.0;
  // Debug: shift lead backward along heading (virtual-scene id 99990).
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
  // YawRate κ blend: false=const ω0; true=ω0→v·κ (lead_history / centerline).
  // Manual Ego copies that YawRate result.
  bool yaw_rate_kappa_blend_enable = false;
  // Straight-side hold / ramp / w_max (curve_* below for bend side).
  double yaw_rate_kappa_blend_hold_sec = 0.4;
  double yaw_rate_blend_time_sec = 0.8;
  double yaw_rate_kappa_blend_max_weight = 0.60;
  // |ω0| in [enter, full] → curve_u; lerp hold/blend/w_max. enter<=0 disables.
  double yaw_rate_curve_enter_radps = 0.0;
  double yaw_rate_curve_full_radps = 0.0;
  double yaw_rate_kappa_blend_hold_sec_curve = 0.4;
  double yaw_rate_blend_time_sec_curve = 0.8;
  double yaw_rate_kappa_blend_max_weight_curve = 0.60;
  // curve_u EMA / |Δ| caps: up=enter turn, down=exit (<0 → reuse up).
  double yaw_rate_curve_u_filter_time_constant_sec = 0.0;
  double yaw_rate_curve_u_filter_time_constant_sec_down = -1.0;
  double yaw_rate_curve_u_max_step = 0.0;
  double yaw_rate_curve_u_max_step_down = -1.0;
  // Blend κ(s) cross-frame EMA on s-grid (0=off).
  double yaw_rate_kappa_path_filter_time_constant_sec = 0.0;
  double yaw_rate_kappa_path_sample_ds_m = 1.0;
  // Extra ω0 EMA for rollout only (0=use primary EMA).
  double yaw_rate_rollout_filter_time_constant_sec = 0.0;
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

  // Front blind strip length (m); moving also capped by front_driving far-s.
  double front_blind_length_m = 7.0;

  // Front driving half-width add-on (ego_half + this).
  double front_driving_lateral_offset_m = 0.3;
  // Cap front_driving / high-risk / crossing at lead entry; also gates
  // front vehicle/VRU / required-decel lead bounds. Blind strip separate.
  bool front_driving_clamp_to_lead = true;
  double front_driving_lead_bound_margin_m = 0.0;

  double default_lane_width_m = 3.0;
  double max_lane_width_m = 5.0;
  // Rear box width = rear_lane_count * default_lane_width_m.
  double rear_lane_count = 3.0;

  // Side band: >0 extends ahead of bumper; ends flush with bumper/tail if 0.
  double side_longitudinal_extend_m = 0.0;
  double side_adjacent_lane_count = 1.0;
  double high_risk_lateral_m = 2.0;
  // High-risk forward hat travel; capped by driving corridor_end_s.
  double high_risk_front_extend_m = 7.0;
  double high_risk_rear_extend_m = 0.0;

  // Crossing ribbon lane count (travel = front_driving corridor_end_s).
  double crossing_lane_count = 5.0;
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
  // Drop radar-only/unset fusion unless is_debug_obstacle==1.
  bool drop_radar_only = true;
  // Align obs/pred to localization time (dt in (0, 0.5]).
  bool time_alignment_enabled = false;  // TMP_BASELINE
  double crossing_min_lat_closing_mps = 0.3;
  double ttc_safety_margin_m = 0.8;
  double history_window_sec = 1.0;
  std::size_t fitted_min_points = 4;
  double fitted_min_dt_sec = 0.6;
  double fitted_min_displacement_m = 0.5;
  // Fitted direction usable only above this; speed magnitude stays native.
  double fitted_min_speed_mps = 1.0;
  bool risk_triggered_frenet_fit_enabled = true;
  double risk_triggered_frenet_fit_hold_sec = 0.5;
  // Heading vs path: above max → XY fit; resume after hold below resume_deg.
  double frenet_fit_max_heading_diff_deg = 40.0;
  double frenet_fit_heading_resume_deg = 15.0;
  double frenet_fit_heading_resume_hold_sec = 1.4;
  FrenetLateralDecayOptions frenet_lateral_decay{true};
  // History heading regression gives the target yaw rate. A moving target
  // angled to the ego path by >= yaw_rate_min_relative_heading_deg with a
  // confident |yaw rate| >= yaw_rate_min_abs_degps replaces the straight-line
  // history prediction with constant turn rate: turning toward parallel stops
  // at parallel, turning away is capped at perpendicular.
  bool yaw_rate_prediction_enabled = true;
  double yaw_rate_fit_residual_gate_deg = 3.0;
  double yaw_rate_min_abs_degps = 3.0;
  double yaw_rate_min_relative_heading_deg = 5.0;
  double yaw_rate_max_heading_motion_diff_deg = 30.0;
  double history_static_speed_mps = 0.2;
  double history_moving_speed_mps = 0.5;
  double history_static_max_displacement_m = 0.5;
  double history_fit_residual_gate_m = 0.3;  // legacy / diagnostic
  double history_max_sample_gap_sec = 0.5;
  double history_max_dimension_change_m = 0.5;
  double history_max_dimension_change_ratio = 0.2;
  double history_pose_max_extrapolation_sec = 0.1;
  std::size_t history_static_confirm_samples = 3;
  std::size_t history_moving_confirm_samples = 3;
  // Ego-frame CA Kalman (p,v,a); radar vel down-weighted + gated.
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
  // Zero ay when |l|>=this or in side regions; <=0 disables.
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

// Trailer articulation angle primary source.
// auto: detection -> sticky -> incremental kinematics -> none
// detection: detection -> sticky -> none (skip kinematics)
// history: incremental kinematics -> detection_fallback -> none
enum class TrailerAngleSourceMode : uint8_t {
  kAuto = 0,
  kDetection = 1,
  kHistory = 2,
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
  // Conf: ego_geometry.trailer.angle_source = auto|detection|history
  TrailerAngleSourceMode angle_source = TrailerAngleSourceMode::kAuto;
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
  // Cabin side mirrors: separate mirror_polygon; never widens tractor_polygon.
  // When true, samples/debug carry mirror_polygon (SG UI checkbox draws them).
  bool enable_side_mirrors = false;
  double mirror_protrusion_m = 0.30;
  double mirror_length_m = 0.40;
  double mirror_rear_of_front_m = 0.35;
  // Collision-only extents grow for mirror boxes (outer/front/rear; inner stays
  // flush to tractor). Independent of collision_buffer_m. Display unbuffered.
  double mirror_collision_buffer_m = 0.15;
  TrailerCollisionConfig trailer;
};

// ---------------------------------------------------------------------------
// Risk assessment
// ---------------------------------------------------------------------------

// Trajectory sanity channels: A input | B geometry | C lead-follow.
struct PlanningTrajectorySanityConfig {
  bool enabled = true;
  double topic_timeout_sec = 1.0;
  // A/B and sway Type A evaluate only in HNP_CONTROL (hnp_work_status == 3),
  // and skip for this long after enter (shared HnpControlGraceGate).
  double input_hnp_control_grace_sec = 3.0;
  // A: consecutive miss frames before lighting trajectory_sanity_warn.
  std::size_t input_missing_consecutive_frames = 2;
  // B: empty / too few points + non-finite + t/s non-monotonic.
  std::size_t min_trajectory_point_count = 2;
  double min_delta_s = -0.2;
  double min_delta_time_sec = -1.0e-3;
  // Shared by planning_path_collision timed sampling (not a B alarm gate).
  double max_time_gap_sec = 0.5;
  // C: ego plan vs lead_reference_line lateral consistency (platoon follow only).
  bool lead_follow_consistency_enabled = true;
  double lead_follow_max_lateral_offset_m = 1.75;
  double lead_follow_sample_s_min_m = 5.0;
  double lead_follow_sample_s_max_m = 40.0;
  std::size_t lead_follow_consecutive_frames = 2;
  // Hold C suppress after deviation clears; <=0 = raw cue only.
  double lead_follow_deviation_suppress_hold_sec = 2.0;
  // Bits: 0 signal, 1 lead, 2 path, 3 lane (default 3 = signal|lead).
  uint32_t lead_follow_deviation_source_mask = 3;
  // Hold HardSteeringSuppressed after safety steer clears; <=0 off.
  double safety_steering_suppress_hold_sec = 2.0;
};

// One sway OR-channel: signed scalar half-cycle + peak-to-peak gates.
struct SwayChannelConfig {
  // Half-cycle exceed gate (|x| > thresh). Units: deg / m / deg/s by channel.
  double thresh = 0.0;
  std::size_t warn_count = 2;
  // Level 2 is two more reversals than the warning count. Peak-to-peak is not used.
  std::size_t brake_count = 4;
  // Peak-to-peak over sway_total_window_sec for the warning gate only.
  double warn_ptp = 0.0;
  // EMA alpha per frame; <=0 disables filtering.
  double filter_alpha = 0.7;
};

inline SwayChannelConfig MakeSwayChannel(double thresh, double warn_ptp) {
  SwayChannelConfig channel;
  channel.thresh = thresh;
  channel.warn_ptp = warn_ptp;
  return channel;
}

// Cap small predicted-only inside-curve departures at WARNING (ELKA).
struct RoadDepartureCurveGateConfig {
  bool enabled = false;
  double enter_radius_m = 200.0;
  double exit_radius_m = 250.0;
  // Lookahead window: clamp(v*lookahead_sec, min, max).
  double lookahead_sec = 4.0;
  double min_lookahead_m = 30.0;
  double max_lookahead_m = 40.0;
  // Sub-window for R; uses 2nd-smallest + whole-window net.
  double sub_window_m = 10.0;
  // Prefer enter_hold=0 so gate arms before first IMMINENT.
  double enter_hold_sec = 0.0;
  double exit_hold_sec = 0.5;
  double lane_id_settle_sec = 0.5;
  double invalid_hold_sec = 0.5;
  double max_predicted_exceed_m = 0.30;
  // Optional tighter radius from planning path / ego motion (off = lane only).
  bool use_planning_path_radius = false;
  bool use_motion_radius = false;
  double motion_min_speed_mps = 2.0;
  std::size_t extra_confirm_frames = 2;
};

struct PlanningMonitorConfig {
  bool enabled = true;
  bool planner_sway_enabled = true;
  // False keeps sway at WARNING and disables the level-two brake alarm.
  bool sway_upgrade_enabled = true;
  bool planner_crosslane_enabled = true;
  // Align safety_monitor FLAGS_enable_planner_crosslane_follow_mode: skip
  // crosslane while chassis ipts_function_mode_req == TRAJ_FOLLOW (2).
  bool skip_crosslane_in_follow_mode = true;
  // Shared oscillation windows (heading / lat / corner).
  // Type A warns only when at least two channels warn together.
  double sway_pair_window_sec = 6.0;
  double sway_total_window_sec = 14.0;
  double sway_min_half_cycle_sec = 0.4;
  // Ch1: path heading error ψ (deg). Level 2 is warn_count + 2 events.
  SwayChannelConfig sway_heading = MakeSwayChannel(2.0, 5.0);
  // Ch2: path lateral error l (m).
  SwayChannelConfig sway_lat = MakeSwayChannel(0.15, 0.4);
  // Ch3: signed FL/FR corner excess over half-width (m); also magnitude gates.
  SwayChannelConfig sway_corner = MakeSwayChannel(0.10, 0.25);
  // Ch3 magnitude on excess = max(|d_FL|,|d_FR|) - ego_half_width.
  double sway_corner_warn_dev_m = 0.26;
  double sway_corner_brake_dev_m = 0.30;
  std::size_t sway_corner_dev_hold_frames = 2;
  // Type B joint-mag: |yaw| warn/brake (deg/s). Not a Type A oscillator.
  double sway_yaw_warn_abs_dps = 10.0;
  double sway_yaw_brake_abs_dps = 12.0;
  std::size_t sway_yaw_abs_hold_frames = 2;
  // Type B: block joint-mag after corner_signed same-sign longer than this
  // (sec). <=0 disables the gate.
  double sway_mag_max_same_sign_sec = 1.5;
  // Type B/C: block joint-mag and single-swing when |path_kappa| exceeds this
  // (1/m). 0.03 is R≈33 m. <=0 disables the curve gate.
  double sway_type_b_curve_kappa_on = 0.03;
  // Keep Type B/C curve suppress for this many seconds after |κ| last exceeded
  // the on-threshold (U-turn mid/exit often dips below thresh). <=0 = no hold.
  double sway_curve_suppress_hold_sec = 2.0;
  // Peak |κ| look-ahead on planning path for the curve gate (sec).
  double sway_curve_kappa_look_ahead_sec = 2.0;
  // Type C: corner events, current excess, and a |yaw| peak in the window.
  // All three are required. <=0 on excess or yaw peak disables Type C.
  bool sway_single_swing_enabled = true;
  std::size_t sway_single_swing_min_events = 1;
  double sway_single_swing_excess_m = 0.45;
  double sway_single_swing_yaw_peak_dps = 5.0;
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
  // true: compare true body (deduct collision_buffer); false: inflated corners.
  bool road_departure_predicted_deduct_body_buffer = false;
  // Predicted channel: include OCC guardrail polylines (false = lane edges only).
  bool road_departure_predicted_occ_guardrail_enabled = false;
  // Report predicted hits only if TTC <= this; <=0 = ungated. Clamped to ELKA.
  double road_departure_prediction_report_ttc_sec = 2.0;
  std::size_t road_departure_consecutive_frames = 3;
  double road_departure_max_abs_sample_x_m = 5.0;
  double road_departure_max_abs_boundary_l_m = 8.0;
  double road_departure_max_freespace_s_m = 2.0;
  double road_departure_toll_buffer_m = 50.0;
  // Also suppress when planning reports toll-gate scenario.
  bool road_departure_suppress_in_toll_scenario_enabled = true;
  // Plan cross-check: may defer escalation only, never drop evidence.
  bool road_departure_plan_cross_check_enabled = true;
  // Both channels must hit within this TTC (filled from ELKA; <=0 = any).
  double road_departure_plan_imminent_ttc_sec = 0.0;
  // Escalate yaw-rate-only when TTC reaches this while plan is clear; <=0 off.
  double road_departure_plan_clear_ttc_sec = 1.0;
  // Ignore plan cross-check above this |tracking_lateral_error_m|.
  double road_departure_plan_trust_max_tracking_error_m = 0.3;
  // Plan boundary sample x-fallback window (yaw-rate keeps max_abs_sample_x).
  double road_departure_plan_max_abs_sample_x_m = 5.0;
  RoadDepartureCurveGateConfig road_departure_curve_gate;
  // Cap WARNING when LEAD is beyond a physical boundary (stale map edge).
  bool road_departure_leader_untrust_enabled = false;
  double road_departure_leader_untrust_min_beyond_m = 0.5;
  double road_departure_leader_untrust_forward_m = 40.0;
  double road_departure_leader_untrust_back_m = 0.0;
  double road_departure_leader_untrust_max_lead_range_m = 150.0;
  // Platoon crawl: plan hugs edge + tracking OK → cap WARNING.
  bool road_departure_leader_untrust_platoon_enabled = false;
  double road_departure_leader_untrust_platoon_max_speed_mps = 5.0;
  double road_departure_leader_untrust_platoon_max_lead_distance_m = 20.0;
  // Both sides tight + no hard obstacle → drop road departure (fail-safe off
  // if body already over edge or one-sided).
  bool road_departure_narrow_corridor_enabled = true;
  double road_departure_narrow_corridor_max_side_clearance_m = 0.5;
  // MARKING_INVALID → drop road departure this frame (incl. freespace/OCC).
  bool road_departure_lane_quality_untrust_enabled = true;
  bool hard_steering_enabled = true;
  // Ego speed must be strictly above this to fire.
  double hard_steering_min_ego_speed_mps = 1.0;
  double hard_steering_timer_sec = 0.2;
  double hard_steering_nominal_period_sec = 0.1;
  double hard_steering_max_delta_time_sec = 1.0;
  // FF κ look-ahead (s); ≤0 → sway_curve_kappa_look_ahead_sec.
  double hard_steering_ff_kappa_look_ahead_sec = 1.0;
  double hard_steering_limit_margin = 1.15;
  std::vector<double> hard_steering_kappa_limit_scale_x = {
      0.0, 0.005, 0.01, 0.02, 0.04, 0.08, 0.15};
  std::vector<double> hard_steering_kappa_rate_scale_y = {
      1.0, 1.0, 1.0, 1.0, 1.25, 1.5, 1.5};
  std::vector<double> hard_steering_kappa_residual_scale_y = {
      1.0, 1.0, 1.0, 1.1, 1.2, 1.3, 1.3};
  // Handwheel deg/s vs speed (km/h).
  std::vector<double> hard_steering_speed_steer_rate_limit_x = {
      0.0, 1.8, 3.6, 9.0, 16.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0};
  std::vector<double> hard_steering_speed_steer_rate_limit_y = {
      80.0, 150.0, 300.0, 300.0, 200.0, 200.0, 200.0, 120.0, 80.0, 60.0, 60.0,
      60.0, 60.0};
  // |steer − κ feedforward| vs speed (km/h).
  std::vector<double> hard_steering_speed_steer_residual_limit_x = {
      10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 72.0, 90.0};
  std::vector<double> hard_steering_speed_steer_residual_limit_y = {
      120.0, 100.0, 80.0, 60.0, 50.0, 40.0, 40.0, 30.0};
};

struct DynamicsMonitorConfig {
  bool enabled = true;
  bool slippery_road_enabled = true;
  bool vehicle_rollover_enabled = true;
  bool vehicle_drifting_enabled = true;
  bool insufficient_braking_enabled = true;
  // Ego speed must be strictly above this to fire.
  double insufficient_braking_min_speed_mps = 1.0;
  // Brake tracking (a_cmd vs localization ax). Intent gate: a_cmd <= this.
  double braking_tracking_intent_mps2 = -0.8;
  double braking_tracking_margin_mps2 = 0.5;
  double braking_tracking_hold_sec = 1.0;
  // After braking intent rising edge, skip a_cmd vs a_meas for this many
  // seconds (do not accumulate tracking_risk_count). <=0 disables grace.
  double braking_tracking_grace_sec = 0.3;
  double dynamics_nominal_period_sec = 0.1;
  double dynamics_max_delta_time_sec = 1.0;
  // Ego speed must be strictly above this to fire. Default 20 kph.
  double slip_rate_min_speed_mps = 5.555556;
  // Shared |slip| rate threshold for all corners; any corner OR. Default 20%.
  double slip_rate_threshold = 0.20;
  // Shared consecutive-frame count for all corners (and wiper boost).
  std::size_t slip_count_threshold = 5;
  // High-speed wiper sensitivity boost (not a standalone trigger).
  double slippery_boost_slip_rate_threshold = 0.10;
  std::size_t slippery_boost_slip_count_threshold = 5;
  double slippery_wiper_boost_hold_sec = 30.0;
  uint32_t slippery_wiper_status_code = 6;
  double vehicle_ltr_threshold = 0.4;
  // Rollover: clamp control mass before CoM / LTR mass path.
  double control_mass_min_kg = 11000.0;
  double control_mass_max_kg = 50000.0;
  // Empty-load CoM height; used as fallback when mass unavailable.
  double rollover_center_of_mass_height_m = 1.878;
  double rollover_com_height_full_m = 2.08;
  // Mass anchors for linear CoM interpolation (kg).
  double rollover_mass_empty_kg = 20000.0;
  double rollover_mass_full_kg = 48000.0;
  double rollover_track_width_m = 1.97;
  double gravity_mps2 = 9.8;
  // Ego speed must be strictly above this to fire.
  double rollover_min_speed_mps = 1.0;
  double rollover_min_yaw_rate_radps = 0.05;
  std::size_t rollover_consecutive_frames = 2;
  double drifting_speed_threshold_kph = 15.0;
  double drifting_lat_accel_gate_mps2 = 4.0;
  // Chassis steer_angle_speed is rad/s (same as hard-steering check).
  double drifting_max_steer_rate_radps = 2.0;
  double drifting_wheel_base_m = 5.0;
  // Handwheel rad / front-wheel rad; injected from truck_config when present.
  double drifting_steer_ratio = 24.85;
  double drifting_understeer_coefficient = 0.04;
  double drifting_yaw_rate_threshold = 0.6;
  double drifting_timer_sec = 1.5;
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
  // Speed-table absolute buffers (kph); empty → scalar buffers above.
  std::vector<double> buffer_speed_kph;
  std::vector<double> ego_buffer_m_by_speed;
  std::vector<double> obstacle_buffer_m_by_speed;
  std::vector<double> truck_obstacle_buffer_m_by_speed;
  std::vector<double> vru_obstacle_buffer_m_by_speed;
  double max_consider_distance_m = 50.0;
  // Skip if entirely behind active rear by more than this; <=0 disables.
  double ignore_behind_trailer_rear_m = 10.0;
  // Body-overlap debug event cutoff; later overlap only fills collision_info.
  double warning_ttc_sec = 3.5;
  double future_trajectory_horizon_sec = 5.0;
  // YawRatePredictedTrajectory body-overlap horizon (s). Actual yaw-rate pass
  // uses min(future_trajectory_horizon_sec, this). <=0 disables that pass.
  double yaw_rate_collision_horizon_sec = 2.0;
  // No path κ: yaw-rate-only upgrades need TTC <= this (s). With κ: uncapped.
  double yaw_rate_no_kappa_upgrade_horizon_sec = 2.0;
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
  // Positive required ego deceleration (m/s^2): hard-brake trigger + IMM
  // floor.
  double hard_brake_decel_mps2 = 3.0;
  // With ego_region_map.front_driving_clamp_to_lead=false, raise only the
  // required-decel IMMINENT threshold for non-lead targets whose current near
  // face is beyond a valid lead path-s bound. Never lower hard_brake_decel.
  // Warning eligibility, TTC, safety distance and confirmation are unchanged.
  // Ignored when clamp=true / lead itself / inside bound / no valid lead bound.
  double past_lead_decel_mps2 = 4.0;
  // Overlap TTC <= this also grades IMMINENT (OR with hard_brake_decel).
  // < 0 disables. Evaluated collisions still need TTC < ttc_sec.
  double imminent_ttc_sec = 2.0;
  // Crossing FCW requires min < |heading_diff| < max (deg). Filters parallel
  // / oncoming traffic that only clips the crossing polygon. Invalid range
  // (min >= max) disables the gate.
  double crossing_heading_min_deg = 30.0;
  double crossing_heading_max_deg = 150.0;
  // Target without buffered current lateral overlap: gap / required-decel
  // upgrades need collision TTC <= this (TTC upgrades unchanged). < 0 disables.
  double side_upgrade_max_ttc_sec = 2.5;
  // required_decel lateral gate: false = current pose overlap; true =
  // predicted collision pose (collision_info.future_lateral_overlap_m).
  bool required_decel_use_current_lateral_overlap = false;
  // corridor_ds only: when target longitudinal speed exceeds ego by more than
  // this (m/s), compare gap against corridor_ds_opening_gap_m instead of d_s.
  // <= 0 disables (always use d_s).
  double corridor_ds_opening_speed_mps = 2.7;
  // Absolute bumper gap (m) used by that fast-target corridor_ds branch.
  // < 0 disables the branch.
  double corridor_ds_opening_gap_m = 2.0;
  // Non-corridor/non-crossing FRONT overlap also excludes oncoming via
  // wrong_way_vehicle.min_heading_diff_deg (see FrontVehicleCollisionAlarmTask).
  std::size_t consecutive_frames = 2;
};

struct FrontVruCollisionAlarmConfig {
  bool enabled = true;
  // False keeps front-VRU evidence at WARNING, including observer confirmation.
  bool upgrade_enabled = true;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Collision body-overlap TTC gate (s). Soft TTC (obstacle.ttc_sec) is unused.
  double ttc_sec = 3.5;
  // Gap OR required deceleration OR collision TTC.
  double hard_brake_decel_mps2 = 3.0;
  // Same past-lead required-decel IMMINENT raise as
  // FrontVehicleCollisionAlarmConfig.past_lead_decel_mps2.
  double past_lead_decel_mps2 = 4.0;
  // Overlap TTC <= this also grades IMMINENT (OR with hard_brake_decel).
  // < 0 disables. Evaluated collisions still need TTC < ttc_sec.
  double imminent_ttc_sec = 2.0;
  // Same side-target gate as FrontVehicleCollisionAlarmConfig.
  // Target without buffered current lateral overlap: gap / required-decel
  // upgrades need collision TTC <= this (TTC upgrades unchanged). < 0 disables.
  double side_upgrade_max_ttc_sec = 2.0;
  // required_decel lateral gate: false = current pose overlap; true =
  // predicted collision pose (collision_info.future_lateral_overlap_m).
  bool required_decel_use_current_lateral_overlap = false;
  std::size_t consecutive_frames = 2;
  // Opening exemption: a faster pure-front VRU (e.g. overtaking a slow ego)
  // keeps WARNING instead of the gap / required-decel IMMINENT upgrade.
  // Enter when v_obs_lon - v_ego_lon > min_rel_speed, stay until <= exit.
  // <= 0 disables.
  double opening_exempt_min_rel_speed_mps = -1.0;
  double opening_exempt_exit_rel_speed_mps = 3.0;
  // Ego longitudinal speed must be below this (kph).
  double opening_exempt_max_ego_speed_kph = 20.0;
  // Target acceleration must be valid and its longitudinal value above
  // -max_target_decel (m/s^2).
  double opening_exempt_max_target_decel_mps2 = 1.0;
  // gap > max(min_gap, ego stop distance - target stop distance at
  // obs_max_decel). obs_max_decel <= 0 ignores the target stop distance.
  double opening_exempt_min_gap_m = 1.3;
  double opening_exempt_obs_max_decel_mps2 = 6.0;
};

struct FrontBlindZoneAlarmConfig {
  bool enabled = true;
  std::size_t consecutive_frames = 2;
  // Presence alert only in [0, max) kph; above this, FCW covers front risk.
  double max_ego_speed_kph = 15.0;
  // Same-target FRONT_VEHICLE / FRONT_VRU this frame → no HMI / no ledger.
  bool suppress_when_front_collision = true;
};

struct SideSqueezeAlarmConfig {
  // Common. Paths A–E; crossing / lon-depart suppress C–E only (A/B stay).
  bool enabled = true;
  std::size_t consecutive_frames = 2;
  // Ego speed must be strictly above this to fire. Parked / creeping ego
  // is not a squeeze scenario.
  double min_ego_speed_mps = 0.2;
  // Crossing / perpendicular traffic is not a squeeze partner. Skip when
  // min < |heading_diff| < max. Same-direction and oncoming stay eligible.
  double crossing_heading_min_deg = 45.0;
  double crossing_heading_max_deg = 135.0;
  // Bumper-to-bumper gap opening along ego-x. Skip when the gap is increasing
  // faster than this. Alongside overlap is never treated as departing.
  double min_lon_departing_mps = 0.5;
  // Front still aft of the tractor rear, and laterally departing: D-IMM and
  // Path E stay off when obstacle longitudinal speed exceeds ego by more
  // than this (m/s). <0 disables that speed half. Does not change cut-out.
  double imm_min_rel_lon_speed_mps = 0.0;

  // Path A/B presence: wide side band ∧ ContourGap in [0, presence_max_gap_m]
  // (same CurrentOverlapGap as D-WARN, body + high_risk_front_extend corridor).
  // A: same-ID dwell wall-time (sec) → WARNING pulse; <= 0 disables dwell.
  // B: same-side turn intent (ResolveSignalOrLeadSide); no extra conf key.
  double high_risk_dwell_sec = 10.0;
  // A/B lateral ContourGap upper bound (m). <= 0 disables this gap gate.
  double presence_max_gap_m = 1.5;

  // Path C soft lateral TTC.
  double min_lat_closing_mps = 0.35;
  // Subtracted from SideGapM before ttc_lat = remaining / v_close.
  double lat_ttc_safety_margin_m = 0.1;
  // true: v_close from Frenet SL_l_dot (dl/dt). false: body-frame vel_y_rel.
  bool use_frenet_lat_ttc = true;
  // Same-direction body AND velocity inward by at least this (deg). Oncoming:
  // left (180+this)~(180+crossing_min); right crossing_min~(180-this).
  // Occupancy skips heading. 0 disables.
  double min_inward_heading_deg = 4.0;
  double warning_ttc_lat_sec = 3.0;
  // Kept for conf compatibility; squeeze IMMINENT no longer uses lat TTC.
  double imminent_ttc_lat_sec = 1.5;

  // Path D occupancy ContourGap (not centerline SideGapM). WARNING may use
  // forward high-risk corridor; IMMINENT is body-only. Negative gap is not
  // occupancy. Path E SideGapM uses fit_closing_max_gap_m, not warning_gap_m.
  double warning_gap_m = 0.90;
  double warning_max_lat_departing_mps = 1.0;
  double imminent_gap_m = 0.50;
  // Absolute Path D-IMM ContourGap ceiling by ego speed (kph). Empty /
  // size-mismatched tables fall back to imminent_gap_m.
  std::vector<double> imminent_gap_speed_kph;
  std::vector<double> imminent_gap_m_by_speed;
  // Non-cut-out Path E also requires ContourGap <= effective imminent gap
  // when ego speed (kph) is at or below this. <= 0 disables (cut-out only).
  double path_e_body_confirm_max_speed_kph = 10.0;
  // Cut-out ContourGap confirm for Path D IMMINENT and Path E (dyn ∨ fit).
  double cutout_side_coll_confirm_gap_m = 0.30;
  double cutout_min_rel_lon_speed_mps = 2.0;
  double cutout_max_obs_lat_speed_mps = 0.4;
  // After raw cut-out drops, keep treating the ID as cut-out until this
  // wall-time elapses (sec). Stops D-IMM from bouncing when ContourGap is
  // still in (confirm, imminent_gap]. <= 0 disables exit hold.
  double cutout_exit_hold_sec = 0.4;

  // Path E side-body collision: dyn TTC arm (strictly below ceilings).
  double imminent_ttc_coll_sec = 0.8;
  // When obstacle front has not passed ego front bumper (incl. equality).
  double not_past_front_ttc_coll_sec = 0.6;
  // When obstacle body is already in front_driving_area; never tightens;
  // <= 0 disables. Labels gate driving_coll when this widen is what fires.
  double intruding_ttc_coll_sec = 2.0;

  // Path E fit arm (always on): FRENET l_dot toward ego + looser TTC; also
  // SideGapM ceiling for both E arms.
  double fit_closing_ttc_coll_sec = 2.0;
  double fit_closing_max_gap_m = 1.5;
  double fit_closing_min_lat_mps = 0.35;
};

struct SideVruAlarmConfig {
  bool enabled = true;
  // False keeps side-VRU evidence at WARNING, including observer confirmation.
  bool upgrade_enabled = true;
  std::size_t consecutive_frames = 2;
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Presence in ego_*_high_risk_area is WARNING. IMMINENT upgrade via gap
  // alone or side/corner CollisionInfo TTC.
  double imminent_gap_m = 0.50;
  // Absolute IMM gap by ego speed (kph). Empty / size-mismatched tables fall
  // back to imminent_gap_m. Same knots as side-squeeze D-IMM.
  std::vector<double> imminent_gap_speed_kph;
  std::vector<double> imminent_gap_m_by_speed;
  // Gap IMM also needs lateral departing speed ≤ this (m/s) on the high-risk
  // side. Closing (negative) still qualifies. <0 disables. Collision-TTC IMM
  // does not use this gate.
  double imminent_gap_max_lat_departing_mps = 0.5;
  double imminent_ttc_coll_sec = 2.0;
  // Obstacle front still aft of the tractor rear bumper: tighter collision TTC.
  // <0 falls back to imminent_ttc_coll_sec. Gap is not split by this bumper.
  double imminent_ttc_coll_before_tractor_rear_sec = 0.8;
  // VRU wholly ahead of the ego front (or behind the rear) with the bumper gap
  // opening faster than this stays WARNING. Negative disables.
  double min_lon_departing_mps = 0.5;
};

struct RearFastApproachingAlarmConfig {
  bool enabled = true;
  // Candidates with fusion_state==2 (radar-only) or 0 (unset) are ignored for
  // both the HMI alarm and the forbid/brake evidence (no is_debug exception).
  // Ego speed must be strictly above this to fire.
  double min_ego_speed_mps = 0.2;
  // Floor for gap-TTC closing speed. Not a standalone "fast enough" gate.
  double min_closing_speed_mps = 0.5;
  // Gap TTC is constant speed: gap / vel_x_rel. Relative acceleration is
  // not used. gap is the Frenet distance from the active rear bumper
  // (trailer rear when jointed) to the obstacle forward face. WARNING
  // latch requires gap TTC < ttc_sec (plus deviation + same side).
  double ttc_sec = 3.0;
  // False keeps rear-fast evidence at WARNING, including observer confirmation.
  // When true, collision TTC <= imminent_ttc_coll_sec also upgrades WARNING → IMM.
  bool upgrade_enabled = false;
  // Collision-TTC IMMINENT threshold under the WARNING premise (upgrade path).
  double imminent_ttc_coll_sec = 2.0;
  double same_direction_heading_deg = 60.0;
  std::size_t consecutive_frames = 2;
  // Deviation side is the first enabled cue that has a side. Priority:
  // ego turn signal, lead LC (body turn or maneuver 3/5), path
  // (shared LaneDeviationConfig kappa residual), pressing a LANE_MARK.
  // Then AND gap TTC < ttc_sec,
  // and the target SL_l/y side must equal that deviation side.
  // Lane press uses ego_geometry half-width. HMI left/right follows the
  // hit obstacle's SL_l (fallback y; + = left). |lateral| ≤ 0.2 m falls
  // back to the deviation side. Ledger forbids the deviation side.
  // Bitmask. Clear a bit to drop that cue.
  // bit0 (1) ego chassis turn signal, else planning turn_signal
  // bit1 (2) lead turn signal or maneuver 3/5
  // bit2 (4) path sample-window kappa residual (LaneDeviationConfig)
  // bit3 (8) pressing a LANE_MARK
  // 15 enables all four.
  uint32_t deviation_source_mask = 15;
};

// Shared path lateral cue for rear_fast / planning sway B/C / hard steering
// (lane_deviation_side::InferPathLaneChangeSide).
struct LaneDeviationConfig {
  // [path_sample_s_min_m, path_sample_s_max_m] mean kappa residual
  // |y_rel - y_exp(kappa,s)| > path_lateral_eps_m (relative to path-start
  // heading; prefers ego predicted motion path in single-vehicle mode).
  double path_lateral_eps_m = 0.6;
  // If max < min after load, the path cue returns no side.
  double path_sample_s_min_m = 5.0;
  double path_sample_s_max_m = 40.0;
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
  // Upgrade OR: required decel OR body-overlap collision TTC.
  // No soft-TTC near window: WARNING already requires has_collision.
  double hard_brake_decel_mps2 = 3.0;
  // Overlap TTC <= this grades IMMINENT (OR with hard_brake_decel).
  // < 0 disables. Wrong-way ttc_hit reads this key directly.
  double imminent_ttc_sec = 2.5;
  // IMM also requires current coverage (ego traj @ TTC × obs now) / ego_width.
  // <=0 disables the coverage gate (front_driving_area still required).
  double min_imminent_overlap_ratio = 0.20;
  std::size_t consecutive_frames = 2;
};

struct ClassifiedRiskConfig {
  FrontVehicleCollisionAlarmConfig front_vehicle_collision;
  FrontVruCollisionAlarmConfig front_vru_collision;
  FrontBlindZoneAlarmConfig front_blind_zone;
  SideSqueezeAlarmConfig side_squeeze;
  SideVruAlarmConfig side_vru;
  RearFastApproachingAlarmConfig rear_fast_approaching;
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
  double warning_ttc_sec = 3.0;
  // IMMINENT required-decel floor (m/s^2); same role as FCW hard_brake_decel.
  double hard_brake_decel_mps2 = 3.0;
  // Overlap TTC <= this also grades IMMINENT (OR with hard_brake_decel).
  double imminent_ttc_sec = 2.0;
  std::size_t consecutive_frames = 2;
  // When true: require IPTS follow modes (2/3) and exact follow_vehicle_id↔lead.id
  // match. When false: skip both; unmatched ID falls back to the sole lead.
  bool require_follow_ipts_mode = false;
  // Observer emergency confirm. Default off.
  // WARNING → Hold (TTL warning_hold_sec); either source rising edge
  // upgrades to IMMINENT for upgrade_hold_frames, then clears Hold.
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
struct StrongBrakeConfig {
  bool enabled = false;
  double max_decel_mps2 = 5.5;  // Positive magnitude, not a global capability.
  double min_overlap_m = 0.5;  // Unbuffered width, strict greater-than.
  double curvature_lookahead_m = 30.0;  // Maximum; shortened to candidate stopping distance.
  double min_average_radius_m = 1000.0;  // Strict greater-than for all 3 paths.
  double rear_horizon_sec = 4.0;
};

struct LonBrakeConfig {
  StrongBrakeConfig strong_brake;
  std::vector<double> safety_dist_speed_kph = {0.0, 10.0, 20.0, 40.0, 60.0,
                                               80.0};
  std::vector<double> safety_dist_m = {2.0, 2.0, 2.0, 2.0, 3.5, 3.5};
  // Multiplies a_req after a_kin - a_lead. Compensates actuator lag.
  // <=0 or non-finite treated as 1.0 in ComputeLonBrakeKinematics.
  double decel_gain = 1.2;
  // Reaction delay; current ego acceleration updates distance and end speed.
  // <0 or non-finite falls back to 0.4 in ComputeLonBrakeKinematics.
  double response_time_sec = 0.4;
  // Positive maximum existing braking credited during response (not output).
  // Positive measured acceleration is treated as zero in this demand model.
  double response_decel_credit_cap_mps2 = 4.0;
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
  // Forward brake exit hysteresis: while ACTIVE with published braking, do not
  // start planning-clear exit confirmation if any in-lane forward obstacle
  // still requires deceleration >= this threshold (m/s^2). <= 0 disables.
  double release_max_req_decel_mps2 = 2.5;
};

struct LateralEscapeConfig {
  bool enabled = true;
  bool tight_curve_brake_only_enabled = true;
  double tight_curve_enter_radius_m = 70.0;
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
  // Passable domain half-width on a side without usable road boundaries (m),
  // including ignored virtual edges. Capped by lateral_domain_m, before inset.
  // Must be finite and positive.
  double no_boundary_side_domain_m = 4.0;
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
  // Lateral horizon (s) of moving-obstacle occupancy: after it l is frozen
  // while s keeps following the prediction. Non-positive or >= the dynamic
  // horizon disables the freeze (VRU non-positive: vehicle value).
  double occupied_lateral_horizon_sec = -1.0;
  double occupied_vru_lateral_horizon_sec = -1.0;
  // Predicted displacement angle to the lead (deg) at or above which a
  // trajectory counts as crossing and keeps its full lateral motion.
  double occupied_crossing_heading_deg = 45.0;
  // Inward lateral inflation of road boundaries and OCC guardrails in occupied l.
  // Added before the vehicle half-width and lat_search_buffer_m inset.
  double occupied_boundary_buffer_m = 1.0;
  // Extra inward displacement: same-side front corner's closing speed
  // along the boundary normal times this horizon (s). Zero disables it.
  double occupied_boundary_closing_time_sec = 0.5;
  // Passable may extend this far outside a typed VIRTUAL road boundary (m).
  // No hard-boundary buffer/closing margin is applied to virtual boundaries.
  // Zero bounds passable at the virtual line; it does not disable the bound.
  double virtual_boundary_extension_m = 1.0;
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

  // Consecutive frames with an EGO_ROAD_DEPARTURE evidence at or above
  // min_severity before ELKA takes over. 1 = legacy behaviour (arm on the
  // first qualifying frame). The predicted channel alone can reach IMMINENT
  // from a persistent lateral offset while the body is still inside the line,
  // so a short confirmation window removes single-frame and marginal triggers
  // without delaying a real departure. Already-tracking episodes do not
  // re-confirm; only a new entry does.
  std::size_t min_confirm_frames = 1;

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

  // Pursuit lookahead time (s): the offset reference point matched by the
  // pursuit is max(5 m, v * this). A longer lookahead turns in more gently
  // (lower path curvature and preview-heading demand) at the cost of slower
  // convergence. <=0 keeps the historical 1.0 s.
  double pursuit_lookahead_sec = 1.0;

  // The longitudinal speed at which the vehicle can close a lateral offset is
  // set by the lateral-acceleration limit, so a fixed 5 m lookahead needs
  // kappa = 2*dl/d^2 and saturates as soon as dl > kappa_max*d^2/2. The pursuit
  // therefore lengthens the lookahead to sqrt(2*|dl|/kappa_max) when that is
  // larger than max(5 m, v*pursuit_lookahead_sec). <=0 disables the adaptive
  // term (historical fixed lookahead).
  // Cap for the adaptive lookahead (m). <=0 uses 20 m.
  double max_pursuit_lookahead_m = 0.0;

  // Clamp the stitched start offset into [ego_l, target_l] (ELKA pursuit only).
  // The pursuit re-seeds its start from the previous path at one frame of
  // travel.  When the ego lags the plan that point walks past the offset target
  // and keeps walking every frame, so the tracker measures a lateral error
  // larger than the correction the vehicle actually owes and keeps commanding
  // until the delayed steering response overshoots.  Clamping keeps the start
  // on the near side of the target: the path may lead the ego toward the
  // correction, never past it.  false = legacy behaviour.
  bool clamp_start_to_target = true;

  // Per-frame cap on the lateral target step (m). The planner projects the
  // preferred offset into the current lat_search space; when the space jumps
  // (boundary buffers, LEAD reference change, map -> no-map switch) a single
  // frame could otherwise ask for a 2 m shift, which at low speed demands a
  // saturated steering angle. Successive frames are stitched, so the target
  // still converges while each frame stays inside what the vehicle can do.
  // <=0 disables the cap (legacy behaviour).
  double max_target_delta_l_m = 0.0;

  // Multiplies the shared speed-scheduled Stanley heading gain for ELKA only.
  // 1.0 = unchanged; 0.5 halves the preview-heading contribution (about -0.5
  // at the 1.0 table gain used in this speed range). <=0 disables the scaling.
  double heading_err_gain_scale = 1.0;

  // Handback confirmation frames for an ELKA episode.
  // The shared FSM hands back after
  // lateral_escape.planning_clear_confirm_frames consecutive frames without an
  // IMMINENT/CRITICAL risk and without an imminent planning-path collision.
  // That budget is sized for lateral avoidance, where the planning path is the
  // obstacle-free path the ego is about to drive. ELKA is triggered by road
  // departure instead and keeps the ego on the LEAD reference: once the
  // predicted corner-cut evidence clears, staying ACTIVE only pins the
  // correction and keeps the FSM in SEARCH. This gives ELKA its own budget.
  // Only applies while the followed escape path was published by ELKA
  // (selected.source == EGO_ROAD_DEPARTURE); 0 = fall back to the shared
  // lateral_escape value (legacy behaviour).
  std::size_t handback_confirm_frames = 0;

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
  // false: always allow alarms and control (still subject to control_permission).
  bool require_hnp_ready_to_run = false;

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
  LaneDeviationConfig lane_deviation;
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
