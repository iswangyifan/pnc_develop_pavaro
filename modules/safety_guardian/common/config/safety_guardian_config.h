/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_H_

#include <cstddef>

#include "common/permission/control_permission.h"

namespace deepway {
namespace safety_guardian {

struct InputConfig {
  double topic_timeout_sec = 1.0;
};

struct ControlPermissionConfig {
  ControlPermissionLevel configured_level =
      ControlPermissionLevel::LONGITUDINAL_BRAKE;
  double recovery_stable_sec = 1.0;
};

struct WorldModelConfig {
  double topic_timeout_sec = 1.0;
  // Historical path retain length in metres (planning LeadVehicle uses 50 m).
  double history_retain_length_m = 50.0;
  // Minimum spacing between consecutive history points.
  double history_min_point_spacing_m = 0.2;
};

struct SceneRecognitionConfig {
  bool enabled = true;
  double topic_timeout_sec = 1.0;
};

// Ego-centric region map used for obstacle spatial classification / debug draw.
struct EgoRegionMapConfig {
  bool enabled = true;
  // Vehicle body (share collision defaults unless overridden).
  double ego_half_width_m = 1.3;
  double ego_front_offset_m = 6.521;
  double ego_rear_offset_m = 1.454;
  double trailer_freshness_sec = 1.0;
  // Switch left/right / high-risk strips to tractor+trailer mode above this.
  double large_articulation_angle_deg = 15.0;

  // Front blind: forward sector centered at bumper.
  double front_blind_radius_m = 3.0;
  // Half-angle from ego heading. 40 deg => 80 deg sector; 90 deg => semicircle.
  double front_blind_half_angle_deg = 50.0;
  int front_blind_arc_samples = 20;

  // Front driving corridor along planning path.
  double front_driving_lateral_offset_m = 0.5;
  double front_driving_max_s_m = 80.0;
  double front_driving_stop_speed_mps = 0.2;

  // Rear corridor along ego history.
  double default_lane_width_m = 3.75;
  double max_lane_width_m = 5.0;
  double rear_lane_count = 3.0;  // ego + left + right

  // Side bands.
  double side_longitudinal_extend_m = 3.0;
  double side_adjacent_lane_count = 2.0;
  double high_risk_lateral_m = 2.0;

  // Crossing spreading funnel (base at bumper, opens forward).
  double crossing_ttc_sec = 2.5;
  double crossing_max_speed_kph = 25.0;
  double crossing_length_cap_m = 20.0;
  double crossing_length_min_m = 8.0;

  // Cut-in corridor from bumper forward.
  double cut_in_min_length_m = 20.0;
  double cut_in_time_sec = 2.5;
  double cut_in_adjacent_lane_count = 1.0;
  double cut_in_max_length_m = 80.0;
};

struct EgoCapabilityLimitsConfig {
  double max_brake_deceleration_mps2 = 5.0;
  double max_lateral_acceleration_mps2 = 3.0;
  double max_abs_steering_deg = 540.0;
  double max_abs_steering_rate_degps = 495.0;
  double brake_reaction_time_sec = 0.3;
  double minimum_stop_distance_m = 1.0;
};

using SafetyEnvelopeConfig = EgoCapabilityLimitsConfig;

struct EgoPredictedTrajectoryConfig {
  bool enabled = true;
  double sample_dt_sec = 0.2;
  double max_horizon_sec = 8.0;
  // Coarse swept envelope window for static collision (e.g. 0-1s, 1-2s, ...).
  double coarse_window_sec = 1.0;
  double speed_filter_time_constant_sec = 0.3;
  double acceleration_filter_time_constant_sec = 1.0;
  // Low-pass filter for the measured yaw rate used by vehicle-motion
  // prediction.
  double yaw_rate_filter_time_constant_sec = 0.5;
  // Ignore small filtered accelerations when integrating sample path_s.
  double acceleration_deadband_mps2 = 0.12;
  double max_filter_gap_sec = 1.0;
};

struct FreeSpaceConfig {
  bool enabled = true;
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

struct PredictionObstacleProcessingConfig {
  double static_speed_threshold_mps = 0.2;
  double static_prediction_displacement_threshold_m = 0.5;
  // Drop fusion_state==2 (radar-only bitmask) from processed obstacles.
  // is_debug_obstacle==2 is not dropped: safety still consumes perception-filtered
  // tracks. OCC radar-only is handled separately.
  bool drop_radar_only = true;
};

struct PlanningMonitorConfig {
  bool enabled = true;
  bool planner_sway_enabled = true;
  bool planner_crosslane_enabled = true;
  double sway_angle_threshold_deg = 30.0;
  double sway_pair_window_sec = 3.0;
  double sway_total_window_sec = 6.0;
  std::size_t sway_min_count = 2;
  double crosslane_ego_half_width_m = 1.3;
  double crosslane_boundary_margin_m = 0.0;
  double crosslane_continuous_sec = 2.0;
  double crosslane_window_sec = 5.0;
  double crosslane_duration_threshold_sec = 3.0;
  double crosslane_nominal_period_sec = 0.1;
  double crosslane_max_delta_time_sec = 1.0;
  double crosslane_max_abs_sample_x_m = 2.0;
  double crosslane_max_abs_lane_l_m = 5.0;
  bool road_departure_enabled = true;
  double road_departure_ego_half_width_m = 1.3;
  double road_departure_margin_m = 0.0;
  std::size_t road_departure_consecutive_frames = 3;
  double road_departure_max_abs_sample_x_m = 5.0;
  double road_departure_max_abs_boundary_l_m = 8.0;
  double road_departure_max_freespace_s_m = 2.0;
};

struct PlanningTrajectorySanityConfig {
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

struct TrailerCollisionConfig {
  bool enabled = true;
  double tractor_rear_axle_to_hitch_m = 0.3;
  // Align with planning_debug_tool / Foxglove ego trailer model:
  // length=12.92, wheel_base=9.0, back_overhang=3.07
  // → front_offset = length - back_overhang = 9.85.
  double hitch_to_trailer_axle_m = 9.0;
  double trailer_front_offset_m = 9.85;
  double trailer_rear_offset_m = 3.07;
  double trailer_half_width_m = 1.275;
};

struct PredictionObstacleCollisionConfig {
  bool collision_enabled = true;
  double ego_half_width_m = 1.3;
  double ego_front_offset_m = 6.521;
  double ego_rear_offset_m = 1.454;
  double lateral_buffer_m = 0.5;
  double max_consider_distance_m = 80.0;
  // Skip collision if object is entirely behind active rear (trailer if
  // jointed, else tractor) by more than this distance. <=0 disables.
  double ignore_behind_trailer_rear_m = 10.0;
  double min_approaching_speed_mps = 0.5;
  double warning_distance_m = 25.0;
  double imminent_distance_m = 12.0;
  double critical_distance_m = 5.0;
  double warning_ttc_sec = 4.0;
  double imminent_ttc_sec = 2.0;
  double critical_ttc_sec = 1.0;
  double future_trajectory_horizon_sec = 2.5;
  double min_future_trajectory_probability = 0.05;
  double imminent_decelerate_mps2 = -3.0;
  double critical_decelerate_mps2 = -5.0;
};

struct OccCollisionConfig {
  bool collision_enabled = true;
  double topic_timeout_sec = 1.0;
  double max_consider_path_s_m = 80.0;
  double future_trajectory_horizon_sec = 2.5;
  double ego_half_width_m = 1.3;
  double ego_front_offset_m = 6.521;
  double ego_rear_offset_m = 1.454;
  // Same semantics as collision.ignore_behind_trailer_rear_m.
  double ignore_behind_trailer_rear_m = 10.0;
  double lateral_buffer_m = 0.2;
  double warning_distance_m = 2.0;
  double imminent_distance_m = 1.0;
  double critical_distance_m = 0.5;
  double imminent_decelerate_mps2 = -3.0;
  double critical_decelerate_mps2 = -5.0;
};

struct DynamicsMonitorConfig {
  bool enabled = true;
  bool slippery_road_enabled = true;
  bool vehicle_rollover_enabled = true;
  bool vehicle_drifting_enabled = true;
  bool insufficient_braking_enabled = true;
  double vehicle_mass_diff_threshold_kg = 60000.0;
  double vehicle_mass_estimated_skip_timer_sec = 600.0;
  double insufficient_braking_skip_timer_sec = 300.0;
  double control_mass_min_kg = 11000.0;
  double control_mass_max_kg = 50000.0;
  double dynamics_nominal_period_sec = 0.1;
  double dynamics_max_delta_time_sec = 1.0;
  double slip_rate_speed_threshold_kph = 5.0;
  double front_left_slip_rate_threshold = 0.15;
  double front_right_slip_rate_threshold = 0.15;
  double rear_left_slip_rate_threshold = 0.15;
  double rear_right_slip_rate_threshold = 0.15;
  std::size_t front_left_slip_count_threshold = 5;
  std::size_t front_right_slip_count_threshold = 5;
  std::size_t rear_left_slip_count_threshold = 5;
  std::size_t rear_right_slip_count_threshold = 5;
  double vehicle_ltr_threshold = 0.8;
  double vehicle_rollover_timer_sec = 0.2;
  double rollover_center_of_mass_height_m = 1.878;
  double rollover_track_width_m = 1.97;
  double gravity_mps2 = 9.8;
  bool rollover_warning_enabled = true;
  double rollover_warning_lat_accel_mps2 = 3.0;
  double rollover_warning_min_yaw_rate_radps = 0.05;
  double rollover_warning_min_speed_mps = 1.0;
  std::size_t rollover_warning_consecutive_frames = 3;
  double drifting_speed_threshold_kph = 15.0;
  double drifting_lat_accel_gate_mps2 = 3.0;
  double drifting_max_steer_rate_degps = 200.0;
  double drifting_wheel_base_m = 5.0;
  double drifting_steer_ratio = 1423.9;
  double drifting_understeer_coefficient = 0.04;
  double drifting_yaw_rate_threshold = 0.4;
  double drifting_timer_sec = 0.8;
};

struct PlatoonSafetyConfig {
  bool enabled = true;
  double warning_thw_sec = 0.8;
  double imminent_thw_sec = 0.5;
  double critical_thw_sec = 0.3;
  double warning_ttc_sec = 4.0;
  double imminent_ttc_sec = 2.0;
  double critical_ttc_sec = 1.0;
  double warning_distance_m = 12.0;
  double imminent_distance_m = 8.0;
  double critical_distance_m = 4.0;
  double min_closing_speed_mps = 0.2;
  double imminent_decelerate_mps2 = -2.0;
  double critical_decelerate_mps2 = -4.0;
};

struct FrontVehicleCollisionAlarmConfig {
  bool enabled = true;
  double ttc_sec = 3.0;
  double hard_brake_accel_mps2 = -3.0;
  double hard_brake_thw_sec = 3.0;
  double hard_brake_distance_m = 40.0;
  double same_direction_heading_deg = 60.0;
  std::size_t consecutive_frames = 3;
};

struct FrontVruCollisionAlarmConfig {
  bool enabled = true;
  double ttc_sec = 4.0;
  double hard_brake_accel_mps2 = -2.0;
  double hard_brake_thw_sec = 2.5;
  double hard_brake_distance_m = 25.0;
  double same_direction_heading_deg = 90.0;
  std::size_t consecutive_frames = 3;
};

struct FrontBlindZoneAlarmConfig {
  bool enabled = true;
  std::size_t consecutive_frames = 3;
};

struct SideSqueezeAlarmConfig {
  bool enabled = true;
  std::size_t consecutive_frames = 3;
};

struct SideMergingAlarmConfig {
  bool enabled = true;
  double min_lat_closing_mps = 0.3;
  double min_speed_mps = 1.0;
  double same_direction_heading_deg = 60.0;
  std::size_t consecutive_frames = 3;
};

struct SideVruAlarmConfig {
  bool enabled = true;
  std::size_t consecutive_frames = 3;
};

struct RearFastApproachingAlarmConfig {
  bool enabled = true;
  double min_closing_speed_mps = 5.0;
  double ttc_sec = 3.0;
  double same_direction_heading_deg = 60.0;
  std::size_t consecutive_frames = 3;
};

struct MultipleVruAlarmConfig {
  bool enabled = true;
  std::size_t min_count = 3;
  std::size_t consecutive_frames = 3;
};

struct VruAbnormalBehaviorAlarmConfig {
  bool enabled = true;
  double min_lat_speed_mps = 1.5;
  double opposite_heading_deg = 120.0;
  std::size_t consecutive_frames = 3;
};

struct PotentialCutInAlarmConfig {
  bool enabled = true;
  double min_lat_closing_mps = 0.3;
  double same_direction_heading_deg = 60.0;
  std::size_t consecutive_frames = 3;
};

struct WrongWayVehicleAlarmConfig {
  bool enabled = true;
  double min_heading_diff_deg = 150.0;
  double min_speed_mps = 1.0;
  std::size_t consecutive_frames = 3;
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

// Shared hold for every risk alarm / model issue after the raw trigger drops.
struct RiskConfig {
  double min_alarm_hold_sec = 2.0;
};

struct LateralEscapeConfig {
  bool enabled = true;
  double max_consider_path_s_m = 40.0;
  double lateral_shift_m = 3.5;
  double required_clearance_m = 0.8;
  double minimum_side_clearance_delta_m = 0.2;
  bool require_lane_boundary = true;
  double min_restricted_line_clearance_m = 0.05;
  double lateral_buffer_m = 0.2;
  double steering_cmd_deg = 60.0;
  double steering_rate_degps = 120.0;
  double decelerate_mps2 = -2.0;
  bool dynamics_validation_enabled = true;
  double tractor_wheel_base_m = 5.0;
  double steering_ratio = 18.0;
  double max_abs_articulation_angle_deg = 45.0;
  double max_abs_articulation_rate_degps = 25.0;
  double trailer_required_clearance_m = 0.5;
  double controller_lookahead_time_sec = 0.6;
  double controller_min_lookahead_m = 4.0;
  double controller_max_lookahead_m = 12.0;
  double controller_tracking_feedback_gain = 0.7;
  double controller_max_cross_track_error_m = 2.0;
  double controller_max_heading_error_deg = 25.0;
  // Search-space lane gate. Defaults keep the previous eAES-style rule:
  // dashed only, neighbor |l|>=3 m, coverage max(10 m, v^2/(2*2.0)).
  bool require_dashed_marking = true;
  double neighbor_min_abs_l_m = 3.0;
  double coverage_min_m = 10.0;
  double coverage_decel_mps2 = 2.0;
  double coverage_v_min_kph = 10.0;
  double coverage_v_max_kph = 90.0;
  // Line may start this far ahead of ego; 0 requires coverage through x=0.
  double coverage_start_max_m = 2.0;
  // Scene-gate hysteresis. Open immediately; close after N consecutive denies.
  // Permission / disabled / ledger forbid still close that frame.
  std::size_t lateral_open_frames = 1;
  std::size_t lateral_close_frames = 3;
};

// Top-level stage pipeline switches. Disabled stages are still constructed and
// Init()'d so flipping the flag only requires a config reload/restart.
struct StagePipelineConfig {
  bool context_build_enabled = true;
  bool risk_assessment_enabled = true;
  bool response_action_enabled = true;
};

struct SafetyGuardianConfig {
  // When true, mirror safety.cc: skip the full guardian pipeline if HNP is not
  // ready (chassis VehicleBodyInfo.hnp_work_status). Default false keeps
  // current always-run behavior.
  bool require_hnp_ready_to_run = false;
  InputConfig input;
  ControlPermissionConfig control_permission;
  StagePipelineConfig stage;
  WorldModelConfig world_model;
  SceneRecognitionConfig scene_recognition;
  EgoRegionMapConfig ego_region_map;
  EgoCapabilityLimitsConfig ego_capability_limits;
  EgoPredictedTrajectoryConfig ego_predicted_trajectory;
  FreeSpaceConfig free_space;
  PredictionObstacleProcessingConfig prediction_obstacle_processing;
  PlanningMonitorConfig planning_monitor;
  PlanningTrajectorySanityConfig planning_trajectory_sanity;
  TrailerCollisionConfig trailer_collision;
  PredictionObstacleCollisionConfig prediction_obstacle_collision;
  OccCollisionConfig occ_collision;
  DynamicsMonitorConfig dynamics_monitor;
  PlatoonSafetyConfig platoon_safety;
  ClassifiedRiskConfig classified_risk;
  LateralEscapeConfig lateral_escape;
  RiskConfig risk;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_GUARDIAN_CONFIG_H_
