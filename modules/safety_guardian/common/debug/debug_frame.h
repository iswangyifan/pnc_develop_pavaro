/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_H_

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/action/trajectory_response.h"
#include "common/action/trajectory_tracking_control.h"
#include "common/debug/collision_event_debug.h"
#include "common/debug/dynamics_monitor_debug.h"
#include "common/debug/trajectory_sanity_debug.h"
#include "common/debug/frenet_fit_debug.h"
#include "common/debug/lateral_escape_debug.h"
#include "common/debug/occ_collision_debug.h"
#include "common/debug/planner_sway_debug.h"
#include "common/debug/prediction_obstacle_collision_debug.h"
#include "common/debug/road_departure_debug.h"
#include "common/debug/task_trace_debug.h"
#include "common/ego/planning_path_collision_result.h"
#include "common/guardian/guardian_output.h"
#include "common/world/lane_topology.h"

namespace deepway {
namespace safety_guardian {

struct DebugSceneMark {
  std::string state;
  double distance_m = 0.0;
  bool distance_valid = false;
  double data_time_sec = 0.0;
  double age_sec = 0.0;
  std::string source;
};

struct DebugSceneContext {
  bool valid = false;
  DebugSceneMark toll_station;
  DebugSceneMark intersection;
  DebugSceneMark ramp;
  DebugSceneMark tunnel;
  std::string primary_scene;
  std::string primary_state;
  double primary_distance_m = 0.0;
  bool primary_distance_valid = false;
  std::string primary_source;
  double data_time_sec = 0.0;
  double age_sec = 0.0;
};

struct DebugPoint2D {
  double x = 0.0;
  double y = 0.0;
};

struct DebugEgo {
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double speed_mps = 0.0;
  double acceleration_mps2 = 0.0;
  double lateral_acceleration_mps2 = 0.0;
  double yaw_rate_radps = 0.0;
  // Yaw-rate sanitizer (raw → EMA → clamp); UI shows when clamped.
  bool yaw_rate_sanitize_valid = false;
  bool yaw_rate_sanitize_clamped = false;
  double yaw_rate_sanitize_raw_radps =
      std::numeric_limits<double>::quiet_NaN();
  double yaw_rate_sanitize_ema_radps =
      std::numeric_limits<double>::quiet_NaN();
  double yaw_rate_sanitize_result_radps =
      std::numeric_limits<double>::quiet_NaN();
  // 0=const ω0, 1=ω0→v·κ smoothstep (lead_history or ego_lane_centerline).
  int yaw_rate_rollout_mode_effective = 0;
  // "none" | "lead_history" | "ego_lane_centerline"
  std::string yaw_rate_kappa_blend_source = "none";
  // Situational κ-blend: curve_u in [0,1], effective hold/blend/w_max.
  double yaw_rate_curve_u = 0.0;
  double yaw_rate_kappa_blend_hold_sec_effective = 0.0;
  double yaw_rate_blend_time_sec_effective = 0.0;
  double yaw_rate_kappa_blend_max_weight_effective = 0.0;
  // Chassis overlay: localization global_state / HNP / IptsFuncModeReq.
  bool has_global_state = false;
  int32_t global_state = -1;
  std::string global_state_name;
  bool has_hnp_work_status = false;
  int32_t hnp_work_status = -1;
  std::string hnp_status_name;
  bool has_ipts_function_mode_req = false;
  int32_t ipts_function_mode_req = -1;
  std::string ipts_function_mode_req_name;
  // Chassis VehicleBodyInfo.emergency_light_signal (hazard / 双闪).
  bool has_emergency_light_signal = false;
  bool emergency_light_signal = false;
  // Chassis VehicleBodyInfo left/right turn signals (转向灯).
  bool has_left_turn_signal = false;
  bool left_turn_signal = false;
  bool has_right_turn_signal = false;
  bool right_turn_signal = false;
  // PredictionLeadVehicle.veh_body_info.leader_veh_safe_stop_req (按键确认).
  bool has_leader_veh_safe_stop_req = false;
  bool leader_veh_safe_stop_req = false;
  std::vector<DebugPoint2D> polygon;
  // Separate cabin mirrors (left then right); filled when enable_side_mirrors.
  std::vector<std::vector<DebugPoint2D>> mirror_polygon;
  DebugPoint2D hitch_point;
  bool hitch_point_valid = false;
  bool trailer_valid = false;
  double trailer_heading = 0.0;
  std::vector<DebugPoint2D> trailer_polygon;
};

struct DebugTrajectoryPoint {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double s = 0.0;
  double v = 0.0;
  double a = std::numeric_limits<double>::quiet_NaN();
  double relative_time = 0.0;
  std::vector<DebugPoint2D> tractor_polygon;
  bool trailer_valid = false;
  std::vector<DebugPoint2D> trailer_polygon;
};

struct DebugTrajectorySeries {
  bool valid = false;
  std::string source;
  std::string coordinate_frame;
  bool has_lane_id = false;
  int32_t lane_id = 0;
  double sample_dt_sec = 0.0;
  double horizon_sec = 0.0;
  std::vector<DebugTrajectoryPoint> points;
};

struct DebugCollisionInfo {
  bool evaluated = false;
  bool has_collision = false;
  std::string contact_region = "UNKNOWN";
  double ttc_sec = 1.0e9;
  double collision_x = 1.0e9;
  double collision_y = 1.0e9;
  double path_s = 1.0e9;
  std::string contact_body = "TRACTOR";
  bool future_overlap_valid = false;
  double future_lateral_overlap_m = 0.0;
  std::string decision_stage;
  std::string trajectory_source = "UNKNOWN";
  bool yaw_rate_relieved = false;
  double yaw_rate_relieved_ttc_sec = 1.0e9;
  double predicted_ttc_sec = 1.0e9;
  double yaw_rate_ttc_sec = 1.0e9;
};

struct DebugObstacleRegion {
  bool front_driving_area = false;
  bool front_blind_area = false;
  bool ego_body_area = false;
  bool ego_rear_area = false;
  bool ego_left_area = false;
  bool ego_right_area = false;
  bool ego_left_high_risk_area = false;
  bool ego_right_high_risk_area = false;
  bool left_crossing_area = false;
  bool right_crossing_area = false;
};

struct DebugFrontGapProjection {
  bool evaluated = false;
  bool valid = false;
  bool on_path = false;
  double near_x = std::numeric_limits<double>::quiet_NaN();
  double near_y = std::numeric_limits<double>::quiet_NaN();
  double near_s = std::numeric_limits<double>::quiet_NaN();
  double ego_front_s = std::numeric_limits<double>::quiet_NaN();
  double gap_m = std::numeric_limits<double>::quiet_NaN();
};

struct DebugObstacle {
  struct PredictionTrajectoryPoint {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double v = 0.0;
    double relative_time = 0.0;
  };

  struct PredictionTrajectory {
    uint32_t maneuver_type = 0;
    double probability = 0.0;
    std::vector<PredictionTrajectoryPoint> points;
  };

  uint32_t id = 0;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  // 自车系速度：vx/vy 为原始速率与选定方向；native 感知原值；kalman 为滤波诊断。
  double vx = 0.0;
  double vy = 0.0;
  double native_vx = 0.0;
  double native_vy = 0.0;
  double kalman_vx = 0.0;
  double kalman_vy = 0.0;
  double fitted_heading = 0.0;
  double tangential_accel_mps2 = std::numeric_limits<double>::quiet_NaN();
  // History heading-regression yaw rate (world, left positive); NaN unless
  // the fit passed its residual / heading-motion gates.
  double history_yaw_rate_radps = std::numeric_limits<double>::quiet_NaN();
  double history_yaw_rate_residual_rad =
      std::numeric_limits<double>::quiet_NaN();
  double req_decel_mps2 = std::numeric_limits<double>::quiet_NaN();
  DebugFrontGapProjection front_gap;
  FrenetFitDebug frenet_fit;
  FrenetFitDebug yaw_rate_fit;
  bool has_fitted_direction = false;
  std::string direction_source;
  std::vector<DebugPoint2D> history_ego_frame;
  double history_timestamp_sec = 0.0;
  double history_span_sec = 0.0;
  bool history_motion_valid = false;
  bool history_dimensions_stable = false;
  double history_speed_mps = 0.0;
  double history_displacement_m = 0.0;
  double history_fit_residual_m = 0.0;
  std::string history_motion_state = "unknown";
  std::string history_motion_state_source = "unknown";
  bool history_is_static = false;
  bool legacy_is_static = false;

  bool has_acceleration = false;
  double ax = 0.0;
  double ay = 0.0;
  double accel_x_rel = 0.0;
  double accel_y_rel = 0.0;
  // Perception velocity / acceleration before the CA-Kalman overwrite.
  bool has_raw_kinematics = false;
  double raw_vx = 0.0;
  double raw_vy = 0.0;
  bool raw_has_acceleration = false;
  double raw_ax = 0.0;
  double raw_ay = 0.0;
  double s = 0.0;
  double l = 0.0;
  double s_dot = 0.0;
  double l_dot = 0.0;
  double length = 0.0;
  double width = 0.0;
  uint32_t type = 0;
  uint32_t sub_type = 0;
  bool is_static = false;
  bool is_in_ego_lane = false;
  bool is_oncoming_vehicle = false;
  std::string classification;
  std::string classification_reason;
  bool used_by_freespace = false;
  bool used_by_lateral_escape = false;
  uint32_t tracking_times = 0;
  int32_t fusion_state = 0;
  uint32_t message_source = 0;
  uint32_t is_debug_obstacle = 0;
  bool is_virtual = false;
  bool has_measurement_timestamp = false;
  double measurement_timestamp_sec = 0.0;
  double time_alignment_dt_sec = 0.0;
  std::vector<DebugPoint2D> polygon;
  std::vector<DebugPoint2D> polygon_points;
  std::vector<PredictionTrajectory> prediction_trajectories;
  std::string collision_prediction_source;
  std::string collision_prediction_reason;
  std::vector<PredictionTrajectory> collision_prediction_trajectories;
  DebugCollisionInfo collision_info;
  DebugObstacleRegion region;
};

struct DebugOccPolygon {
  int32_t id = 0;
  bool has_id = false;
  double vx = 0.0;
  double vy = 0.0;
  bool has_velocity = false;
  bool is_static = true;
  uint32_t type = 0;
  uint32_t sub_type = 0;
  uint32_t tracking_times = 0;
  int32_t platoon_veh_order = -1;
  int32_t fusion_state = 0;
  std::string source;
  bool is_virtual = false;
  std::vector<DebugPoint2D> points;
  DebugCollisionInfo collision_info;
};

struct DebugNamedPolygon {
  std::string name;
  std::vector<DebugPoint2D> points;
};

struct DebugEgoRegionMap {
  bool valid = false;
  std::string invalid_reason;
  bool has_trailer = false;
  double articulation_angle_rad = 0.0;
  bool articulation_angle_valid = false;
  std::vector<DebugNamedPolygon> polygons;
};

struct DebugLaneLine {
  std::string id;
  std::string type;
  std::string source;
  std::vector<DebugPoint2D> points;
  // Parallel to points for road boundaries (empty for other lane lines).
  std::vector<std::string> boundary_types;
  std::vector<WorldModelLaneTopology> lane_topology;
};

struct DebugPlatoonObject {
  struct PredictionTrajectoryPoint {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double v = 0.0;
    double relative_time = 0.0;
  };

  struct PredictionTrajectory {
    uint32_t maneuver_type = 0;
    double probability = 0.0;
    std::vector<PredictionTrajectoryPoint> points;
  };

  std::string id;
  std::string role;
  std::string source;
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double speed_mps = 0.0;
  // Raw lead accelerate (NaN when absent); platoon FCW reads the same field.
  double acceleration_mps2 = std::numeric_limits<double>::quiet_NaN();
  std::vector<DebugPoint2D> polygon;
  std::vector<DebugPoint2D> tractor_polygon;
  DebugPoint2D hitch_point;
  bool hitch_point_valid = false;
  bool trailer_valid = false;
  double trailer_heading = 0.0;
  std::vector<DebugPoint2D> trailer_polygon;
  std::vector<PredictionTrajectory> prediction_trajectories;
};

struct DebugRiskTrigger {
  std::string source;
  std::string severity;
  std::string target_id;
  std::string label;
  double x = 0.0;
  double y = 0.0;
};

struct DebugSuggestedAction {
  LateralNotAction lateral_not_action = LateralNotAction::NONE;
  LonNotAction lon_not_action = LonNotAction::NONE;
  bool has_min_lateral_offset_m = false;
  double min_lateral_offset_m = 1.0e9;
  bool has_target_deceleration_mps2 = false;
  double target_deceleration_mps2 = 1.0e9;
};

// Mirrors RiskDetails variant fields; `kind` selects which subset is meaningful.
struct DebugRiskDetails {
  std::string kind;
  uint32_t obstacle_id = 0;
  std::string target_id;
  uint32_t obstacle_type = 0;
  RiskDirection direction = RiskDirection::NONE;
  double ttc_sec = 1.0e9;
  double time_to_overlap_sec = 1.0e9;
  double longitudinal_distance_m = 1.0e9;
  double lateral_distance_m = 1.0e9;
  double center_distance_m = 1.0e9;
  double d_rss_m = 1.0e9;
  double req_decel_mps2 = 1.0e9;
  double confidence = 0.0;
  bool hit_left = false;
  bool hit_right = false;
  double gap_m = 1.0e9;
  double ttc_lat_sec = 1.0e9;
  double ttc_coll_sec = 1.0e9;
  double v_close_mps = 0.0;
  std::string gate;
  std::string contact;
  double body_gap_m = 1.0e9;
  bool has_cutout = false;
  bool cutout = false;
  bool has_opening_exempt = false;
  bool opening_exempt = false;
  // Grade arms. Unset when has_grade_arms=false.
  bool has_grade_arms = false;
  bool ttc_hit = false;
  bool gap_hit = false;
  bool decel_hit = false;
  std::string imm_rear_mode;
  bool lon_departing = false;
  bool has_lon_gap_rate = false;
  double lon_gap_rate_mps = 0.0;
  bool has_behind_imm_rear = false;
  bool behind_imm_rear = false;
  bool capped = false;
  std::string cap_reason;
  std::string side;
  std::string metric_name;
  double metric_value = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
  int oscillation_count = 0;
};

// Mirrors RiskEvidence { id, key, type, severity, details, suggested_action,
// reason, upgraded_by_observer_emergency }.
struct DebugRiskEvidence {
  std::string evidence_id;
  std::string evidence_key;
  RiskType type = RiskType::UNKNOWN;
  RiskSeverity severity = RiskSeverity::NONE;
  DebugRiskDetails details;
  DebugSuggestedAction suggested_action;
  std::string reason;
  bool upgraded_by_observer_emergency = false;
};

struct DebugAction {
  bool emergency_brake = false;
  bool emergency_steering = false;
  bool decelerate_isvalid = false;
  bool steering_isvalid = false;
  double decelerate = 0.0;
  double steering = 0.0;
  double steering_rate = 0.0;
};

struct DebugPlatoonStatus {
  std::string function_mode;
  std::string scenario;
  std::string stage;
  std::string role;
  std::string platoon_state;
  std::string target_vehicle_id;
  std::string lead_vehicle_id;
  double target_speed_mps = 0.0;
  double lead_speed_mps = 0.0;
  double relative_speed_mps = 0.0;
  double thw_sec = 0.0;
  double target_thw_sec = 0.0;
  double inter_distance_m = 0.0;
  double target_inter_distance_m = 0.0;
  double ttc_sec = 0.0;
};

struct DebugPlanningStatus {
  std::string mode;
  std::string scenario;
  std::string stage;
  std::string trajectory_type;
  std::string target_lane_id;
  std::string path_id;
  bool is_replan = false;
  std::string error_code;
  double timestamp_sec = 0.0;
  double delay_ms = 0.0;
};

struct DebugModelIssue {
  std::string code;
  std::string reason;
  std::string target_id;
  std::string metric_name;
  double metric_value = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
};

struct DebugPlanningTrajectorySummary {
  bool checked = false;
  bool valid = true;
  uint64_t point_count = 0;
  double horizon_time_sec = 0.0;
  double horizon_distance_m = 0.0;
  double max_time_gap_sec = 0.0;
  double max_distance_gap_m = 0.0;
  double max_speed_mps = 0.0;
  double min_speed_mps = 0.0;
  double max_abs_accel_mps2 = 0.0;
  double max_abs_kappa = 0.0;
  std::string reason;
};

struct DebugPrimaryDriverModel {
  DebugPlanningTrajectorySummary planning_trajectory;
  std::vector<DebugModelIssue> issues;
};

struct DebugEgoModel {
  std::vector<DebugModelIssue> issues;
};

struct DebugEgoPredictedPathPoint {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double kappa = 0.0;
  double s = 0.0;
  bool theta_sub_valid = false;
  double theta_sub = 0.0;
};

struct DebugEgoPredictedTrajectorySample {
  double relative_time = 0.0;
  double path_s = 0.0;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double kappa = 0.0;
  double v = 0.0;
  double a = 0.0;
  std::vector<DebugPoint2D> tractor_polygon;
  // Separate left/right cabin mirrors; filled when enable_side_mirrors.
  std::vector<std::vector<DebugPoint2D>> mirror_polygon;
  bool trailer_valid = false;
  std::vector<DebugPoint2D> trailer_polygon;
  bool coarse_envelope_valid = false;
  double coarse_window_t_begin = 0.0;
  double coarse_window_t_end = 0.0;
  std::vector<DebugPoint2D> tractor_coarse_envelope;
  std::vector<DebugPoint2D> trailer_coarse_envelope;
};

struct DebugEgoPredictedTrajectory {
  std::string source;
  bool path_valid = false;
  std::vector<DebugEgoPredictedPathPoint> path_points;
  bool trajectory_valid = false;
  double sample_dt_sec = 0.2;
  double horizon_sec = 0.0;
  double coarse_window_sec = 1.0;
  std::vector<DebugEgoPredictedTrajectorySample> trajectory_samples;
};

struct DebugHistoryTrajectory {
  bool valid = false;
  int32_t id = 0;
  std::vector<DebugTrajectoryPoint> points;
};

struct DebugControlStatus {
  double timestamp_sec = 0.0;
  double delay_ms = 0.0;
  double steering_cmd_deg = 0.0;
  double steering_actual_deg = 0.0;
  double steering_torque_nm = 0.0;
  double acceleration_cmd_mps2 = 0.0;
  double acceleration_actual_mps2 = 0.0;
  // /pnc/control ControlCommand.decelerate (m/s²); NaN when decelerate_isvalid=false.
  double decelerate_mps2 = 0.0;
  bool decelerate_isvalid = false;
  bool brake_cmd = false;
  double brake_pedal_percent = 0.0;
  double brake_pedal_actual = 0.0;
  bool emergency_brake = false;
  double lateral_error_m = 0.0;
  double heading_error_deg = 0.0;
  double speed_error_mps = 0.0;
  std::string solver_status;
};

struct DebugControlPermissionBlocker {
  std::string code;
  std::string reason;
};

struct DebugInputHealth {
  bool required_inputs_ready = false;
  bool allow_control_release = false;
  bool observation_ready = false;
  bool longitudinal_ready = false;
  bool lateral_ready = false;
  std::string reason;
  std::vector<DebugControlPermissionBlocker> observation_blockers;
  std::vector<DebugControlPermissionBlocker> longitudinal_blockers;
  std::vector<DebugControlPermissionBlocker> lateral_blockers;
  double localization_delay_ms = 0.0;
  double chassis_delay_ms = 0.0;
  double planning_delay_ms = 0.0;
  double prediction_delay_ms = 0.0;
  double occ_delay_ms = 0.0;
  double control_delay_ms = 0.0;
  std::vector<std::string> stale_topics;
  bool sensor_lost = false;
  std::string map_quality;
  std::vector<DebugModelIssue> issues;
};

struct DebugControlPermissionDecision {
  std::string configured_level;
  std::string health_ceiling;
  std::string effective_level;
  std::string released_level;
  int configured_level_value = 0;
  int health_ceiling_value = 0;
  int effective_level_value = 0;
  int released_level_value = 0;
  double state_duration_sec = 0.0;
  double recovery_progress_sec = 0.0;
  std::string transition_reason;
  std::vector<DebugControlPermissionBlocker> longitudinal_blockers;
  std::vector<DebugControlPermissionBlocker> lateral_blockers;
};

struct DebugTopicState {
  std::string name;
  std::string category;
  bool received = false;
  bool stale = false;
  double last_receive_time_sec = 0.0;
  double message_timestamp_sec = 0.0;
  double delay_ms = 0.0;
  uint64_t element_count = 0;
};

struct DebugLateralEscapeSide {
  std::string candidate_id;
  std::string direction;
  bool selected = false;
  bool evaluated = false;
  bool drivable = false;
  bool valid = false;
  bool dynamics_valid = false;
  bool trailer_trajectory_valid = false;
  double max_abs_curvature = 0.0;
  double max_lateral_acceleration_mps2 = 0.0;
  double max_abs_steering_feedforward_deg = 0.0;
  double max_abs_steering_rate_degps = 0.0;
  double max_abs_articulation_angle_deg = 0.0;
  double max_abs_articulation_rate_degps = 0.0;
  double trailer_obstacle_clearance_m = 1.0e9;
  double trailer_restricted_line_clearance_m = 1.0e9;
  double lateral_shift_m = 0.0;
  double obstacle_clearance_m = 1.0e9;
  double restricted_line_clearance_m = 1.0e9;
  uint64_t evaluation_count = 0;
  uint64_t swept_polygon_count = 0;
  uint64_t lane_segment_count = 0;
  uint64_t lane_precise_distance_count = 0;
  uint64_t obstacle_precise_distance_count = 0;
  double swept_polygon_build_ms = 0.0;
  double lane_check_ms = 0.0;
  double obstacle_clearance_ms = 0.0;
  double avoidance_path_build_ms = 0.0;
  std::string blocked_reason;
  std::vector<DebugTrajectoryPoint> avoidance_path;
};

struct DebugLateralEscape {
  LateralAdmissionDebug admission;
  std::string avoidance_state;
  std::string avoidance_mode;
  std::string avoidance_reason;
  uint32_t planning_clear_exit_count = 0;
  // Consecutive-frame entry confirmation for a NEW ELKA episode.
  uint32_t elka_confirm_count = 0;
  bool enabled = false;
  bool evaluated = false;
  std::string selected_direction;
  std::string selected_candidate_id;
  bool current_target_valid = false;
  double sticky_target_l_m = 0.0;
  double current_target_l_m = 0.0;
  double current_target_dl_m = 0.0;
  uint64_t trajectory_point_count = 0;
  uint64_t search_trajectory_point_count = 0;
  uint64_t obstacle_polygon_count = 0;
  uint64_t filtered_obstacle_polygon_count = 0;
  uint64_t lane_line_count = 0;
  double collect_trajectory_ms = 0.0;
  double build_search_trajectory_ms = 0.0;
  double collect_obstacles_ms = 0.0;
  double filter_obstacles_ms = 0.0;
  double left_search_ms = 0.0;
  double right_search_ms = 0.0;
  DebugLateralEscapeSide left;
  DebugLateralEscapeSide right;
  std::vector<DebugLateralEscapeSide> candidates;
};

struct DebugCapabilityLimitsDecision {
  bool valid = false;
  bool decelerate_requested = false;
  bool steering_requested = false;
  double requested_decelerate = 0.0;
  double final_decelerate = 0.0;
  double min_allowed_decelerate = 0.0;
  double max_allowed_decelerate = 0.0;
  bool decelerate_clamped = false;
  double requested_steering = 0.0;
  double final_steering = 0.0;
  double max_abs_steering = 0.0;
  bool steering_clamped = false;
  double requested_steering_rate = 0.0;
  double final_steering_rate = 0.0;
  double max_abs_steering_rate = 0.0;
  bool steering_rate_clamped = false;
};

// Classified warning channels aligned with safety_guardian_msgs AlarmOutput.
struct DebugAlarms {
  bool front_veh_collision_warn = false;
  bool front_vru_collision_warn = false;
  bool front_blind_zone_warn = false;
  bool side_squeeze_warn = false;
  bool side_vru_warn = false;
  bool rear_fast_approach_veh_warn = false;
  bool wrong_way_veh_warn = false;
  bool road_departure_warn = false;
  bool ego_rollover_warn = false;
  bool front_warn = false;
  bool left_warn = false;
  bool right_warn = false;
  bool rear_warn = false;
  bool ego_inssufficient_braking_warn = false;
  bool ego_drifting_warn = false;
  bool ego_sway_warn = false;
  bool ego_sway_brake = false;
  bool ego_crosslane_warn = false;
  bool ego_hard_steering_warn = false;
  bool road_slippery_warn = false;
  bool trajectory_sanity_warn = false;
  bool reserved_1 = false;
  bool reserved_2 = false;
  bool reserved_3 = false;
  bool reserved_4 = false;
  bool reserved_5 = false;

  bool AnyActive() const {
    return front_veh_collision_warn || front_vru_collision_warn ||
           front_blind_zone_warn || side_squeeze_warn || side_vru_warn ||
           rear_fast_approach_veh_warn || wrong_way_veh_warn ||
           road_departure_warn || ego_rollover_warn ||
           front_warn || left_warn || right_warn || rear_warn ||
           ego_inssufficient_braking_warn || ego_drifting_warn ||
           ego_sway_warn || ego_sway_brake || ego_crosslane_warn ||
           ego_hard_steering_warn || road_slippery_warn ||
           trajectory_sanity_warn || reserved_1 || reserved_2 || reserved_3 ||
           reserved_4 || reserved_5;
  }
};

struct DebugSafetyCoDriver {
  double timestamp_sec = 0.0;
  std::string guardian_state;
  DebugControlPermissionDecision control_permission;
  uint64_t risk_evidence_count = 0;
  bool has_highest_risk = false;
  DebugRiskEvidence highest_risk;
  uint64_t selected_trajectory_id = 0;
  DebugAction action_snapshot;
  DebugAction final_output_snapshot;
  bool final_output_released = false;
  bool output_guard_applied = false;
  bool hnp_output_suppressed = false;
  DebugAlarms alarms;
  DebugAlarms published_alarms;
  std::string reason;
};

struct DebugWorldModelStats {
  bool valid = false;
  std::string invalid_reason;
  uint64_t planning_trajectory_point_count = 0;
  uint64_t control_adjusted_planning_trajectory_point_count = 0;
  uint64_t prediction_obstacle_count = 0;
  uint64_t processed_prediction_obstacle_count = 0;
  uint64_t static_prediction_obstacle_count = 0;
  uint64_t dynamic_prediction_obstacle_count = 0;
  uint64_t occ_polygon_count = 0;
  uint64_t processed_occ_polygon_count = 0;
  uint64_t static_occ_polygon_count = 0;
  uint64_t dynamic_occ_polygon_count = 0;
  bool freespace_valid = false;
  std::string freespace_invalid_reason;
  uint64_t freespace_sample_count = 0;
  uint64_t freespace_static_obstacle_count = 0;
  bool freespace_center_corridor_blocked = false;
  double freespace_nearest_center_blocked_s = 1.0e9;
  uint64_t lateral_escape_obstacle_polygon_count = 0;
  uint64_t lateral_escape_filtered_obstacle_polygon_count = 0;
  std::vector<DebugModelIssue> issues;
};

struct DebugFreeSpaceLateralInterval {
  double l_min = 0.0;
  double l_max = 0.0;
};

struct DebugFreeSpaceBlockedInterval {
  double l_min = 0.0;
  double l_max = 0.0;
  std::string source_type;
  std::string source_id;
};

struct DebugFreeSpaceSample {
  bool valid = false;
  std::string invalid_reason;
  double s = 0.0;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  bool has_road_boundary = false;
  double road_right_l = 0.0;
  double road_left_l = 0.0;
  std::vector<DebugFreeSpaceBlockedInterval> blocked_intervals;
  std::vector<DebugFreeSpaceLateralInterval> free_intervals;
  bool center_blocked = false;
  double center_clearance_m = 0.0;
  double widest_interval_width_m = 0.0;
  DebugFreeSpaceLateralInterval widest_interval;
};

struct DebugFreeSpace {
  bool valid = false;
  std::string invalid_reason;
  bool used_default_road_boundary = false;
  double sample_step_m = 0.0;
  double max_s_m = 0.0;
  uint64_t static_obstacle_count = 0;
  bool center_corridor_blocked = false;
  double nearest_center_blocked_s = 1.0e9;
  std::vector<DebugFreeSpaceSample> samples;
};

// Slim trailer debug: resolved present/length/angle after source selection.
struct TrailerProbeDebug {
  bool trailer_enabled_conf = false;
  bool present = false;
  std::string present_source = "off";
  bool has_hmi_towing = false;
  uint32_t hmi_towing = 0;
  bool has_hmi_vehicle_length = false;
  double hmi_vehicle_length_m = 0.0;
  bool detection_valid = false;
  double detection_angle_deg = 0.0;
  double articulation_deg = 0.0;
  std::string angle_source = "none";
  double effective_total_length_m = 0.0;
  double trailer_rear_m = 0.0;
  // Self-history health: rejected this frame, end age/gap, cumulative resets.
  bool history_rejected = false;
  double history_end_age_sec = 0.0;
  double history_end_gap_m = 0.0;
  uint32_t history_reset_count = 0;
};

// Shared lane-deviation cues for rear-fast / debug (ResolveDeviationSide).
struct LaneDeviationDebug {
  bool valid = false;
  // "none" / "left" / "right"
  std::string side = "none";
  // "none" / "signal" / "lead" / "path" / "lane"
  std::string source = "none";
  uint32_t source_mask = 0;
  bool chassis_left_turn = false;
  bool chassis_right_turn = false;
  // Planning turn_signal: 0=NONE, 1=LEFT, 2=RIGHT.
  uint32_t planning_turn_signal = 0;
  bool intent_active = false;
};

struct SafetyGuardianDebugFrame {
  static const char* Schema() { return "safety_guardian.debug_frame.v2"; }

  uint64_t frame_index = 0;
  double timestamp_sec = 0.0;
  // Outer RunOnce wall clock (BuildFrame through diagnosis). Same value as
  // topic latency_stats.total_time_ms. Does not include JSONL I/O.
  double process_time_ms = 0.0;
  DebugEgo ego;
  TrailerProbeDebug trailer_probe;
  LaneDeviationDebug lane_deviation;
  std::vector<DebugTrajectoryPoint> planning_trajectory;
  std::vector<DebugTrajectoryPoint> control_adjusted_planning_trajectory;
  DebugTrajectorySeries yaw_rate_predicted_trajectory;
  DebugTrajectorySeries yaw_rate_const_predicted_trajectory;
  DebugTrajectorySeries ego_lane_centerline_trajectory;
  DebugEgoPredictedTrajectory ego_predicted_trajectory;
  DebugHistoryTrajectory ego_history_path;
  DebugHistoryTrajectory lead_history_path;
  std::vector<DebugLaneLine> lane_lines;
  std::vector<DebugPlatoonObject> platoon_objects;
  std::vector<DebugObstacle> prediction_obstacles;
  std::vector<DebugOccPolygon> occ_polygons;
  std::vector<DebugOccPolygon> processed_occ_polygons;
  DebugEgoRegionMap ego_region_map;
  OccCollisionDebug occ_collision;
  PlannerSwayDebug planner_sway;
  RoadDepartureDebug road_departure;
  DynamicsMonitorDebug dynamics_monitor;
  TrajectorySanityDebug trajectory_sanity;
  PredictionObstacleCollisionDebug prediction_obstacle_collision;
  PlanningPathCollisionResult planning_path_collision;
  std::vector<DebugRiskTrigger> risk_triggers;
  std::vector<CollisionEventDebug> collision_events;
  std::vector<DebugRiskEvidence> risk_evidences;
  RiskSeverity risk_severity = RiskSeverity::NONE;
  RiskType risk_source = RiskType::UNKNOWN;
  std::string reason;
  std::string primary_risk_evidence_id;
  std::string controlling_evidence_id;
  uint64_t selected_trajectory_id = 0;
  DebugAction action;
  SelectedTrajectory selected_trajectory;
  TrajectoryTrackingControl trajectory_tracking_control;
  DebugPlatoonStatus platoon;
  DebugPrimaryDriverModel primary_driver_model;
  DebugEgoModel ego_model;
  DebugPlanningStatus planning_status;
  DebugControlStatus control_status;
  DebugInputHealth input_health;
  std::vector<DebugTopicState> topic_states;
  DebugWorldModelStats world_model;
  DebugFreeSpace freespace;
  DebugLateralEscape lateral_escape;
  TrajectorySearchSpace search_space;
  // In-memory compatibility copy; JSONL serializes search_space only.
  LateralFreeLSpace lateral_free_l;
  TaskTraceDebugList task_trace;
  DebugCapabilityLimitsDecision capability_limits_decision;
  DebugSafetyCoDriver safety_codriver;
  DebugSceneContext scene_context;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_DEBUG_FRAME_H_
