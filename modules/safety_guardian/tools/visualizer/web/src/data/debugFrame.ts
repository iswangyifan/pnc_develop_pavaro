export const DEBUG_FRAME_SCHEMA = "safety_guardian.debug_frame.v2";

export type RiskSeverity = "NONE" | "WARNING" | "IMMINENT" | "CRITICAL";

export type RiskType =
  | "UNKNOWN"
  | "EGO_TRAJECTORY_SANITY"
  | "EGO_SWAY"
  | "EGO_CROSSLANE"
  | "EGO_HARD_STEERING"
  | "EGO_ROAD_DEPARTURE"
  | "EGO_SLIPPERY_ROAD"
  | "EGO_ROLLOVER"
  | "EGO_DRIFTING"
  | "EGO_INSUFFICIENT_BRAKING"
  | "FRONT_VEHICLE"
  | "FRONT_VRU"
  | "FRONT_BLIND_ZONE"
  | "SIDE_SQUEEZE"
  | "SIDE_VRU"
  | "REAR_FAST_APPROACH"
  | "WRONG_WAY"
  | "PLATOON_LEAD_FCW";

export type CollisionEventSource = "NONE" | "PREDICTION" | "OCC";

export type RiskSource =
  | "NONE"
  | "INPUT_HEALTH"
  | "PLANNING_TRAJECTORY"
  | "WORLD_MODEL"
  | "COLLISION"
  | "OCC_COLLISION"
  | "MAIN_FUNCTION"
  | "DYNAMICS"
  | "PLATOON"
  | RiskType
  | CollisionEventSource;

export interface Point2D {
  x: number | null;
  y: number | null;
}

export interface EgoDebug {
  valid: boolean;
  x: number | null;
  y: number | null;
  heading: number | null;
  speed_mps: number | null;
  /** From Localization.linear_acceleration.x (vehicle frame). */
  acceleration_mps2?: number | null;
  /** From Localization.linear_acceleration.y (vehicle frame). */
  lateral_acceleration_mps2?: number | null;
  /** From Localization.angular_velocity.z (rad/s). */
  yaw_rate_radps?: number | null;
  /** Localization raw → EMA → clamp result (rad/s). */
  yaw_rate_sanitize_valid?: boolean | null;
  yaw_rate_sanitize_clamped?: boolean | null;
  yaw_rate_sanitize_raw_radps?: number | null;
  yaw_rate_sanitize_ema_radps?: number | null;
  yaw_rate_sanitize_result_radps?: number | null;
  /** 0=const ω0, 1=ω0→v·κ smoothstep. */
  yaw_rate_rollout_mode_effective?: number | null;
  /** none | lead_history | ego_lane_centerline */
  yaw_rate_kappa_blend_source?: string | null;
  /** Situational κ-blend: |ω0|→curve_u, then effective hold/blend/w_max. */
  yaw_rate_curve_u?: number | null;
  yaw_rate_kappa_blend_hold_sec_effective?: number | null;
  yaw_rate_blend_time_sec_effective?: number | null;
  yaw_rate_kappa_blend_max_weight_effective?: number | null;
  /** Localization GlobalLocalizeState, e.g. 10 = AHRS_FUSE_ALL_GOOD. */
  global_state?: number | null;
  global_state_name?: string | null;
  /** Chassis VehicleBodyInfo.hnp_work_status, e.g. 3 = HNP_CONTROL. */
  hnp_work_status?: number | null;
  hnp_status_name?: string | null;
  /** Chassis VehicleBodyInfo.ipts_function_mode_req, e.g. 2 = TRAJECTORY_FOLLOW. */
  ipts_function_mode_req?: number | null;
  ipts_function_mode_req_name?: string | null;
  /** Chassis VehicleBodyInfo.emergency_light_signal (hazard / 双闪). */
  emergency_light_signal?: boolean | null;
  /** Chassis VehicleBodyInfo.left_turn_signal (转向灯左). */
  left_turn_signal?: boolean | null;
  /** Chassis VehicleBodyInfo.right_turn_signal (转向灯右). */
  right_turn_signal?: boolean | null;
  /** PredictionLeadVehicle.veh_body_info.leader_veh_safe_stop_req (按键确认). */
  leader_veh_safe_stop_req?: boolean | null;
  polygon: Point2D[];
  /** Separate cabin mirrors (left then right); present when enable_side_mirrors. */
  mirror_polygon?: Point2D[][];
  hitch_point?: Point2D | null;
  trailer_valid?: boolean | null;
  trailer_heading?: number | null;
  trailer_polygon?: Point2D[];
}

export interface TrajectoryPointDebug {
  x: number | null;
  y: number | null;
  theta: number | null;
  s: number | null;
  v: number | null;
  a?: number | null;
  relative_time: number | null;
  tractor_polygon?: Point2D[];
  trailer_valid?: boolean | null;
  trailer_polygon?: Point2D[];
}

export interface TrajectorySeriesDebug {
  valid?: boolean | null;
  source?: string | null;
  coordinate_frame?: string | null;
  lane_id?: number | null;
  sample_dt_sec?: number | null;
  horizon_sec?: number | null;
  points?: TrajectoryPointDebug[];
}

export interface CollisionInfoDebug {
  evaluated?: boolean | null;
  has_collision?: boolean | null;
  contact_region?: string | null;
  ttc_sec?: number | null;
  collision_x?: number | null;
  collision_y?: number | null;
  path_s?: number | null;
  contact_body?: string | null;
  decision_stage?: string | null;
  yaw_rate_relieved?: boolean | null;
  yaw_rate_relieved_ttc_sec?: number | null;
  predicted_ttc_sec?: number | null;
  yaw_rate_ttc_sec?: number | null;
}

export interface ObstacleRegionDebug {
  front_driving_area?: boolean | null;
  front_blind_area?: boolean | null;
  ego_body_area?: boolean | null;
  ego_rear_area?: boolean | null;
  ego_left_area?: boolean | null;
  ego_right_area?: boolean | null;
  ego_left_high_risk_area?: boolean | null;
  ego_right_high_risk_area?: boolean | null;
  left_crossing_area?: boolean | null;
  right_crossing_area?: boolean | null;
}

export type HistoryFitDebug = {
  valid: boolean;
  in_roi: boolean;
  truncated: boolean;
  mode: string;
  reason: string;
  reference_id: string;
  reference_type: string;
  reference_timestamp_sec: number;
  s_dot: number;
  l_dot: number;
  s_residual_m: number;
  l_residual_m: number;
  span_sec: number;
  roi_rear_s: number;
  roi_front_s: number;
  roi_half_width_m: number;
  heading_diff_deg?: number | null;
  motion_model?: string;
  yaw_rate_radps?: number | null;
  relative_heading_deg?: number | null;
  history: (Point2D & { t: number; s: number; l: number })[];
  reference: (Point2D & { t: number; s: number; l: number })[];
  prediction: (Point2D & { t: number; s: number; l: number })[];
};

export interface ObstacleDebug {
  tangential_accel_mps2?: number | null;
  history_yaw_rate_radps?: number | null;
  history_yaw_rate_residual_rad?: number | null;
  req_decel_mps2?: number | null;
  collision_prediction_source?: string;
  collision_prediction_reason?: string;
  collision_prediction_trajectories?: PredictionTrajectoryDebug[];
  prediction_trajectories?: {
    maneuver_type: number;
    probability: number | null;
    points: {
      x: number | null;
      y: number | null;
      theta: number | null;
      v: number | null;
      relative_time: number | null;
    }[];
  }[];
  id: number;
  x: number | null;
  y: number | null;
  heading: number | null;
  vx: number | null;
  vy: number | null;
  native_vx?: number | null;
  native_vy?: number | null;
  kalman_vx?: number | null;
  kalman_vy?: number | null;
  fitted_heading?: number | null;
  has_measurement_timestamp?: boolean;
  measurement_timestamp_sec?: number | null;
  frenet_fit?: HistoryFitDebug;
  yaw_rate_fit?: HistoryFitDebug;
  has_fitted_direction?: boolean | null;
  direction_source?: string | null;
  history_ego_frame?: Point2D[];
  has_acceleration?: boolean | null;
  ax?: number | null;
  ay?: number | null;
  accel_x_rel?: number | null;
  accel_y_rel?: number | null;
  raw_vx?: number | null;
  raw_vy?: number | null;
  raw_has_acceleration?: boolean | null;
  raw_ax?: number | null;
  raw_ay?: number | null;
  s?: number | null;
  l?: number | null;
  s_dot?: number | null;
  l_dot?: number | null;
  length: number | null;
  width: number | null;
  type?: number | null;
  sub_type?: number | null;
  is_static?: boolean | null;
  is_in_ego_lane?: boolean | null;
  is_oncoming_vehicle?: boolean | null;
  classification?: string | null;
  classification_reason?: string | null;
  used_by_freespace?: boolean | null;
  used_by_lateral_escape?: boolean | null;
  tracking_times?: number | null;
  fusion_state?: number | null;
  is_debug_obstacle?: number | null;
  is_virtual?: boolean | null;
  polygon: Point2D[];
  polygon_points?: Point2D[];
  collision_info?: CollisionInfoDebug | null;
  region?: ObstacleRegionDebug | null;
}

export interface PredictionTrajectoryDebug {
  maneuver_type: number;
  probability: number | null;
  points: {
    x: number | null;
    y: number | null;
    theta: number | null;
    v: number | null;
    relative_time: number | null;
  }[];
}

export interface OccPolygonDebug {
  id?: number | null;
  has_id?: boolean | null;
  vx?: number | null;
  vy?: number | null;
  has_velocity?: boolean | null;
  is_static?: boolean | null;
  type?: number | null;
  sub_type?: number | null;
  tracking_times?: number | null;
  platoon_veh_order?: number | null;
  fusion_state?: number | null;
  source?: string | null;
  is_virtual?: boolean | null;
  points: Point2D[];
  collision_info?: CollisionInfoDebug | null;
}

export interface FreeSpaceLateralIntervalDebug {
  l_min: number | null;
  l_max: number | null;
}

export interface FreeSpaceBlockedIntervalDebug
  extends FreeSpaceLateralIntervalDebug {
  source_type?: string | null;
  source_id?: string | null;
}

export interface FreeSpaceSampleDebug {
  valid?: boolean | null;
  invalid_reason?: string | null;
  s?: number | null;
  x?: number | null;
  y?: number | null;
  theta?: number | null;
  has_road_boundary?: boolean | null;
  road_right_l?: number | null;
  road_left_l?: number | null;
  blocked_intervals?: FreeSpaceBlockedIntervalDebug[];
  free_intervals?: FreeSpaceLateralIntervalDebug[];
  center_blocked?: boolean | null;
  center_clearance_m?: number | null;
  widest_interval_width_m?: number | null;
  widest_interval?: FreeSpaceLateralIntervalDebug | null;
}

export interface FreeSpaceDebug {
  valid?: boolean | null;
  invalid_reason?: string | null;
  used_default_road_boundary?: boolean | null;
  sample_step_m?: number | null;
  max_s_m?: number | null;
  static_obstacle_count?: number | null;
  center_corridor_blocked?: boolean | null;
  nearest_center_blocked_s?: number | null;
  samples?: FreeSpaceSampleDebug[];
}

export interface LaneLineDebug {
  id: string;
  type: string;
  source: string;
  points: Point2D[];
  /** Parallel to points for road boundaries (curb/barrier/natural/...). */
  boundary_types?: string[];
  lane_topology?: LaneTopologyDebug[];
}

export interface LaneTopologyDebug {
  lane_id: number;
  overlap_lane_id: number;
  start_s: number;
  end_s: number;
  lane_length: number;
  lane_split: boolean;
  lane_merge: boolean;
  lane_cross: boolean;
  lane_overlap: boolean;
  valid: boolean;
}

export interface PlatoonObjectDebug {
  id: string;
  role: string;
  source: string;
  valid: boolean;
  x: number | null;
  y: number | null;
  heading: number | null;
  speed_mps: number | null;
  acceleration_mps2?: number | null;
  polygon: Point2D[];
  tractor_polygon?: Point2D[];
  hitch_point?: Point2D | null;
  trailer_valid?: boolean | null;
  trailer_heading?: number | null;
  trailer_polygon?: Point2D[];
  prediction_trajectories?: PredictionTrajectoryDebug[];
}

export interface RiskTriggerDebug {
  source: RiskSource | string;
  severity: RiskSeverity | string;
  target_id: string;
  label: string;
  x: number | null;
  y: number | null;
}

export interface CollisionEventDebug {
  valid?: boolean | null;
  source?: RiskSource | string | null;
  severity?: RiskSeverity | string | null;
  trajectory_source?: string | null;
  target_id?: string | null;
  ttc_sec?: number | null;
  track_duration_sec?: number | null;
  contact_valid?: boolean | null;
  contact_x?: number | null;
  contact_y?: number | null;
  contact_region?: string | null;
  contact_body?: string | null;
  articulation_angle_rad?: number | null;
  ego_x?: number | null;
  ego_y?: number | null;
  ego_heading?: number | null;
  ego_s?: number | null;
  path_s_begin?: number | null;
  path_s_end?: number | null;
  obstacle_x?: number | null;
  obstacle_y?: number | null;
  obstacle_heading?: number | null;
  risk_distance_m?: number | null;
  overlap?: boolean | null;
  trigger_type?: string | null;
  contour_distance_m?: number | null;
  buffered_contour_distance_m?: number | null;
  stop_corridor_distance_m?: number | null;
  probability?: number | null;
  maneuver_type?: number | null;
  reason?: string | null;
}

export interface RiskDebug {
  severity: RiskSeverity;
  source: RiskSource;
  reason: string;
}

export type RiskDirection = "NONE" | "FRONT" | "REAR" | "LEFT" | "RIGHT";

export interface SuggestedActionDebug {
  /** Suppress this side: NONE / NOT_LEFT / NOT_RIGHT / NOT_BOTH. */
  lateral_not_action?: string | null;
  /** 禁刹: NONE, or NOT_BRAKE to forbid braking. */
  lon_not_action?: string | null;
  min_lateral_offset_m?: number | null;
  target_deceleration_mps2?: number | null;
}

export interface RiskDetailsDebug {
  kind?: string | null;
  obstacle_id?: number | null;
  target_id?: string | null;
  obstacle_type?: number | null;
  direction?: RiskDirection | string | null;
  ttc_sec?: number | null;
  time_to_overlap_sec?: number | null;
  longitudinal_distance_m?: number | null;
  lateral_distance_m?: number | null;
  center_distance_m?: number | null;
  d_rss_m?: number | null;
  req_decel_mps2?: number | null;
  confidence?: number | null;
  hit_left?: boolean | null;
  hit_right?: boolean | null;
  gap_m?: number | null;
  ttc_lat_sec?: number | null;
  ttc_coll_sec?: number | null;
  v_close_mps?: number | null;
  gate?: string | null;
  /** Grade arms. Absent on evidence that does not run forward grading. */
  ttc_hit?: boolean | null;
  gap_hit?: boolean | null;
  decel_hit?: boolean | null;
  contact?: string | null;
  body_gap_m?: number | null;
  cutout?: boolean | null;
  opening_exempt?: boolean | null;
  imm_rear_mode?: string | null;
  lon_departing?: boolean | null;
  lon_gap_rate_mps?: number | null;
  behind_imm_rear?: boolean | null;
  capped?: boolean | null;
  /** CapObstacle non_primary or CapShortTracked tracking_times. */
  cap_reason?: string | null;
  side?: string | null;
  metric_name?: string | null;
  metric_value?: number | null;
  metric_unit?: string | null;
  duration_sec?: number | null;
  oscillation_count?: number | null;
}

/** Mirrors RiskEvidence { id, key, type, severity, details, suggested_action, reason }. */
export interface RiskEvidenceDebug {
  evidence_id?: string | null;
  evidence_key?: string | null;
  type?: RiskType | string | null;
  source?: RiskSource | string | null;
  severity: RiskSeverity;
  details?: RiskDetailsDebug | null;
  suggested_action?: SuggestedActionDebug | null;
  reason: string;
  /** True when WARNING→IMMINENT via observer emergency (hazard rising edge). */
  upgraded_by_observer_emergency?: boolean | null;
  /** @deprecated Flat fields from older jsonl; prefer details / suggested_action. */
  direction?: RiskDirection | string | null;
  target_id?: string | null;
  ttc_sec?: number | null;
  center_distance_m?: number | null;
  contour_distance_m?: number | null;
  buffered_contour_distance_m?: number | null;
  stop_corridor_distance_m?: number | null;
  longitudinal_distance_m?: number | null;
  lateral_distance_m?: number | null;
  time_to_overlap_sec?: number | null;
  time_to_min_distance_sec?: number | null;
  stop_margin_m?: number | null;
  gap_m?: number | null;
  confidence?: number | null;
  /** Suppress this side: NONE / NOT_LEFT / NOT_RIGHT / NOT_BOTH. */
  lateral_not_action?: string | null;
  /** 禁刹: NONE, or NOT_BRAKE to forbid braking. */
  lon_not_action?: string | null;
  min_lateral_offset_m?: number | null;
  target_deceleration_mps2?: number | null;
  brake_feasibility_evaluated?: boolean | null;
  brake_feasible?: boolean | null;
  required_deceleration_mps2?: number | null;
  available_deceleration_mps2?: number | null;
  brake_margin_mps2?: number | null;
  effective_brake_distance_m?: number | null;
  closing_speed_mps?: number | null;
}

export function evidenceType(
  evidence: Pick<RiskEvidenceDebug, "type" | "source"> | null | undefined,
): string {
  const type = evidence?.type;
  if (type != null && String(type).length > 0) {
    return String(type);
  }
  const source = evidence?.source;
  if (source != null && String(source).length > 0) {
    return String(source);
  }
  return "UNKNOWN";
}

export function evidenceTargetId(evidence: RiskEvidenceDebug | null | undefined): string {
  const nested = evidence?.details?.target_id;
  if (nested != null && String(nested).length > 0) {
    return String(nested);
  }
  const obstacleId = evidence?.details?.obstacle_id;
  if (obstacleId != null && Number.isFinite(obstacleId) && obstacleId !== 0) {
    return String(obstacleId);
  }
  return String(evidence?.target_id ?? "");
}

export function evidenceTtcSec(evidence: RiskEvidenceDebug | null | undefined): number | null {
  const details = evidence?.details;
  if (details?.kind === "ObstacleNearDetails") {
    const value = details.ttc_lat_sec ?? details.ttc_sec;
    return value != null && Number.isFinite(value) ? value : null;
  }
  if (details?.ttc_sec != null && Number.isFinite(details.ttc_sec)) {
    return details.ttc_sec;
  }
  if (evidence?.ttc_sec != null && Number.isFinite(evidence.ttc_sec)) {
    return evidence.ttc_sec;
  }
  return null;
}

export function collisionEventTtcSec(
  event: CollisionEventDebug | null | undefined,
): number | null {
  if (event?.ttc_sec != null && Number.isFinite(event.ttc_sec)) {
    return event.ttc_sec;
  }
  return null;
}

export function evidenceDirection(
  evidence: RiskEvidenceDebug | null | undefined,
): string {
  const nested = evidence?.details?.direction;
  if (nested != null && String(nested).length > 0) {
    return String(nested);
  }
  return String(evidence?.direction ?? "NONE");
}

export interface ActionDebug {
  emergency_brake: boolean;
  emergency_steering: boolean;
  decelerate_isvalid: boolean;
  steering_isvalid: boolean;
  decelerate: number | null;
  steering: number | null;
  steering_rate: number | null;
}

export interface TrajectoryTrackingControlDebug {
  evaluated?: boolean | null;
  tracking_valid?: boolean | null;
  trajectory_id?: number | null;
  timestamp_sec?: number | null;
  nearest_point_index?: number | null;
  target_point_index?: number | null;
  lookahead_m?: number | null;
  speed_mps?: number | null;
  speed_kph?: number | null;
  yaw_rate_radps?: number | null;
  measured_steer_deg?: number | null;
  vehicle_mass_kg?: number | null;
  cross_track_error_m?: number | null;
  heading_error_deg?: number | null;
  preview_heading_error_deg?: number | null;
  heading_error_combine_deg?: number | null;
  preview_time_sec?: number | null;
  lat_err_k?: number | null;
  heading_err_gain?: number | null;
  target_x?: number | null;
  target_y?: number | null;
  target_heading?: number | null;
  target_curvature?: number | null;
  curvature_feedforward_preview_time_sec?: number | null;
  curvature_feedforward_kappa?: number | null;
  curvature_feedforward_wheelbase_m?: number | null;
  lateral_integral_deg?: number | null;
  feedforward_steering_deg?: number | null;
  curvature_feedforward_steering_deg?: number | null;
  feedback_steering_deg?: number | null;
  stanley_steering_deg?: number | null;
  yaw_rate_error?: number | null;
  yaw_rate_kp?: number | null;
  yaw_rate_err_gain?: number | null;
  yaw_rate_pid_output?: number | null;
  yaw_rate_feedback_raw_deg?: number | null;
  yaw_rate_feedback_deg?: number | null;
  yaw_rate_blend_weight?: number | null;
  steer_d_term_deg?: number | null;
  steering_offset_deg?: number | null;
  requested_steering_deg?: number | null;
  max_abs_steer_deg?: number | null;
  max_steer_rate_degps?: number | null;
  rate_limit_origin_deg?: number | null;
  limited_steering_deg?: number | null;
  steering_rate_degps?: number | null;
  steering_clamped?: boolean | null;
  steering_rate_clamped?: boolean | null;
  stop_flg?: boolean | null;
  activation_seeded?: boolean | null;
  rejection_reason?: string | null;
}

export interface AlarmsDebug {
  front_veh_collision_warn?: boolean | null;
  front_vru_collision_warn?: boolean | null;
  front_blind_zone_warn?: boolean | null;
  side_squeeze_warn?: boolean | null;
  side_vru_warn?: boolean | null;
  rear_fast_approach_veh_warn?: boolean | null;
  wrong_way_veh_warn?: boolean | null;
  road_departure_warn?: boolean | null;
  ego_rollover_warn?: boolean | null;
  front_warn?: boolean | null;
  left_warn?: boolean | null;
  right_warn?: boolean | null;
  rear_warn?: boolean | null;
  ego_inssufficient_braking_warn?: boolean | null;
  ego_drifting_warn?: boolean | null;
  ego_sway_warn?: boolean | null;
  ego_sway_brake?: boolean | null;
  ego_crosslane_warn?: boolean | null;
  ego_hard_steering_warn?: boolean | null;
  road_slippery_warn?: boolean | null;
  trajectory_sanity_warn?: boolean | null;
  reserved_1?: boolean | null;
  reserved_2?: boolean | null;
  reserved_3?: boolean | null;
  reserved_4?: boolean | null;
  reserved_5?: boolean | null;
}

// Order matches DebugAlarms / AlarmOutput / JSONL WriteAlarmsObject.
export const ALARM_CHANNEL_LABELS: ReadonlyArray<{
  key: keyof AlarmsDebug;
  label: string;
}> = [
  { key: "front_veh_collision_warn", label: "前车碰撞" },
  { key: "front_vru_collision_warn", label: "前向VRU碰撞" },
  { key: "front_blind_zone_warn", label: "前盲区目标" },
  { key: "side_squeeze_warn", label: "侧向挤压" },
  { key: "side_vru_warn", label: "侧向VRU" },
  { key: "rear_fast_approach_veh_warn", label: "后方快速接近" },
  { key: "wrong_way_veh_warn", label: "逆行车辆" },
  { key: "road_departure_warn", label: "偏离道路" },
  { key: "ego_rollover_warn", label: "侧翻风险" },
  { key: "front_warn", label: "前碰撞风险提示" },
  { key: "left_warn", label: "左侧碰撞风险提示" },
  { key: "right_warn", label: "右侧碰撞风险提示" },
  { key: "rear_warn", label: "后碰撞风险提示" },
  { key: "ego_inssufficient_braking_warn", label: "制动能力不足" },
  { key: "ego_drifting_warn", label: "车辆漂移" },
  // ego_sway_brake stays on AlarmsDebug / JSONL but is not a separate UI
  // channel; level is on ledger severity (WARNING / IMMINENT).
  { key: "ego_sway_warn", label: "画龙预警" },
  { key: "ego_crosslane_warn", label: "压线预警" },
  { key: "ego_hard_steering_warn", label: "急打方向" },
  { key: "road_slippery_warn", label: "路面湿滑" },
  { key: "trajectory_sanity_warn", label: "轨迹合理性" },
  { key: "reserved_1", label: "预留1" },
  { key: "reserved_2", label: "预留2" },
  { key: "reserved_3", label: "预留3" },
  { key: "reserved_4", label: "预留4" },
  { key: "reserved_5", label: "预留5" },
];

export function activeAlarmChannels(
  alarms: AlarmsDebug | null | undefined,
): Array<{ key: keyof AlarmsDebug; label: string }> {
  if (alarms == null) {
    return [];
  }
  return ALARM_CHANNEL_LABELS.filter((item) => alarms[item.key] === true);
}

export function suppressedAlarmChannels(
  computed: AlarmsDebug | null | undefined,
  published: AlarmsDebug | null | undefined,
): Array<{ key: keyof AlarmsDebug; label: string }> {
  if (computed == null || published == null) {
    return [];
  }
  return ALARM_CHANNEL_LABELS.filter(
    (item) => computed[item.key] === true && published[item.key] !== true,
  );
}

export interface SafetyCoDriverDebug {
  timestamp_sec?: number | null;
  /** Legacy debug-frame field. New logs no longer emit it. */
  safety_mode?: string | null;
  guardian_state?: string | null;
  control_permission?: ControlPermissionDecisionDebug | null;
  /** Legacy debug-frame field, normalized by debugLogLoader. */
  control_authority?: ControlPermissionDecisionDebug | null;
  risk_evidence_count?: number | null;
  has_highest_risk?: boolean | null;
  highest_risk?: Partial<RiskEvidenceDebug> | null;
  selected_trajectory_id?: number | null;
  action_snapshot?: Partial<ActionDebug> | null;
  final_output_snapshot?: Partial<ActionDebug> | null;
  final_output_released?: boolean | null;
  output_guard_applied?: boolean | null;
  hnp_output_suppressed?: boolean | null;
  alarms?: AlarmsDebug | null;
  published_alarms?: AlarmsDebug | null;
  reason?: string | null;
}

export interface ControlPermissionBlockerDebug {
  code?: string | null;
  reason?: string | null;
}

export interface ControlPermissionDecisionDebug {
  configured_level?: string | null;
  health_ceiling?: string | null;
  effective_level?: string | null;
  released_level?: string | null;
  configured_level_value?: number | null;
  health_ceiling_value?: number | null;
  effective_level_value?: number | null;
  released_level_value?: number | null;
  state_duration_sec?: number | null;
  recovery_progress_sec?: number | null;
  transition_reason?: string | null;
  longitudinal_blockers?: ControlPermissionBlockerDebug[];
  lateral_blockers?: ControlPermissionBlockerDebug[];
}

export interface PlatoonStatusDebug {
  function_mode?: string | null;
  scenario?: string | null;
  stage?: string | null;
  role?: string | null;
  platoon_state?: string | null;
  target_vehicle_id?: string | null;
  lead_vehicle_id?: string | null;
  target_speed_mps?: number | null;
  lead_speed_mps?: number | null;
  relative_speed_mps?: number | null;
  thw_sec?: number | null;
  target_thw_sec?: number | null;
  inter_distance_m?: number | null;
  target_inter_distance_m?: number | null;
  ttc_sec?: number | null;
}

export interface PlanningStatusDebug {
  mode?: string | null;
  scenario?: string | null;
  stage?: string | null;
  trajectory_type?: string | null;
  target_lane_id?: string | null;
  path_id?: string | null;
  is_replan?: boolean | null;
  error_code?: string | null;
  timestamp_sec?: number | null;
  delay_ms?: number | null;
}

export interface ControlStatusDebug {
  timestamp_sec?: number | null;
  delay_ms?: number | null;
  steering_cmd_deg?: number | null;
  steering_actual_deg?: number | null;
  /** Chassis steer_info.steer_torque, Nm when available. */
  steering_torque_nm?: number | null;
  acceleration_cmd_mps2?: number | null;
  acceleration_actual_mps2?: number | null;
  /** /pnc/control ControlCommand.decelerate when decelerate_isvalid. */
  decelerate_mps2?: number | null;
  decelerate_isvalid?: boolean | null;
  brake_cmd?: boolean | null;
  /** Chassis brake pedal opening, percent 0~100 when available. */
  brake_pedal_percent?: number | null;
  /** Raw chassis brake_info.pedal_actual when available. */
  brake_pedal_actual?: number | null;
  emergency_brake?: boolean | null;
  lateral_error_m?: number | null;
  heading_error_deg?: number | null;
  speed_error_mps?: number | null;
  solver_status?: string | null;
}

export interface InputHealthDebug {
  required_inputs_ready?: boolean | null;
  allow_control_release?: boolean | null;
  observation_ready?: boolean | null;
  longitudinal_ready?: boolean | null;
  lateral_ready?: boolean | null;
  reason?: string | null;
  observation_blockers?: ControlPermissionBlockerDebug[];
  longitudinal_blockers?: ControlPermissionBlockerDebug[];
  lateral_blockers?: ControlPermissionBlockerDebug[];
  localization_delay_ms?: number | null;
  chassis_delay_ms?: number | null;
  planning_delay_ms?: number | null;
  prediction_delay_ms?: number | null;
  occ_delay_ms?: number | null;
  control_delay_ms?: number | null;
  stale_topics?: string[];
  sensor_lost?: boolean | null;
  map_quality?: string | null;
  issues?: ModelIssueDebug[];
}

export interface TopicStateDebug {
  name: string;
  category?: string | null;
  received?: boolean | null;
  stale?: boolean | null;
  last_receive_time_sec?: number | null;
  message_timestamp_sec?: number | null;
  delay_ms?: number | null;
  element_count?: number | null;
}

export interface LateralEscapeSideDebug {
  candidate_id?: string | null;
  direction?: string | null;
  selected?: boolean | null;
  evaluated?: boolean | null;
  drivable?: boolean | null;
  valid?: boolean | null;
  dynamics_valid?: boolean | null;
  trailer_trajectory_valid?: boolean | null;
  lateral_shift_m?: number | null;
  obstacle_clearance_m?: number | null;
  restricted_line_clearance_m?: number | null;
  max_abs_curvature?: number | null;
  max_lateral_acceleration_mps2?: number | null;
  max_abs_steering_feedforward_deg?: number | null;
  max_abs_steering_rate_degps?: number | null;
  max_abs_articulation_angle_deg?: number | null;
  max_abs_articulation_rate_degps?: number | null;
  trailer_obstacle_clearance_m?: number | null;
  trailer_restricted_line_clearance_m?: number | null;
  blocked_reason?: string | null;
  avoidance_path?: TrajectoryPointDebug[];
}

export interface LateralEscapeDebug {
  avoidance_state?: string | null;
  avoidance_mode?: string | null;
  avoidance_reason?: string | null;
  planning_clear_exit_count?: number | null;
  enabled?: boolean | null;
  evaluated?: boolean | null;
  selected_direction?: string | null;
  selected_candidate_id?: string | null;
  current_target_valid?: boolean | null;
  sticky_target_l_m?: number | null;
  current_target_l_m?: number | null;
  current_target_dl_m?: number | null;
  left?: LateralEscapeSideDebug;
  right?: LateralEscapeSideDebug;
  candidates?: LateralEscapeSideDebug[];
}

export interface ActionTraceDebug {
  primary_risk_evidence_id?: string | null;
  controlling_evidence_id?: string | null;
  selected_trajectory_id?: number | null;
}

export interface TaskTraceDebug {
  name: string;
  success: boolean;
  duration_ms: number | null;
  evidence_before: number;
  evidence_after: number;
  trajectories_before: number;
  trajectories_after: number;
  risk_before: string;
  risk_after: string;
  brake_before: boolean;
  brake_after: boolean;
  steer_before: boolean;
  steer_after: boolean;
  summary: string;
}

export type SceneState = "UNKNOWN" | "APPROACH" | "ON" | "EXIT";
export type SceneType = "TOLL_STATION" | "INTERSECTION" | "RAMP" | "TUNNEL";

export interface DebugSceneMark {
  state: SceneState | string;
  distance_m: number | null;
  distance_valid?: boolean | null;
  data_time_sec?: number | null;
  age_sec?: number | null;
  source?: string | null;
}

export interface DebugSceneContext {
  valid: boolean;
  toll_station: DebugSceneMark;
  intersection: DebugSceneMark;
  ramp: DebugSceneMark;
  tunnel: DebugSceneMark;
  primary_scene: SceneType | string;
  primary_state: SceneState | string;
  primary_distance_m: number | null;
  primary_distance_valid?: boolean | null;
  primary_source?: string | null;
  data_time_sec?: number | null;
  age_sec?: number | null;
}

export interface CapabilityLimitsDecisionDebug {
  valid: boolean;
  decelerate_requested: boolean;
  steering_requested: boolean;
  requested_decelerate: number | null;
  final_decelerate: number | null;
  min_allowed_decelerate: number | null;
  max_allowed_decelerate: number | null;
  decelerate_clamped: boolean;
  requested_steering: number | null;
  final_steering: number | null;
  max_abs_steering: number | null;
  steering_clamped: boolean;
  requested_steering_rate: number | null;
  final_steering_rate: number | null;
  max_abs_steering_rate: number | null;
  steering_rate_clamped: boolean;
}

export interface ModelIssueDebug {
  code: string;
  reason?: string | null;
  target_id?: string | null;
  metric_name?: string | null;
  metric_value?: number | null;
  metric_unit?: string | null;
  duration_sec?: number | null;
}

export interface PlanningTrajectorySummaryDebug {
  checked?: boolean | null;
  valid?: boolean | null;
  point_count?: number | null;
  horizon_time_sec?: number | null;
  horizon_distance_m?: number | null;
  max_time_gap_sec?: number | null;
  max_distance_gap_m?: number | null;
  max_speed_mps?: number | null;
  min_speed_mps?: number | null;
  max_abs_accel_mps2?: number | null;
  max_abs_kappa?: number | null;
  reason?: string | null;
}

export interface PrimaryDriverModelDebug {
  planning_trajectory?: PlanningTrajectorySummaryDebug;
  issues?: ModelIssueDebug[];
}

export interface EgoModelDebug {
  issues?: ModelIssueDebug[];
}

export interface EgoPredictedTrajectorySampleDebug {
  relative_time?: number | null;
  path_s?: number | null;
  x: number | null;
  y: number | null;
  theta?: number | null;
  kappa?: number | null;
  v?: number | null;
  a?: number | null;
  tractor_polygon?: Point2D[];
  mirror_polygon?: Point2D[][];
  trailer_valid?: boolean | null;
  trailer_polygon?: Point2D[];
  coarse_envelope_valid?: boolean | null;
  coarse_window_t_begin?: number | null;
  coarse_window_t_end?: number | null;
  tractor_coarse_envelope?: Point2D[];
  trailer_coarse_envelope?: Point2D[];
}

export interface EgoPredictedPathPointDebug extends Point2D {
  theta: number | null;
  kappa: number | null;
  s: number | null;
  theta_sub?: number | null;
}

export interface EgoPredictedTrajectoryDebug {
  source?: string | null;
  path_valid?: boolean | null;
  path_points?: EgoPredictedPathPointDebug[];
  trajectory_valid?: boolean | null;
  sample_dt_sec?: number | null;
  horizon_sec?: number | null;
  coarse_window_sec?: number | null;
  trajectory_samples?: EgoPredictedTrajectorySampleDebug[];
}

export interface HistoryTrajectoryDebug {
  valid?: boolean | null;
  id?: number | null;
  points?: TrajectoryPointDebug[];
}

export interface PredictionObstacleCollisionDebug {
  evaluated?: boolean | null;
  use_kinematic_trajectory?: boolean | null;
  // Older JSONL used this name when the source was constant-velocity.
  use_constant_velocity_trajectory?: boolean | null;
  obstacle_count?: number | null;
  static_obstacle_count?: number | null;
  dynamic_obstacle_count?: number | null;
  total_ms?: number | null;
}

export interface WorldModelStatsDebug {
  valid?: boolean | null;
  invalid_reason?: string | null;
  planning_trajectory_point_count?: number | null;
  control_adjusted_planning_trajectory_point_count?: number | null;
  prediction_obstacle_count?: number | null;
  processed_prediction_obstacle_count?: number | null;
  static_prediction_obstacle_count?: number | null;
  dynamic_prediction_obstacle_count?: number | null;
  occ_polygon_count?: number | null;
  processed_occ_polygon_count?: number | null;
  static_occ_polygon_count?: number | null;
  dynamic_occ_polygon_count?: number | null;
  freespace_valid?: boolean | null;
  freespace_invalid_reason?: string | null;
  freespace_sample_count?: number | null;
  freespace_static_obstacle_count?: number | null;
  freespace_center_corridor_blocked?: boolean | null;
  freespace_nearest_center_blocked_s?: number | null;
  lateral_escape_obstacle_polygon_count?: number | null;
  lateral_escape_filtered_obstacle_polygon_count?: number | null;
  issues?: ModelIssueDebug[];
}

export interface EgoRegionNamedPolygonDebug {
  name?: string | null;
  points?: Point2D[];
}

export interface EgoRegionMapDebug {
  valid?: boolean | null;
  invalid_reason?: string | null;
  has_trailer?: boolean | null;
  articulation_angle_rad?: number | null;
  articulation_angle_valid?: boolean | null;
  polygons?: EgoRegionNamedPolygonDebug[];
}

export interface EgoRegionMapLayerVisibility {
  enabled: boolean;
  regions: Record<string, boolean>;
}

/** Master on by default; occupancy boxes nest under the trajectory toggle. */
export interface EgoPredictedTrajectoryLayerVisibility {
  enabled: boolean;
  occupancyBox: boolean;
}

export interface YawRatePredictedTrajectoryLayerVisibility {
  enabled: boolean;
  occupancyBox: boolean;
  constOccupancyBox: boolean;
}

export function createDefaultEgoPredictedTrajectoryLayers(): EgoPredictedTrajectoryLayerVisibility {
  return {
    enabled: true,
    occupancyBox: true,
  };
}

export function createDefaultYawRatePredictedTrajectoryLayers(): YawRatePredictedTrajectoryLayerVisibility {
  return {
    enabled: true,
    occupancyBox: true,
    constOccupancyBox: false,
  };
}

/** Master off by default; tractor/trailer can be toggled after enabling. */
export interface CoarseEnvelopeLayerVisibility {
  enabled: boolean;
  tractor: boolean;
  trailer: boolean;
}

export function createDefaultCoarseEnvelopeLayers(): CoarseEnvelopeLayerVisibility {
  return {
    enabled: false,
    tractor: false,
    trailer: false,
  };
}

export interface LateralLIntervalDebug {
  l_min?: number | null;
  l_max?: number | null;
}

export interface LateralFreeLSpaceDebug {
  valid?: boolean | null;
  invalid_reason?: string | null;
  ego_s_m?: number | null;
  window_back_m?: number | null;
  window_front_m?: number | null;
  horizon_sec?: number | null;
  sample_dt_sec?: number | null;
  sample_count?: number | null;
  ref_point_count?: number | null;
  moving_obstacle_count?: number | null;
  boundary_sample_count?: number | null;
  has_left_boundary?: boolean | null;
  has_right_boundary?: boolean | null;
  ignored_virtual_boundary_ids?: string[];
  ego_half_width_m?: number | null;
  lat_search_buffer_m?: number | null;
  lat_search_min_width_m?: number | null;
  ego_l_m?: number | null;
  occupied?: LateralLIntervalDebug[];
  passable?: LateralLIntervalDebug[];
  lat_search_space?: LateralLIntervalDebug[];
}

export interface SearchSpaceDebug {
  lateral_free_l?: LateralFreeLSpaceDebug | null;
}

/** Resolved trailer present / length / angle after source selection. */
export interface TrailerProbeDebug {
  trailer_enabled_conf?: boolean | null;
  present?: boolean | null;
  present_source?: string | null;
  hmi_towing?: number | null;
  hmi_vehicle_length_m?: number | null;
  detection_valid?: boolean | null;
  detection_angle_deg?: number | null;
  articulation_deg?: number | null;
  angle_source?: string | null;
  effective_total_length_m?: number | null;
  trailer_rear_m?: number | null;
}

/**
 * Curve gate + planning-trajectory cross-check state for the predicted
 * road-departure channel (mirrors `RoadDepartureDebug` in
 * common/debug/road_departure_debug.h).
 *
 * The predicted channel extrapolates the yaw rate, so a curve entry can look
 * like a departure while the main function is already steering back. These
 * fields make the suppression / deferral decision explainable per frame.
 */
export interface RoadDepartureDebug {
  gate_enabled?: boolean | null;
  gate_active?: boolean | null;
  radius_valid?: boolean | null;
  radius_m?: number | null;
  lane_id?: number | null;
  has_lane_id?: boolean | null;
  /** 1 lane center, 2 reference line, 3 right boundary, 4 left boundary,
   *  5 4 s projected trajectory, 6 planning path curvature, 7 motion radius. */
  geometry_source?: number | null;
  /** +1 left turn, -1 right turn, 0 unknown / straight. */
  inside_side?: number | null;
  arming_sec?: number | null;
  capped?: boolean | null;
  cap_reason?: string | null;
  leader_untrust_enabled?: boolean | null;
  leader_untrust_side?: string | null;
  leader_untrust_begin_m?: number | null;
  leader_untrust_end_m?: number | null;
  leader_untrust_beyond_m?: number | null;
  leader_x_m?: number | null;
  leader_y_m?: number | null;
  leader_valid?: boolean | null;
  geometry_untrusted?: boolean | null;
  /** Planning-trajectory cross-check (dual-trajectory gate for ELKA). */
  plan_cross_check_enabled?: boolean | null;
  plan_available?: boolean | null;
  /** true when the planning body reaches a boundary inside the IMMINENT window
   *  (also true if unavailable, i.e. fail-safe). */
  plan_risk?: boolean | null;
  plan_ttc_sec?: number | null;
  plan_exceed_m?: number | null;
  plan_tracking_ok?: boolean | null;
  plan_tracking_error_m?: number | null;
  /** This frame was reported but held at WARNING because the plan looked safer. */
  escalate_deferred?: boolean | null;
  /** Escalation allowed but capped at IMMINENT (CRITICAL needs a plan hit). */
  severity_capped_at_imminent?: boolean | null;
  /** Yaw-rate channel of this frame, before any delay. */
  predicted_hit?: boolean | null;
  /** Earliest yaw-rate hit (>=1e9 = none, or found but outside the report window). */
  predicted_ttc_sec?: number | null;
  predicted_exceed_m?: number | null;
  /** TTC that actually drove the severity (1e9 when the frame was delayed). */
  predicted_escalation_ttc_sec?: number | null;
  current_body_hit?: boolean | null;
  /** Lane-marking quality gate: any lane_mark with quality == MARKING_INVALID
   *  makes the whole EM boundary unusable and drops this frame's road
   *  departure outright (all channels, no alarm, no escalation). */
  lane_quality_gate_enabled?: boolean | null;
  lane_quality_untrusted?: boolean | null;
  lane_mark_count?: number | null;
  lane_mark_invalid_count?: number | null;
}

export interface SafetyGuardianDebugFrame {
  schema: typeof DEBUG_FRAME_SCHEMA;
  frame_index: number;
  timestamp_sec: number | null;
  /** Outer RunOnce wall clock (ms). Same as topic latency_stats.total_time_ms. */
  process_time_ms?: number | null;
  ego: EgoDebug;
  planning_trajectory: TrajectoryPointDebug[];
  control_adjusted_planning_trajectory?: TrajectoryPointDebug[];
  yaw_rate_predicted_trajectory?: TrajectorySeriesDebug;
  yaw_rate_const_predicted_trajectory?: TrajectorySeriesDebug;
  ego_lane_centerline_trajectory?: TrajectorySeriesDebug;
  ego_predicted_trajectory?: EgoPredictedTrajectoryDebug;
  ego_history_path?: HistoryTrajectoryDebug;
  lead_history_path?: HistoryTrajectoryDebug;
  lane_lines?: LaneLineDebug[];
  platoon_objects?: PlatoonObjectDebug[];
  prediction_obstacles: ObstacleDebug[];
  prediction_obstacle_collision?: PredictionObstacleCollisionDebug;
  occ_polygons: OccPolygonDebug[];
  processed_occ_polygons?: OccPolygonDebug[];
  /** @deprecated Prefer processed_occ_polygons filtered by is_static. */
  static_occ_polygons?: OccPolygonDebug[];
  /** @deprecated Prefer processed_occ_polygons filtered by is_static. */
  dynamic_occ_polygons?: OccPolygonDebug[];
  ego_region_map?: EgoRegionMapDebug;
  freespace?: FreeSpaceDebug;
  risk_triggers?: RiskTriggerDebug[];
  collision_events?: CollisionEventDebug[];
  risk_evidences?: RiskEvidenceDebug[];
  risk: RiskDebug;
  action_trace?: ActionTraceDebug;
  trajectory_tracking_control?: TrajectoryTrackingControlDebug;
  safety_codriver?: SafetyCoDriverDebug;
  action: ActionDebug;
  platoon?: PlatoonStatusDebug;
  primary_driver_model?: PrimaryDriverModelDebug;
  ego_model?: EgoModelDebug;
  planning_status?: PlanningStatusDebug;
  control_status?: ControlStatusDebug;
  input_health?: InputHealthDebug;
  topic_states?: TopicStateDebug[];
  world_model?: WorldModelStatsDebug;
  lateral_escape?: LateralEscapeDebug;
  search_space?: SearchSpaceDebug;
  /** Legacy JSONL alias; current writers emit search_space.lateral_free_l only. */
  lateral_free_l?: LateralFreeLSpaceDebug | null;
  task_trace?: TaskTraceDebug[];
  capability_limits_decision?: CapabilityLimitsDecisionDebug;
  safety_envelope_decision?: CapabilityLimitsDecisionDebug;
  scene_context?: DebugSceneContext;
  trailer_probe?: TrailerProbeDebug;
  /** Curve gate + planning-trajectory cross-check for road departure. */
  road_departure?: RoadDepartureDebug | null;
}

export interface LayerVisibility {
  lane: boolean;
  refLines: boolean;
  lateralEscape: boolean;
  platoon: boolean;
  planning: boolean;
  yawRatePredictedTrajectory: YawRatePredictedTrajectoryLayerVisibility;
  egoLaneCenterlineTrajectory: boolean;
  egoPredictedTrajectory: EgoPredictedTrajectoryLayerVisibility;
  egoHistoryPath: boolean;
  leadHistoryPath: boolean;
  prediction: boolean;
  historyFit?: boolean;
  obstacleOverlays?: boolean;
  obstacleNativeVelocity?: boolean;
  obstacleKalmanVelocity?: boolean;
  obstacleHistory?: boolean;
  obstaclePrediction?: boolean;
  occInner: boolean;
  occObstacle: boolean;
  occTarget: boolean;
  occStatic: boolean;
  occDynamic: boolean;
  freespace: boolean;
  evidence: boolean;
  ego: boolean;
  grid: boolean;
  egoRegionMap: EgoRegionMapLayerVisibility;
  coarseEnvelope: CoarseEnvelopeLayerVisibility;
}

export function severityLevel(severity: RiskSeverity): number {
  switch (severity) {
    case "WARNING":
      return 1;
    case "IMMINENT":
      return 2;
    case "CRITICAL":
      return 3;
    case "NONE":
    default:
      return 0;
  }
}

export function severityColor(severity: RiskSeverity): string {
  switch (severity) {
    case "WARNING":
      return "#d99a00";
    case "IMMINENT":
      return "#d66436";
    case "CRITICAL":
      return "#d93025";
    case "NONE":
    default:
      return "#1b8a5a";
  }
}

export function normalizeRiskSeverity(
  severity: RiskSeverity | string | null | undefined,
): RiskSeverity {
  const normalized = String(severity ?? "NONE").toUpperCase();
  if (
    normalized === "WARNING" ||
    normalized === "IMMINENT" ||
    normalized === "CRITICAL"
  ) {
    return normalized;
  }
  return "NONE";
}

function considerRiskCandidate(
  severity: RiskSeverity | string | null | undefined,
  source: RiskSource | string | null | undefined,
  best: { severity: RiskSeverity; source: RiskSource | string },
): void {
  const normalized = normalizeRiskSeverity(severity);
  const level = severityLevel(normalized);
  if (level <= severityLevel(best.severity)) {
    return;
  }
  best.severity = normalized;
  if (source != null && String(source).length > 0) {
    best.source = source;
  }
}

/** Max severity among valid collision_events (chart-only; not Guardian risk). */
export function collisionEventsSeverity(
  frame: SafetyGuardianDebugFrame,
): RiskSeverity {
  let best: RiskSeverity = "NONE";
  for (const event of frame.collision_events ?? []) {
    if (event.valid === false) {
      continue;
    }
    const severity = normalizeRiskSeverity(event.severity);
    if (severityLevel(severity) > severityLevel(best)) {
      best = severity;
    }
  }
  return best;
}

/** Ledger severity from highest_risk / risk_evidences (not raw collision_events). */
export function detectedRiskSeverity(
  frame: SafetyGuardianDebugFrame,
): RiskSeverity {
  return detectedRiskSummary(frame).severity;
}

export function detectedRiskSource(
  frame: SafetyGuardianDebugFrame,
): RiskSource | string {
  return detectedRiskSummary(frame).source;
}

export function detectedRiskSummary(frame: SafetyGuardianDebugFrame): {
  severity: RiskSeverity;
  source: RiskSource | string;
} {
  const best = {
    severity: "NONE" as RiskSeverity,
    source: "NONE" as RiskSource | string,
  };
  considerRiskCandidate(
    frame.safety_codriver?.highest_risk?.severity,
    evidenceType(frame.safety_codriver?.highest_risk),
    best,
  );
  for (const evidence of frame.risk_evidences ?? []) {
    considerRiskCandidate(evidence.severity, evidenceType(evidence), best);
  }
  // collision_events stay in the Collision Events panel only; they must not
  // lift chart/HUD risk to WARN by themselves.
  return best;
}

/** Chart / HUD severity: prefer detected risk, fall back to Guardian output. */
export function effectiveRiskSeverity(
  frame: SafetyGuardianDebugFrame,
): RiskSeverity {
  const detected = detectedRiskSeverity(frame);
  if (detected !== "NONE") {
    return detected;
  }
  return normalizeRiskSeverity(frame.risk?.severity);
}

export function effectiveRiskSource(
  frame: SafetyGuardianDebugFrame,
): RiskSource | string {
  const detected = detectedRiskSummary(frame);
  if (detected.severity !== "NONE") {
    return detected.source;
  }
  return frame.risk?.source ?? "NONE";
}
