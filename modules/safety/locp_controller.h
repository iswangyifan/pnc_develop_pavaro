/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_LOCP_CONTROLLER_H_
#define SAFETY_LOCP_CONTROLLER_H_

#include <cstdint>

#include "common/cascade_pid.h"
#include "common/local_view.h"
#include "common/locp_lane_manager.h"
#include "common/locp_components.h"
#include "common/locp_state_machine.h"
#include "common/lookup_table_1d.h"
#include "common/ltcp_manager.h"
#include "common/trajectory_planner.h"
#include "occpnc_detection.pb.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"
#include "planning.pb.h"

namespace deepway {
namespace safety {

// Evalute ADC collision
struct PlannerTrajectoryRisk {
  bool collision_detected = false;          
  double min_ttc_sec = 999.0;               
  double collision_x = 0.0;                 
  double collision_y = 0.0;                 
  CollisionSide collision_side = CollisionSide::kNone; 
  int collision_polygon_index = -1;         
};


class LocpController {
 public:
  LocpController() = default;
  ~LocpController() = default;

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, pnc::SafetyOutput* const safety);

  pnc::SafetyOutput::RiskLevel ComputeRisk();

  void GenerateTrajectory();

  void Reset();

  void SetLaneInputMode(LaneInputMode mode) {
    locp_lane_manager_.SetLaneInputMode(mode);
  }

 private:
  struct RiskDebounceState {
    RiskLevel stable{RiskLevel::NONE};
    RiskLevel pending{RiskLevel::NONE};
    uint32_t count{0};
  };

  struct LocpDebugData {
    double y_ref{0.0};
    double delta_timer{0.0};
    double y_local{0.0};
    double ay_ref{0.0};
    double ego_lateral_acceleration{0.0};
    double target_obstacle_x{0.0};
    double target_obstacle_y{0.0};
    double steering_angle_deg{0.0};
    double yaw_rate_rad_per_s{0.0};
    double ego_speed_mps{0.0};
    double vehicle_speed_kph{0.0};
    double lat_dist{0.0};
    double localization_x{0.0};
    double localization_y{0.0};
    double localization_heading{0.0};
    double predicted_ttc_sec{5.0};
    EgoCurvatureEstimatorOutput curvature_output;
    pnc::SafetyOutput::RiskLevel safety_level{pnc::SafetyOutput::NO_RISK};
    int zero_reason_code{9};
  };

  void ResetTrajectoryState();
  void WriteLocpDebug(pnc::SafetyOutput* safety,
                      const LocpDebugData& data) const;
  void WriteLocpEnvelopeDebug(
      pnc::SafetyOutput* safety,
      const std::vector<EgoPredictedState>& predicted_states) const;
  void ResetSideRiskFilters();
  bool UpdateSteeringSpeedAvailability(double vehicle_speed_kph);
  RiskLevel UpdateSideRisk(RiskLevel raw_risk,
                           RiskDebounceState* filter_state);
  double ApplySteeringReturnSaturation(
      double steer_cmd_deg, bool active_steering_control,
      double delta_timer, double trajectory_duration,
      double intervention_direction, RiskLevel left_risk, RiskLevel right_risk,
      bool* saturated, double y_local, double desired_d) const;
  void ResetSteeringReturnState();
  void ResetSteeringOverlayState();
  bool ApplySteeringOverlayBlend(pnc::SafetyOutput* safety,
                                 double intervention_direction,
                                 RiskLevel left_risk,
                                 RiskLevel right_risk);

  // ---- Phase 1: Occupancy Grid ----
  // Update the occupancy grid from lane manager and OCC polygons.
  void UpdateOccupancyGrid(double ego_speed_mps, double ego_accel_mpss, double lead_vehicle_distance_m);

  // Mark which grid cells are occupied by OCC polygons.
  void MarkOccupiedCells(
      const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles);

  // Check if the left evasion strip is clear (REAR_LEFT cell not occupied).
  bool CanEvadeLeft() const;

  // Check if the right evasion strip is clear (REAR_RIGHT cell not occupied).
  bool CanEvadeRight() const;

  // Check if a single AABB box overlaps with an OCC polygon.
  static bool PolygonOverlapsCell(
      const pnc::EmOccObstacle& obstacle,
      double cell_x_min, double cell_x_max,
      double cell_y_min, double cell_y_max);

  // ---- Phase 2: Lead Funnel (from /pnc/ref_lines) ----
  // Extract LEAD_VEHICLE type reference lines from planning and build funnel if no lane lines.
  void UpdateLeadFunnel();

  // ---- Phase 3: Obstacle Prediction ----
  // Predict obstacles and mark predicted_occupied on grid cells.
  void EvaluateGridPrediction();

  // Check if obstacle predicted state overlaps with a grid cell.
  static bool ObstacleOverlapsCell(
      const ObstaclePredictedState& state,
      double cell_x_min, double cell_x_max,
      double cell_y_min, double cell_y_max);

  // ---- Unified pre-state-machine enable check ----
  // Checks evasion space, grid blocks, and other suppression conditions.
  // If any condition fails, sets input.risk = NONE and logs the reason.
  void CheckLocpEnable(LocpInput* input, bool dominant_left_side);

  // ---- LTCP warn enable check (speed gate only) ----
  // Returns true if vehicle speed is within the LTCP operating window
  // (locp_steering_min/max_vehicle_speed + hysteresis).
  // LTCP warn targets bypass this gate → no WARNING state entry.
  bool CheckLtcpWarnEnabled(double vehicle_speed_kph);

  // ---- Process OCC obstacles into envelope polygons and near-field distances ----
  // Fills envelope_candidate_polygons and writes nearest-obstacle distances
  // into *left_lat, *left_lon, *right_lat, *right_lon.
  // When add_envelope_polygons=false, the 5-circle near-field check still runs
  // but no static polygons are added to the envelope candidate list.
  // When skip_road_filter=true, the road-boundary filter is bypassed
  // (used for LTCP targets that have already been pre-filtered).
  void ProcessOccObstacles(
      double ego_speed_mps,
      double lead_vehicle_distance_m,
      const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
      std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
      bool add_envelope_polygons,
      double* left_lat, double* left_lon,
      double* right_lat, double* right_lon,
      bool skip_road_filter = false);

  // ---- Compute longitudinal TTC with acceleration ----
  // Solves: Δx + Δv·t + 0.5·Δa·t² = 0 for the smallest positive t.
  // ego_front_offset_m = vehicle_length - rear_axle_to_center (rear axle to front bumper).
  // Returns infinity if no real positive root.
  static double ComputeLongitudinalTtc(
      double ego_speed_mps, double ego_accel_mpss,
      double target_x_m, double target_vx_mps, double target_ax_mpss,
      double ego_front_offset_m);
  
  PlannerTrajectoryRisk EvaluatePlannerTrajectoryAgainstTarget(
      const planning::ADCTrajectory* adc_trajectory,
      int target_obs_id,
      double max_horizon_sec = 3.0);

  SafetyConfig config_;
  LocalView local_view_;

  LocpInput input_;
  LocpOutput output_;
  LocpStateMachine state_machine_;
  LocpLaneManager locp_lane_manager_;
  LtcpManager ltcp_manager_;
  LtcpOutput ltcp_output_{};
  EgoCurvatureEstimator ego_curvature_estimator_;
  EgoMotionPredictor ego_motion_predictor_;
  EgoEnvelopeCollisionChecker ego_envelope_collision_checker_;
  bool ego_envelope_collision_enabled_{false};
  double collision_ttc_threshold_sec_{2.0};
  double no_collision_ttc_sec_{5.0};
  deepway::safety::LocpState last_state_ = deepway::safety::LocpState::OFF;
  RiskDebounceState left_risk_filter_;
  RiskDebounceState right_risk_filter_;
  uint32_t side_attention_confirm_cycles_{2};
  uint32_t side_risk_fall_confirm_cycles_{5};
  bool steering_speed_config_valid_{false};
  bool steering_speed_available_{false};
  bool steering_intervention_allowed_{false};
  double steering_speed_hysteresis_kph_{0.0};

  // LTCP warn speed gate: independent of steering window, uses wider range.
  bool ltcp_warn_speed_available_{false};
  double ltcp_warn_speed_hysteresis_kph_{0.0};

  int intervention_direction_ = 0;

  TrajectoryPlanner quintic_polynomial_planner_;

  CascadePid cascade_pid_;

  // // 边界
  // BoundaryInfo GetBoundary();
  // // 轨迹
  // QuinticCoeff traj_coeff_;
  // float traj_duration_;
  // float target_offset_;
  // bool has_boundary_;

  double timer_ = 0.0;

  double left_occ_lon_distance_ = 25.0;
  double left_occ_lat_distance_ = 10.0;

  double right_occ_lon_distance_ = 25.0;
  double right_occ_lat_distance_ = -10.0;

  // ---- LTCP warn targets (indices 8,10,12,14): alarm only (5-1) ----
  // Same semantics as occ_*_distance_ but populated from LTCP warn targets.
  double ltcp_warn_left_lat_distance_  = 10.0;
  double ltcp_warn_left_lon_distance_  = 25.0;
  double ltcp_warn_right_lat_distance_ = -10.0;
  double ltcp_warn_right_lon_distance_ = 25.0;

  // ---- LTCP brake targets (indices 9,11,13,15): steering avoidance (5-2) ----
  // These can override input_ and trigger the state machine into ACTIVE.
  double ltcp_brake_left_lat_distance_  = 10.0;
  double ltcp_brake_left_lon_distance_  = 25.0;
  double ltcp_brake_right_lat_distance_ = -10.0;
  double ltcp_brake_right_lon_distance_ = 25.0;

  double wheel_base_tractor_ = 5.175;
  double vehicle_length_ = 7.975;
  double vehicle_width_ = 2.55;
  double rear_axle_to_center_ = 2.5335;
  double exe_start_time_ = 0.0;

  bool trajectory_generated_ = false;
  double origin_localization_x_ = 0.0;
  double origin_localization_y_ = 0.0;
  double origin_localization_heading_ = 0.0;
  double trajectory_tracking_x_local_ = 0.0;
  double trajectory_tracking_y_local_ = 0.0;
  double trajectory_tracking_heading_local_ = 0.0;
  double trajectory_tracking_last_time_ms_ = 0.0;
  double last_steering_cmd_deg_ = 0.0;
  bool has_last_steering_cmd_ = false;
  mutable double steering_return_filter_output_deg_ = 0.0;
  mutable bool steering_return_filter_initialized_ = false;
  mutable double steering_return_initial_abs_deg_ = 0.0;
  bool last_emergency_steering_valid_ = false;  // for frame-to-frame steering rate limit
  double last_output_steer_cmd_deg_ = 0.0;       // previous frame's final steering output

  // ---- Steering overlay blend: LOCP delta × (1-main_ratio) + main × main_ratio ----
  double steering_overlay_ratio_ = 0.0;
  double steering_overlay_last_time_ms_ = 0.0;
  double steering_overlay_last_delta_cmd_deg_ = 0.0;
  bool steering_overlay_active_ = false;
  double main_steering_overlay_ratio_ = 1.0;
  double main_steering_overlay_start_time_ms_ = 0.0;
  bool main_steering_overlay_active_ = false;
  bool hard_boundary_squeezed_ = false;

  // OCC road filter: filter out OCC targets outside road boundaries
  // (curb edges or lead funnel + margin) to reduce false triggers from
  // roadside static objects (e.g. trees, poles, guardrails).
  bool occ_road_filter_enabled_ = true;
  double occ_filter_left_y_ = 10.0;
  double occ_filter_right_y_ = -10.0;

  // Intrusion filter: filter out obstacles whose lateral overlap with ego
  // exceeds the threshold (large overlap → AEB/AES domain, not LOCP).
  // When TTC filter is enabled, predicted positions at TTC time are also
  // checked against the same threshold.
  bool intrusion_filter_enabled_ = true;
  double intrusion_threshold_m_ = 0.5;
  bool intrusion_filter_ttc_enabled_ = true;
  double intrusion_ttc_max_sec_ = 3.0;

  // ---- Phase 1: Occupancy Grid ----
  // Occupancy grid (3 strips × 2 segments = 6 cells) for evasion safety check.
  OccupancyGrid grid_;

  // Configurable grid parameters
  bool occupancy_grid_enabled_ = true;
  double grid_rear_range_m_ = -20.0;
  double grid_forward_speed_factor_ = 1.5;
  double grid_forward_min_m_ = 10.0;
  double grid_mid_point_speed_factor_ = 0.5;

  // ---- Phase 2: Lead Funnel (from /pnc/ref_lines) ----
  FunnelBoundary lead_funnel_;
  bool lead_funnel_enabled_ = true;

  // ---- Phase 3: Obstacle Prediction ----
  ObstaclePredictor obstacle_predictor_;
  bool obstacle_prediction_enabled_ = true;
  double obstacle_prediction_horizon_sec_ = 2.0;
  double obstacle_prediction_time_step_sec_ = 0.1;
  double pred_obs_ttc_max_sec_ = 3.0;
  bool pred_obs_envelope_collision_enabled_ = false;
  bool front_ltcp_trigger_enabled_ = false;
  double front_ltcp_ttc_max_sec_ = 3.0;
  bool occ_detection_enabled_ = true;

  // Last valid LOCP steering delta — used as a hold-over when the
  // trajectory expires and a new one cannot be generated immediately.
  double last_valid_locp_steer_cmd_deg_ = 0.0;

  // Track last intervention direction for trajectory re-generation.
  double last_intervention_direction_for_traj_ = 0.0;

  // Side-switch cooldown: track the last ACTIVE→exit timestamp and
  // direction to prevent the main controller from immediately
  // triggering a reverse intervention after a LOCP evasion.
  double last_active_exit_time_ms_ = 0.0;
  double last_active_intervention_direction_ = 0.0;

  // Cached cascade PID gains for FF→FB blend logic.
  double locp_cascade_kp_y_ = 0.0;
  double locp_cascade_kp_psi_ = 0.0;
  double locp_cascade_kd_psi_ = 0.0;

  bool steering_overlay_initialized_ = false;
  double steering_overlay_initial_value_deg_ = 0.0;
  double max_frame_delta_deg_ = 100.0;

  double planner_collision_ttc_threshold_sec_ = 1.8;
  double planner_collision_horizon_sec_ = 3.0;

  // Lookup table for desired lateral offset vs speed.
  LookupTable1D desired_d_lut_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LOCP_CONTROLLER_H_
