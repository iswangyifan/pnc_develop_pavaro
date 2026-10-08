/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_LOCP_CONTROLLER_H_
#define SAFETY_LOCP_CONTROLLER_H_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "common/cascade_pid.h"
#include "common/frenet_trajectory_planner.h"
#include "common/local_view.h"
#include "locp/locp_lane_manager.h"
#include "locp/locp_components.h"
#include "locp/locp_state_machine.h"
#include "common/lookup_table_1d.h"
#include "occpnc_detection.pb.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"
#include "planning.pb.h"

namespace deepway {
namespace safety {

enum class LocpPrepareStatus { kReady, kSkip, kError };

// ---------------------------------------------------------------------------
// FiveCircleModelParams: unified configuration for the 5-circle near-field
// collision detection model.  Used by both the forward (tractor) and rear
// (trailer) 5-circle models.  Callers populate the struct and delegate to
// ProcessFiveCircleModel().
// ---------------------------------------------------------------------------
struct FiveCircleModelParams {
  // Initial lon distance (signed; positive=forward, negative=rear)
  double default_lon = 25.0;

  // 5 circle center x positions (in ego frame, along longitudinal axis)
  std::array<double, 5> centers_x = {0.0, 1.5, 3.0, 4.5, 6.0};

  // 5 circle radii (base, before speed compensation)
  std::array<double, 5> radii = {2.5, 2.6, 2.7, 2.8, 3.0};

  // Point x-range filter: only process points with x in [min, max]
  double point_x_min = -1e9;
  double point_x_max = 1e9;

  // Polygon center filter (forward model: filter obstacles by centroid)
  bool enable_polygon_center_filter = false;
  double polygon_center_forward_boundary = 100.0;
  double polygon_center_rear_boundary = -100.0;
  double polygon_lateral_boundary = 6.0;

  // Road boundary filter (uses member vars occ_filter_left_y_/right_y_)
  bool enable_road_filter = false;

  // Intrusion filter (skip obstacles with large lateral overlap)
  bool enable_intrusion_filter = false;

  // Log prefix for AINFO messages
  const char* log_prefix = "occ";
};

// ---------------------------------------------------------------------------
// Pipeline data structures (refactored from monolithic Process())
// ---------------------------------------------------------------------------

// Stage 1 output: sensor data extracted from LocalView
struct LocpSensorData {
  double speed_mps = 0.0;            // |v|, curvature-input speed
  double accel_mpss = 0.0;
  double yaw_rate_rad_per_s = 0.0;
  double lateral_accel_mpss = 0.0;
  double lateral_speed_mps = 0.0;
  double steer_angle_rad = 0.0;
  EgoCurvatureEstimatorOutput curvature;
  double localization_x = 0.0;
  double localization_y = 0.0;
  double localization_heading = 0.0;
  double lead_vehicle_distance_m = 10.0;
  bool is_platoon_following = false;
};

// Stage 2 output: environment / road context
struct LocpEnvironment {
  double polygon_center_forward_boundary_m = 0.0;
  double polygon_center_rear_boundary_m = 0.0;
};

// Stage 3 output: obstacle detection results
struct LocpObstacleResult {
  std::vector<EgoEnvelopeOccPolygon> candidate_polygons;
  pnc::EmOccObstacles ltcp_brake_obstacles;
};

// Stage 4 output: risk assessment
struct LocpRiskAssessment {
  RiskLevel left_raw = RiskLevel::NONE;
  RiskLevel right_raw = RiskLevel::NONE;
  RiskLevel left = RiskLevel::NONE;
  RiskLevel right = RiskLevel::NONE;
  RiskLevel input = RiskLevel::NONE;
  RiskLevel ltcp_warn = RiskLevel::NONE;
  RiskLevel ltcp_brake = RiskLevel::NONE;

  bool ltcp_warn_triggered = false;
  bool ltcp_brake_triggered = false;
  bool dominant_left = true;
  bool triggered_by_trajectory_collision = false;
  bool envelope_already_set_risk = false;
  int ltcp_selected_obs_id = 0;

  double lat_dist = 0.0;
  double lat_ttc = 5.0;
  double right_lat_ttc = 5.0;
  double right_lat_dist = 5.0;
  double left_lateral_clearance = 0.0;
  double right_lateral_clearance = 0.0;
};

// Stage 5 output: state machine decision
struct LocpStateDecision {
  bool steering_speed_available = false;
  bool entering_active = false;
  bool turn_light = false;
};

// Stage 6 output: steering command
struct LocpSteeringResult {
  bool active_locp_control = false;
  bool active_steering_control = false;
  bool grid_blocks_evasion = false;
  double steer_cmd_deg = 0.0;
};

class LocpController {
 public:
  LocpController() = default;
  ~LocpController() = default;

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, pnc::SafetyOutput* const safety);

  pnc::SafetyOutput::RiskLevel ComputeRisk();

  void Reset();

  void SetLaneInputMode(LaneInputMode mode) {
    locp_lane_manager_.SetLaneInputMode(mode);
  }

 private:
  // ---- 8-stage pipeline (refactored from monolithic Process()) ----

  // Stage 1: Extract sensor data from LocalView, validate inputs.
  // Returns kReady on success, kSkip if no further processing needed.
  LocpPrepareStatus PrepareInputData(LocpSensorData& sensor,
                                     pnc::SafetyOutput& safety);

  // Stage 2: Update lane manager, occupancy grid, lead funnel, OCC filter.
  void UpdateEnvironment(const LocpSensorData& sensor,
                         LocpEnvironment& env,
                         pnc::SafetyOutput* safety);

  // Stage 3: Detect obstacles via 5-circle, LTCP, prediction, envelope.
  void DetectObstacles(const LocpSensorData& sensor,
                       LocpObstacleResult& obstacles,
                       pnc::SafetyOutput* safety);

  // Stage 4: Assess risk from obstacle distances and envelope collision.
  void AssessRisk(const LocpSensorData& sensor,
                  const LocpObstacleResult& obstacles,
                  LocpRiskAssessment& risk,
                  pnc::SafetyOutput* safety);

  // Stage 5: Run state machine, handle LTCP suppression, side-switch cooldown.
  void RunStateMachine(const LocpSensorData& sensor,
                       LocpStateDecision& decision);

  // Stage 6: Generate steering command via trajectory planning + PID.
  void GenerateSteeringCommand(const LocpSensorData& sensor,
                               const LocpRiskAssessment& risk,
                               const LocpStateDecision& decision,
                               LocpSteeringResult& steering,
                               pnc::SafetyOutput* safety);

  // Stage 7: Post-process: overlay blend, rate limit, persistent clamp.
  void PostProcessOutput(const LocpRiskAssessment& risk,
                         const LocpSteeringResult& steering,
                         pnc::SafetyOutput* safety);

  // Stage 8: Write debug output.
  void WriteDebugOutput(pnc::SafetyOutput* safety);

  // ---- Internal helpers ----

  struct RiskDebounceState {
    RiskLevel stable{RiskLevel::NONE};
    RiskLevel pending{RiskLevel::NONE};
    uint32_t count{0};
  };

  // Debounce state for LTCP envelope collision holdover.
  // When the envelope collision target disappears (e.g. prediction tracking
  // glitch), the last valid collision result is held for kHoldFrames frames
  // so that lat_dist / risk do not abruptly revert to OCC defaults.
  struct EnvelopeCollisionDebounceState {
    EgoEnvelopeCollisionResult stable;
    int hold_count{0};
    static constexpr int kHoldFrames = 3;

    bool active() const { return hold_count > 0; }

    // Store a valid collision result.  Returns true if it was actually stored
    // (i.e. collision is valid).
    bool Store(const EgoEnvelopeCollisionResult& result) {
      if (!result.collision) return false;
      stable = result;
      hold_count = kHoldFrames;
      return true;
    }

    // If the debounce is active and the current result is not a valid
    // collision, replace it with the stored result and decay the counter.
    // Returns true if the replacement happened.
    bool Apply(EgoEnvelopeCollisionResult& output) const {
      if (hold_count <= 0) return false;
      if (output.collision) return false;   // real collision still present
      output = stable;
      return true;
    }

    void Decay() {
      if (hold_count > 0) --hold_count;
    }

    void Reset() {
      hold_count = 0;
      stable = EgoEnvelopeCollisionResult();
    }
  };

  // Debounce state for LTCP 5-circle distance holdover.
  // When the LTCP 5-circle stops detecting an obstacle (e.g. perception
  // flicker at the given safety_related_obstacles slot), the last non-default
  // lat/lon distances are held for kHoldFrames frames so that the clearance-
  // based risk assessment does not snap from IMMINENT to NONE in one frame.
  struct LtcpDistanceDebounceState {
    double stable_left_lat{10.0};
    double stable_left_lon{25.0};
    double stable_right_lat{-10.0};
    double stable_right_lon{25.0};
    int hold_count{0};
    static constexpr int kHoldFrames = 3;
    static constexpr double kDefaultVal = 10.0;

    bool active() const { return hold_count > 0; }

    static bool IsDefault(double val, double default_val) {
      return std::fabs(val - default_val) < 1e-6;
    }

    static bool IsNonDefault(double left_lat, double left_lon,
                             double right_lat, double right_lon) {
      return !IsDefault(left_lat, kDefaultVal) ||
             !IsDefault(left_lon, 25.0) ||
             !IsDefault(right_lat, -kDefaultVal) ||
             !IsDefault(right_lon, 25.0);
    }

    void Store(double left_lat, double left_lon,
               double right_lat, double right_lon) {
      stable_left_lat = left_lat;
      stable_left_lon = left_lon;
      stable_right_lat = right_lat;
      stable_right_lon = right_lon;
      hold_count = kHoldFrames;
    }

    // Apply the debounce: if current values are all defaults and stored
    // values are still relevant, override the outputs with the stored
    // values and decay the hold counter.  Returns true if a holdover was
    // applied (so callers can log if desired).
    bool ApplyDecay(double& left_lat, double& left_lon,
                    double& right_lat, double& right_lon) {
      if (hold_count <= 0) return false;
      if (IsNonDefault(left_lat, left_lon, right_lat, right_lon)) {
        // Non-default values detected: refresh the debounce.
        Store(left_lat, left_lon, right_lat, right_lon);
        return false;
      }
      // All default: override with stored values.
      left_lat = stable_left_lat;
      left_lon = stable_left_lon;
      right_lat = stable_right_lat;
      right_lon = stable_right_lon;
      --hold_count;
      return true;
    }

    void Reset() { hold_count = 0; }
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
  // ---- Return saturation activation mode ----
  enum class ReturnSaturationMode {
    kInactive,
    kNormalReturn,
    kEmergencyReverse,
  };

  struct ReturnSaturationDecision {
    ReturnSaturationMode mode = ReturnSaturationMode::kInactive;
    bool has_evaded_enough = false;
    explicit operator bool() const {
      return mode != ReturnSaturationMode::kInactive;
    }
  };

  double ApplySteeringReturnSaturation(
      double steer_cmd_deg, bool active_steering_control,
      double delta_timer, double trajectory_duration,
      double intervention_direction, RiskLevel left_risk, RiskLevel right_risk,
      bool* saturated, double y_local, double desired_d,
      FrenetTrajectoryPlanner::TrajectoryMode traj_mode) const;
  ReturnSaturationDecision EvaluateReturnActivation(
      double steer_cmd_deg, bool active_steering_control,
      double delta_timer, double trajectory_duration,
      double intervention_direction,
      double y_local, double desired_d,
      FrenetTrajectoryPlanner::TrajectoryMode traj_mode) const;
  double SelectClampReference(
      const ReturnSaturationDecision& decision,
      double steer_cmd_deg) const;
  double ComputeReturnMaxDeltaDeg(
      double delta_timer, double trajectory_duration,
      FrenetTrajectoryPlanner::TrajectoryMode traj_mode,
      double steer_cmd_deg,
      const ReturnSaturationDecision& decision) const;
  double ApplyDirectionalClamp(
      double steer_cmd_deg, double clamp_reference,
      double max_delta_deg, double y_local, double desired_d) const;
  double UpdateReturnFilter(
      double clamped_deg, double clamp_reference,
      double y_local, double desired_d) const;
  void ResetReturnFilter() const;
  void ResetSteeringReturnState();
  // ---- Occupancy Grid helpers ----
  void MarkOccupiedCells(
      const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles);
  bool CanEvadeLeft() const;
  bool CanEvadeRight() const;
  static bool PolygonOverlapsCell(
      const pnc::EmOccObstacle& obstacle,
      double cell_x_min, double cell_x_max,
      double cell_y_min, double cell_y_max);

  // ---- Lead Funnel helpers ----
  void UpdateLeadFunnel();

  // ---- Obstacle Prediction helpers ----
  void EvaluateGridPrediction();
  static bool ObstacleOverlapsCell(
      const ObstaclePredictedState& state,
      double cell_x_min, double cell_x_max,
      double cell_y_min, double cell_y_max);

  // ---- Frenet helpers ----
  // Extract the best available reference path from the current LocalView.
  // Priority: kLEADVEHICLE > kLANE > adc_trajectory.path_point.
  bool GetReferencePath(
      std::vector<pnc::PathPoint>& path_points,
      bool* path_in_vehicle_frame = nullptr) const;

  // ---- Enable check helpers ----
  void CheckLocpEnable(LocpInput* input, bool dominant_left_side);
  bool CheckLtcpWarnEnabled(double vehicle_speed_kph);

  // ---- OCC processing helpers ----
  void ProcessOccObstacles(
      double ego_speed_mps,
      double lead_vehicle_distance_m,
      const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
      std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
      bool add_envelope_polygons,
      double* left_lat, double* left_lon,
      double* right_lat, double* right_lon,
      bool skip_road_filter = false);

  // ---- Unified 5-circle model (forward & rear) ----
  void ProcessFiveCircleModel(
      const FiveCircleModelParams& params,
      double ego_speed_mps,
      const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
      std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
      bool add_envelope_polygons,
      double* left_lat, double* left_lon,
      double* right_lat, double* right_lon);

  // ---- Trailer rear 5-circle helpers ----
  void ProcessTrailerRearObstacles(
      double ego_speed_mps,
      const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
      std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
      bool add_envelope_polygons,
      double* left_lat, double* left_lon,
      double* right_lat, double* right_lon);
  bool IsTractorTrailerAligned(double articulation_angle_deg) const;
  void MergeTrailerRiskWithTractor(
      double tractor_left_lat, double tractor_left_lon,
      double tractor_right_lat, double tractor_right_lon,
      double trailer_left_lat, double trailer_left_lon,
      double trailer_right_lat, double trailer_right_lon,
      double* merged_left_lat, double* merged_left_lon,
      double* merged_right_lat, double* merged_right_lon);

  // ===================================================================
  // Member variables (organized by category)
  // ===================================================================

  // ---- Config & local view ----
  SafetyConfig config_;
  LocalView local_view_;

  // ---- Core state ----
  LocpInput input_;
  LocpOutput output_;
  LocpStateMachine state_machine_;
  LocpLaneManager locp_lane_manager_;

  deepway::safety::LocpState last_state_ = deepway::safety::LocpState::OFF;

  // ---- Ego motion / envelope ----
  EgoCurvatureEstimator ego_curvature_estimator_;
  EgoMotionPredictor ego_motion_predictor_;
  EgoEnvelopeCollisionChecker ego_envelope_collision_checker_;
  bool ego_envelope_collision_enabled_{false};
  double collision_ttc_threshold_sec_{2.0};
  double no_collision_ttc_sec_{5.0};

  // ---- Risk debounce ----
  RiskDebounceState left_risk_filter_;
  RiskDebounceState right_risk_filter_;
  uint32_t side_attention_confirm_cycles_{2};
  uint32_t side_risk_fall_confirm_cycles_{5};

  // ---- Steering speed gate ----
  bool steering_speed_config_valid_{false};
  bool steering_speed_available_{false};
  bool steering_intervention_allowed_{false};
  double steering_speed_hysteresis_kph_{0.0};

  // ---- LTCP warn speed gate ----
  bool ltcp_warn_speed_available_{false};
  double ltcp_warn_speed_hysteresis_kph_{0.0};

  // ---- Intervention direction ----
  int intervention_direction_ = 0;

  // ---- Trajectory / control ----
  FrenetTrajectoryPlanner frenet_planner_;
  CascadePid cascade_pid_;
  double timer_ = 0.0;

  // ---- Frenet trajectory tracking state ----
  bool use_frenet_planner_ = true;  // Toggle between Frenet and quintic
  bool frenet_trajectory_generated_ = false;
  double frenet_trajectory_start_time_ms_ = 0.0;  // Timestamp when trajectory was generated
  double frenet_current_l_ = 0.0;       // Current Frenet lateral offset [m]
  double frenet_current_l_dot_ = 0.0;    // Current dl/ds
  double frenet_desired_l_ = 0.0;        // Target lateral offset from planner
  double frenet_heading_error_ = 0.0;    // Heading error vs reference path
  bool frenet_evasion_completed_ = false;    // Avoidance offset reached
  bool frenet_recovery_completed_ = false;   // Return-to-center completed
  double avoid_start_ego_l_ = 0.0;           // Ego l at AVOID entry (for ratio calc)
  bool avoid_start_ego_l_initialized_ = false;
  double frenet_recovery_start_time_ = 0.0;
  double frenet_recovery_completion_l_threshold_ = 0.05;  // [m]
  double frenet_recovery_timeout_sec_ = 5.0;

  // Consecutive trajectory failure counter.  Reset to 0 when a trajectory
  // generates successfully; incremented each frame the generation fails.
  // When this reaches 3, the ACTIVE state is forced to exit on the
  // assumption that the planner cannot produce a usable trajectory.
  uint32_t frenet_trajectory_failure_count_ = 0;

  // Previous trajectory mode, used to detect AVOID↔RECOVERY transitions.
  // When the mode changes, frenet_trajectory_start_time_ms_ is reset so
  // that delta_timer in ApplySteeringReturnSaturation measures the actual
  // time elapsed since the mode switch (not the time since the last frame).
  int prev_traj_mode_ = -1;

  // ---- OCC near-field distances (from 5-circle OCC obstacles) ----
  double left_occ_lat_distance_ = 10.0;
  double left_occ_lon_distance_ = 25.0;
  double right_occ_lat_distance_ = -10.0;
  double right_occ_lon_distance_ = 25.0;

  // ---- LTCP warn target distances (indices 8,10,12,14): alarm only (5-1) ----
  double ltcp_warn_left_lat_distance_ = 10.0;
  double ltcp_warn_left_lon_distance_ = 25.0;
  double ltcp_warn_right_lat_distance_ = -10.0;
  double ltcp_warn_right_lon_distance_ = 25.0;

  // ---- LTCP brake target distances (indices 9,11,13,15): steering avoidance (5-2) ----
  double ltcp_brake_left_lat_distance_ = 10.0;
  double ltcp_brake_left_lon_distance_ = 25.0;
  double ltcp_brake_right_lat_distance_ = -10.0;
  double ltcp_brake_right_lon_distance_ = 25.0;

  // ---- LTCP debounce states (3-frame holdover on target loss) ----
  EnvelopeCollisionDebounceState envelope_collision_debounce_;
  LtcpDistanceDebounceState ltcp_brake_distance_debounce_;
  LtcpDistanceDebounceState ltcp_warn_distance_debounce_;

  // ---- Vehicle geometry ----
  double wheel_base_tractor_ = 5.175;
  double vehicle_length_ = 7.975;
  double vehicle_width_ = 2.55;
  double rear_axle_to_center_ = 2.5335;

  // ---- Trajectory tracking state ----
  double exe_start_time_ = 0.0;
  bool trajectory_generated_ = false;
  double origin_localization_x_ = 0.0;
  double origin_localization_y_ = 0.0;
  double origin_localization_heading_ = 0.0;
  double trajectory_tracking_x_local_ = 0.0;
  double trajectory_tracking_y_local_ = 0.0;
  double trajectory_tracking_heading_local_ = 0.0;
  double trajectory_tracking_last_time_ms_ = 0.0;

  // ---- Steering return saturation ----
  double last_steering_cmd_deg_ = 0.0;
  bool has_last_steering_cmd_ = false;
  mutable double steering_return_filter_output_deg_ = 0.0;
  mutable bool steering_return_filter_initialized_ = false;
  mutable double steering_return_initial_abs_deg_ = 0.0;

  // ---- Steering rate limit / output tracking ----
  bool last_emergency_steering_valid_ = false;
  double last_output_steer_cmd_deg_ = 0.0;

  // ---- OCC road filter ----
  bool occ_road_filter_enabled_ = true;
  double occ_filter_left_y_ = 10.0;
  double occ_filter_right_y_ = -10.0;

  // ---- Intrusion filter ----
  bool intrusion_filter_enabled_ = true;
  double intrusion_threshold_m_ = 0.5;
  bool intrusion_filter_ttc_enabled_ = true;
  double intrusion_ttc_max_sec_ = 3.0;

  // ---- Occupancy Grid ----
  bool occupancy_grid_enabled_ = true;
  double grid_rear_range_m_ = -20.0;
  double grid_forward_speed_factor_ = 1.5;
  double grid_forward_min_m_ = 10.0;
  double grid_mid_point_speed_factor_ = 0.5;

  // ---- Lead Funnel ----
  FunnelBoundary lead_funnel_;
  bool lead_funnel_enabled_ = true;

  // ---- Obstacle Prediction ----
  ObstaclePredictor obstacle_predictor_;
  bool obstacle_prediction_enabled_ = true;
  double obstacle_prediction_horizon_sec_ = 2.0;
  double obstacle_prediction_time_step_sec_ = 0.1;
  double pred_obs_ttc_max_sec_ = 3.0;
  bool pred_obs_envelope_collision_enabled_ = false;
  bool front_ltcp_trigger_enabled_ = false;
  bool occ_detection_enabled_ = true;

  // ---- LTCP brake target envelope collision detection (targets 9/11) ----
  bool ltcp_envelope_collision_enabled_ = false;
  double ltcp_envelope_collision_horizon_sec_ = 3.0;

  // ---- Holdover / side-switch cooldown ----
  double last_valid_locp_steer_cmd_deg_ = 0.0;
  double last_intervention_direction_for_traj_ = 0.0;
  double last_active_exit_time_ms_ = 0.0;
  double last_active_intervention_direction_ = 0.0;

  // ---- Cached cascade PID gains ----
  double locp_cascade_kp_y_ = 0.0;
  double locp_cascade_kp_psi_ = 0.0;
  double locp_cascade_kd_psi_ = 0.0;

  // ---- Trailer avoidance config ----
  double trailer_alignment_threshold_deg_ = 10.0;
  bool trailer_rear_circle_enabled_ = true;
  int trailer_rear_circle_count_ = 5;
  double trailer_rear_circle_base_radius_ = 2.5;
  double trailer_rear_circle_spacing_ = 2.0;
  double trailer_rear_max_extension_ = 6.0;

  // ---- Trailer risk ----
  double trailer_left_lat_distance_ = 10.0;
  double trailer_left_lon_distance_ = -25.0;
  double trailer_right_lat_distance_ = -10.0;
  double trailer_right_lon_distance_ = -25.0;
  bool trailer_risk_available_ = false;

  // ---- Desired-D lookup table ----
  LookupTable1D desired_d_lut_;

  // ---- Per-frame debug accumulation (reset at start of Process) ----
  LocpDebugData debug_data_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LOCP_CONTROLLER_H_
