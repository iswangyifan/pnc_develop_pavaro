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
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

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
  void ResetSteeringSoftRampOutState();
  bool ApplySteeringSoftRampOut(pnc::SafetyOutput* safety);
  void ResetSteeringOverlayState();
  bool ApplySteeringOverlayBlend(pnc::SafetyOutput* safety,
                                 bool force_overlay_ramp_out,
                                 double intervention_direction,
                                 RiskLevel left_risk,
                                 RiskLevel right_risk);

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
  bool steering_soft_ramp_out_active_ = false;
  double steering_soft_ramp_out_start_time_ms_ = 0.0;
  double steering_soft_ramp_out_initial_cmd_deg_ = 0.0;
  double steering_soft_ramp_out_last_cmd_deg_ = 0.0;
  bool last_steering_output_valid_ = false;
  double last_steering_output_cmd_deg_ = 0.0;
  bool has_last_steering_output_state_ = false;
  double steering_overlay_ratio_ = 0.0;
  double steering_overlay_last_time_ms_ = 0.0;
  double steering_overlay_last_delta_cmd_deg_ = 0.0;
  bool steering_overlay_active_ = false;
  double main_steering_overlay_ratio_ = 1.0;
  double main_steering_overlay_start_time_ms_ = 0.0;
  bool main_steering_overlay_active_ = false;
  bool hard_boundary_squeezed_ = false;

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

  // Lookup table for desired lateral offset vs speed.
  LookupTable1D desired_d_lut_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LOCP_CONTROLLER_H_
