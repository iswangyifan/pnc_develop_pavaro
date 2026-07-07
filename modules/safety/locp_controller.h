/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_LOCP_CONTROLLER_H_
#define SAFETY_LOCP_CONTROLLER_H_

#include <cstdint>

#include "common/cascade_pid.h"
#include "common/local_view.h"
#include "common/locp_lane_manager.h"
#include "common/locp_state_machine.h"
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

  void ResetTrajectoryState();
  void ResetSideRiskFilters();
  bool UpdateSteeringSpeedAvailability(double vehicle_speed_kph);
  RiskLevel UpdateSideRisk(RiskLevel raw_risk,
                           RiskDebounceState* filter_state);
  double ApplySteeringReturnSaturation(
      double steer_cmd_deg, bool active_steering_control,
      double delta_timer, double trajectory_duration,
      double intervention_direction, RiskLevel left_risk, RiskLevel right_risk,
      bool* saturated) const;

  SafetyConfig config_;
  LocalView local_view_;

  LocpInput input_;
  LocpOutput output_;
  LocpStateMachine state_machine_;
  LocpLaneManager locp_lane_manager_;
  LtcpManager ltcp_manager_;
  LtcpOutput ltcp_output_{};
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
  double vehicle_width_ = 2.55;
  double exe_start_time_ = 0.0;

  bool trajectory_generated_ = false;
  double origin_localization_x_ = 0.0;
  double origin_localization_y_ = 0.0;
  double origin_localization_heading_ = 0.0;
  double trajectory_tracking_x_local_ = 0.0;
  double trajectory_tracking_y_local_ = 0.0;
  double trajectory_tracking_heading_local_ = 0.0;
  double trajectory_tracking_last_time_ms_ = 0.0;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LOCP_CONTROLLER_H_
