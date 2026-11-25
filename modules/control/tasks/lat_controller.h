/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_LAT_CONTROLLER_H_
#define CONTROL_TASKS_LAT_CONTROLLER_H_

#include "Eigen/Core"
#include "common/dependency_injector.h"
#include "common/math/interpolation_1d_linear.h"
#include "common/math/interpolation_2d.h"
#include "common/filter/digital_filter.h"
#include "common/filter/mean_filter.h"
#include "common/filter/second_order_lowpass_filter.h"
#include "common/mpc_lat_solver.h"
#include "common/mpc_xy_solver.h"
#include "common/kalman_filter.h"
#include "common/pid_controller.h"
#include "common/trajectory_analyzer.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "tasks/task.h"

#include <fstream>
#include <memory>
#include "common/filter/steering_adaptive_filter.h"
#include "common/trend_analyzer.h"
#include "common/serpentine_driving_detector.h"

namespace deepway {
namespace control {
class LatController : public Task {
 public:
  LatController(const pnc::TaskConfig& config,
                const std::shared_ptr<DependencyInjector>& injector);
  ~LatController();

  bool Init(const pnc::TaskConfig& config) override;

  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  void Reset() override;

 private:
  bool ComputeControlCommand(const LocalView& local_view,
                            ControlCommand* const cmd);
  void loadTruckParameter();

  void LoadInitialQRState();

  bool LoadMpcGainScheduler();

  void InitControlBound();

  void InitKalmanFilter();

  void UpdateControlBound();

  void UpdateState(MpcSlDebug* const debug, const LocalView& local_view);

  void ComputeLongitudinalLateralErrors(MpcSlDebug* const debug, const LocalView& local_view);

//   void UpdateMpcTs();
  void UpdateMpcTs(MpcSlDebug* const debug, const LocalView& local_view);

  bool RsampleTrajectory(MpcSlDebug* const debug);
  bool RsampleTrajectoryXy();

  void UpdateStateBound(
      const std::vector<pnc::TrajectoryPoint>& resample_trajectory,
      MpcSlDebug* const debug);

  void UpdateStateBoundXy(
      const std::vector<pnc::TrajectoryPoint>& resample_trajectory);

  void UpdateQRMatrix();

  void UpdateQRMatrixXy();

  void UpdateMpcModeBlendWeight();

  void PerformanceAnalysis(const std::vector<double>& predicted_state,
                           const std::vector<double>& control_cmd,
                           MpcSlDebug* const debug);

  void PredictedTrajectoryCalculation(
      const std::vector<double>* const predicted_state,
      MpcSlDebug* const debug);
    
  void CsvAnalysis(const std::vector<double>* predicted_state,
                   const std::vector<double>* control_cmd,
                   MpcSlDebug* const debug);

 private:
  LatControllerConfig config_;
  pnc::TruckConfig truck_param_;
  double wheel_base_ = 0.0;
  double wheel_base_xy_ = 0.0;
  bool use_configured_wheel_base_xy_ = false;
  double cartesian_lateral_error_input_limit_m_ = 0.0;
  double steer_ratio_ = 0.0;
  double steer_single_direction_max_degree_ = 0.0;  // maximum turn of steer
  double max_steer_degree_ = 0.0;  // maximum turn of vehicle wheel
  double max_steer_rate_ = 0.0;

  // state: e_d, e_theta, s, v, delta, a
  int state_size_ = 3;
  int control_size_ = 1;
  int state_size_xy_ = 5;
  int control_size_xy_ = 1;
  Eigen::VectorXd matrix_state_;
  Eigen::VectorXd matrix_state_xy_;

  double mpc_ts_ = 0.0;
  int prediction_horizon_ = 0;
  int control_horizon_ = 0;
  int prediction_horizon_xy_ = 0;
  int control_horizon_xy_ = 0;

  std::unique_ptr<pnc::Interpolation2D> lat_err_mass_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> heading_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_real_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> station_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_rate_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> speed_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> mpc_ts_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_bound_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_rate_bound_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> k_delta_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_heading_comp_gain_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_heading_comp_limit_base_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> yaw_rate_steer_limit_table_;

  std::unique_ptr<pnc::Interpolation1DLinear> kappa_lateral_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> kappa_steer_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> acceleration_weight_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_filter_tau_table_;

  Eigen::MatrixXd matrix_ad_;
  std::vector<Eigen::MatrixXd> matrix_a_vec_;
  Eigen::MatrixXd matrix_bd_;
  std::vector<Eigen::MatrixXd> matrix_b_vec_;
  Eigen::VectorXd matrix_wd_;
  std::vector<Eigen::VectorXd> matrix_wd_vec_;

  Eigen::MatrixXd matrix_ad_xy_;
  std::vector<Eigen::MatrixXd> matrix_a_vec_xy_;
  Eigen::MatrixXd matrix_bd_xy_;
  std::vector<Eigen::MatrixXd> matrix_b_vec_xy_;
  Eigen::VectorXd matrix_cd_xy_;
  std::vector<Eigen::VectorXd> matrix_wd_vec_xy_;

  std::vector<Eigen::VectorXd> reference_state_vec_;
  std::vector<Eigen::VectorXd> reference_control_vec_;
  // zjc@20260825 Inter-frame smoothing cache for delta_r sequence
  std::vector<Eigen::VectorXd> prev_reference_state_vec_;

  std::vector<Eigen::VectorXd> reference_state_vec_xy_;
  std::vector<Eigen::VectorXd> reference_control_vec_xy_;

  // QR matrix
  Eigen::MatrixXd matrix_r_;
  Eigen::MatrixXd matrix_r_updated_;
  Eigen::MatrixXd matrix_rd_;
  Eigen::MatrixXd matrix_rd_updated_;
  Eigen::MatrixXd matrix_q_;
  Eigen::MatrixXd matrix_q_updated_;
  Eigen::MatrixXd matrix_qf_;
  Eigen::MatrixXd matrix_qf_updated_;

  Eigen::MatrixXd matrix_r_xy_;
  Eigen::MatrixXd matrix_r_xy_updated_;
  Eigen::MatrixXd matrix_rd_xy_;
  Eigen::MatrixXd matrix_rd_xy_updated_;
  Eigen::MatrixXd matrix_q_xy_;
  Eigen::MatrixXd matrix_q_xy_updated_;
  Eigen::MatrixXd matrix_qf_xy_;
  Eigen::MatrixXd matrix_qf_xy_updated_;

  // state and control bound
  Eigen::VectorXd lower_control_bound_;
  Eigen::VectorXd upper_control_bound_;
  Eigen::VectorXd lower_control_rate_bound_;
  Eigen::VectorXd upper_control_rate_bound_;

  Eigen::VectorXd lower_control_bound_xy_;
  Eigen::VectorXd upper_control_bound_xy_;
  Eigen::VectorXd lower_control_rate_bound_xy_;
  Eigen::VectorXd upper_control_rate_bound_xy_;

  std::shared_ptr<MpcSolver> mpc_solver_;
  std::shared_ptr<MpcSolver> mpc_xy_solver_;

  // for mpc calculate error
  std::vector<double> pre_predicted_state_;
  std::vector<double> pre_control_cmd_;
  std::vector<double> pre_predicted_state_xy_;
  std::vector<double> pre_control_cmd_xy_;
  double previous_xy_ref_arc_len_m_ = -1.0;
  int mpc_failure_count_ = 0;
  int mpc_xy_failure_count_ = 0;

  bool use_cartesian_mpc_ = false;
  bool run_both_mpc_ = false;
  bool enable_xy_steer_reference_cost_ = false;
  double cartesian_blend_weight_ = 0.0;
  double cartesian_enter_speed_mps_ = 4.0;
  double cartesian_exit_speed_mps_ = 5.0;

  TrajectoryAnalyzer trajectory_analyzer_;

  pnc::TrajectoryPoint matched_point_;
  pnc::TrajectoryPoint matched_position_point_;

  double pre_lateral_acceleration_ = 0.0;
  double previous_acceleration_reference_ = 0.0;
  double previous_lon_acceleration_ = 0.0;

  std::vector<pnc::TrajectoryPoint> resample_trajectory_;
  std::vector<pnc::TrajectoryPoint> resample_trajectory_xy_;
  std::vector<pnc::TrajectoryPoint> predicted_trajectory_;

  double predicted_sum_x_ = 0.0;
  double predicted_sum_y_ = 0.0;
  double reference_acceleration_sum_ = 0;

  double cost_of_state_lon_ = 0.0;
  double cost_of_state_lat_ = 0.0;
  double cost_of_state_speed_ = 0.0;
  double cost_of_state_heading_ = 0.0;

  pnc::MeanFilter lateral_error_mean_filter_ = pnc::MeanFilter(10);
  pnc::MeanFilter heading_error_mean_filter_ = pnc::MeanFilter(10);
  pnc::MeanFilter kappa_mean_filter_ = pnc::MeanFilter(10);
  double real_steering_angle_ = 0.0;

  // csv
  std::ofstream mpc_log_file_;
  std::ofstream lat_control_log_file_;

  // kalman filter
  KalmanFilter heading_angle_kalman_filter_;
  bool is_observer_initialized_ = false;

  double lateral_error_before_ = 0.0;
  double heading_error_before_ = 0.0;
  double theta_bias_ = 0.0;

  // csv
  // bool enable_csv_ = false;
  // bool enable_first_control_rate_bound_ = true;

  // yaw rate
  pnc::SecondOrderLowPassFilter yaw_rate_error_filter_;
  pnc::MeanFilter yaw_rate_error_mean_filter_;
  PIDController yaw_rate_pid_controller_;

  double prev_steer_angle_raw_ = 0.0;
  // double prev_mpc_steer_cmd_ = 0.0;
  double prev_yaw_rate_error_ = 0.0;

  double prev_lateral_error_ = 0.0;
  double prev_heading_error_ = 0.0;

  double kappa_lateral_gain_ = 0.0;
//   bool is_first_lane_change_ = true;
//   planning::LaneChangeStatus_Status pre_lane_change_status_ = planning::LaneChangeStatus::LANE_FOLLOW;

  // steer filter
  pnc::DigitalFilter steer_digital_filter_;
  pnc::SteeringAdaptiveFilter steer_adaptive_filter_;
  double steer_blend_weight_ = 0.0;
  double theta_blend_weight_ = 0.0;
  double heading_comp_blend_weight_ = 0.0;
  bool enable_steer_heading_compensation_limit_ = false;
  double steer_heading_compensation_min_deg_ = -14.21;
  double steer_heading_compensation_max_deg_ = 14.21;

  // zjc@20260720: Add debug info 
  google::protobuf::Map<std::string, double>* nv_ptr_ = nullptr;
  // zjc@20260727: Magnify laterr bound at large curvature
  bool prev_magnify_laterr_bound_flag_ = false;
  // zjc@20260729: use feedforward at large curvature when larger laterr
  bool prev_use_feedforward_flag_ = false;
  double feedforward_factor_ = 0.0;
  // zjc@20260803 Add lookahead for heading error compensation
  double lookahead_time_ = 0.2;
  double lookahead_heading_error_before_ = 0.0;
  double heading_error_comp_kp_ = 1.0;
  // zjc@20260804 Add lateral error PID compensation
  PIDController lat_err_pid_controller_;
  PidConf lat_err_pid_conf_;
  double lat_err_pid_comp_limit_deg_ = 10.0;
  // zjc@20260820 Optimize the overshoot after step excitation
  int prev_target_lane_id_ = 9999;
  int lane_change_window_cnt_ = 0;
  int lane_change_excitation_filt_cnt_ = 0;
  double prev_max_kappa_ = 0.0;
  double prev_max_kappa_2_ = 0.0;
  // zjc@20260827 Add: Smooth transition for switching between dual MPC
  bool prev_use_cartesian_output_ = false;
  double prev_mpc_steer_out = 0.0;
  bool is_need_to_smooth_transition_ = false;
  int mpc_smooth_transition_cnt_ = 0;
  // zjc@20260907 Judge the trend based on 10 historical data
  TrendAnalyzer mpc_error_trend_analyzer_;
  TrendAnalyzer mpc_cartesian_trend_analyzer_;
  int mpc_error_trend_ = 0;
  int mpc_cartesian_trend_ = 0;
  // zjc@20260907 Limit error-comp when serpentine‑driving at high-speed
  SerpentineDrivingDetector serpentine_detector_;
  SerpentineDrivingParam serpentine_params_;
  double error_comp_factor_ = 1.0;
  // zjc@20260915 Fallback: using fixed mpc_ts values, mpc_xy_ts_ = 0.1, mpc_ts_ = 0.06
  const double mpc_xy_ts_ = 0.1;
  // zjc@20260927 Add log: Analyze localization input
  double prev_vehicle_x_ = 0.0;
  double prev_vehicle_y_ = 0.0;
  double prev_vehicle_heading_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_LAT_CONTROLLER_H_
