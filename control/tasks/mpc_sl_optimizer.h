/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_MPC_SL_OPTIMIZER_H_
#define CONTROL_TASKS_MPC_SL_OPTIMIZER_H_

#include "Eigen/Core"
#include "common/dependency_injector.h"
#include "common/math/interpolation_1d_linear.h"
#include "common/filter/second_order_lowpass_filter.h"
#include "common/mpc_simple_solver.h"
#include "common/mpc_sl_solver.h"
#include "common/mpc_solver.h"
#include "common/trajectory_analyzer.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "tasks/task.h"

namespace deepway {
namespace control {
class MpcSlOptimizer : public Task {
 public:
  MpcSlOptimizer(const pnc::TaskConfig& config,
                 const std::shared_ptr<DependencyInjector>& injector);
  ~MpcSlOptimizer();

  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

 private:
  bool ComputeControlCommand(const LocalView& local_view,
                             ControlCommand* const cmd);
  void loadTruckParameter();
  bool LoadInitialQRState();
  bool LoadMpcGainScheduler();
  void InitControlBound();
  void InitialMatrixState(MpcSlDebug* const debug);
  void ComputeLongitudinalLateralErrors(MpcSlDebug* const debug);
  void CalculateHeadingBiasByKappa();
  void UpdateMatrixStateBound(
      const std::vector<pnc::TrajectoryPoint>& resample_trajectory);
  void UpdateQRMatrix();
  void UpdateMpcTs();
  void UpdateControlBound();
  void PerformanceAnalysis(const std::vector<double>& predicted_state,
                           const std::vector<double>& control_cmd,
                           MpcSlDebug* const debug);

  void PredictedTrajectoryCalculation(
      const std::vector<double>* const predicted_state,
      MpcSlDebug* const debug);
  void UpdateStateForDelayCompensation();

 private:
  MpcSlOptimizerConfig config_;
  pnc::TruckConfig truck_param_;
  double wheel_base_ = 0.0;
  double steer_ratio_ = 0.0;
  double steer_single_direction_max_degree_ = 0.0;  // maximum turn of steer
  double max_steer_degree_ = 0.0;  // maximum turn of vehicle wheel
  double max_steer_rate_ = 0.0;

  double steering_tau_ = 0.0;

  TrajectoryAnalyzer trajectory_analyzer_;

  pnc::TrajectoryPoint matched_point_;
  pnc::TrajectoryPoint matched_position_point_;

  // state: e_d, e_theta, s, v, delta, a
  int state_size_ = 0;
  const int control_size_ = 2;
  Eigen::VectorXd matrix_state_;

  double mpc_ts_ = 0.0;
  int prediction_horizon_ = 0;
  int control_horizon_ = 0;

  std::unique_ptr<pnc::Interpolation1DLinear> lat_err_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> heading_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> station_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_rate_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> speed_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> mpc_ts_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_bound_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_rate_bound_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> k_delta_table_;

  std::unique_ptr<pnc::Interpolation1DLinear> kappa_lateral_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> kappa_steer_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> acceleration_weight_table_;

  std::vector<pnc::TrajectoryPoint> resample_trajectory_;
  std::vector<pnc::TrajectoryPoint> predicted_trajectory_;

  Eigen::MatrixXd matrix_ad_;
  std::vector<Eigen::MatrixXd> matrix_a_vec_;
  Eigen::MatrixXd matrix_bd_;
  std::vector<Eigen::MatrixXd> matrix_b_vec_;
  Eigen::VectorXd matrix_wd_;
  std::vector<Eigen::VectorXd> matrix_wd_vec_;

  std::vector<Eigen::VectorXd> reference_state_vec_;
  std::vector<Eigen::VectorXd> reference_control_vec_;

  // QR matrix
  Eigen::MatrixXd matrix_r_;
  Eigen::MatrixXd matrix_r_updated_;
  Eigen::MatrixXd matrix_rd_;
  Eigen::MatrixXd matrix_rd_updated_;
  Eigen::MatrixXd matrix_q_;
  Eigen::MatrixXd matrix_q_updated_;
  Eigen::MatrixXd matrix_qf_;
  Eigen::MatrixXd matrix_qf_updated_;

  // state and control bound
  Eigen::VectorXd lower_control_bound_;
  Eigen::VectorXd upper_control_bound_;
  Eigen::VectorXd lower_control_rate_bound_;
  Eigen::VectorXd upper_control_rate_bound_;

  std::shared_ptr<MpcSolver> mpc_solver_;

  // for mpc calculate error
  std::vector<double> pre_predicted_state_;
  std::vector<double> pre_control_cmd_;
  int mpc_failure_count_ = 0;

  size_t lon_exceed_point_ = 0;
  size_t lon_lag_point_ = 0;

  double heading_bias_ = 0.0;

  double cost_of_state_lon_ = 0.0;
  double cost_of_state_lat_ = 0.0;
  double cost_of_state_speed_ = 0.0;
  double cost_of_state_heading_ = 0.0;

  double predicted_sum_x_ = 0.0;
  double predicted_sum_y_ = 0.0;
  double reference_acceleration_sum_ = 0;

  std::deque<double> control_command_buffer_;  // MPC output buffer for delay
  // time compensation.
  double real_steering_angle_ = 0.0;
  double pre_lateral_acceleration_ = 0.0;
  double previous_acceleration_reference_ = 0.0;
  double previous_lon_acceleration_ = 0.0;

  pnc::SecondOrderLowPassFilter ref_acc_low_pass_filter_;
  pnc::MeanFilter ref_acc_mean_filter_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MPC_SL_OPTIMIZER_H_