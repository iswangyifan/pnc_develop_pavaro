/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_MPC_OPTIMIZER_H_
#define CONTROL_TASKS_MPC_OPTIMIZER_H_

#include <memory>

#include "Eigen/Core"
#include "common/math/interpolation_1d_linear.h"
#include "common/truck_config/truck_config_provider.h"
#include "control/common/mpc_solver.h"
#include "control/common/mpc_xy_solver.h"
#include "control/common/trajectory_analyzer.h"
#include "control/tasks/task.h"

namespace deepway {
namespace control {

class MpcOptimizer : public Task {
 public:
  MpcOptimizer(const pnc::TaskConfig& config,
               const std::shared_ptr<DependencyInjector>& injector);
  ~MpcOptimizer();

  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

 private:
  void loadTruckParameter();
  bool LoadInitialQRState();
  bool LoadMpcGainScheduler();
  bool LoadPreviewTimeGainScheduler();

  bool ComputeControlCommand(const LocalView& local_view,
                             ControlCommand* const cmd);
  void UpdateMatrixStateBound(
      const std::vector<pnc::TrajectoryPoint>& resample_trajectory);
  void UpdateStateMatrix(MpcDebug* const debug);
  void UpdateQRMatrix(MpcDebug* const debug);
  void UpdateControlBound();
  void CalculatePredictedTrajectory(
      const std::vector<double>* const predicted_state, MpcDebug* const debug);
  void CalculateHeadingBiasByKappa();

 private:
  MpcOptimizerConfig config_;
  pnc::TruckConfig truck_param_;
  double wheel_base_ = 0.0;
  double steer_ratio_ = 0.0;
  double steer_single_direction_max_degree_ = 0.0;  // maximum turn of steer
  double max_steer_degree_ = 0.0;  // maximum turn of vehicle wheel

  const int state_size_ = 4;
  const int control_size_ = 2;

  // mpc solver config
  double mpc_ts_ = 0.0;
  int prediction_horizon_ = 0;
  int control_horizon_ = 0;

  // vehilce state matrix
  Eigen::MatrixXd matrix_ad_;
  std::vector<Eigen::MatrixXd> matrix_a_vec_;
  Eigen::MatrixXd matrix_bd_;
  std::vector<Eigen::MatrixXd> matrix_b_vec_;
  Eigen::VectorXd matrix_cd_;
  std::vector<Eigen::VectorXd> matrix_c_vec_;

  // gain matrix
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
  //   std::vector<Eigen::VectorXd> lower_state_bound_vec_;
  //   std::vector<Eigen::VectorXd> upper_state_bound_vec_;

  // state matrix [4,1]
  Eigen::VectorXd matrix_state_;
  // reference state vec
  std::vector<Eigen::VectorXd> reference_state_vec_;

  TrajectoryAnalyzer trajectory_analyzer_;
  pnc::TrajectoryPoint matched_point_;
  std::vector<pnc::TrajectoryPoint> resample_trajectory_;
  std::vector<pnc::TrajectoryPoint> predicted_trajectory_;

  std::shared_ptr<MpcSolver> mpc_solver_;

  std::unique_ptr<pnc::Interpolation1DLinear> lat_err_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> heading_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> lon_err_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_rate_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> v_err_interpolation_table_;

  std::unique_ptr<pnc::Interpolation1DLinear> preview_time_table_;

  // for mpc calculate error
  std::vector<double> pre_predicted_state_;
  std::vector<double> pre_control_cmd_;
  int mpc_failure_count_ = 0;

  double cost_of_state_x_ = 0.0;
  double cost_of_state_y_ = 0.0;
  double cost_of_state_v_ = 0.0;
  double cost_of_state_phi_ = 0.0;
  double cost_of_control_acc_ = 0.0;
  double cost_of_control_steer_ = 0.0;
  double cost_of_control_rate_acc_ = 0.0;
  double cost_of_control_rate_phi_ = 0.0;

  double heading_bias_ = 0.0;
  double path_remain_ = 50.0;

  double reference_acceleration_sum_ = 0;
  double enable_log_points_ = false;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MPC_OPTIMIZER_H_