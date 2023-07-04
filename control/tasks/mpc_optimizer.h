/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_MPC_OPTIMIZER_H_
#define CONTROL_TASKS_MPC_OPTIMIZER_H_

#include <memory>

#include "Eigen/Core"
#include "common/math/interpolation_1d.h"
#include "common/truck_config/truck_config_provider.h"
#include "control/common/mpc_solver.h"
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

  bool ComputeControlCommand(const LocalView& local_view,
                             ControlCommand* const cmd);
  void UpdateMatrixStateBound(
      const std::vector<pnc::TrajectoryPoint>& resample_trajectory);
  void UpdateStateMatrix(MpcDebug* const debug);
  void UpdateQRMatrix(MpcDebug* const debug);
  void UpdateControlBound();
  void CalculatePredictedTrajectory(
      const std::vector<std::vector<double>>* const predicted_state,
      MpcDebug* const debug);

 private:
  MpcOptimizerConfig config_;
  pnc::TruckConfig truck_param_;
  double wheel_base_ = 0.0;
  double steer_ratio_ = 0.0;  // calibration table or single value
  double steer_single_direction_max_degree_ = 0.0;  // maximum turn of steer
  double max_steer_degree_ = 0.0;  // maximum turn of vehicle wheel

  // change by model
  const int state_size_ = 4;    // state variable nums
  const int control_size_ = 2;  // control variable nums

  // mpc solver config
  double mpc_ts_ = 0.0;
  int prediction_horizon_ = 0;
  int control_horizon_ = 0;

  // vehilce state matrix
  Eigen::MatrixXd matrix_ad_;
  std::vector<Eigen::MatrixXd> matrix_a_vec_;
  Eigen::MatrixXd matrix_bd_;
  std::vector<Eigen::MatrixXd> matrix_b_vec_;
  Eigen::MatrixXd matrix_cd_;
  std::vector<Eigen::MatrixXd> matrix_c_vec_;

  // gain matrix
  Eigen::MatrixXd matrix_r_;  // control weighting matrix
  Eigen::MatrixXd matrix_r_updated_;
  Eigen::MatrixXd matrix_rd_;  // control rate weighting matrix, not used
  Eigen::MatrixXd matrix_q_;   // state weighting matrix
  Eigen::MatrixXd matrix_q_updated_;
  // each cycle last point weighting matrix
  Eigen::MatrixXd matrix_qf_;

  // state and control bound
  Eigen::VectorXd lower_control_bound_;
  Eigen::VectorXd upper_control_bound_;
  Eigen::VectorXd lower_control_rate_bound_;
  Eigen::VectorXd upper_control_rate_bound_;
  std::vector<Eigen::VectorXd> lower_state_bound_vec_;
  std::vector<Eigen::VectorXd> upper_state_bound_vec_;

  // state matrix [4,1]
  Eigen::VectorXd matrix_state_;
  // reference state vec
  std::vector<Eigen::VectorXd> reference_state_vec_;

  TrajectoryAnalyzer trajectory_analyzer_;

  std::unique_ptr<pnc::Interpolation1D> heading_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1D> steer_interpolation_table_;

  // for mpc calculate error
  std::vector<std::vector<double>> pre_predicted_state_;
  std::vector<std::vector<double>> pre_control_cmd_;
  int mpc_failure_count_ = 0;

};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MPC_OPTIMIZER_H_