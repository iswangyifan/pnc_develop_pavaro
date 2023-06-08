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

  bool Execute(const LocalView& local_view, ControlCommand* cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

  const std::string& Name() const override { return name_; }

 private:
  void loadTruckParameter();
  void SetMpcParameters();
  bool LoadInitalQRState();
  bool LoadMpcGainScheduler();

  bool ComputeControlCommand(const LocalView& local_view, ControlCommand* const cmd);
  void UpdateMatrixandStateBound(
      const std::vector<pnc::TrajectoryPoint>& mpc_resample_trajectory);
  void UpdateStateMatrix(MpcProcessInfo* const process_info);
  void UpdateQRMatrix(MpcProcessInfo* const process_info);
  void UpdateControlBound();
  void CalculatePredictedTrajectory(
      const std::vector<std::vector<double>>* const predicted_state,
      MpcProcessInfo* const process_info);

 private:
  MpcOptimizerConfig control_config_;
  double ts_ = 0.01;
  double wheel_base_ = 0.0;
  double steer_ratio_ = 0.0;  // calibration table or single value
  double steer_single_direction_max_degree_ = 0.0;  // maximum turn of steer
  double max_steer_degree_ = 0.0;  // maximum turn of vehicle wheel
  double max_acceleration_ = 0.0;  // 1.3
  double max_deceleration_ = 0.0;  // -1.5
  std::string name_;

  // change by model
  const int basic_state_size_ = 4;    // state variable nums
  const int control_state_size_ = 2;  // control variable nums

  // mpc solver config
  double prediction_sampling_time_ = 0.01;  // 0.1
  MpcSolverData mpc_solver_data_;
  int prediction_horizon_ = 0;  // 10, read from config
  int control_horizon_ = 0;     // 5, read from config

  double min_vehicle_speed_ = -20 / 3.6;      // [m/s]
  double max_vehicle_speed_ = 100 / 3.6;      // [m/s]
  double constraint_delta_x_ = 10;            // [m]
  double constraint_delta_y_ = 5;             // [m]
  double constraint_delta_speed_ = 5;         // [m/s]
  double constraint_delta_phi_ = M_PI / 2.0;  // [rad]
  double vehicle_jerk_limit_ = 2.0;           // [m/s^2]
  double max_steer_rate_ = 500 / M_PI;        // [rad/s]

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
  Eigen::MatrixXd
      matrix_q_final_point_;  //  each cycle last point weighting matrix

  // state and control bound
  Eigen::MatrixXd lower_control_bound_;
  Eigen::MatrixXd upper_control_bound_;
  Eigen::MatrixXd lower_control_rate_bound_;
  Eigen::MatrixXd upper_control_rate_bound_;
  std::vector<Eigen::MatrixXd> lower_state_bound_vec_;
  std::vector<Eigen::MatrixXd> upper_state_bound_vec_;

  // state matrix [4,1]
  Eigen::MatrixXd matrix_state_;
  // reference state vec
  std::vector<Eigen::MatrixXd> reference_state_vec_;

  TrajectoryAnalyzer trajectory_analyzer_;
  pnc::TruckConfig truck_param_;

  double mpc_init_start_time_ = 0.0;

  std::unique_ptr<pnc::Interpolation1D> heading_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1D> steer_interpolation_table_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MPC_OPTIMIZER_H_