/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/mpc_solver.h"
#include "common/mpc_xy_solver.h"

#include "common/time/time.h"
#include "common/logger.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

// TEST(MpcSolverTest, ConstructionTimeTest) {
//   MpcSolverConfig mpc_solver_data_;

//   mpc_solver_data_.set_eps_abs(0.001);
//   mpc_solver_data_.set_eps_rel(0.001);
//   mpc_solver_data_.set_max_iteration(500);
//   mpc_solver_data_.set_time_limit(1);
//   mpc_solver_data_.set_polish(true);
//   mpc_solver_data_.set_enable_print_log(true);
//   mpc_solver_data_.set_prediction_horizon(10);
//   mpc_solver_data_.set_control_horizon(5);
//   mpc_solver_data_.set_mpc_ts(0.01);

//   const int states = 4;
//   const int controls = 2;
//   Eigen::MatrixXd A(states, states);
//   A << 1, 0, 0.01, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1;
//   std::vector<Eigen::MatrixXd> matrix_a_vec_(
//       mpc_solver_data_.prediction_horizon() + 1, A);
//   Eigen::MatrixXd B(states, controls);
//   B << 0, 0, 0, 0, 0.01, 0, 0, 0;
//   std::vector<Eigen::MatrixXd> matrix_b_vec_(
//       mpc_solver_data_.prediction_horizon() + 1, B);
//   Eigen::MatrixXd C(states, 1);
//   C << 0, 0, 0, 0;
//   std::vector<Eigen::MatrixXd> matrix_c_vec_(
//       mpc_solver_data_.prediction_horizon() + 1, C);

//   Eigen::MatrixXd matrix_q_updated_(states, states);
//   matrix_q_updated_ << 10, 0, 0, 0, 0, 10, 0, 0, 0, 0, 10, 0, 0, 0, 0, 10;
//   Eigen::MatrixXd matrix_q_final_point_(states, states);
//   matrix_q_final_point_ << 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1;
//   Eigen::MatrixXd matrix_r_updated_(controls, controls);
//   matrix_r_updated_ << 10, 0, 0, 10;
//   Eigen::MatrixXd matrix_rd_(controls, controls);
//   //   matrix_rd_ << 1, 0, 0, 1;
//   matrix_rd_ << 0, 0, 0, 0;

//   Eigen::VectorXd matrix_state_(states, 1);
//   matrix_state_ << 0.1, 0.1, 0.1, 0.1;

//   Eigen::VectorXd lower_control_bound(controls, 1);
//   lower_control_bound << -3, -M_PI / 4;

//   Eigen::VectorXd upper_control_bound(controls, 1);
//   upper_control_bound << 3, M_PI / 4;

//   Eigen::VectorXd lower_control_rate_bound(controls, 1);
//   lower_control_rate_bound << -5, -M_PI / 4;

//   Eigen::VectorXd upper_control_rate_bound(controls, 1);
//   upper_control_rate_bound << 5, M_PI / 4;

//   Eigen::VectorXd lower_state_bound(states, 1);
//   lower_state_bound << -10, -10, -10, -M_PI / 2;
//   Eigen::VectorXd upper_state_bound(states, 1);
//   upper_state_bound << 10, 10, 10, M_PI / 2;

//   std::vector<Eigen::VectorXd> lower_state_bound_vec(
//       mpc_solver_data_.prediction_horizon() + 1, lower_state_bound);  //
//   std::vector<Eigen::VectorXd> upper_state_bound_vec(
//       mpc_solver_data_.prediction_horizon() + 1, upper_state_bound);  //

//   Eigen::VectorXd reference_state(states, 1);
//   reference_state << 0.1, 0.1, 0.1, 0.1;
//   std::vector<Eigen::VectorXd> reference(
//       mpc_solver_data_.prediction_horizon() + 1, reference_state);  //

//   // raw predicted state vec
//   std::vector<std::vector<double>> predicted_state(
//       mpc_solver_data_.prediction_horizon(), std::vector<double>(states, 0));
//   // raw control command vec
//   std::vector<std::vector<double>> control_cmd(
//       mpc_solver_data_.prediction_horizon(), std::vector<double>(controls, 0));
//   double start_time = pnc::Time::NowInSeconds();
//   for (size_t i = 0; i < 100000; i++) {
//     MpcSolver solver(
//         matrix_a_vec_, matrix_b_vec_, matrix_c_vec_, matrix_q_updated_,
//         matrix_q_final_point_, matrix_r_updated_, matrix_rd_, matrix_state_,
//         lower_control_bound, upper_control_bound, lower_control_rate_bound,
//         upper_control_rate_bound, lower_state_bound_vec, upper_state_bound_vec,
//         reference, mpc_solver_data_);
//   }
//   AINFO << "Construction time cost :" << pnc::Time::NowInSeconds() - start_time;
// }

TEST(MpcSolverTest, ComputationTimeTest) {
  MpcSolverConfig mpc_solver_data_;

  mpc_solver_data_.set_eps_abs(0.001);
  mpc_solver_data_.set_eps_rel(0.001);
  mpc_solver_data_.set_max_iteration(500);
  mpc_solver_data_.set_time_limit(1);
  mpc_solver_data_.set_polish(true);
  mpc_solver_data_.set_enable_print_log(true);
  mpc_solver_data_.set_prediction_horizon(10);
  mpc_solver_data_.set_control_horizon(5);
  mpc_solver_data_.set_mpc_ts(0.01);

  const int states = 4;
  const int controls = 2;
  Eigen::MatrixXd A(states, states);
  A << 1, 0, 0.01, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1;
  std::vector<Eigen::MatrixXd> matrix_a_vec_(
      mpc_solver_data_.prediction_horizon() + 1, A);
  Eigen::MatrixXd B(states, controls);
  B << 0, 0, 0, 0, 0.01, 0, 0, 0;
  std::vector<Eigen::MatrixXd> matrix_b_vec_(
      mpc_solver_data_.prediction_horizon() + 1, B);
  Eigen::MatrixXd C(states, 1);
  C << 0, 0, 0, 0;
  std::vector<Eigen::MatrixXd> matrix_c_vec_(
      mpc_solver_data_.prediction_horizon() + 1, C);

  Eigen::MatrixXd matrix_q_updated_(states, states);
  matrix_q_updated_ << 10, 0, 0, 0, 0, 10, 0, 0, 0, 0, 10, 0, 0, 0, 0, 10;
  Eigen::MatrixXd matrix_q_final_point_(states, states);
  matrix_q_final_point_ << 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1;
  Eigen::MatrixXd matrix_r_updated_(controls, controls);
  matrix_r_updated_ << 10, 0, 0, 10;
  Eigen::MatrixXd matrix_rd_(controls, controls);
  //   matrix_rd_ << 1, 0, 0, 1;
  matrix_rd_ << 0, 0, 0, 0;

  Eigen::VectorXd matrix_state_(states, 1);
  matrix_state_ << 0.0, 0.0, 0.0, 0.0;

  Eigen::VectorXd lower_control_bound(controls, 1);
  lower_control_bound << -3, -M_PI / 4;

  Eigen::VectorXd upper_control_bound(controls, 1);
  upper_control_bound << 3, M_PI / 4;

  Eigen::VectorXd lower_control_rate_bound(controls, 1);
  lower_control_rate_bound << -5, -M_PI / 4;

  Eigen::VectorXd upper_control_rate_bound(controls, 1);
  upper_control_rate_bound << 5, M_PI / 4;

  Eigen::VectorXd lower_state_bound(states, 1);
  lower_state_bound << -10, -10, -10, -M_PI / 2;
  Eigen::VectorXd upper_state_bound(states, 1);
  upper_state_bound << 10, 10, 10, M_PI / 2;

  std::vector<Eigen::VectorXd> lower_state_bound_vec(
      mpc_solver_data_.prediction_horizon() + 1, lower_state_bound);  //
  std::vector<Eigen::VectorXd> upper_state_bound_vec(
      mpc_solver_data_.prediction_horizon() + 1, upper_state_bound);  //

  Eigen::VectorXd reference_state(states, 1);
  reference_state << 0.0, 0.0, 0.0, 0.0;
  std::vector<Eigen::VectorXd> reference(
      mpc_solver_data_.prediction_horizon() + 1, reference_state);  //

  // raw predicted state vec
  std::vector<std::vector<double>> predicted_state(
      mpc_solver_data_.prediction_horizon(), std::vector<double>(states, 0));
  // raw control command vec
  std::vector<std::vector<double>> control_cmd(
      mpc_solver_data_.prediction_horizon(), std::vector<double>(controls, 0));
  MpcXySolver solver;
  solver.Init(mpc_solver_data_, matrix_q_updated_, matrix_q_final_point_,
              matrix_r_updated_, matrix_rd_, 0.0, 0.0, 0.0, 0.0, 0.0);
  solver.SetControlBound(lower_control_bound, upper_control_bound,
                         lower_control_rate_bound, upper_control_rate_bound);
  std::vector<Eigen::VectorXd> matrix_w_vec(
      mpc_solver_data_.prediction_horizon() + 1,
      Eigen::VectorXd::Zero(states));
  std::vector<Eigen::VectorXd> control_ref(
      mpc_solver_data_.prediction_horizon() + 1,
      Eigen::VectorXd::Zero(controls));
  solver.Update(matrix_a_vec_, matrix_b_vec_, matrix_w_vec, matrix_state_,
                reference, control_ref);
  std::vector<double> predicted_state_flat(states * mpc_solver_data_.prediction_horizon(), 0.0);
  std::vector<double> control_cmd_flat(controls * mpc_solver_data_.prediction_horizon(), 0.0);
  bool status = solver.Solve(&predicted_state_flat, &control_cmd_flat);

  EXPECT_TRUE(status);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
