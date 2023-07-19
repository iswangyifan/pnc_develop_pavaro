/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef CONTROL_COMMON_MPC_SOLVER_H_
#define CONTROL_COMMON_MPC_SOLVER_H_

#include <algorithm>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "Eigen/Eigen"
// #include "common/logger/logger.h"
#include "mpc_solver_config.pb.h"
#include "osqp/osqp.h"

namespace deepway {
namespace control {

class MpcSolver {
 public:
  MpcSolver(const std::vector<Eigen::MatrixXd>& matrix_a,
            const std::vector<Eigen::MatrixXd>& matrix_b,
            const std::vector<Eigen::MatrixXd>& matrix_c,
            const Eigen::MatrixXd& matrix_q, const Eigen::MatrixXd& matrix_q_f,
            const Eigen::MatrixXd& matrix_r, const Eigen::MatrixXd& matrix_rd,
            const Eigen::VectorXd& matrix_initial_x,
            const Eigen::VectorXd& matrix_u_lower,
            const Eigen::VectorXd& matrix_u_upper,
            const Eigen::VectorXd& matrix_dot_u_lower,
            const Eigen::VectorXd& matrix_dot_u_upper,
            const std::vector<Eigen::VectorXd>& matrix_x_lower,
            const std::vector<Eigen::VectorXd>& matrix_x_upper,
            const std::vector<Eigen::VectorXd>& matrix_x_ref,
            const MpcSolverConfig& config);

  // control vector
  bool Solve(std::vector<std::vector<double>>* const predicted_state,
             std::vector<std::vector<double>>* const control_cmd);

 private:
  /* P_indices,  Vector of row indices,rowIndices the row index of the entry.
  data = row index of non-zero data by cols; the size of P_indices equals to the
  size of P_data. P_indptr,  Vector of column pointers, colPtrs the index
  corresponding to the start of a new column. the fist element is zero, data =
  the nums of non-zero data in the cols and all the before cols; the size of
  P_indices equals to (cols + 1); */
  void CalculateKernel(std::vector<c_float>* P_data,
                       std::vector<c_int>* P_indices,
                       std::vector<c_int>* P_indptr);
  void CalculateEqualityConstraint(std::vector<c_float>* A_data,
                                   std::vector<c_int>* A_indices,
                                   std::vector<c_int>* A_indptr);

  void CalculateMatrixAc(std::vector<c_float>* A_data,
                         std::vector<c_int>* A_indices,
                         std::vector<c_int>* A_indptr);

  void CalculateGradient();
  void CalculateConstraintVectors();
  OSQPSettings* MpcProblemSettings();
  OSQPData* FormulateMpcProblem();
  void OsqpCleanUpData(OSQPWorkspace* osqp_workspace, OSQPData* data,
                       OSQPSettings* settings);

  template <typename T>
  T* CopyData(const std::vector<T>& vec) {
    T* data = new T[vec.size()];
    memcpy(data, vec.data(), sizeof(T) * vec.size());
    return data;
  }

 private:
  std::vector<Eigen::MatrixXd> matrix_a_;
  std::vector<Eigen::MatrixXd> matrix_b_;
  std::vector<Eigen::MatrixXd> matrix_c_;

  Eigen::MatrixXd matrix_q_;
  Eigen::MatrixXd matrix_q_f_;
  Eigen::MatrixXd matrix_r_;
  Eigen::MatrixXd matrix_r_d_;
  Eigen::VectorXd matrix_initial_x_;
  const Eigen::VectorXd matrix_u_lower_;
  const Eigen::VectorXd matrix_u_upper_;
  const Eigen::VectorXd matrix_dot_u_lower_;
  const Eigen::VectorXd matrix_dot_u_upper_;
  const std::vector<Eigen::VectorXd> matrix_x_lower_;
  const std::vector<Eigen::VectorXd> matrix_x_upper_;
  const std::vector<Eigen::VectorXd> matrix_x_ref_;

  MpcSolverConfig config_;
  size_t prediction_horizon_;
  size_t control_horizon_;
  size_t state_dim_;
  size_t control_dim_;

  size_t state_num_;
  size_t control_num_;
  size_t total_param_num_;  // number of variables
  size_t constraint_num_;      // number of constrains

  Eigen::VectorXd gradient_;
  Eigen::VectorXd lowerBound_;
  Eigen::VectorXd upperBound_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_MPC_SOLVER_H_