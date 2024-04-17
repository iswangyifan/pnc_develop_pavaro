/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_MPC_SIMPLE_SOLVER_H_
#define CONTROL_COMMON_MPC_SIMPLE_SOLVER_H_

#include <algorithm>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "control/common/mpc_solver.h"

namespace deepway {
namespace control {

class MpcSimpleSolver : public MpcSolver {
 public:
  MpcSimpleSolver() = default;
  ~MpcSimpleSolver() = default;
  void Update(const std::vector<Eigen::MatrixXd>& matrix_a,
              const std::vector<Eigen::MatrixXd>& matrix_b,
              const std::vector<Eigen::VectorXd>& matrix_w,
              const Eigen::VectorXd& matrix_initial_x,
              const std::vector<Eigen::VectorXd>& matrix_x_ref,
              const std::vector<Eigen::VectorXd>& matrix_u_ref) override;

  void Init(const MpcSolverConfig& config, const Eigen::MatrixXd& matrix_q,
            const Eigen::MatrixXd& matrix_q_f, const Eigen::MatrixXd& matrix_r,
            const Eigen::MatrixXd& matrix_rd, const double delta_lat,
            const double delta_heading, const double delta_lon,
            const double delta_speed, const double delta_steer) override;

 private:
  void CalculateMatrixAc(const std::vector<Eigen::MatrixXd>& matrix_a,
                         const std::vector<Eigen::MatrixXd>& matrix_b,
                         std::vector<c_float>* A_data,
                         std::vector<c_int>* A_indices,
                         std::vector<c_int>* A_indptr) override;
  void CalculateConstraintVectors(const Eigen::VectorXd& matrix_initial_x,
                                  const std::vector<Eigen::VectorXd>& matrix_w,
                                  std::vector<c_float>* lower_bounds,
                                  std::vector<c_float>* upper_bounds) override;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_MPC_SIMPLE_SOLVER_H_