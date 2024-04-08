/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIZER_PIECEWISE_JERK_OSQP_
#define PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIZER_PIECEWISE_JERK_OSQP_

#include <array>
#include <vector>

#include "common/math/qp_solver/qp_solver.h"
#include "planning_task_config.pb.h"
#include "planning/tasks/optimizers/speed_optimizer/piecewise_jerk_speed_optimizer.h"

namespace deepway {
namespace planning {

class PiecewiseJerkOSQP : public pnc::QPSolver, public PiecewiseJerkSpeedOptimizer  {
 public:
  PiecewiseJerkOSQP(const size_t num_of_knots, const double delta_t,
                              const std::array<double, 3>& s_init);
  ~PiecewiseJerkOSQP() = default;

  bool Optimize(std::vector<double>* s, std::vector<double>* ds,
                std::vector<double>* dds) override;

 protected:
  void CalculateKernelAndOffset(std::vector<c_float>* P_data,
                                std::vector<c_int>* P_indices,
                                std::vector<c_int>* P_indptr,
                                std::vector<c_float>* q) override;

  void CalculateAffineConstraint(std::vector<c_float>* A_data,
                                 std::vector<c_int>* A_indices,
                                 std::vector<c_int>* A_indptr,
                                 std::vector<c_float>* lower_bounds,
                                 std::vector<c_float>* upper_bounds) override;

  void SetWarmStartX() override;


 private:
  void CalculateAffineInequalityConstraint(
      std::vector<c_float>* const lower_bounds,
      std::vector<c_float>* const upper_bounds,
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables,
      int* const constraint_index);

  void CalculateAffineEquationConstraint(
      std::vector<c_float>* const lower_bounds,
      std::vector<c_float>* const upper_bounds,
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables,
      int* const constraint_index);

  void CalculateAffineStartConstraint(
      std::vector<c_float>* const lower_bounds,
      std::vector<c_float>* const upper_bounds,
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables,
      int* const constraint_index);

  void CalculateAffineEndConstraint(
      std::vector<c_float>* const lower_bounds,
      std::vector<c_float>* const upper_bounds,
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables,
      int* const constraint_index);

  void CalculateAffineEndConstraint_Acc(
      std::vector<c_float>* const lower_bounds,
      std::vector<c_float>* const upper_bounds,
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables,
      int* const constraint_index);
  





};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIZER_PIECEWISE_JERK_OSQP_