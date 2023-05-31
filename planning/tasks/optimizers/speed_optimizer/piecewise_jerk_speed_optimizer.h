/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASK_PIECEWISE_JERK_SPEED_OPTIMIZER_H_
#define PLANNING_TASK_PIECEWISE_JERK_SPEED_OPTIMIZER_H_

#include <array>
#include <vector>

#include "common/math/qp_solver/qp_solver.h"

namespace deepway {
namespace planning {

class PiecewiseJerkSpeedOptimizer : public pnc::QPSolver {
 public:
  PiecewiseJerkSpeedOptimizer(const size_t& num_of_knots, const double& delta_t,
                              const std::array<double, 3>& s_init);
  ~PiecewiseJerkSpeedOptimizer() = default;

  bool Optimize(std::vector<double>& s, std::vector<double>& ds,
                std::vector<double>& dds);

  void set_s_bounds(const std::vector<std::pair<double, double>>& s_bounds);

  void set_ds_bounds(const std::vector<std::pair<double, double>>& ds_bounds);

  void set_dds_bounds(const double& dds_lower_bound,
                      const double& dds_upper_bound);

  void set_ddds_bounds(const double& ddds_lower_bound,
                       const double& ddds_upper_bounds);

  void set_ds_stack_bounds(const double& stack_lower_bound = 0.0,
                           const double& stack_upper_bound = 1.0e10);

  void set_dds_stack_bounds(const double& stack_lower_bound = -1.0e2,
                            const double& stack_upper_bound = 1.0e2);

  void set_ddds_stack_bounds(const double& stack_lower_bound = -1.0e2,
                             const double& stack_upper_bound = 1.0e2);

  void set_s_ref(const std::vector<double>& s_ref);

  void set_ds_ref(const std::vector<double>& ds_ref);

  void set_kappa_ref(const std::vector<double>& kappa_ref);

  void set_weight_dds(const double& weight_dds) { weight_dds_ = weight_dds; }

  void set_weight_ddds(const double& weight_ddds) {
    weight_ddds_ = weight_ddds;
  }

  void set_weight_a_c(const double& weight_a_c) { weight_a_c_ = weight_a_c; }

  void set_weight_s_ref(const double& weight_s_ref) {
    weight_s_ref_ = weight_s_ref;
  }

  void set_weight_ds_ref(const double& weight_ds_ref) {
    weight_ds_ref_ = weight_ds_ref;
  }

  void set_weight_ds_stack(const double& weight_ds_stack) {
    weight_ds_stack_ = weight_ds_stack;
  }

  void set_weight_dds_stack(const double& weight_dds_stack) {
    weight_dds_stack_ = weight_dds_stack;
  }

  void set_weight_ddds_stack(const double& weight_ddds_stack) {
    weight_ddds_stack_ = weight_ddds_stack;
  }

  // warm start
  void set_start_s(const std::vector<double>& start_s) { start_s_ = start_s; }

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
  std::vector<double> get_s();

  std::vector<double> get_ds();

  std::vector<double> get_dds();

 private:
  int num_of_knots_;
  double delta_t_;
  std::array<double, 3> s_init_;
  std::array<double, 3> scale_factor_ = {{1.0, 10.0, 100.0}};

  double weight_dds_;
  double weight_ddds_;
  double weight_a_c_;
  double weight_s_ref_;
  double weight_ds_ref_;
  double weight_ds_stack_;
  double weight_dds_stack_;
  double weight_ddds_stack_;

  std::vector<double> start_s_;  // 6*n-1   //warm start

  // ref
  std::vector<double> s_ref_;      // n
  std::vector<double> ds_ref_;     // n
  std::vector<double> kappa_ref_;  // n

  // bound
  std::vector<std::pair<double, double>> s_bounds_;           // n
  std::vector<std::pair<double, double>> ds_bounds_;          // n
  std::vector<std::pair<double, double>> dds_bounds_;         // n
  std::vector<std::pair<double, double>> ddds_bounds_;        // n-1
  std::vector<std::pair<double, double>> stack_ds_bounds_;    // n
  std::vector<std::pair<double, double>> stack_dds_bounds_;   // n
  std::vector<std::pair<double, double>> stack_ddds_bounds_;  // n-1
};

}  // namespace planning
}  // namespace deepway

#endif