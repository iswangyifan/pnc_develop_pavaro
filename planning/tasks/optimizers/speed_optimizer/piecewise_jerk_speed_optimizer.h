/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIZER_PIECEWISE_JERK_SPEED_OPTIMIZER_H_
#define PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIZER_PIECEWISE_JERK_SPEED_OPTIMIZER_H_

#include <array>
#include <vector>

#include "common/math/qp_solver/qp_solver.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class PiecewiseJerkSpeedOptimizer {
 public:
  PiecewiseJerkSpeedOptimizer(const size_t num_of_knots, const double delta_t,
                              const std::array<double, 3>& s_init);
  ~PiecewiseJerkSpeedOptimizer() = default;

  virtual bool Optimize(std::vector<double>* s, std::vector<double>* ds,
                        std::vector<double>* dds) = 0;

  void set_s_bounds(const std::vector<std::pair<double, double>>& s_bounds);

  void set_ds_bounds(const std::vector<std::pair<double, double>>& ds_bounds);

  void set_dds_bounds(const double dds_lower_bound,
                      const double dds_upper_bound);

  void set_ddds_bounds(const double ddds_lower_bound,
                       const double ddds_upper_bounds);

  void set_dds_slack_bounds(const double slack_lower_bound,
                            const double slack_upper_bound);

  void set_ddds_slack_bounds(const double slack_lower_bound,
                             const double slack_upper_bound);

  bool set_s_ref(const std::vector<double>& s_ref);

  bool set_ds_ref(const std::vector<double>& ds_ref);

  bool set_kappa_ref(const std::vector<double>& kappa_ref);

  void set_weight(const SpeedOptimizerWeights& config);

  // warm start
  void set_warm_start_val(const std::vector<double>& warm_start_val) {
    warm_start_val_ = warm_start_val;
  }
  void set_end_constraints(bool has_end_constraint, double end_s, double end_v);
  void set_objective_value(double objectove_value) {
    objectove_value_ = objectove_value;
  }
  const double objective_value() const {
    return objectove_value_;
  }

  const double time_consumed() const {
    return time_consumed_;
  }
  inline const double weight_dds() const { return weight_dds_; }
  inline const double weight_ddds() const { return weight_ddds_; }
  inline const double weight_a_c() const { return weight_a_c_; }
  inline const double weight_s_ref() const { return weight_s_ref_; }
  inline const double weight_ds_ref() const { return weight_ds_ref_; }
  inline const double weight_dds_slack() const { return weight_dds_slack_; }
  inline const double weight_ddds_slack() const { return weight_ddds_slack_; }

  void set_terminal_constraints_flag(bool flag) {
    terminal_constraints_flag_ = flag;
  }

 protected:
  int num_of_knots_;
  double delta_t_;
  std::array<double, 3> s_init_;
  std::array<double, 4> scale_factor_ = {{1.0, 5.0, 6.5, 60.0}};  // s v a jerk

  double weight_dds_;
  double weight_ddds_;
  double weight_a_c_;
  double weight_s_ref_;
  double weight_ds_ref_;
  double weight_dds_slack_;
  double weight_ddds_slack_;

  std::vector<double> warm_start_val_;  // 6*n-1

  // ref
  std::vector<double> s_ref_;      // n
  std::vector<double> ds_ref_;     // n
  std::vector<double> kappa_ref_;  // n

  // bound
  std::vector<std::pair<double, double>> s_bounds_;           // n
  std::vector<std::pair<double, double>> ds_bounds_;          // n
  std::vector<std::pair<double, double>> dds_bounds_;         // n
  std::vector<std::pair<double, double>> ddds_bounds_;        // n-1
  std::vector<std::pair<double, double>> slack_dds_bounds_;   // n
  std::vector<std::pair<double, double>> slack_ddds_bounds_;  // n-1
  double end_s_;
  double end_v_;
  bool has_end_constraint_ = false;
  bool terminal_constraints_flag_ = false;
  double objectove_value_ = 0.0;
  double time_consumed_ = 0.0;
  
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIZER_PIECEWISE_JERK_SPEED_OPTIMIZER_H_