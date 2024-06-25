/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/speed_optimizer/piecewise_jerk_speed_optimizer.h"

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

namespace {
constexpr double kMaxVariableRange = 1.0e10;
}  // namespace

PiecewiseJerkSpeedOptimizer::PiecewiseJerkSpeedOptimizer(
    const size_t num_of_knots, const double delta_t,
    const std::array<double, 3>& s_init) {
  num_of_knots_ = static_cast<int>(num_of_knots);
  delta_t_ = delta_t;
  s_init_ = s_init;
  s_bounds_.resize(num_of_knots,
                   std::make_pair(-kMaxVariableRange, kMaxVariableRange));
  ds_bounds_.resize(num_of_knots,
                    std::make_pair(-kMaxVariableRange, kMaxVariableRange));
  dds_bounds_.resize(num_of_knots,
                     std::make_pair(-kMaxVariableRange, kMaxVariableRange));
  ddds_bounds_.resize(num_of_knots - 1,
                      std::make_pair(-kMaxVariableRange, kMaxVariableRange));
  slack_dds_bounds_.resize(
      num_of_knots, std::make_pair(-kMaxVariableRange, kMaxVariableRange));
  slack_ddds_bounds_.resize(
      num_of_knots - 1, std::make_pair(-kMaxVariableRange, kMaxVariableRange));
}



void PiecewiseJerkSpeedOptimizer::set_s_bounds(
    const std::vector<std::pair<double, double>>& s_bounds) {
  s_bounds_ = s_bounds;
}

void PiecewiseJerkSpeedOptimizer::set_ds_bounds(
    const std::vector<std::pair<double, double>>& ds_bounds) {
  ds_bounds_ = ds_bounds;
}

void PiecewiseJerkSpeedOptimizer::set_dds_bounds(const double dds_lower_bound,
                                                 const double dds_upper_bound) {
  for (auto& it : dds_bounds_) {
    it.first = dds_lower_bound;
    it.second = dds_upper_bound;
  }
}

void PiecewiseJerkSpeedOptimizer::set_ddds_bounds(
    const double ddds_lower_bound, const double ddds_upper_bound) {
  for (auto& it : ddds_bounds_) {
    it.first = ddds_lower_bound;
    it.second = ddds_upper_bound;
  }
}

void PiecewiseJerkSpeedOptimizer::set_dds_slack_bounds(
    const double slack_lower_bound, const double slack_upper_bound) {
  for (auto& it : slack_dds_bounds_) {
    it.first = slack_lower_bound;
    it.second = slack_upper_bound;
  }
}

void PiecewiseJerkSpeedOptimizer::set_ddds_slack_bounds(
    const double slack_lower_bound, const double slack_upper_bound) {
  for (auto& it : slack_ddds_bounds_) {
    it.first = slack_lower_bound;
    it.second = slack_upper_bound;
  }
}

bool PiecewiseJerkSpeedOptimizer::set_s_ref(const std::vector<double>& s_ref) {
  if (s_ref.size() != num_of_knots_) {
    AERROR << "size of reference s is " << s_ref.size() << ", not equal to "
           << num_of_knots_;
    return false;
  }
  s_ref_ = s_ref;
  return true;
}

bool PiecewiseJerkSpeedOptimizer::set_ds_ref(
    const std::vector<double>& ds_ref) {
  if (ds_ref.size() != num_of_knots_) {
    AERROR << "size of reference ds is " << ds_ref.size() << ", not equal to "
           << num_of_knots_;
    return false;
  }
  ds_ref_ = ds_ref;
  return true;
}

bool PiecewiseJerkSpeedOptimizer::set_kappa_ref(
    const std::vector<double>& kappa_ref) {
  if (kappa_ref.size() != num_of_knots_) {
    AERROR << "size of reference kappa is " << kappa_ref.size()
           << ", not equal to " << num_of_knots_;
    return false;
  }
  kappa_ref_ = kappa_ref;
  return true;
}

void PiecewiseJerkSpeedOptimizer::set_weight(
    const SpeedOptimizerWeights& config) {
  weight_dds_ = config.dds();
  weight_ddds_ = config.ddds();
  weight_a_c_ = config.a_c();
  weight_s_ref_ = config.s_ref();
  weight_ds_ref_ = config.ds_ref();
  weight_dds_slack_ = config.dds_slack();
  weight_ddds_slack_ = config.ddds_slack();
}

void PiecewiseJerkSpeedOptimizer::set_end_constraints(bool has_end_constraint,
                                                    double end_s,
                                                    double end_v) {
  has_end_constraint_ = has_end_constraint;
  end_s_ = end_s;
  end_v_ = end_v;
}

}  // namespace planning
}  // namespace deepway
