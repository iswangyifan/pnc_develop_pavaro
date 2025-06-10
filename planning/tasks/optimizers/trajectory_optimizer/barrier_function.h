/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_BARRIER_FUNCTION_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_BARRIER_FUNCTION_H_

#include <Eigen/Eigen>
#include <cmath>

#include "common/math/math_utils.h"
#include "common/math/vec2d.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

template<int N>
class BarrierFunction {
 public:
  BarrierFunction() = default;

  void SetParam(const BarrierFunctionConfig& config) {
    param_ = config.param();
    reciprocal_param_ = 1.0 / (param_ + pnc::kMathEpsilon);
    epsilon_ = config.epsilon();
  }

  double Value(const double x) {
    if (x < -epsilon_) {
      return 0.0;
    }
    if (x < -epsilon_) {
      return -reciprocal_param_ * std::log(-x);
    } else {
      return 0.5 * reciprocal_param_ * (std::pow((-x - 2.0 * epsilon_) / epsilon_, 2.0) - 1) 
                 - reciprocal_param_ * std::log(epsilon_);
    }
  }

  Eigen::Matrix<double, N, 1> Jacbian(
      const double x, const Eigen::Matrix<double, N, 1>& dx) {
    if (x < -epsilon_) {
      return -reciprocal_param_ / x * dx;
    } else {
      return reciprocal_param_ * (x + 2.0 * epsilon_) / epsilon_ / epsilon_ * dx;
    }
  }
  
  Eigen::Matrix<double, N, N>
  Hessian(
      const double x, 
      const Eigen::Matrix<double, N, 1>& dx, 
      const Eigen::Matrix<double, N, N>& ddx = Eigen::MatrixXd::Zero(N, N)) {
    if (x < -epsilon_) {
      return reciprocal_param_ / x / x * dx * dx.transpose() - reciprocal_param_ / x * ddx;
    } else {
      return reciprocal_param_ * (x + 2.0 * epsilon_) / epsilon_ / epsilon_ * dx * dx.transpose();
    }
  }

 private:
  double param_ = 5.0;
  double reciprocal_param_ = 0.2;
  double epsilon_ = 0.01;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_BARRIER_FUNCTION_H_