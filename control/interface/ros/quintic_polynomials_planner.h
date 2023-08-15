/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_INTERFACES_ROS_QUINTIC_POLYNOMIALS_PLANNER_H_
#define CONTROL_INTERFACES_ROS_QUINTIC_POLYNOMIALS_PLANNER_H_

#include "Eigen/Core"
#include "Eigen/Eigen"

namespace deepway {
namespace control {
class QuinticPolynomials {
 public:
  QuinticPolynomials(const double xs, const double vxs, const double axs,
                     const double xe, const double vxe, const double axe,
                     const double time);
  ~QuinticPolynomials();

  const double CalculatePoint(const double t);
  const double CalculateFirstDerivative(const double t);
  const double CalculateSecondDerivative(const double t);
  const double CalculateThirdDerivative(const double t);

 private:
  double a0_ = 0.0;
  double a1_ = 0.0;
  double a2_ = 0.0;
  double a3_ = 0.0;
  double a4_ = 0.0;
  double a5_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_INTERFACES_ROS_QUINTIC_POLYNOMIALS_PLANNER_H_