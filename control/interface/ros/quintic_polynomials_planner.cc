/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/interface/ros/quintic_polynomials_planner.h"

#include <algorithm>
#include <vector>

#include "common/logger/logger.h"
#include "math.h"

namespace deepway {
namespace control {

QuinticPolynomials::QuinticPolynomials(const double xs, const double vxs,
                                       const double axs, const double xe,
                                       const double vxe, const double axe,
                                       const double time)
    : a0_(xs), a1_(vxs), a2_(axs / 2.0) {
  Eigen::MatrixXd matrix_a = Eigen::MatrixXd::Zero(3, 3);

  matrix_a(0, 0) = std::pow(time, 3);
  matrix_a(0, 1) = std::pow(time, 4);
  matrix_a(0, 2) = std::pow(time, 5);

  matrix_a(1, 0) = 3.0 * std::pow(time, 2);
  matrix_a(1, 1) = 4.0 * std::pow(time, 3);
  matrix_a(1, 2) = 5.0 * std::pow(time, 4);

  matrix_a(2, 0) = 6.0 * time;
  matrix_a(2, 1) = 12.0 * std::pow(time, 2);
  matrix_a(2, 2) = 20.0 * std::pow(time, 3);

  Eigen::VectorXd vec_b = Eigen::VectorXd ::Zero(3, 1);

  vec_b(0) = xe - a0_ - a1_ * time - a2_ * std::pow(time, 2);
  vec_b(1) = vxe - a1_ - 2 * a2_ * time;
  vec_b(2) = axe - 2 * a2_;

  Eigen::VectorXd vec_x = Eigen::VectorXd ::Zero(3, 1);

  // Eigen::VectorXd vec_test = Eigen::VectorXd ::Zero(3, 1);
  // vec_test = matrix_a.llt().solve(vec_b);
  // vec_test = matrix_a.colPivHouseholderQr().solve(vec_b);
  // AINFO << "test_a3: " << vec_test(0);
  // AINFO << "test_a4: " << vec_test(1);
  // AINFO << "test_a5: " << vec_test(2);

  vec_x = matrix_a.inverse() * vec_b;

  a3_ = vec_x(0);
  a4_ = vec_x(1);
  a5_ = vec_x(2);

  // AINFO << "a0: " << a0_;
  // AINFO << "a1: " << a1_;
  // AINFO << "a2: " << a2_;
  // AINFO << "a3: " << a3_;
  // AINFO << "a4: " << a4_;
  // AINFO << "a5: " << a5_;
}

const double QuinticPolynomials::CalculatePoint(const double t) {
  return a0_ + a1_ * t + a2_ * std::pow(t, 2) + a3_ * std::pow(t, 3) +
         a4_ * std::pow(t, 4) + a5_ * std::pow(t, 5);
}

const double QuinticPolynomials::CalculateFirstDerivative(const double t) {
  return a1_ + 2 * a2_ * t + 3 * a3_ * std::pow(t, 2) +
         4 * a4_ * std::pow(t, 3) + 5 * a5_ * std::pow(t, 4);
}
const double QuinticPolynomials::CalculateSecondDerivative(const double t) {
  return 2 * a2_ + 6 * a3_ * t + 12 * a4_ * std::pow(t, 2) +
         20 * a5_ * std::pow(t, 3);
}
const double QuinticPolynomials::CalculateThirdDerivative(const double t) {
  return 6 * a3_ + 24 * a4_ * t + 60 * a5_ * std::pow(t, 2);
}

QuinticPolynomials::~QuinticPolynomials() {}

}  // namespace control
}  // namespace deepway