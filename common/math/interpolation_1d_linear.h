/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_INTERPOLATION_1D_LINEAR_H_
#define COMMON_MATH_INTERPOLATION_1D_LINEAR_H_

#include <map>
#include <memory>
#include <tuple>
#include <utility>
#include <vector>

#include "eigen3/unsupported/Eigen/Splines"  // poistion should before Eigen/Core
#include "Eigen/Core"

namespace deepway {
namespace pnc {

class Interpolation1DLinear {
 public:
  typedef std::vector<std::pair<double, double>> DataType;

  Interpolation1DLinear() = default;

  bool Init(const DataType& xy);

  double Interpolate(const double x) const;

 private:

  double ScaledValue(const double x) const;
  Eigen::RowVectorXd ScaledValues(const Eigen::VectorXd& x_vec) const;

  double x_min_ = 0.0;
  double x_max_ = 0.0;
  double y_start_ = 0.0;
  double y_end_ = 0.0;

  // Spline of one-dimensional "points."
  std::unique_ptr<Eigen::Spline<double, 1>> spline_;
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_INTERPOLATION_1D_LINEAR_H_