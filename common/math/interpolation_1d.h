/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_INTERPOLATION_1D_H_
#define COMMON_MATH_INTERPOLATION_1D_H_

#include <vector>
#include <map>
#include <tuple>
#include <memory>
#include <utility>
#include "eigen3/unsupported/Eigen/Splines" // poistion should before Eigen/Core
#include "Eigen/Core"

namespace deepway {
namespace pnc {

class Interpolation1D {
public:
    typedef std::vector<std::pair<double, double>> DataType;

    Interpolation1D() = default;

    // Return true if init is ok.
    bool Init(const DataType& xy);

    // Only interpolate x between [x_min, x_max]
    // For x out of range, start or end y value is returned.
    double Interpolate_x(double x) const;

private:
    // Helpers to scale X values down to [0, 1]
    double ScaledValue(double x) const;

    Eigen::RowVectorXd ScaledValues(Eigen::VectorXd const& x_vec) const;

    double x_min_ = 0.0;
    double x_max_ = 0.0;
    double y_start_ = 0.0;
    double y_end_ = 0.0;

    // Spline of one-dimensional "points."
    std::unique_ptr<Eigen::Spline<double, 1>> spline_;

};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_INTERPOLATION_1D_H_