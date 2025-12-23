/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_LINEAR_INTERPOLATION_H_
#define COMMON_MATH_LINEAR_INTERPOLATION_H_

#include <cmath>

#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "pnc_point.pb.h"

namespace deepway {
namespace pnc {
template <typename T>
T lerp(const T& x0, const double t0, const T& x1, const double t1,
       const double t) {
  if (std::fabs(t1 - t0) <= kMathEpsilon) {
    AERROR << "input time difference is too small";
    return x0;
  }
  const double r = (t - t0) / (t1 - t0);
  const T x = x0 + r * (x1 - x0);
  return x;
}

template <typename T>
T lerp(const T& x0, const T& x1, const double t) {
  if (std::fabs(t) <= kMathEpsilon) {
    AERROR << "input time difference is too small";
    return x0;
  }
  const T x = x0 + t * (x1 - x0);
  return x;
}

double AngleSlerp(const double a0, const double t0, const double a1,
                  const double t1, const double t);

double AngleSlerp(const double a0, const double a1, const double t);

SLPoint Interpolate(const SLPoint& p0, const SLPoint& p1, const double w);

PathPoint InterpolateByRatio(const PathPoint& p0, const PathPoint& p1,
                             const double r);

PathPoint Interpolate(const PathPoint& p0, const PathPoint& p1, const double s);

SpeedPoint Interpolate(const SpeedPoint& p0, const SpeedPoint& p1, const double t);

TrajectoryPoint Interpolate(const TrajectoryPoint& p0,
                            const TrajectoryPoint& p1, const double t);

std::vector<double> lerp(const std::vector<double>& base_keys,
                         const std::vector<double>& base_values,
                         const std::vector<double>& query_keys);

double lerp(const std::vector<double>& base_keys,
            const std::vector<double>& base_values, const double query_key);

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_LINEAR_INTERPOLATION_H_
