
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_AMTH_UTILS_H_
#define COMMON_MATH_AMTH_UTILS_H_

#include "pnc_point.pb.h"

// TODO(mpt): just small function, not class
namespace deepway {
namespace pnc {

constexpr double kMathEpsilon = 1e-10;

double NormalizeAngle(const double angle);

double AngleDiff(const double from, const double to);

double ToRadian(const double angle);

double CrossProd(const double x0, const double y0, const double x1,
                 const double y1);

double InnerProd(const double x0, const double y0, const double x1,
                 const double y1);

template <typename T>
double CrossProd(const T& start_point, const T& end_point_1,
                 const T& end_point_2) {
  return CrossProd(
      end_point_1.x() - start_point.x(), end_point_1.y() - start_point.y(),
      end_point_2.x() - start_point.x(), end_point_2.y() - start_point.y());
}

template <typename T>
double InnerProd(const T& start_point, const T& end_point_1,
                 const T& end_point_2) {
  return InnerProd(
      end_point_1.x() - start_point.x(), end_point_1.y() - start_point.y(),
      end_point_2.x() - start_point.x(), end_point_2.y() - start_point.y());
}

double QuaternionToHeading(const double qw, const double qx,
                           const double qy, const double qz);

double Distance(const PathPoint& pt0, const PathPoint& pt1);
double Distance(const TrajectoryPoint& pt0, const TrajectoryPoint& pt1);

} // namespace pnc
} // namespace deepway

#endif // COMMON_MATH_AMTH_UTILS_H_