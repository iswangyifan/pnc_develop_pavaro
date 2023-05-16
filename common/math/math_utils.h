
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_AMTH_UTILS_H_
#define COMMON_MATH_AMTH_UTILS_H_

#include "pnc_point.pb.h"
#include "common/math/vec2d.h"

// TODO(mpt): just small function, not class
namespace deepway {
namespace pnc {

double NormalizeAngle(const double angle);

double AngleDiff(const double from, const double to);

double ToRadian(const double angle);

double CrossProd(const double x0, const double y0, const double x1,
                 const double y1);

double InnerProd(const double x0, const double y0, const double x1,
                 const double y1);

double CrossProd(const Vec2d &start_point, const Vec2d &end_point_1,
                 const Vec2d &end_point_2);

double InnerProd(const Vec2d &start_point, const Vec2d &end_point_1,
                 const Vec2d &end_point_2);

double CrossProd(const PathPoint &start_point, const PathPoint &end_point_1,
                 const PathPoint &end_point_2);

double InnerProd(const PathPoint &start_point, const PathPoint &end_point_1,
                 const PathPoint &end_point_2);

template <typename T>
inline T Square(const T value) {
  return value * value;
}

double QuaternionToHeading(const double qw, const double qx,
                           const double qy, const double qz);

double Distance(const PathPoint& pt0, const PathPoint& pt1);
double Distance(const TrajectoryPoint& pt0, const TrajectoryPoint& pt1);
double DistanceSquare(const PathPoint& pt0, const PathPoint& pt1);

// Perpendicular point pt to pt0-pt1
bool ProjectPoint(const PathPoint& pt0, const PathPoint& pt1,
                  const double x, const double y,
                  PathPoint* project_point);

} // namespace pnc
} // namespace deepway

#endif // COMMON_MATH_AMTH_UTILS_H_
