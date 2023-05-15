
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/math/curve_math.h"

#include <cmath>

namespace deepway {
namespace pnc {

// x(t) y(t)
// kappa = (dx * d2y - dy * d2x) / [(dx * dx + dy * dy)^(3/2)]
double CurveMath::ComputeCurvature(const double dx, const double d2x,
                                   const double dy, const double d2y) {
  const double a = dx * d2y - dy * d2x;
  auto norm_square = dx * dx + dy * dy;
  auto norm = std::sqrt(norm_square);
  const double b = norm * norm_square;
  return a / b;
}

double CurveMath::ComputeCurvatureDerivative(const double dx, const double d2x,
                                             const double d3x, const double dy,
                                             const double d2y,
                                             const double d3y) {
  const double a = dx * d2y - dy * d2x;
  const double b = dx * d3y - dy * d3x;
  const double c = dx * d2x + dy * d2y;
  const double d = dx * dx + dy * dy;
  return (b * d - 3.0 * a * c) / (d * d * d);
}

// y(x)
double CurveMath::ComputeCurvature(const double dy, const double d2y) {
  double a = d2y;
  double norm_square = 1 + dy * dy;
  double norm = std::sqrt(norm_square);
  double b = norm_square * norm;
  return a / b;
}

double CurveMath::ComputeCurvatureDerivative(const double dy, const double d2y,
                                             const double d3y) {
  double a = d2y;
  double b = d3y;
  double c = dy * d2y;
  double d = 1.0 + dy * dy;
  return (b * d - 3.0 * a * c) / (d * d * d);
}

// https://mathworld.wolfram.com/SSSTheorem.html
double CurveMath::ComputeDiscretePointCurvature(const Vec2d p1, const Vec2d p2,
                                                const Vec2d p3) {
  double curvature = 0;
  double a, b, c, s, K;
  a = p1.DistanceTo(p2);
  b = p2.DistanceTo(p3);
  c = p1.DistanceTo(p3);
  s = (a + b + c) / 2;
  K = sqrt(fabs(s * (s - a) * (s - b) * (s - c)));
  if (a * b * c) {
    curvature = 4 * K / (a * b * c);
  } else {
    curvature = 0;
  }
  return curvature * ComputeDiscretePointCurvatureDirection(p1, p2, p3);
}

double CurveMath::ComputeDiscretePointCurvatureDirection(const Vec2d p1,
                                                         const Vec2d p2,
                                                         const Vec2d p3) {
  auto vec12 = p2 - p1;
  vec12.SelfRotate(M_PI_2);
  auto vec23 = p3 - p2;
  double val = vec12.InnerProd(vec23);
  if (val >= 0) {
    return 1;
  } else {
    return -1;
  }
}

}  // namespace pnc
}  // namespace deepway
