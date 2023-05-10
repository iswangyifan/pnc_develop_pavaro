
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_CURVE_MATH_H_
#define COMMON_MATH_CURVE_MATH_H_

#include "common/math/vec2d.h"

namespace deepway {
namespace pnc {

class CurveMath {
 public:
  CurveMath() = delete;
  // x(t) y(t)
  /**
   * @brief Compute the curvature (kappa) given curve X = (x(t), y(t))
   *        which t is an arbitrary parameter.
   * @param dx dx / dt
   * @param d2x d(dx) / dt
   * @param dy dy / dt
   * @param d2y d(dy) / dt
   * @return the curvature
   */
  static double ComputeCurvature(const double dx, const double d2x,
                                 const double dy, const double d2y);

  /**
   * @brief Compute the curvature change rate w.r.t. curve length (dkappa) given
   * curve X = (x(t), y(t))
   *        which t is an arbitrary parameter.
   * @param dx dx / dt
   * @param d2x d(dx) / dt
   * @param dy dy / dt
   * @param d2y d(dy) / dt
   * @param d3x d(d2x) / dt
   * @param d3y d(d2y) / dt
   * @return the curvature change rate
   */
  static double ComputeCurvatureDerivative(const double dx, const double d2x,
                                           const double d3x, const double dy,
                                           const double d2y, const double d3y);

  // y(x)
  static double ComputeCurvature(const double dy, const double d2y);

  static double ComputeCurvatureDerivative(const double dy, const double d2y,
                                           const double d3y);

  // Use discerete point calculate curvature
  static double ComputeDiscretePointCurvature(const Vec2d p1, const Vec2d p2,
                                              const Vec2d p3);
  static double ComputeDiscretePointCurvatureDirection(const Vec2d p1,
                                                       const Vec2d p2,
                                                       const Vec2d p3);
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_CURVE_MATH_H_