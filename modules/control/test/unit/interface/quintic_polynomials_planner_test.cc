/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include <cmath>
#include "interface/ros/quintic_polynomials_planner.h"

namespace deepway {
namespace control {
namespace test {

TEST(QuinticPolynomialsTest, BoundaryValuesAndDerivatives) {
  QuinticPolynomials polynomial(1.0, 2.0, 0.5, 5.0, 1.0, -0.25, 2.0);

  EXPECT_NEAR(polynomial.CalculatePoint(0.0), 1.0, 1e-6);
  EXPECT_NEAR(polynomial.CalculateFirstDerivative(0.0), 2.0, 1e-6);
  EXPECT_NEAR(polynomial.CalculateSecondDerivative(0.0), 0.5, 1e-6);

  EXPECT_NEAR(polynomial.CalculatePoint(2.0), 5.0, 1e-4);
  EXPECT_NEAR(polynomial.CalculateFirstDerivative(2.0), 1.0, 1e-4);
  EXPECT_NEAR(polynomial.CalculateSecondDerivative(2.0), -0.25, 1e-4);

  EXPECT_TRUE(std::isfinite(polynomial.CalculateThirdDerivative(1.0)));
}

TEST(QuinticPolynomialsTest, ZeroInitialAndFinalVelocity) {
  QuinticPolynomials polynomial(0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 5.0);

  EXPECT_NEAR(polynomial.CalculatePoint(5.0), 10.0, 1e-4);
  EXPECT_NEAR(polynomial.CalculateFirstDerivative(5.0), 0.0, 1e-3);
  EXPECT_NEAR(polynomial.CalculateSecondDerivative(5.0), 0.0, 1e-3);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
