/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_curve_suppress.h"

#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

std::vector<WorldModelTrajectoryPoint> MakeHeadingPath(double first,
                                                     double second) {
  std::vector<WorldModelTrajectoryPoint> path(2);
  path[0].theta = first;
  path[1].theta = second;
  path[1].x = 1.0;
  path[1].relative_time = 0.1;
  for (auto& point : path) {
    point.kappa = std::numeric_limits<double>::quiet_NaN();
  }
  return path;
}

TEST(PlanningCurveSuppressTest, WrapsHeadingAcrossPi) {
  const auto path = MakeHeadingPath(M_PI - 0.01, -M_PI + 0.01);
  double kappa = 0.0;
  ASSERT_TRUE(ResolveSwayPeakPathKappa(&path, nullptr, 1.0, &kappa));
  EXPECT_NEAR(kappa, 0.02, 1e-12);
}

TEST(PlanningCurveSuppressTest, HandlesLargeHeadingAndDifferenceOverflow) {
  const double maximum = std::numeric_limits<double>::max();
  for (const auto& path : {MakeHeadingPath(0.0, 1e20),
                           MakeHeadingPath(-maximum, maximum)}) {
    double kappa = 0.0;
    ASSERT_TRUE(ResolveSwayPeakPathKappa(&path, nullptr, 1.0, &kappa));
    EXPECT_TRUE(std::isfinite(kappa));
    EXPECT_LE(std::fabs(kappa), M_PI);
  }
}

TEST(PlanningCurveSuppressTest, RejectsNonFiniteHeadings) {
  const auto path = MakeHeadingPath(
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity());
  double kappa = 1.0;
  EXPECT_FALSE(ResolveSwayPeakPathKappa(&path, nullptr, 1.0, &kappa));
  EXPECT_DOUBLE_EQ(kappa, 0.0);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
