#include "pnc_map/discrete_points_math.h"

#include <cmath>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "support/a_map_geometry.h"

namespace deepway {
namespace planning {
namespace test {

class DiscretePointsMathTest : public ::testing::Test {
 protected:
  static bool AllFinite(const std::vector<pnc::PathPoint>& points) {
    for (const auto& pt : points) {
      if (!std::isfinite(pt.theta()) || !std::isfinite(pt.kappa()) ||
          !std::isfinite(pt.dkappa()) || !std::isfinite(pt.s())) {
        return false;
      }
    }
    return true;
  }
};

TEST_F(DiscretePointsMathTest, StraightLine_HeadingAndKappaNearZero) {
  std::vector<pnc::PathPoint> path;
  ASSERT_TRUE(DiscretePointsMath::ComputePathProfile(
      MapGeometry::StraightXy(11, 1.0), &path));
  ASSERT_EQ(path.size(), 11u);
  EXPECT_TRUE(AllFinite(path));
  for (const auto& pt : path) {
    EXPECT_NEAR(pt.theta(), 0.0, 1e-6);
    EXPECT_NEAR(pt.kappa(), 0.0, 1e-6);
  }
  EXPECT_NEAR(path.front().s(), 0.0, 1e-9);
  EXPECT_NEAR(path.back().s(), 10.0, 1e-6);
}

TEST_F(DiscretePointsMathTest, QuarterCircle_KappaSignMatchesTurn) {
  std::vector<pnc::PathPoint> left;
  std::vector<pnc::PathPoint> right;
  ASSERT_TRUE(DiscretePointsMath::ComputePathProfile(
      MapGeometry::QuarterCircle(20.0, 17, true), &left));
  ASSERT_TRUE(DiscretePointsMath::ComputePathProfile(
      MapGeometry::QuarterCircle(20.0, 17, false), &right));
  // End samples are one-sided differences; the middle of the arc is the turn.
  const auto& left_mid = left[left.size() / 2];
  const auto& right_mid = right[right.size() / 2];
  EXPECT_GT(left_mid.kappa(), 0.0);
  EXPECT_LT(right_mid.kappa(), 0.0);
  EXPECT_NEAR(std::fabs(left_mid.kappa()), 1.0 / 20.0, 5e-3);
  EXPECT_NEAR(std::fabs(right_mid.kappa()), 1.0 / 20.0, 5e-3);
}

TEST_F(DiscretePointsMathTest, LeftKink_KappaAtCornerIsPositive) {
  std::vector<pnc::PathPoint> path;
  ASSERT_TRUE(DiscretePointsMath::ComputePathProfile(
      MapGeometry::Kink(10.0, 5, 1.0), &path));
  // The sample on the corner changes heading from 0 toward +pi/2.
  EXPECT_GT(path[5].kappa(), 0.0);
}

TEST_F(DiscretePointsMathTest, TooFewPointsOrNull_ReturnsFalse) {
  std::vector<pnc::PathPoint> path;
  EXPECT_FALSE(DiscretePointsMath::ComputePathProfile({}, &path));
  EXPECT_FALSE(DiscretePointsMath::ComputePathProfile({{0.0, 0.0}}, &path));
  EXPECT_FALSE(
      DiscretePointsMath::ComputePathProfile(MapGeometry::StraightXy(4, 1.0),
                                              nullptr));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
