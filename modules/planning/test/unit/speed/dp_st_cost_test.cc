#include "tasks/deciders/speed_decider/dp_st_cost.h"

#include <cmath>
#include <limits>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "support/c_speed_helper.h"

namespace deepway {
namespace planning {
namespace test {

class DpStCostTest : public ::testing::Test {
 protected:
  static constexpr double kUnitT = 1.0;
  static constexpr double kTotalT = 8.0;
  static constexpr double kTotalS = 100.0;

  void SetUp() override { init_point_.set_v(5.0); }

  // Adds a non-virtual obstacle with the given st boundary.
  Obstacle* AddObstacle(const std::string& id, int perception_id,
                        double speed, const STBoundary& boundary,
                        double heading = 0.0) {
    Obstacle obstacle = CSpeedHelper::MakeObstacle(id, perception_id, 50.0, 0.0,
                                                   speed, heading);
    obstacle.set_st_boundary(boundary);
    return obstacles_.Add(id, obstacle);
  }

  DpStCost MakeCost() {
    return DpStCost(kUnitT, kTotalT, kTotalS, obstacles_, init_point_);
  }

  static StGraphPoint Point(uint32_t t_index, double s, double t) {
    StGraphPoint point;
    point.Init(t_index, 0, STPoint(s, t));
    return point;
  }

  IndexedObstacles obstacles_;
  pnc::TrajectoryPoint init_point_;
};

TEST_F(DpStCostTest, ObstacleCostIsInfInsideBoundary) {
  AddObstacle("a", 1, 0.0, CSpeedHelper::MakeBlock(0.0, 8.0, 20.0, 24.0, "a"));
  DpStCost cost = MakeCost();
  EXPECT_TRUE(std::isinf(cost.GetObstacleCost(Point(2, 22.0, 2.0))));
}

TEST_F(DpStCostTest, ObstacleCostZeroOutsideBoundaryTimeRange) {
  AddObstacle("a", 1, 0.0, CSpeedHelper::MakeBlock(2.0, 6.0, 20.0, 24.0, "a"));
  DpStCost cost = MakeCost();
  EXPECT_DOUBLE_EQ(cost.GetObstacleCost(Point(1, 22.0, 1.0)), 0.0);
  EXPECT_DOUBLE_EQ(cost.GetObstacleCost(Point(7, 22.0, 7.0)), 0.0);
}

TEST_F(DpStCostTest, ObstacleCostZeroWhenFarBehindObstacle) {
  AddObstacle("a", 1, 0.0, CSpeedHelper::MakeBlock(0.0, 8.0, 40.0, 44.0, "a"));
  DpStCost cost = MakeCost();
  // Safe distance is far smaller than the 35 m gap.
  EXPECT_DOUBLE_EQ(cost.GetObstacleCost(Point(2, 5.0, 2.0)), 0.0);
}

TEST_F(DpStCostTest, ObstacleCostPenalisesTooCloseFollow) {
  AddObstacle("a", 1, 0.0, CSpeedHelper::MakeBlock(0.0, 8.0, 20.0, 24.0, "a"));
  DpStCost cost = MakeCost();
  const double near = cost.GetObstacleCost(Point(2, 17.0, 2.0));
  const double nearer = cost.GetObstacleCost(Point(2, 19.0, 2.0));
  EXPECT_GT(near, 0.0);
  EXPECT_GT(nearer, near);
}

TEST_F(DpStCostTest, ObstacleCostIgnoresFollowGapWhenObstacleFaster) {
  // Obstacle (10 m/s) is faster than ego (5 m/s): no follow penalty.
  AddObstacle("a", 1, 10.0, CSpeedHelper::MakeBlock(0.0, 8.0, 20.0, 24.0, "a"));
  DpStCost cost = MakeCost();
  EXPECT_DOUBLE_EQ(cost.GetObstacleCost(Point(2, 19.0, 2.0)), 0.0);
}

TEST_F(DpStCostTest, ObstacleCostPenalisesTooCloseOvertake) {
  AddObstacle("a", 1, 0.0, CSpeedHelper::MakeBlock(0.0, 8.0, 20.0, 24.0, "a"));
  DpStCost cost = MakeCost();
  EXPECT_GT(cost.GetObstacleCost(Point(2, 26.0, 2.0)), 0.0);
  // Far ahead of the obstacle (beyond the overtake distance) is free.
  EXPECT_DOUBLE_EQ(cost.GetObstacleCost(Point(2, 60.0, 2.0)), 0.0);
}

TEST_F(DpStCostTest, ObstacleCostSkipsBoundaryBeyondDecisionHorizon) {
  const double far = FLAGS_speed_lon_decision_horizon + 10.0;
  AddObstacle("a", 1, 0.0,
              CSpeedHelper::MakeBlock(0.0, 8.0, far, far + 4.0, "a"));
  DpStCost cost = MakeCost();
  EXPECT_DOUBLE_EQ(cost.GetObstacleCost(Point(2, far - 1.0, 2.0)), 0.0);
}

TEST_F(DpStCostTest, ObstacleCostCachesBoundaryRange) {
  AddObstacle("a", 1, 0.0, CSpeedHelper::MakeBlock(0.0, 8.0, 20.0, 24.0, "a"));
  DpStCost cost = MakeCost();
  const double first = cost.GetObstacleCost(Point(2, 17.0, 2.0));
  const double second = cost.GetObstacleCost(Point(2, 17.0, 2.0));
  EXPECT_DOUBLE_EQ(first, second);
}

TEST_F(DpStCostTest, VirtualObstacleRejectsFastEndOfHorizon) {
  // Negative perception id marks a virtual obstacle.
  AddObstacle("v", -5, 0.0,
              CSpeedHelper::MakeBlock(0.0, 8.0, 30.0, 34.0, "v"));
  DpStCost cost = MakeCost();
  StGraphPoint end = Point(8, 20.0, FLAGS_trajectory_time_length);
  // Still moving at 5 m/s (init speed) at the end of the horizon -> rejected.
  EXPECT_TRUE(std::isinf(cost.GetObstacleCost(end)));
  // A point before the horizon end is not rejected by that rule.
  EXPECT_FALSE(std::isinf(cost.GetObstacleCost(Point(2, 5.0, 2.0))));
}

TEST_F(DpStCostTest, SpeedCostRejectsNegativeSpeed) {
  DpStCost cost = MakeCost();
  EXPECT_TRUE(std::isinf(
      cost.GetSpeedCost(STPoint(10.0, 0.0), STPoint(9.0, 1.0), 10.0, 10.0)));
}

TEST_F(DpStCostTest, SpeedCostRejectsExceedingLimitWhenStartedBelow) {
  DpStCost cost = MakeCost();  // init v = 5 < limit 8
  EXPECT_TRUE(std::isinf(
      cost.GetSpeedCost(STPoint(0.0, 0.0), STPoint(12.0, 1.0), 8.0, 8.0)));
}

TEST_F(DpStCostTest, SpeedCostFiniteWhenAlreadyAboveLimit) {
  init_point_.set_v(12.0);
  DpStCost cost = MakeCost();
  const double c =
      cost.GetSpeedCost(STPoint(0.0, 0.0), STPoint(12.0, 1.0), 8.0, 8.0);
  EXPECT_FALSE(std::isinf(c));
  EXPECT_GT(c, 0.0);
}

TEST_F(DpStCostTest, SpeedCostMinimalAtCruiseSpeed) {
  DpStCost cost = MakeCost();
  const double at = cost.GetSpeedCost(STPoint(0.0, 0.0), STPoint(8.0, 1.0), 8.0, 8.0);
  const double slow = cost.GetSpeedCost(STPoint(0.0, 0.0), STPoint(4.0, 1.0), 8.0, 8.0);
  EXPECT_NEAR(at, 0.0, 1e-9);
  EXPECT_GT(slow, at);
}

TEST_F(DpStCostTest, SpeedCostPenalisesStandingInKeepClearZone) {
  AddObstacle("kc", 2, 0.0,
              CSpeedHelper::MakeBlock(0.0, 8.0, 30.0, 40.0, "kc",
                                      STBoundary::BoundaryType::KEEP_CLEAR));
  DpStCost cost = MakeCost();
  const double inside =
      cost.GetSpeedCost(STPoint(34.9, 0.0), STPoint(35.0, 1.0), 8.0, 8.0);
  const double outside =
      cost.GetSpeedCost(STPoint(14.9, 0.0), STPoint(15.0, 1.0), 8.0, 8.0);
  EXPECT_GT(inside, outside);
}

TEST_F(DpStCostTest, KeepClearRangesAreMerged) {
  AddObstacle("k1", 2, 0.0,
              CSpeedHelper::MakeBlock(0.0, 8.0, 30.0, 40.0, "k1",
                                      STBoundary::BoundaryType::KEEP_CLEAR));
  AddObstacle("k2", 3, 0.0,
              CSpeedHelper::MakeBlock(0.0, 8.0, 35.0, 50.0, "k2",
                                      STBoundary::BoundaryType::KEEP_CLEAR));
  DpStCost cost = MakeCost();
  // Both zones count; point at 45 is only inside the second one.
  const double in_second =
      cost.GetSpeedCost(STPoint(44.9, 0.0), STPoint(45.0, 1.0), 8.0, 8.0);
  const double outside =
      cost.GetSpeedCost(STPoint(54.9, 0.0), STPoint(55.0, 1.0), 8.0, 8.0);
  EXPECT_GT(in_second, outside);
}

TEST_F(DpStCostTest, AccelCostZeroForConstantSpeedAndGrowsWithMagnitude) {
  DpStCost cost = MakeCost();
  const STPoint p0(0.0, 0.0), p1(5.0, 1.0), p2(10.0, 2.0);
  EXPECT_NEAR(cost.GetAccelCostByThreePoints(p0, p1, p2), 0.0, 1e-9);
  const double mild = cost.GetAccelCostByThreePoints(p0, STPoint(5.0, 1.0), STPoint(11.0, 2.0));
  const double hard = cost.GetAccelCostByThreePoints(p0, STPoint(5.0, 1.0), STPoint(13.0, 2.0));
  EXPECT_GT(mild, 0.0);
  EXPECT_GT(hard, mild);
}

TEST_F(DpStCostTest, AccelCostIsCachedAndSymmetricInitialCase) {
  DpStCost cost = MakeCost();
  const STPoint p0(0.0, 0.0), p1(5.0, 1.0), p2(11.0, 2.0);
  const double a = cost.GetAccelCostByThreePoints(p0, p1, p2);
  const double b = cost.GetAccelCostByThreePoints(p0, p1, p2);
  EXPECT_DOUBLE_EQ(a, b);
}

TEST_F(DpStCostTest, AccelCostRejectsImpossibleAcceleration) {
  DpStCost cost = MakeCost();
  // 40 m/s^2 is outside the lookup table.
  EXPECT_TRUE(std::isinf(cost.GetAccelCostByThreePoints(
      STPoint(0.0, 0.0), STPoint(0.0, 1.0), STPoint(40.0, 2.0))));
}

TEST_F(DpStCostTest, AccelCostByTwoPointsUsesInitialSpeed) {
  DpStCost cost = MakeCost();
  // Speed after the step equals the pre speed -> no acceleration.
  EXPECT_NEAR(cost.GetAccelCostByTwoPoints(5.0, STPoint(0.0, 0.0), STPoint(5.0, 1.0)), 0.0, 1e-9);
  EXPECT_GT(cost.GetAccelCostByTwoPoints(5.0, STPoint(0.0, 0.0), STPoint(7.0, 1.0)), 0.0);
}

TEST_F(DpStCostTest, JerkCostZeroForConstantAccelerationAndPositiveOtherwise) {
  DpStCost cost = MakeCost();
  // s = 0.5 * a * t^2 with a = 2 -> zero jerk.
  const STPoint p0(0.0, 0.0), p1(1.0, 1.0), p2(4.0, 2.0), p3(9.0, 3.0);
  EXPECT_NEAR(cost.GetJerkCostByFourPoints(p0, p1, p2, p3), 0.0, 1e-9);
  const STPoint q3(12.0, 3.0);
  EXPECT_GT(cost.GetJerkCostByFourPoints(p0, p1, p2, q3), 0.0);
  EXPECT_GT(cost.GetJerkCostByFourPoints(p0, p1, p2, STPoint(6.0, 3.0)), 0.0);
}

TEST_F(DpStCostTest, JerkCostRejectsImpossibleJerk) {
  DpStCost cost = MakeCost();
  EXPECT_TRUE(std::isinf(cost.GetJerkCostByFourPoints(
      STPoint(0.0, 0.0), STPoint(0.0, 1.0), STPoint(0.0, 2.0), STPoint(100.0, 3.0))));
}

TEST_F(DpStCostTest, JerkCostByTwoAndThreePointsMatchDefinition) {
  DpStCost cost = MakeCost();
  // Two points: speed 5, accel 0, jerk 0 for steady motion.
  EXPECT_NEAR(cost.GetJerkCostByTwoPoints(5.0, 0.0, STPoint(0.0, 0.0), STPoint(5.0, 1.0)), 0.0, 1e-9);
  EXPECT_GT(cost.GetJerkCostByTwoPoints(5.0, 0.0, STPoint(0.0, 0.0), STPoint(8.0, 1.0)), 0.0);
  // Three points: steady motion from first_speed = 5 has zero jerk.
  EXPECT_NEAR(cost.GetJerkCostByThreePoints(5.0, STPoint(0.0, 0.0), STPoint(5.0, 1.0), STPoint(10.0, 2.0)), 0.0, 1e-9);
  EXPECT_GT(cost.GetJerkCostByThreePoints(5.0, STPoint(0.0, 0.0), STPoint(5.0, 1.0), STPoint(12.0, 2.0)), 0.0);
}

TEST_F(DpStCostTest, ReferenceAndSpatialCostsAreNonNegative) {
  DpStCost cost = MakeCost();
  EXPECT_GE(cost.GetReferenceCost(STPoint(10.0, 1.0), STPoint(12.0, 1.0)), 0.0);
  EXPECT_GE(cost.GetSpatialPotentialCost(Point(1, 10.0, 1.0)), 0.0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
