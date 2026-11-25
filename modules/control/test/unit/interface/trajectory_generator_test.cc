/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/ros/trajectory_generator.h"

#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class TrajectoryGeneratorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    gen_.SetHeaderTime(1000.0);
  }

  TrajectoryGenerator gen_;
};

TEST_F(TrajectoryGeneratorTest, StraightConstSpeedProducesTrajectory) {
  gen_.GenerateStraightTrajectoryConstSpeed();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, StraightAccProducesTrajectory) {
  gen_.GenerateStraightTrajectoryAcc();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, CircularConstSpeedProducesTrajectory) {
  gen_.GenerateCircularMotionTrajectoryConstSpeed();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, SineWaveConstSpeedProducesTrajectory) {
  gen_.GenerateSineWaveTrajectoryConstSpeed();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, DoubleLaneChangeConstSpeedProducesTrajectory) {
  gen_.GenerateDoubleLaneChangeTrajectoryConstSpeed();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, FiveOrderSplinesProducesTrajectory) {
  gen_.GenerateTrajectoryByFiveOrderSplines();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, SetHeaderTimeUpdatesTimestamp) {
  gen_.SetHeaderTime(12345.0);
  auto traj = gen_.Trajectory();
  EXPECT_DOUBLE_EQ(traj.header().timestamp_sec(), 12345.0);
}

TEST_F(TrajectoryGeneratorTest, TrajectoryPointsHaveValidFields) {
  gen_.GenerateStraightTrajectoryConstSpeed();
  auto traj = gen_.Trajectory();
  ASSERT_GT(traj.trajectory_point_size(), 0);
  for (int i = 0; i < traj.trajectory_point_size(); ++i) {
    const auto& tp = traj.trajectory_point(i);
    EXPECT_TRUE(std::isfinite(tp.path_point().x()));
    EXPECT_TRUE(std::isfinite(tp.path_point().y()));
    EXPECT_TRUE(std::isfinite(tp.v()));
  }
}

TEST_F(TrajectoryGeneratorTest, HybridAStarProducesTrajectory) {
  gen_.GenerateStraightTrajectoryByHybridAStar();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
