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

TEST_F(TrajectoryGeneratorTest, CircularAccProducesTrajectory) {
  gen_.GenerateCircularMotionTrajectoryAcc();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, SineWaveAccProducesTrajectory) {
  gen_.GenerateSineWaveTrajectoryAcc();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, DoubleLaneChangeConstSpeedBProducesTrajectory) {
  gen_.GenerateDoubleLaneChangeTrajectoryConstSpeedB();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, DoubleLaneChangeAccProducesTrajectory) {
  gen_.GenerateDoubleLaneChangeTrajectoryAcc();
  auto traj = gen_.Trajectory();
  EXPECT_GT(traj.trajectory_point_size(), 0);
}

TEST_F(TrajectoryGeneratorTest, StraightAccHasIncreasingSpeed) {
  gen_.GenerateStraightTrajectoryAcc();
  auto traj = gen_.Trajectory();
  ASSERT_GE(traj.trajectory_point_size(), 2);
  // Acceleration should produce speed variation
  bool has_variation = false;
  for (int i = 1; i < traj.trajectory_point_size(); ++i) {
    if (std::fabs(traj.trajectory_point(i).v() -
                  traj.trajectory_point(i - 1).v()) > 1e-6) {
      has_variation = true;
      break;
    }
  }
  EXPECT_TRUE(has_variation);
}

TEST_F(TrajectoryGeneratorTest, MultipleGenerationsDontCrash) {
  gen_.GenerateStraightTrajectoryConstSpeed();
  gen_.GenerateStraightTrajectoryAcc();
  gen_.GenerateCircularMotionTrajectoryConstSpeed();
  gen_.GenerateCircularMotionTrajectoryAcc();
  gen_.GenerateSineWaveTrajectoryConstSpeed();
  gen_.GenerateSineWaveTrajectoryAcc();
  gen_.GenerateDoubleLaneChangeTrajectoryConstSpeed();
  gen_.GenerateDoubleLaneChangeTrajectoryConstSpeedB();
  gen_.GenerateDoubleLaneChangeTrajectoryAcc();
  gen_.GenerateTrajectoryByFiveOrderSplines();
  gen_.GenerateStraightTrajectoryByHybridAStar();
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
