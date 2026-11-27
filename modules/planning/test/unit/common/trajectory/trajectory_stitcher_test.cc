#include "common/trajectory_stitcher/trajectory_stitcher.h"

#include <vector>

#include "common/trajectory/discretized_trajectory.h"
#include "common/trajectory/publishable_trajectory.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class StayStoppedPlanTest : public ::testing::Test {
 protected:
  // Points 0.1 s apart with the given speeds
  static PublishableTrajectory Traj(const std::vector<double>& speeds) {
    DiscretizedTrajectory traj;
    for (size_t i = 0; i < speeds.size(); ++i) {
      pnc::TrajectoryPoint p;
      p.set_relative_time(0.1 * static_cast<double>(i));
      p.set_v(speeds[i]);
      traj.push_back(p);
    }
    return PublishableTrajectory(0.0, traj);
  }
};

TEST_F(StayStoppedPlanTest, HoldPlanStaysStopped) {
  EXPECT_TRUE(TrajectoryStitcher::IsStayStoppedPlan(Traj({0.0, 0.0, 0.05, 0.0}), 0));
}

// Plan waits a few steps then launches: keep its curvature (L4-47982)
TEST_F(StayStoppedPlanTest, PlannedLaunchIsNotStayStopped) {
  EXPECT_FALSE(TrajectoryStitcher::IsStayStoppedPlan(Traj({0.0, 0.0, 0.0, 0.2, 0.5}), 0));
}

// Speed before the stop sits in the stitched history, not ahead
TEST_F(StayStoppedPlanTest, SpeedBehindFromIndexIgnored) {
  EXPECT_TRUE(TrajectoryStitcher::IsStayStoppedPlan(Traj({1.0, 0.3, 0.0, 0.0, 0.0}), 2));
}

TEST_F(StayStoppedPlanTest, EmptyTailStaysStopped) {
  EXPECT_TRUE(TrajectoryStitcher::IsStayStoppedPlan(Traj({0.5, 0.5}), 2));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
