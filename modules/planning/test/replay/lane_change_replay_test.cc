#include <algorithm>
#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "support/planning_replay_runner.h"
#include "support/trajectory_metrics.h"

namespace deepway {
namespace planning {
namespace test {

// L4-37376 good case: leader changes lane to the right, ego follows, a fast
// rear car closes in and ego cancels back to its lane. Record covers bag
// 40-61 s; vehicle frame, left positive.
TEST(LaneChangeReplay, L4_37376_FollowThenCancel) {
  PlanningReplayRunner runner;
  ASSERT_TRUE(runner.Init("replay/l4_37376_lc_cancel.rec.gz"));
  const double t0 = runner.record().start_ns() * 1e-9 - 40.0;

  double min_y40_follow = 1e9;  // 52-54 s
  double max_y40_cancel = -1e9;  // 54-56 s
  double min_y40_hold = 1e9;  // 56-59 s
  double min_a0 = 1e9;
  int bad_frames = 0;
  const int frames = runner.Run([&](const PlanningReplayRunner::FrameResult& f) {
    const auto& traj = *f.trajectory;
    const double t = f.t - t0;
    if (traj.trajectory_point_size() < 50 || traj.estop().is_estop() ||
        traj.trajectory_type() != ADCTrajectory::NORMAL) {
      ++bad_frames;
      return;
    }
    const double y40 = TrajectoryMetrics::LateralAtS(traj, 40.0);
    if (t >= 52.0 && t < 54.0) min_y40_follow = std::min(min_y40_follow, y40);
    if (t >= 54.0 && t < 56.0) max_y40_cancel = std::max(max_y40_cancel, y40);
    if (t >= 56.0 && t < 59.0) min_y40_hold = std::min(min_y40_hold, y40);
    min_a0 = std::min(min_a0, TrajectoryMetrics::MinAccel(traj, 1.0));
  });

  EXPECT_EQ(frames, 211);
  EXPECT_EQ(bad_frames, 0) << "estop / fallback / short trajectory frames";
  EXPECT_LT(min_y40_follow, -0.5) << "should follow the leader to the right";
  EXPECT_GT(max_y40_cancel, 0.8) << "should pull back to the original lane";
  EXPECT_GT(min_y40_hold, -1.2) << "should not restart lane change before rear car passes";
  EXPECT_GT(min_a0, -1.5) << "no hard brake in the first second";
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
