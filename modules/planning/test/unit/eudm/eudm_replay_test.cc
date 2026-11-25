#include <algorithm>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "support/planning_replay_runner.h"
#include "support/trajectory_metrics.h"

namespace deepway {
namespace planning {
namespace test {

// Whole-chain replays; EUDM output is read from the published debug.
class EudmReplayTest : public ::testing::Test {
 protected:
  struct Stats {
    int frames = 0;
    int bad_frames = 0;
    double min_a0 = 1e9;
  };

  static Stats Replay(PlanningReplayRunner* runner, double from_rel, double to_rel, int max_frames = -1) {
    Stats st;
    const double t0 = runner->record().start_ns() * 1e-9;
    st.frames = runner->Run(
        [&](const PlanningReplayRunner::FrameResult& f) {
          const double t = f.t - t0;
          if (t < from_rel || t > to_rel) return;
          const auto& traj = *f.trajectory;
          if (traj.trajectory_point_size() < 50 || traj.estop().is_estop() ||
              traj.trajectory_type() != ADCTrajectory::NORMAL) {
            ++st.bad_frames;
            return;
          }
          st.min_a0 = std::min(st.min_a0, TrajectoryMetrics::MinAccel(traj, 1.0));
        },
        max_frames);
    return st;
  }
};

// L4-37376: leader changes lane right, fast rear car closes in; EUDM must keep
// producing futures (no estop / fallback) with debug print on.
TEST_F(EudmReplayTest, L4_37376_LaneChangeCancel_NoEstopWithDebugPrint) {
  PlanningReplayRunner runner;
  ASSERT_TRUE(runner.Init("replay/l4_37376_lc_cancel.rec.gz"));
  FLAGS_enable_eudm_debug_print = true;
  const Stats st = Replay(&runner, 0.0, 1e9);
  EXPECT_GT(st.frames, 200);
  EXPECT_EQ(st.bad_frames, 0);
  EXPECT_GT(st.min_a0, -1.5);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
