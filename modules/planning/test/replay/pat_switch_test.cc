#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "stage_config.pb.h"
#include "support/planning_replay_runner.h"

namespace deepway {
namespace planning {
namespace test {

// Open-loop stage order for a pattern switch. Entry frames may slip by 5.
// Duration is not checked: open loop does not hold a stage the way the truck did.
class PatSwitchReplay : public ::testing::Test {
 protected:
  struct Mark {
    int frame;
    pnc::StageType stage;
  };

  static bool BadFrame(const ADCTrajectory& traj) {
    const auto type = traj.trajectory_type();
    return traj.estop().is_estop() || type == ADCTrajectory::PATH_FALLBACK ||
           type == ADCTrajectory::SPEED_FALLBACK ||
           type == ADCTrajectory::TRAJECTORY_FALLBACK;
  }

  static void ExpectEntries(const std::vector<int>& stages,
                            const std::vector<Mark>& expect) {
    std::vector<Mark> got;
    for (int i = 0; i < static_cast<int>(stages.size()); ++i) {
      if (i == 0 || stages[i] != stages[i - 1]) {
        got.push_back({i, static_cast<pnc::StageType>(stages[i])});
      }
    }
    ASSERT_EQ(got.size(), expect.size()) << "stage sequence length";
    for (size_t i = 0; i < expect.size(); ++i) {
      EXPECT_EQ(got[i].stage, expect[i].stage) << "step " << i;
      EXPECT_NEAR(got[i].frame, expect[i].frame, 5) << "step " << i;
    }
  }

  static void RunRecord(const std::string& file, const std::vector<Mark>& expect,
                        bool check_bad_frames = true) {
    PlanningReplayRunner runner;
    ASSERT_TRUE(runner.Init(file));
    std::vector<int> stages;
    int bad = 0;
    runner.Run([&](const PlanningReplayRunner::FrameResult& frame) {
      if (BadFrame(*frame.trajectory)) {
        ++bad;
      }
      stages.push_back(frame.trajectory->scenario_status().stage_type());
    });
    if (check_bad_frames) {
      EXPECT_EQ(bad, 0) << "estop or fallback frames";
    }
    ExpectEntries(stages, expect);
  }
};

// Tail vehicle leaves the platoon and planning switches to lane follow.
TEST_F(PatSwitchReplay, TailDepartureEntersLaneFollow) {
  RunRecord("replay/l4_35989_tail_departure.rec.gz",
            {{0, pnc::StageType::PLATOON_FOLLOW_STAGE},
             {21, pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE}});
}

// MRM pull-over: lane change, slow down, approach, then standby.
TEST_F(PatSwitchReplay, MrmPullOverStageOrder) {
  RunRecord("replay/l4_39150_mrm_pullover.rec.gz",
            {{0, pnc::StageType::PLATOON_FOLLOW_STAGE},
             {20, pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE},
             {21, pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN},
             {22, pnc::StageType::EMERGENCY_PULL_OVER_APPROACH},
             {54, pnc::StageType::EMERGENCY_PULL_OVER_STANDBY}});
}

// Pull-over lane change hands over to emergency-stop recenter, approach, standby.
TEST_F(PatSwitchReplay, MrmEstopStageOrder) {
  RunRecord("replay/l4_38335_mrm_estop.rec.gz",
            {{0, pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE},
             {21, pnc::StageType::EMERGENCY_STOP_RECENTER},
             {22, pnc::StageType::EMERGENCY_STOP_APPROACH},
             {157, pnc::StageType::EMERGENCY_STOP_STANDBY}},
            false);  // fallback frames 145-154 tracked by ScnTimeline.L4_38335_NoFallbackFrames
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
