#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "scenarios/scenario.h"
#include "support/planning_replay_runner.h"

namespace deepway {
namespace planning {
namespace test {

// Same open-loop chains as the replay timeline, run in this binary so the
// scenario objects are exercised under the production Planning::Process.
class ScnProdChainTest : public ::testing::Test {
 protected:
  struct Hit {
    int frame = 0;
    int stage = 0;
  };

  static bool BadFrame(const ADCTrajectory& traj) {
    return traj.trajectory_point_size() < 50 || traj.estop().is_estop() ||
           traj.trajectory_type() != ADCTrajectory::NORMAL;
  }

  static std::vector<Hit> Transitions(const std::vector<int>& stages) {
    std::vector<Hit> hits;
    for (int i = 0; i < static_cast<int>(stages.size()); ++i) {
      if (hits.empty() || hits.back().stage != stages[i]) {
        hits.push_back({i, stages[i]});
      }
    }
    return hits;
  }

  static void ExpectEntries(
      const std::vector<Hit>& hits,
      const std::vector<std::pair<int, pnc::StageType>>& expected) {
    size_t cursor = 0;
    for (const auto& item : expected) {
      bool found = false;
      for (; cursor < hits.size(); ++cursor) {
        if (hits[cursor].stage != static_cast<int>(item.second)) {
          continue;
        }
        EXPECT_NEAR(hits[cursor].frame, item.first, 5)
            << "stage " << static_cast<int>(item.second);
        ++cursor;
        found = true;
        break;
      }
      EXPECT_TRUE(found) << "missing stage " << static_cast<int>(item.second);
    }
  }

  // Returns the bad-frame count. Stage hits are written to `hits`.
  static int RunChain(const std::string& record, std::vector<Hit>* hits) {
    PlanningReplayRunner runner;
    if (!runner.Init(record)) {
      ADD_FAILURE() << record;
      return -1;
    }
    std::vector<int> stages;
    int bad_frames = 0;
    runner.Run([&](const PlanningReplayRunner::FrameResult& f) {
      const auto& traj = *f.trajectory;
      if (BadFrame(traj)) {
        ++bad_frames;
      }
      stages.push_back(traj.scenario_status().stage_type());
    });
    *hits = Transitions(stages);
    return bad_frames;
  }
};

TEST_F(ScnProdChainTest, L4_39150_PullOverEntries) {
  std::vector<Hit> hits;
  EXPECT_EQ(RunChain("replay/l4_39150_mrm_pullover.rec.gz", &hits), 0);
  ExpectEntries(hits, {{0, pnc::StageType::PLATOON_FOLLOW_STAGE},
                       {20, pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE},
                       {21, pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN},
                       {22, pnc::StageType::EMERGENCY_PULL_OVER_APPROACH},
                       {54, pnc::StageType::EMERGENCY_PULL_OVER_STANDBY}});
}

TEST_F(ScnProdChainTest, L4_38335_EstopEntries) {
  // Stage order only. Fallback frames are a separate disabled replay check.
  std::vector<Hit> hits;
  ASSERT_GE(RunChain("replay/l4_38335_mrm_estop.rec.gz", &hits), 0);
  ExpectEntries(hits, {{0, pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE},
                       {21, pnc::StageType::EMERGENCY_STOP_RECENTER},
                       {22, pnc::StageType::EMERGENCY_STOP_APPROACH},
                       {157, pnc::StageType::EMERGENCY_STOP_STANDBY}});
}

TEST_F(ScnProdChainTest, L4_43440_TollEntries) {
  std::vector<Hit> hits;
  EXPECT_EQ(RunChain("replay/l4_43440_toll_gate.rec.gz", &hits), 0);
  ExpectEntries(hits,
                {{1, pnc::StageType::TOLL_GATE_CREEP_STAGE},
                 {2, pnc::StageType::TOLL_GATE_STOP_STAGE},
                 {52, pnc::StageType::TOLL_GATE_CREEP_STAGE},
                 {73, pnc::StageType::TOLL_GATE_STOP_STAGE}});
}

TEST_F(ScnProdChainTest, L4_35989_TailDepartureEntries) {
  std::vector<Hit> hits;
  EXPECT_EQ(RunChain("replay/l4_35989_tail_departure.rec.gz", &hits), 0);
  ExpectEntries(hits, {{0, pnc::StageType::PLATOON_FOLLOW_STAGE},
                       {21, pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE}});
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
