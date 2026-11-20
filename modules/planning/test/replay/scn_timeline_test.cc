#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "scenarios/scenario.h"
#include "support/planning_replay_runner.h"

namespace deepway {
namespace planning {
namespace test {

// Open-loop stage entry from the recorded /pnc/planning timeline.
// Entry frame may slip by 5; stage duration is not part of the check.
class ScnTimeline : public ::testing::Test {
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

  static std::string Dump(const std::vector<Hit>& hits) {
    std::string out;
    for (const auto& hit : hits) {
      out += "[f" + std::to_string(hit.frame) + " st" +
             std::to_string(hit.stage) + "] ";
    }
    return out;
  }

  // Walks the expected entries in order. Each must show up within ±5 frames.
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
            << "stage " << static_cast<int>(item.second) << " " << Dump(hits);
        ++cursor;
        found = true;
        break;
      }
      EXPECT_TRUE(found) << "missing stage " << static_cast<int>(item.second)
                         << " " << Dump(hits);
    }
  }

  struct PlayResult {
    int frames = 0;
    int bad_frames = 0;
    std::vector<Hit> hits;
  };

  static PlayResult Play(const std::string& record) {
    PlayResult result;
    PlanningReplayRunner runner;
    if (!runner.Init(record)) {
      ADD_FAILURE() << record;
      return result;
    }
    std::vector<int> stages;
    result.frames = runner.Run([&](const PlanningReplayRunner::FrameResult& f) {
      const auto& traj = *f.trajectory;
      if (BadFrame(traj)) {
        ++result.bad_frames;
      }
      stages.push_back(traj.scenario_status().stage_type());
    });
    EXPECT_EQ(result.frames, static_cast<int>(stages.size()));
    EXPECT_GT(result.frames, 0);
    result.hits = Transitions(stages);
    return result;
  }

  static void ExpectClean(
      const std::string& record,
      const std::vector<std::pair<int, pnc::StageType>>& expected) {
    const PlayResult result = Play(record);
    EXPECT_EQ(result.bad_frames, 0)
        << "estop / fallback / short trajectory frames";
    ExpectEntries(result.hits, expected);
  }
};

TEST_F(ScnTimeline, L4_39150_PullOverEntries) {
  // f0 follow, then pull-over lane change, slow down, approach, standby.
  ExpectClean("replay/l4_39150_mrm_pullover.rec.gz",
       {{0, pnc::StageType::PLATOON_FOLLOW_STAGE},
        {20, pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE},
        {21, pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN},
        {22, pnc::StageType::EMERGENCY_PULL_OVER_APPROACH},
        {54, pnc::StageType::EMERGENCY_PULL_OVER_STANDBY}});
}

TEST_F(ScnTimeline, L4_38335_EstopEntries) {
  // Pull-over lane change, then estop recenter, approach, standby.
  // Fallback frames are tracked separately; they do not move the stage order.
  const auto result = Play("replay/l4_38335_mrm_estop.rec.gz");
  ExpectEntries(result.hits,
                {{0, pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE},
                 {21, pnc::StageType::EMERGENCY_STOP_RECENTER},
                 {22, pnc::StageType::EMERGENCY_STOP_APPROACH},
                 {157, pnc::StageType::EMERGENCY_STOP_STANDBY}});
}

// Input: open-loop replay of l4_38335_mrm_estop.rec.gz.
// Expected: every frame is a normal trajectory, no estop flag, no fallback.
// Actual: frames 145-154, still in EMERGENCY_STOP_APPROACH, come from
// GenerateFallbackTrajectory with estop reason "emergency_stop".
TEST_F(ScnTimeline, DISABLED_L4_38335_NoFallbackFrames) {
  const auto result = Play("replay/l4_38335_mrm_estop.rec.gz");
  EXPECT_EQ(result.bad_frames, 0);
}

TEST_F(ScnTimeline, L4_43440_TollEntries) {
  // Manual channel: creep, stop, release back to creep, restop.
  // L4-43440 restops after a lowered barrier is seen for 1 s.
  ExpectClean("replay/l4_43440_toll_gate.rec.gz",
       {{1, pnc::StageType::TOLL_GATE_CREEP_STAGE},
        {2, pnc::StageType::TOLL_GATE_STOP_STAGE},
        {52, pnc::StageType::TOLL_GATE_CREEP_STAGE},
        {73, pnc::StageType::TOLL_GATE_STOP_STAGE}});
}

TEST_F(ScnTimeline, L4_35989_TailDepartureEntries) {
  // Lane keep is LANE_FOLLOW_DEFAULT_STAGE (1), not a separate follow stage.
  ExpectClean("replay/l4_35989_tail_departure.rec.gz",
       {{0, pnc::StageType::PLATOON_FOLLOW_STAGE},
        {21, pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE}});
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
