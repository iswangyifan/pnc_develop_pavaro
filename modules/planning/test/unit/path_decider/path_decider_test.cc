#include "tasks/deciders/path_decider/path_decider.h"

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Frame from L4-37376 at bag 42 s (planning warmed up by 2 s of replay).
class PathDeciderTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(runner_.Init("replay/l4_37376_lc_cancel.rec.gz"));
    ASSERT_EQ(runner_.Run(nullptr, 20), 20);
    ASSERT_TRUE(snapshot_.Build(runner_.feeder()->local_view()));
    ASSERT_TRUE(PlanningTestEnv::DefaultTaskConfig(pnc::PATH_DECIDER, &config_));
    lane_info_ = FindInfo(false);
    leader_info_ = FindInfo(true);
    ASSERT_NE(lane_info_, nullptr);
    ASSERT_NE(leader_info_, nullptr);
  }

  std::shared_ptr<ReferenceLineInfo> FindInfo(bool leader_line) {
    for (auto& info : snapshot_.frame()->GetReferenceLineInfos()) {
      const bool is_leader = info->reference_line().platoon_property().type ==
                             PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH;
      if (is_leader == leader_line) {
        return info;
      }
    }
    return nullptr;
  }

  // Straight frenet path along the reference line, [0, length] every 1 m.
  static void SetFrenetPath(double length, ReferenceLineInfo* info) {
    std::vector<pnc::FrenetFramePoint> points;
    for (double s = 0.0; s <= length; s += 1.0) {
      pnc::FrenetFramePoint pt;
      pt.set_s(s);
      pt.set_l(0.0);
      points.push_back(pt);
    }
    info->mutable_path_data()->set_frenet_points(points);
  }

  bool RunDecider(const std::shared_ptr<ReferenceLineInfo>& info) {
    PathDecider decider(config_, snapshot_.internal());
    return decider.Process(info, snapshot_.frame());
  }

  static bool HasStopWall(ReferenceLineInfo* info, const std::string& prefix) {
    const std::string id = prefix + info->reference_line().id();
    const Obstacle* obstacle = info->path_decision()->Find(id);
    return obstacle != nullptr && obstacle->longitudinal_decision().has_stop();
  }

  PlanningReplayRunner runner_;
  FrameSnapshot snapshot_;
  pnc::TaskConfig config_;
  std::shared_ptr<ReferenceLineInfo> lane_info_;
  std::shared_ptr<ReferenceLineInfo> leader_info_;
};

TEST_F(PathDeciderTest, ShortPathAddsPathEndStop) {
  SetFrenetPath(10.0, lane_info_.get());
  ASSERT_TRUE(RunDecider(lane_info_));
  EXPECT_TRUE(HasStopWall(lane_info_.get(), "8000000"));
}

TEST_F(PathDeciderTest, LongPathHasNoPathEndStop) {
  const double threshold = config_.path_decider_config().short_path_length_threshold();
  SetFrenetPath(threshold + 30.0, lane_info_.get());
  ASSERT_TRUE(RunDecider(lane_info_));
  EXPECT_FALSE(HasStopWall(lane_info_.get(), "8000000"));
}

TEST_F(PathDeciderTest, DisabledConfigSkipsAllDecisions) {
  config_.mutable_path_decider_config()->set_enabled(false);
  config_.mutable_path_decider_config()->set_min_reference_line_remain_length(1e5);
  SetFrenetPath(10.0, lane_info_.get());
  ASSERT_TRUE(RunDecider(lane_info_));
  EXPECT_FALSE(HasStopWall(lane_info_.get(), "8000000"));
  EXPECT_FALSE(HasStopWall(lane_info_.get(), "8200000"));
}

// Remaining length is always "too short" with a huge threshold.
TEST_F(PathDeciderTest, ShortReferenceLineAddsEndStopExceptLeaderLine) {
  config_.mutable_path_decider_config()->set_min_reference_line_remain_length(1e5);
  SetFrenetPath(60.0, lane_info_.get());
  SetFrenetPath(60.0, leader_info_.get());
  ASSERT_TRUE(RunDecider(lane_info_));
  ASSERT_TRUE(RunDecider(leader_info_));
  EXPECT_TRUE(HasStopWall(lane_info_.get(), "8200000"));
  EXPECT_FALSE(HasStopWall(leader_info_.get(), "8200000"));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
