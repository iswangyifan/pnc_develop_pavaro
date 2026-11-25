#include "tasks/deciders/lane_borrow_decider/lane_borrow_decider.h"

#include "gtest/gtest.h"
#include "support/b_scene.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

class LaneBorrowDeciderTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scene_.Init());
    ASSERT_TRUE(
        PlanningTestEnv::DefaultTaskConfig(pnc::LANE_BORROW_DECIDER, &config_));
  }

  void Build() {
    ASSERT_TRUE(scene_.Build());
    info_ = scene_.Line("45");
    ASSERT_NE(info_, nullptr);
    decider_ = std::make_unique<LaneBorrowDecider>(config_, scene_.internal_ptr());
    pnc::SLPoint sl;
    const auto& p = info_->planning_start_point().path_point();
    info_->reference_line().XYToSL(pnc::Vec2d(p.x(), p.y()), &sl);
    ego_s_ = sl.s();
  }

  const LaneBorrowStatus& Status() {
    return scene_.internal()->planning_status().lane_borrow_status();
  }

  void RunOnce() { ASSERT_TRUE(decider_->Process(info_, scene_.frame())); }

  // Hold counter lives on the decider, so repeat on the same instance.
  void RunRepeated(int n) {
    for (int i = 0; i < n; ++i) {
      RunOnce();
    }
  }

  bool AddBox(double s, double l, int id, double speed, bool is_static,
              double length = 6.0, double width = 2.0) {
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    pnc::Vec2d xy;
    if (!info_->reference_line().SLToXY(sl, &xy)) {
      return false;
    }
    BScene::Obs obs;
    obs.id = id;
    obs.x = xy.x();
    obs.y = xy.y();
    obs.heading = info_->reference_line().GetReferencePoint(s).theta();
    obs.length = length;
    obs.width = width;
    obs.speed = speed;
    obs.is_static = is_static;
    scene_.AddObstacle(obs);
    return true;
  }

  BScene scene_;
  pnc::TaskConfig config_;
  std::unique_ptr<LaneBorrowDecider> decider_;
  std::shared_ptr<ReferenceLineInfo> info_;
  double ego_s_ = 0.0;
};

TEST_F(LaneBorrowDeciderTest, DisabledConfigClearsBorrow) {
  config_.mutable_lane_borrow_decider_config()->set_enabled(false);
  scene_.ClearObstacles();
  Build();
  RunOnce();
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
  EXPECT_EQ(Status().side_pass_direction(), LaneBorrowStatus::NONE);
}

TEST_F(LaneBorrowDeciderTest, LaneChangeForbidsBorrow) {
  scene_.ClearObstacles();
  Build();
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  RunOnce();
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
}

TEST_F(LaneBorrowDeciderTest, SpeedAboveLimitForbidsBorrow) {
  config_.mutable_lane_borrow_decider_config()->set_lane_borrow_max_speed(0.0);
  scene_.ClearObstacles();
  Build();
  RunOnce();
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
}

TEST_F(LaneBorrowDeciderTest, EmptyRoadDoesNotBorrow) {
  scene_.ClearObstacles();
  Build();
  RunRepeated(config_.lane_borrow_decider_config().hold_on_nudge_count());
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
  EXPECT_TRUE(Status().front_static_obstacle_id().empty());
}

TEST_F(LaneBorrowDeciderTest, MovingVehicleAheadDoesNotBorrow) {
  scene_.ClearObstacles();
  Build();
  // Above FLAGS_static_obstacle_speed_threshold, so it is not a nudge target.
  ASSERT_TRUE(AddBox(ego_s_ + 25.0, 1.2, 911, 5.0, false));
  Build();
  RunRepeated(config_.lane_borrow_decider_config().hold_on_nudge_count());
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
}

TEST_F(LaneBorrowDeciderTest, ObstacleBehindEgoDoesNotBorrow) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(AddBox(ego_s_ - 30.0, 1.2, 912, 0.0, true));
  Build();
  RunRepeated(config_.lane_borrow_decider_config().hold_on_nudge_count());
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
}

TEST_F(LaneBorrowDeciderTest, ObstacleAcrossCenterlineDoesNotBorrow) {
  scene_.ClearObstacles();
  Build();
  // start_l and end_l have opposite signs, so it is not a side-pass target.
  ASSERT_TRUE(AddBox(ego_s_ + 25.0, 0.0, 913, 0.0, true, 6.0, 2.4));
  Build();
  RunRepeated(config_.lane_borrow_decider_config().hold_on_nudge_count());
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
}

TEST_F(LaneBorrowDeciderTest, ObstacleBeyondForwardCheckDoesNotBorrow) {
  scene_.ClearObstacles();
  Build();
  const double min_check =
      config_.lane_borrow_decider_config().forward_check_min_distance();
  ASSERT_TRUE(AddBox(ego_s_ + min_check + 40.0, 1.5, 914, 0.0, true));
  Build();
  RunRepeated(config_.lane_borrow_decider_config().hold_on_nudge_count());
  EXPECT_FALSE(Status().is_in_lane_borrow_scenario());
}

TEST_F(LaneBorrowDeciderTest, StaticVehicleOnLeftSideBorrowsRight) {
  scene_.ClearObstacles();
  Build();
  double left_w = 1.8;
  double right_w = 1.8;
  info_->reference_line().GetLaneWidth(ego_s_ + 20.0, &left_w, &right_w);
  // Invade the lane by 0.8 m, under pass_obstacle_max_invade_to_nudge (1.5).
  const double width = 2.0;
  const double l = (left_w - 0.8) + width / 2.0;
  ASSERT_TRUE(AddBox(ego_s_ + 20.0, l, 915, 0.0, true, 6.0, width));
  Build();
  // One more than the hold count: the count starts at 0 and borrows when
  // it reaches hold_on_nudge_count.
  RunRepeated(config_.lane_borrow_decider_config().hold_on_nudge_count() + 1);
  EXPECT_TRUE(Status().is_in_lane_borrow_scenario());
  EXPECT_EQ(Status().side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
  EXPECT_FALSE(Status().front_static_obstacle_id().empty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
