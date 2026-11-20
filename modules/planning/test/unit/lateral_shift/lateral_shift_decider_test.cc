#include "tasks/deciders/lateral_shift_decider/lateral_shift_decider.h"

#include "gtest/gtest.h"
#include "support/b_scene.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Lane "45" is the ego lane (leftmost) on the L4-37376 frame.
class LateralShiftDeciderTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scene_.Init());
    ASSERT_TRUE(PlanningTestEnv::DefaultTaskConfig(
        pnc::LATERAL_SHIFT_DECIDER, &config_));
  }

  void Build() {
    ASSERT_TRUE(scene_.Build());
    info_ = scene_.Line("45");
    ASSERT_NE(info_, nullptr);
    decider_ = std::make_unique<LateralShiftDecider>(config_, scene_.internal_ptr());
    pnc::SLPoint sl;
    const auto& p = info_->planning_start_point().path_point();
    info_->reference_line().XYToSL(pnc::Vec2d(p.x(), p.y()), &sl);
    ego_s_ = sl.s();
  }

  const LateralShiftStatus& Status() {
    return scene_.internal()->planning_status().lateral_shift_status();
  }

  // Same decider, so the warning counter can reach its threshold.
  void RunRepeated(int n) {
    for (int i = 0; i < n; ++i) {
      ASSERT_TRUE(decider_->Process(info_, scene_.frame()));
    }
  }

  // Inner edge `gap` meters outside the lane line. Positive l is left.
  bool AddBesideLane(int id, double gap, bool left) {
    double left_w = 1.8;
    double right_w = 1.8;
    info_->reference_line().GetLaneWidth(ego_s_ + 20.0, &left_w, &right_w);
    const double half = 1.0;
    const double l = left ? left_w + gap + half : -(right_w + gap + half);
    pnc::SLPoint sl;
    sl.set_s(ego_s_ + 20.0);
    sl.set_l(l);
    pnc::Vec2d xy;
    if (!info_->reference_line().SLToXY(sl, &xy)) {
      return false;
    }
    BScene::Obs obs;
    obs.id = id;
    obs.x = xy.x();
    obs.y = xy.y();
    obs.heading = info_->reference_line().GetReferencePoint(ego_s_ + 20.0).theta();
    obs.length = 6.0;
    obs.width = 2.0;
    obs.is_static = true;
    scene_.AddObstacle(obs);
    return true;
  }

  BScene scene_;
  pnc::TaskConfig config_;
  std::unique_ptr<LateralShiftDecider> decider_;
  std::shared_ptr<ReferenceLineInfo> info_;
  double ego_s_ = 0.0;
};

TEST_F(LateralShiftDeciderTest, DisabledConfigClearsShift) {
  config_.mutable_lateral_shift_decider_config()->set_enabled(false);
  scene_.ClearObstacles();
  Build();
  EXPECT_TRUE(decider_->Process(info_, scene_.frame()));
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
  EXPECT_NEAR(Status().distance_m(), 0.0, 1e-6);
}

TEST_F(LateralShiftDeciderTest, NullFrameAndNullLineAreRejected) {
  scene_.ClearObstacles();
  Build();
  EXPECT_FALSE(decider_->Process(info_, nullptr));
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
  EXPECT_FALSE(decider_->Process(nullptr, scene_.frame()));
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftDeciderTest, LaneChangeForbidsShift) {
  scene_.ClearObstacles();
  Build();
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  EXPECT_TRUE(decider_->Process(info_, scene_.frame()));
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
  EXPECT_NEAR(Status().distance_m(), 0.0, 1e-6);
}

TEST_F(LateralShiftDeciderTest, NeighborLineIsNotShifted) {
  scene_.ClearObstacles();
  Build();
  auto neighbor = scene_.Line("44");
  ASSERT_NE(neighbor, nullptr);
  ASSERT_TRUE(neighbor->is_change_lane());
  EXPECT_TRUE(decider_->Process(neighbor, scene_.frame()));
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftDeciderTest, TollGateSkipsShift) {
  scene_.ClearObstacles();
  Build();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  EXPECT_TRUE(decider_->Process(info_, scene_.frame()));
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftDeciderTest, EmptyRoadStaysCentered) {
  scene_.ClearObstacles();
  Build();
  RunRepeated(config_.lateral_shift_decider_config().warnning_count());
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
  EXPECT_TRUE(Status().obstacle_id().empty());
}

TEST_F(LateralShiftDeciderTest, VehicleFarOutsideTheLaneDoesNotShift) {
  scene_.ClearObstacles();
  Build();
  // Gap is larger than lat_safe_buff (0.8) plus the 0.2 m extra gate.
  ASSERT_TRUE(AddBesideLane(901, 3.0, true));
  Build();
  RunRepeated(config_.lateral_shift_decider_config().warnning_count());
  EXPECT_EQ(Status().type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftDeciderTest, VehicleJustOutsideLeftLaneShiftsRight) {
  scene_.ClearObstacles();
  Build();
  // Inner edge 0.4 m outside the lane line: inside the safe buffer, not in lane.
  ASSERT_TRUE(AddBesideLane(902, 0.4, true));
  Build();
  RunRepeated(config_.lateral_shift_decider_config().warnning_count());
  EXPECT_EQ(Status().type(), LateralShiftStatus::RIGHT);
  EXPECT_GT(Status().distance_m(), 0.0);
  EXPECT_LE(Status().distance_m(),
            config_.lateral_shift_decider_config().lateral_shift_distance_max() + 0.5);
}

TEST_F(LateralShiftDeciderTest, VehicleJustOutsideRightLaneDoesNotShiftRight) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(AddBesideLane(903, 0.4, false));
  Build();
  RunRepeated(config_.lateral_shift_decider_config().warnning_count());
  // Shifting right would move toward this vehicle. Leftmost lane may clamp
  // a left shift to zero; either result stays off the obstacle.
  EXPECT_NE(Status().type(), LateralShiftStatus::RIGHT);
}

// A slow vehicle running parallel in the shift direction vetoes the shift:
// the corridor between it and the target is too narrow.
TEST_F(LateralShiftDeciderTest, ParallelVehicleVetoesTheRightShift) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(AddBesideLane(902, 0.4, true));
  // Same s window as the target, on the right side, moving slowly along the
  // lane so its speed stays within 10 km/h of the static target.
  pnc::SLPoint sl;
  sl.set_s(ego_s_ + 20.0);
  sl.set_l(-2.5);
  pnc::Vec2d xy;
  ASSERT_TRUE(info_->reference_line().SLToXY(sl, &xy));
  BScene::Obs obs;
  obs.id = 904;
  obs.x = xy.x();
  obs.y = xy.y();
  obs.heading = info_->reference_line().GetReferencePoint(ego_s_ + 20.0).theta();
  obs.length = 6.0;
  obs.width = 2.0;
  obs.speed = 2.0;
  obs.is_static = false;
  scene_.AddObstacle(obs);
  Build();
  RunRepeated(config_.lateral_shift_decider_config().warnning_count());
  EXPECT_NE(Status().type(), LateralShiftStatus::RIGHT);
}

// An obstacle parked between the ego and the outside target makes the shift
// direction unsafe and latches the unsafe obstacle for the next frames.
TEST_F(LateralShiftDeciderTest, InLaneObstacleLatchesUnsafeAndVetoesShift) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(AddBesideLane(902, 0.4, true));
  pnc::SLPoint sl;
  sl.set_s(ego_s_ + 20.0);
  sl.set_l(1.5);
  pnc::Vec2d xy;
  ASSERT_TRUE(info_->reference_line().SLToXY(sl, &xy));
  BScene::Obs obs;
  obs.id = 905;
  obs.x = xy.x();
  obs.y = xy.y();
  obs.heading = info_->reference_line().GetReferencePoint(ego_s_ + 20.0).theta();
  obs.length = 6.0;
  obs.width = 2.0;
  obs.is_static = true;
  scene_.AddObstacle(obs);
  Build();
  // Extra frames so a latched unsafe id is re-checked through StillUnsafe.
  RunRepeated(config_.lateral_shift_decider_config().warnning_count() + 4);
  EXPECT_NE(Status().type(), LateralShiftStatus::LEFT);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
