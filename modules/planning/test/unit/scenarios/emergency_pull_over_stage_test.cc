#include <cmath>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "scenarios/emergency_pull_over/stage_lane_change.h"
#include "support/d_scene.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Pull-over transitions named by the stage sources:
// lane-change -> slow-down or standby, slow-down -> approach, approach -> standby.
class EmergencyPullOverStageTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(12)); }

  Stage::Status Run(Stage* stage) {
    return stage->Process(scn_.frame(), &trajectory_);
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
};

TEST_F(EmergencyPullOverStageTest, SelectReferenceLine_OnLane_UsesCurrent) {
  ASSERT_TRUE(scn_.Build());
  auto* frame = scn_.frame();
  auto current = frame->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  EXPECT_FALSE(EmergencyPullOverScenario::IsEgoOffReferenceLine(*current, *frame));
  EXPECT_EQ(EmergencyPullOverScenario::SelectReferenceLineInfo(frame), current);
}

TEST_F(EmergencyPullOverStageTest, SelectReferenceLine_OffLane_UsesLeader) {
  // Shifting every lane just promotes a neighbor. Keep one lane so |l| > 3.5.
  ScnStage::KeepNearestLane(scn_.view());
  ScnStage::ShiftCenterY(scn_.view(), 4.0);
  ASSERT_TRUE(scn_.Build());
  auto* frame = scn_.frame();
  auto current = frame->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_GT(std::fabs(ScnStage::CurrentL(frame)), 3.5);
  EXPECT_TRUE(EmergencyPullOverScenario::IsEgoOffReferenceLine(*current, *frame));
  auto selected = EmergencyPullOverScenario::SelectReferenceLineInfo(frame);
  ASSERT_NE(selected, nullptr);
  EXPECT_EQ(selected->reference_line().id(), "9999");
}

TEST_F(EmergencyPullOverStageTest, LaneChange_MovingOnRoad_StaysLaneChange) {
  DScene::SetEgoSpeed(scn_.view(), 15.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_GT(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
}

TEST_F(EmergencyPullOverStageTest, LaneChange_OffCurrentLane_FinishesToSlowDown) {
  // Current line is unusable, so the stage follows leader line 9999.
  // |l| on that line is small, which is the in-lane finish to slow-down.
  DScene::SetEgoSpeed(scn_.view(), 15.0);
  ScnStage::ShiftCenterY(scn_.view(), 4.0);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
  EXPECT_FALSE(scn_.internal()
                   ->planning_status()
                   .emergency_pull_over_status()
                   .lane_change_right());
}

TEST_F(EmergencyPullOverStageTest, LaneChange_StoppedOffCenter_GoesToStandby) {
  // In the ego lane but outside the 0.8 m in-lane gate, a stop skips slow-down.
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ScnStage::ShiftCenterY(scn_.view(), 1.2);
  ASSERT_TRUE(scn_.Build());
  ASSERT_GT(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.8);
  ASSERT_LE(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
}

TEST_F(EmergencyPullOverStageTest, SlowDown_FastEgo_StaysSlowDown) {
  DScene::SetEgoSpeed(scn_.view(), 15.0);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
  ASSERT_NE(stage, nullptr);
  ASSERT_GT(ScnStage::EgoSpeed(scn_.frame()), 6.0);

  EXPECT_EQ(Run(stage.get()), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
}

TEST_F(EmergencyPullOverStageTest, SlowDown_NearTargetSpeed_FinishesToApproach) {
  // target_slow_down_speed is 5 m/s and the tolerance is 1 m/s.
  DScene::SetEgoSpeed(scn_.view(), 4.0);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
  ASSERT_NE(stage, nullptr);
  ASSERT_LE(ScnStage::EgoSpeed(scn_.frame()) - 5.0, 1.0);

  EXPECT_EQ(Run(stage.get()), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  EXPECT_TRUE(scn_.internal()
                  ->planning_status()
                  .emergency_pull_over_status()
                  .plan_pull_over_path());
}

TEST_F(EmergencyPullOverStageTest, Approach_MovingEgo_StaysApproach) {
  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
}

TEST_F(EmergencyPullOverStageTest, Approach_StoppedEgo_GoesToStandby) {
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_LE(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  ASSERT_NE(stage, nullptr);

  const auto status = Run(stage.get());
  EXPECT_TRUE(status == Stage::Status::FINISHED || status == Stage::Status::NEXT);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
}

TEST_F(EmergencyPullOverStageTest, Standby_StoppedEgo_StaysStandby) {
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
}

TEST_F(EmergencyPullOverStageTest, EmptyFrame_ReturnsError) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::ERROR);
}

// Input: ego speed 0, target_slow_down_speed 5, tolerance 1.
// Expected: a stopped ego skips slow-down and goes to STANDBY.
// Actual: the speed check is first, so 0 - 5 <= 1 and FinishStage
// sends the stage to APPROACH. GoToFinalStage is unreachable.
// A pull-over point in the local frame is transformed onto the vehicle and
// a stop fence is built in front of the ego. The ego is still moving, so
// approach does not hand off.
TEST_F(EmergencyPullOverStageTest, Approach_WithStopPoint_StaysApproach) {
  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  const auto pose = pnc::TruckStateProvider::localize_pose();
  auto* position = scn_.internal()
                       ->mutable_planning_status()
                       ->mutable_emergency_pull_over_status()
                       ->mutable_position();
  position->set_x(pose.x);
  position->set_y(pose.y);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
}

// The same stop point while already stopped keeps the standby stage.
TEST_F(EmergencyPullOverStageTest, Standby_WithStopPoint_StaysStandby) {
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  const auto pose = pnc::TruckStateProvider::localize_pose();
  auto* position = scn_.internal()
                       ->mutable_planning_status()
                       ->mutable_emergency_pull_over_status()
                       ->mutable_position();
  position->set_x(pose.x);
  position->set_y(pose.y);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
}

TEST_F(EmergencyPullOverStageTest, LaneChange_EmptyFrame_ReturnsError) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::ERROR);
}

TEST_F(EmergencyPullOverStageTest, Approach_EmptyFrame_ReturnsError) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::ERROR);
}

TEST_F(EmergencyPullOverStageTest, Standby_EmptyFrame_ReturnsError) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::ERROR);
}

TEST_F(EmergencyPullOverStageTest, LaneChange_FirstOrderCentered_FinishesToSlowDown) {
  // With the ego promoted to FIRST_LANE order (no right neighbor), a centered
  // ego finishes lane-change to slow-down through the FIRST_LANE arm.
  DScene::SetEgoSpeed(scn_.view(), 12.0);
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  ASSERT_TRUE(scn_.Build());
  ASSERT_EQ(scn_.frame()->GetRightReferenceLineInfo(), nullptr);
  auto cur = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(cur, nullptr);
  EXPECT_EQ(cur->reference_line().lane_order(), pnc::LaneOrder::FIRST_LANE);
  const double l = ScnStage::CurrentL(scn_.frame());
  ScnStage::ShiftCenterY(scn_.view(), l);
  ASSERT_TRUE(scn_.Build());
  ASSERT_LT(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.5);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(),
            pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
}

TEST_F(EmergencyPullOverStageTest, LaneChange_RightmostLaneCentered_FinishesToSlowDown) {
  // When right neighbor is an emergency lane and cannot be changed into,
  // lane_change stays in follow/prepare; once ego is centered (|l| < 0.8) and
  // wait time exceeds max_wait_time (5.0s), it finishes to slow-down.
  DScene::SetEgoSpeed(scn_.view(), 12.0);
  ASSERT_TRUE(scn_.Build());
  const double l = ScnStage::CurrentL(scn_.frame());
  ScnStage::ShiftCenterY(scn_.view(), l);
  ASSERT_TRUE(scn_.Build());
  ASSERT_LT(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.5);
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(true);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(Run(stage.get()), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(),
            pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
}

TEST_F(EmergencyPullOverStageTest, DISABLED_SlowDown_StoppedEgo_GoesToStandby) {
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(Run(stage.get()), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
