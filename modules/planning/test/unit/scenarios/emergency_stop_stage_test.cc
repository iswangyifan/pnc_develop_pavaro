#include <cmath>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "gtest/gtest.h"
#include "scenarios/emergency_stop/emergency_stop_scenario.h"
#include "scenarios/emergency_stop/stage_recenter.h"
#include "support/d_scene.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Recenter hands off in the same Scenario::Process when |l| is inside
// center_line_offset_threshold (0.5 m). A lateral offset keeps PROCESSING.
class EmergencyStopStageTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(12)); }

  Scenario::Status Run(Scenario* scenario) {
    return scenario->Process(scn_.frame(), &trajectory_);
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
};

TEST_F(EmergencyStopStageTest, Recenter_CenteredEgo_FinishesToApproach) {
  ASSERT_TRUE(scn_.Build());
  EXPECT_LE(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.5);
  EXPECT_GT(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  auto scenario = scn_.Make(pnc::ScenarioType::EMERGENCY_STOP);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_RECENTER);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  // Same cycle: recenter is done and the current stage is already approach.
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_APPROACH);
}

TEST_F(EmergencyStopStageTest, Recenter_LateralOffset_StaysProcessing) {
  // 1.2 m is outside the 0.5 m finish threshold and inside the 1.9 m
  // "current line still usable" gate, so recenter cannot hand off.
  ScnStage::ShiftCenterY(scn_.view(), 1.2);
  ASSERT_TRUE(scn_.Build());
  const double lateral = std::fabs(ScnStage::CurrentL(scn_.frame()));
  ASSERT_GT(lateral, 0.5);
  ASSERT_LT(lateral, 1.9);
  ASSERT_GT(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  auto scenario = scn_.Make(pnc::ScenarioType::EMERGENCY_STOP);
  ASSERT_NE(scenario, nullptr);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_RECENTER);
}

TEST_F(EmergencyStopStageTest, Recenter_StoppedOffset_GoesToStandby) {
  // |l| outside 0.5 m skips approach. A stopped ego then goes to standby.
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ScnStage::ShiftCenterY(scn_.view(), 1.2);
  ASSERT_TRUE(scn_.Build());
  const double lateral = std::fabs(ScnStage::CurrentL(scn_.frame()));
  ASSERT_GT(lateral, 0.5);
  ASSERT_LT(lateral, 1.9);
  ASSERT_LE(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  auto scenario = scn_.Make(pnc::ScenarioType::EMERGENCY_STOP);
  ASSERT_NE(scenario, nullptr);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_STANDBY);
}

TEST_F(EmergencyStopStageTest, Approach_StoppedEgo_GoesToStandby) {
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::EMERGENCY_STOP);
  ASSERT_NE(scenario, nullptr);
  ASSERT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  ASSERT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_APPROACH);

  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_LE(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_STANDBY);
}

TEST_F(EmergencyStopStageTest, Approach_MovingEgo_StaysApproach) {
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::EMERGENCY_STOP);
  ASSERT_NE(scenario, nullptr);
  ASSERT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  ASSERT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_APPROACH);

  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_GT(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_APPROACH);
}

TEST_F(EmergencyStopStageTest, Standby_StoppedEgo_StaysStandby) {
  // A fence already on the reference line lets standby plan. The computed
  // fence can fall past the line end and BuildStopDecision then returns -1.
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_LE(ScnStage::EgoSpeed(scn_.frame()), 0.2);
  const auto pose = pnc::TruckStateProvider::localize_pose();
  double fence_x = 15.0;
  double fence_y = 0.0;
  pnc::TransformVehicleToLocalCoord(pose.x, pose.y, pose.heading, &fence_x, &fence_y);
  auto* fence = scn_.internal()
                    ->mutable_planning_status()
                    ->mutable_emergency_stop_status()
                    ->mutable_local_stop_fence_point();
  fence->set_x(fence_x);
  fence->set_y(fence_y);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_STANDBY);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_STOP_STANDBY);
}

TEST_F(EmergencyStopStageTest, Approach_StoredFence_StaysApproach) {
  // A fence already ahead of the bumper is reused. The ego is still moving,
  // so approach does not hand off.
  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  const auto pose = pnc::TruckStateProvider::localize_pose();
  double fence_x = 20.0;
  double fence_y = 0.0;
  pnc::TransformVehicleToLocalCoord(pose.x, pose.y, pose.heading, &fence_x,
                                    &fence_y);
  auto* fence = scn_.internal()
                    ->mutable_planning_status()
                    ->mutable_emergency_stop_status()
                    ->mutable_local_stop_fence_point();
  fence->set_x(fence_x);
  fence->set_y(fence_y);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_APPROACH);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_),
            Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_STOP_APPROACH);
}

TEST_F(EmergencyStopStageTest, Approach_LeaderPath_StaysApproach) {
  // path id 9999 keeps the leader line while the ego is still moving.
  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_NE(scn_.frame()->GetPlatoonLeaderReferenceLineInfo(), nullptr);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_path_id("9999");
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_APPROACH);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_),
            Stage::Status::PROCESSING);
}

TEST_F(EmergencyStopStageTest, Recenter_ManualBrake_Finishes) {
  // A manual brake builds the emergency fence. A centered ego still finishes
  // recenter.
  ASSERT_NE(scn_.view()->chassis_info, nullptr);
  scn_.view()
      ->chassis_info->mutable_vehicle_body_info()
      ->set_manual_emergency_brake(true);
  ASSERT_TRUE(scn_.Build());
  EXPECT_LE(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.5);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_RECENTER);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::FINISHED);
}

TEST_F(EmergencyStopStageTest, EmptyFrame_ReturnsUnknown) {
  // A frame with no reference line has nothing to recenter onto.
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::EMERGENCY_STOP);
  ASSERT_NE(scenario, nullptr);
  Frame empty;
  EXPECT_EQ(empty.GetCurrentReferenceLineInfo(), nullptr);
  EXPECT_EQ(scenario->Process(&empty, &trajectory_), Scenario::Status::UNKNOWN);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::EMERGENCY_STOP_RECENTER);
}

TEST_F(EmergencyStopStageTest, Approach_EmptyFrame_ReturnsError) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_APPROACH);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::ERROR);
}

TEST_F(EmergencyStopStageTest, Standby_EmptyFrame_ReturnsError) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_STANDBY);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::ERROR);
}

TEST_F(EmergencyStopStageTest, Recenter_StoredFenceAndLeaderLine_Finishes) {
  // When local_stop_fence_point is already set and ego is off current lane,
  // recenter selects the leader line and reuses the stored fence.
  ScnStage::KeepNearestLane(scn_.view());
  ScnStage::ShiftCenterY(scn_.view(), 4.0);
  ASSERT_TRUE(scn_.Build());
  const auto pose = pnc::TruckStateProvider::localize_pose();
  double fence_x = 20.0;
  double fence_y = 0.0;
  pnc::TransformVehicleToLocalCoord(pose.x, pose.y, pose.heading, &fence_x,
                                    &fence_y);
  auto* fence = scn_.internal()
                    ->mutable_planning_status()
                    ->mutable_emergency_stop_status()
                    ->mutable_local_stop_fence_point();
  fence->set_x(fence_x);
  fence->set_y(fence_y);
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_RECENTER);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_),
            Stage::Status::FINISHED);
}

TEST_F(EmergencyStopStageTest, Recenter_SecondRunUsesSameTargetLine) {
  // Calling Process twice on the same EmergencyStopStageRecenter exercises
  // first_enter_stage_ == false and wait_time calculation.
  ScnStage::ShiftCenterY(scn_.view(), 1.2);
  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_RECENTER);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_),
            Stage::Status::PROCESSING);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_),
            Stage::Status::PROCESSING);
}

TEST_F(EmergencyStopStageTest, Approach_ManualBrake_StaysApproach) {
  DScene::SetEgoSpeed(scn_.view(), 8.0);
  scn_.view()
      ->chassis_info->mutable_vehicle_body_info()
      ->set_manual_emergency_brake(true);
  ASSERT_TRUE(scn_.Build());
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_emergency_stop_status()
      ->clear_local_stop_fence_point();
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_APPROACH);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_),
            Stage::Status::PROCESSING);
}

TEST_F(EmergencyStopStageTest, Standby_LeaderPathWithoutFence_StaysStandby) {
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_path_id("9999");
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_emergency_stop_status()
      ->clear_local_stop_fence_point();
  auto stage = scn_.Open(pnc::StageType::EMERGENCY_STOP_STANDBY);
  ASSERT_NE(stage, nullptr);
  stage->Process(scn_.frame(), &trajectory_);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::EMERGENCY_STOP_STANDBY);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
