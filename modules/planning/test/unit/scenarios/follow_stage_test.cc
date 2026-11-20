#include <cmath>
#include <functional>

#include "common/time/time.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/d_replay_driver.h"
#include "support/d_scene.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Platoon follow hands off only when the lane, leader and lane-change
// status all say so. Autonomous follow hands back when the lane is not usable.
class FollowStageTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(12)); }

  Scenario::Status Run(Scenario* scenario) {
    return scenario->Process(scn_.frame(), &trajectory_);
  }

  // Empty leader lane id counts as the same lane, and a cleared body
  // signal stays NONE across reset().
  static void ClearLeader(LocalView* view) {
    for (auto& vehicle : *view->lead_vehicles->mutable_lead_vehicles()) {
      auto* body = vehicle.mutable_vehicle_body_info();
      body->set_left_turn_signal(false);
      body->set_right_turn_signal(false);
    }
    LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(),
                                        *view->lead_vehicles, *view->platoon_state,
                                        *view->v2v_localization);
    LeadVehicle::Instance()->reset();
  }

  static void SetLaneFollow(const std::shared_ptr<PlanningInternal>& internal) {
    auto* status = internal->mutable_planning_status()->mutable_lane_change_status();
    status->set_status(LaneChangeStatus::LANE_FOLLOW);
    status->set_timestamp(pnc::Time::NowInSeconds());
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
};

TEST_F(FollowStageTest, PlatoonFollow_SameLane_FinishesToAutonomous) {
  scn_.view()->chassis_info->mutable_vehicle_body_info()->set_ipts_function_mode_req(
      pnc::VehicleBodyInfo::IptsFuncModeReq::
          VehicleBodyInfo_IptsFuncModeReq_LANE_CRUISE);
  ASSERT_TRUE(scn_.Build());
  ClearLeader(scn_.view());
  SetLaneFollow(scn_.internal());
  ASSERT_LE(std::fabs(ScnStage::CurrentL(scn_.frame())), 3.5);
  ASSERT_TRUE(scn_.frame()->IsCurrentLaneMarkingValid());
  ASSERT_EQ(LeadVehicle::Instance()->current_turn_signal(), pnc::TurnSignal::TURN_NONE);
  ASSERT_NE(scn_.frame()->GetIptsFuncModeReq(),
            pnc::VehicleBodyInfo::IptsFuncModeReq::
                VehicleBodyInfo_IptsFuncModeReq_TRAJ_FOLLOW);
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING)
      << "lane_change_status="
      << scn_.internal()->planning_status().lane_change_status().status();
  EXPECT_EQ(scenario->current_stage_type(),
            pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, PlatoonFollow_TrajFollow_StaysFollow) {
  scn_.view()->chassis_info->mutable_vehicle_body_info()->set_ipts_function_mode_req(
      pnc::VehicleBodyInfo::IptsFuncModeReq::
          VehicleBodyInfo_IptsFuncModeReq_TRAJ_FOLLOW);
  ASSERT_TRUE(scn_.Build());
  ClearLeader(scn_.view());
  SetLaneFollow(scn_.internal());
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON);
  ASSERT_NE(scenario, nullptr);

  Run(scenario.get());
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, AutonomousFollow_UsableLane_StaysAutonomous) {
  scn_.view()->chassis_info->mutable_vehicle_body_info()->set_ipts_function_mode_req(
      pnc::VehicleBodyInfo::IptsFuncModeReq::
          VehicleBodyInfo_IptsFuncModeReq_LANE_CRUISE);
  ASSERT_TRUE(scn_.Build());
  ClearLeader(scn_.view());
  ASSERT_TRUE(scn_.frame()->IsCurrentLaneMarkingValid());
  ASSERT_LE(std::fabs(ScnStage::CurrentL(scn_.frame())), 3.5);
  ASSERT_EQ(LeadVehicle::Instance()->current_turn_signal(), pnc::TurnSignal::TURN_NONE);
  auto stage = scn_.Open(pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, AutonomousFollow_LateralOffset_ReturnsToFollow) {
  ScnStage::KeepNearestLane(scn_.view());
  ScnStage::ShiftCenterY(scn_.view(), 4.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_GT(std::fabs(ScnStage::CurrentL(scn_.frame())), 3.5);
  auto stage = scn_.Open(pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);

  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, LaneFollow_DefaultStage_KeepsProcessing) {
  DScene::DropLeader(scn_.view());
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::LANE_FOLLOW);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
}

TEST_F(FollowStageTest, LaneFollow_EmptyFrame_ReturnsUnknown) {
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::LANE_FOLLOW);
  ASSERT_NE(scenario, nullptr);
  Frame empty;
  EXPECT_EQ(scenario->Process(&empty, &trajectory_), Scenario::Status::UNKNOWN);
}

TEST_F(FollowStageTest, PlatoonFollow_EmptyFrame_ReturnsError) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::PLATOON_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::ERROR);
}

TEST_F(FollowStageTest, AutonomousFollow_EmptyFrame_FinishesToFollow) {
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);
  Frame empty;
  EXPECT_EQ(stage->Process(&empty, &trajectory_), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, AutonomousFollow_TrajFollowMode_ReturnsToFollow) {
  scn_.view()->chassis_info->mutable_vehicle_body_info()->set_ipts_function_mode_req(
      pnc::VehicleBodyInfo::IptsFuncModeReq::
          VehicleBodyInfo_IptsFuncModeReq_TRAJ_FOLLOW);
  ASSERT_TRUE(scn_.Build());
  ClearLeader(scn_.view());
  auto stage = scn_.Open(pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, AutonomousFollow_LeaderTurning_ReturnsToFollow) {
  scn_.view()->chassis_info->mutable_vehicle_body_info()->set_ipts_function_mode_req(
      pnc::VehicleBodyInfo::IptsFuncModeReq::
          VehicleBodyInfo_IptsFuncModeReq_LANE_CRUISE);
  for (auto& vehicle : *scn_.view()->lead_vehicles->mutable_lead_vehicles()) {
    vehicle.mutable_vehicle_body_info()->set_left_turn_signal(true);
  }
  ASSERT_TRUE(scn_.Build());
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(),
                                      *scn_.view()->lead_vehicles,
                                      *scn_.view()->platoon_state,
                                      *scn_.view()->v2v_localization);
  ASSERT_EQ(LeadVehicle::Instance()->current_turn_signal(),
            pnc::TurnSignal::TURN_LEFT);
  auto stage = scn_.Open(pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, AutonomousFollow_InvalidMarking_ReturnsToFollow) {
  scn_.view()->chassis_info->mutable_vehicle_body_info()->set_ipts_function_mode_req(
      pnc::VehicleBodyInfo::IptsFuncModeReq::
          VehicleBodyInfo_IptsFuncModeReq_LANE_CRUISE);
  ASSERT_TRUE(scn_.Build());
  ClearLeader(scn_.view());
  auto cur = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(cur, nullptr);
  ScnStage::MutableLine(cur)->set_left_lane_marking_quality(
      pnc::LaneMarkingQuality::MARKING_INVALID);
  ASSERT_FALSE(scn_.frame()->IsCurrentLaneMarkingValid());
  auto stage = scn_.Open(pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);
}

TEST_F(FollowStageTest, PlatoonFollow_OffCurrentLane_StaysFollow) {
  scn_.view()->chassis_info->mutable_vehicle_body_info()->set_ipts_function_mode_req(
      pnc::VehicleBodyInfo::IptsFuncModeReq::
          VehicleBodyInfo_IptsFuncModeReq_LANE_CRUISE);
  ScnStage::KeepNearestLane(scn_.view());
  ScnStage::ShiftCenterY(scn_.view(), 4.0);
  ASSERT_TRUE(scn_.Build());
  ClearLeader(scn_.view());
  SetLaneFollow(scn_.internal());
  auto stage = scn_.Open(pnc::StageType::PLATOON_FOLLOW_STAGE);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_),
            Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::PLATOON_FOLLOW_STAGE);
}

class ScenarioSwitchTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(driver_.Init("replay/l4_37376_lc_cancel.rec.gz"));
  }

  DScene::Trace Run(int frames, const std::function<void(int, LocalView*)>& edit) {
    DScene::Trace trace;
    driver_.Run(frames,
                [&](int frame, double, LocalView* view) { edit(frame, view); },
                [&](int, double, const ADCTrajectory& traj) { trace.Add(traj); });
    return trace;
  }

  DReplayDriver driver_;
};

TEST_F(ScenarioSwitchTest, Mrm2Moving_ReachesApproachAndNotStandby) {
  auto trace = Run(40, [](int frame, LocalView* view) {
    DScene::SetHnp(view, frame >= 12 && frame < 36 ? pnc::HNPStatus::HNP_MRM_2
                                                   : pnc::HNPStatus::HNP_CONTROL);
  });
  EXPECT_NE(trace.FirstStage(pnc::StageType::EMERGENCY_STOP_APPROACH, 12), -1)
      << trace.Summary();
  EXPECT_EQ(trace.FirstStage(pnc::StageType::EMERGENCY_STOP_STANDBY, 12), -1)
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 38, 40)) << trace.Summary();
}

TEST_F(ScenarioSwitchTest, Mrm2Stopped_ApproachThenStandby) {
  auto trace = Run(40, [](int frame, LocalView* view) {
    const bool stopping = frame >= 12 && frame < 36;
    DScene::SetHnp(view, stopping ? pnc::HNPStatus::HNP_MRM_2
                                  : pnc::HNPStatus::HNP_CONTROL);
    if (stopping) DScene::SetEgoSpeed(view, 0.0);
  });
  const int approach = trace.FirstStage(pnc::StageType::EMERGENCY_STOP_APPROACH, 12);
  const int standby = trace.FirstStage(pnc::StageType::EMERGENCY_STOP_STANDBY, 12);
  EXPECT_NE(approach, -1) << trace.Summary();
  EXPECT_NE(standby, -1) << trace.Summary();
  EXPECT_LT(approach, standby) << trace.Summary();
}

TEST_F(ScenarioSwitchTest, Mrm1_EntersPullOverLaneChange) {
  auto trace = Run(30, [](int frame, LocalView* view) {
    DScene::SetHnp(view, frame >= 12 && frame < 28 ? pnc::HNPStatus::HNP_MRM_1
                                                   : pnc::HNPStatus::HNP_CONTROL);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER, 14, 28))
      << trace.Summary();
  EXPECT_EQ(trace.StageAt(20), pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE)
      << trace.Summary();
}

TEST_F(ScenarioSwitchTest, ManualBrake_EntersEmergencyStopNotPullOver) {
  auto trace = Run(36, [](int frame, LocalView* view) {
    view->chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(
        frame >= 12 && frame < 28);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 14, 28))
      << trace.Summary();
  EXPECT_EQ(trace.FirstScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER), -1)
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 31, 36)) << trace.Summary();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
