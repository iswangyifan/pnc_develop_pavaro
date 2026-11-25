#include <cmath>
#include <vector>

#include "common/file/file.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "gtest/gtest.h"
#include "support/planning_test_env.h"
#include "platoon/lead_vehicle.h"
#include "scenarios/common/lane_decider.h"
#include "support/d_scene.h"
#include "support/scn2_view.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Stage snapshots from the new records. LocalView is edited, then the stage
// or lane decider runs on a FrameSnapshot. Pairs follow the source branches.
class ScnSnapshotBranchTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(1)); }

  void Load(const std::string& record, int frame) {
    LocalView captured;
    ASSERT_TRUE(Scn2View::Capture(record, frame, &captured)) << record;
    *scn_.view() = captured;
  }

  void RefreshLeader() {
    LeadVehicle::Instance()->UpdateInfo(
        pnc::Time::NowInSeconds(), *scn_.view()->lead_vehicles,
        *scn_.view()->platoon_state, *scn_.view()->v2v_localization);
  }

  void PlaceOnCenter() {
    ASSERT_TRUE(scn_.Build());
    const double l = ScnStage::CurrentL(scn_.frame());
    ScnStage::ShiftCenterY(scn_.view(), l);
  }

  // TruckStateProvider keeps a 3-sample median of localization speed.
  void SettleSpeed(double speed) {
    DScene::SetEgoSpeed(scn_.view(), speed);
    for (int i = 0; i < 3; ++i) {
      ASSERT_TRUE(scn_.Build());
    }
  }

  Stage::Status RunStage(pnc::StageType type) {
    RefreshLeader();
    auto stage = scn_.Open(type);
    EXPECT_NE(stage, nullptr);
    const auto status = stage->Process(scn_.frame(), &trajectory_);
    next_ = stage->next_stage_type();
    return status;
  }

  static void ArmFollow(const std::shared_ptr<PlanningInternal>& internal) {
    auto* status =
        internal->mutable_planning_status()->mutable_lane_change_status();
    status->set_status(LaneChangeStatus::LANE_FOLLOW);
    status->set_timestamp(0.0);
  }

  // Every optional lane-change reason off, so HNP is the only branch.
  static void DisableLaneChange(LaneDeciderConfig* config) {
    config->set_enable_lane_change(false);
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
  pnc::StageType next_ = pnc::StageType::NO_STAGE;
};

TEST_F(ScnSnapshotBranchTest, PullOverLaneChange_Speed_StopsOrContinues) {
  // |l| above 0.8 skips the in-lane handoff. Stopped goes to standby.
  // Moving stays in the lane-change stage.
  Load("replay/l4_39150_mrm_pullover.rec.gz", 20);
  PlaceOnCenter();
  ScnStage::ShiftCenterY(scn_.view(), 1.2);
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_GT(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.8);
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);

  DScene::SetEgoSpeed(scn_.view(), 12.0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE),
            Stage::Status::PROCESSING);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
}

TEST_F(ScnSnapshotBranchTest, PullOverSlowDown_Speed_NearTargetOrNot) {
  // target_slow_down_speed is 5 m/s with a 1 m/s tolerance.
  Load("replay/l4_39150_mrm_pullover.rec.gz", 21);
  DScene::SetEgoSpeed(scn_.view(), 5.0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);

  DScene::SetEgoSpeed(scn_.view(), 12.0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN),
            Stage::Status::PROCESSING);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
}

TEST_F(ScnSnapshotBranchTest, EstopRecenter_OffsetAndSpeed) {
  // On the line the recenter finishes to approach. Off the line, only a
  // stop jumps to standby; a moving ego keeps recentering.
  Load("replay/l4_38335_mrm_estop.rec.gz", 21);
  PlaceOnCenter();
  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_LE(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.5);
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_STOP_RECENTER),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_STOP_APPROACH);

  ScnStage::ShiftCenterY(scn_.view(), 1.2);
  SettleSpeed(0.0);
  ASSERT_GT(std::fabs(ScnStage::CurrentL(scn_.frame())), 0.5);
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_STOP_RECENTER),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_STOP_STANDBY);

  SettleSpeed(8.0);
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_STOP_RECENTER),
            Stage::Status::PROCESSING);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_STOP_RECENTER);
}

TEST_F(ScnSnapshotBranchTest, EstopApproach_Speed_StandbyOrStay) {
  // Standstill leaves approach for standby. A moving ego stays.
  Load("replay/l4_38335_mrm_estop.rec.gz", 22);
  DScene::SetEgoSpeed(scn_.view(), 0.0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_STOP_APPROACH),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_STOP_STANDBY);

  DScene::SetEgoSpeed(scn_.view(), 8.0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::EMERGENCY_STOP_APPROACH),
            Stage::Status::PROCESSING);
  EXPECT_EQ(next_, pnc::StageType::EMERGENCY_STOP_APPROACH);
}

TEST_F(ScnSnapshotBranchTest, TollCreep_BarrierModeAndCommand) {
  // A stop line ahead of the bumper. Manual approaches and stops, ETC stops
  // only while the arm is down, and a creep command forces the creep stage.
  Load("replay/l4_43440_toll_gate.rec.gz", 2);
  DScene::SetEgoSpeed(scn_.view(), 5.0);
  DScene::AddTollStopLine(scn_.view(), 25.0, 0.0);
  scn_.view()->platoon_state->set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  scn_.view()->platoon_state->set_platoon_toll_station_mode_set(
      pnc::PlatoonState::MODE_MANUAL);
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  DScene::SetTollGate(scn_.view(), 0, 1);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::TOLL_GATE_CREEP_STAGE),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::TOLL_GATE_STOP_STAGE);

  scn_.view()->platoon_state->set_platoon_toll_station_mode_set(
      pnc::PlatoonState::MODE_ETC);
  DScene::SetTollGate(scn_.view(), 0, 1);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::TOLL_GATE_CREEP_STAGE),
            Stage::Status::PROCESSING);
  EXPECT_EQ(next_, pnc::StageType::TOLL_GATE_CREEP_STAGE);

  DScene::SetTollGate(scn_.view(), 1, 0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::TOLL_GATE_CREEP_STAGE),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::TOLL_GATE_STOP_STAGE);

  scn_.view()->platoon_state->set_state(pnc::PlatoonState::OFF);
  scn_.view()->platoon_state->set_platoon_toll_station_mode_set(
      pnc::PlatoonState::MODE_MANUAL);
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP);
  DScene::SetTollGate(scn_.view(), 1, 0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::TOLL_GATE_CREEP_STAGE),
            Stage::Status::PROCESSING);
  EXPECT_EQ(next_, pnc::StageType::TOLL_GATE_CREEP_STAGE);

  scn_.view()->platoon_state->set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_STOP);
  DScene::SetTollGate(scn_.view(), 0, 1);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(RunStage(pnc::StageType::TOLL_GATE_CREEP_STAGE),
            Stage::Status::FINISHED);
  EXPECT_EQ(next_, pnc::StageType::TOLL_GATE_STOP_STAGE);
}

TEST_F(ScnSnapshotBranchTest, HnpStatus_ControlArmAndOtherArm) {
  // enable_lane_change is off, so neither arm invents a lane change.
  // CONTROL and MRM_1 share one arm; every other status takes the other.
  Load("replay/l4_45312_left_lane.rec.gz", 8);
  DScene::SetHnp(scn_.view(), pnc::HNPStatus::HNP_CONTROL);
  ASSERT_TRUE(scn_.Build());
  LaneDeciderConfig config;
  ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
      FLAGS_lane_decider_default_config_file, &config));
  DisableLaneChange(&config);
  auto internal = scn_.internal();
  const pnc::HNPStatus::Status control_arm[] = {pnc::HNPStatus::HNP_CONTROL,
                                                pnc::HNPStatus::HNP_MRM_1};
  const pnc::HNPStatus::Status other_arm[] = {
      pnc::HNPStatus::HNP_OFF,     pnc::HNPStatus::HNP_READY,
      pnc::HNPStatus::HNP_REJECT,  pnc::HNPStatus::HNP_MRM_2,
      pnc::HNPStatus::HNP_MRM_3,   pnc::HNPStatus::HNP_FAILURE};
  for (const auto status : control_arm) {
    DScene::SetHnp(scn_.view(), status);
    ASSERT_TRUE(scn_.Build());
    ArmFollow(internal);
    LaneDecider decider(config, internal);
    EXPECT_TRUE(decider.Process(scn_.frame())) << status;
    EXPECT_EQ(internal->planning_status().lane_change_status().status(),
              LaneChangeStatus::LANE_FOLLOW)
        << status;
  }
  for (const auto status : other_arm) {
    DScene::SetHnp(scn_.view(), status);
    ASSERT_TRUE(scn_.Build());
    auto* lane = internal->mutable_planning_status()->mutable_lane_change_status();
    lane->set_status(LaneChangeStatus::LANE_CHANGE);
    lane->set_timestamp(0.0);
    LaneDecider decider(config, internal);
    EXPECT_TRUE(decider.Process(scn_.frame())) << status;
    EXPECT_EQ(internal->planning_status().lane_change_status().status(),
              LaneChangeStatus::LANE_FOLLOW)
        << status;
  }
}

TEST_F(ScnSnapshotBranchTest, PlatoonStage_PrefersLeaderOrEgo) {
  // Follow / toll stages put the leader line first. Any other stage keeps
  // the ego line when it is long enough.
  Load("replay/l4_37376_lc_cancel.rec.gz", 10);
  DScene::SetPlatoon(scn_.view(), pnc::PlatoonState::FOLLOW_PLATOONING, 1);
  DScene::SetHnp(scn_.view(), pnc::HNPStatus::HNP_CONTROL);
  ASSERT_TRUE(scn_.Build());
  auto leader = scn_.frame()->GetPlatoonLeaderReferenceLineInfo();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(leader, nullptr);
  ASSERT_NE(current, nullptr);
  auto internal = scn_.internal();
  LaneDeciderConfig config;
  ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
      FLAGS_lane_decider_default_config_file, &config));
  DisableLaneChange(&config);

  internal->mutable_planning_status()->mutable_scenario_status()->set_stage_type(
      pnc::StageType::PLATOON_FOLLOW_STAGE);
  ArmFollow(internal);
  LaneDecider follow(config, internal);
  EXPECT_TRUE(follow.PlatooningProcess(scn_.frame()));
  ASSERT_FALSE(scn_.frame()->GetPrioritizedReferenceLineInfos().empty());
  EXPECT_EQ(scn_.frame()->GetPrioritizedReferenceLineInfos().front()->reference_line().id(),
            leader->reference_line().id());

  internal->mutable_planning_status()->mutable_scenario_status()->set_stage_type(
      pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  ArmFollow(internal);
  LaneDecider cruise(config, internal);
  EXPECT_TRUE(cruise.PlatooningProcess(scn_.frame()));
  ASSERT_FALSE(scn_.frame()->GetPrioritizedReferenceLineInfos().empty());
  EXPECT_EQ(scn_.frame()->GetPrioritizedReferenceLineInfos().front()->reference_line().id(),
            current->reference_line().id());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
