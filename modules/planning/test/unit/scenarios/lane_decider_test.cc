#include <array>
#include <cmath>
#include <vector>

#include "common/file/file.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "gtest/gtest.h"
#include "scenarios/common/lane_break_decider.h"
#include "scenarios/common/lane_change_speed_decider.h"
#include "scenarios/common/lane_decider.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Public entries only: one accept path and one reject path each.
class LaneDeciderEntryTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scn_.Warm(12));
    ASSERT_TRUE(scn_.Build());
  }

  ScnStage scn_;
};

TEST_F(LaneDeciderEntryTest, Process_WithReferenceLine_Succeeds) {
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_FALSE(scn_.frame()->GetPrioritizedReferenceLineInfos().empty());
}

TEST_F(LaneDeciderEntryTest, Process_EmptyFrame_Rejects) {
  Frame empty;
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  EXPECT_FALSE(decider.Process(&empty));
}

TEST_F(LaneDeciderEntryTest, PlatooningProcess_WithLeaderLine_Succeeds) {
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  EXPECT_TRUE(decider.PlatooningProcess(scn_.frame()));
  EXPECT_FALSE(scn_.frame()->GetPrioritizedReferenceLineInfos().empty());
}

TEST_F(LaneDeciderEntryTest, PlatooningProcess_EmptyFrame_Rejects) {
  Frame empty;
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  EXPECT_FALSE(decider.PlatooningProcess(&empty));
}

TEST_F(LaneDeciderEntryTest, VehicleFollowProcess_WithCurrentLine_Succeeds) {
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  EXPECT_TRUE(decider.VehicleFollowProcess(scn_.frame()));
}

TEST_F(LaneDeciderEntryTest, VehicleFollowProcess_EmptyFrame_Rejects) {
  Frame empty;
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  EXPECT_FALSE(decider.VehicleFollowProcess(&empty));
}

TEST_F(LaneDeciderEntryTest, RampProcess_TargetIsEgoLane_StaysForward) {
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  bool ignore_prepare = false;
  EXPECT_TRUE(decider.Process(scn_.frame()->ego_lane_id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_FALSE(ignore_prepare);
}

TEST_F(LaneDeciderEntryTest, RampProcess_EmptyFrame_Rejects) {
  Frame empty;
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  bool ignore_prepare = true;
  EXPECT_FALSE(decider.Process("1", &empty, &ignore_prepare));
}

TEST_F(LaneDeciderEntryTest, Process_OffsetLane_Rejects) {
  // |l| above 3.5 fails LaneDeciderInit, so the public Process rejects.
  ScnStage::KeepNearestLane(scn_.view());
  ScnStage::ShiftCenterY(scn_.view(), 4.0);
  ASSERT_TRUE(scn_.Build());
  ASSERT_GT(std::fabs(ScnStage::CurrentL(scn_.frame())), 3.5);
  auto internal = scn_.internal();
  LaneDecider decider(internal);
  EXPECT_FALSE(decider.Process(scn_.frame()));
}

class LaneBreakDeciderEntryTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scn_.Warm(12));
    ASSERT_TRUE(scn_.Build());
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
};

TEST_F(LaneBreakDeciderEntryTest, Process_NullFrame_Rejects) {
  auto internal = scn_.internal();
  LaneBreakDecider decider(internal);
  EXPECT_FALSE(decider.Process(nullptr));
}

TEST_F(LaneBreakDeciderEntryTest, Process_NoDrivableLine_Rejects) {
  // A freshly built frame has no drivable line, so the search rejects.
  auto internal = scn_.internal();
  LaneBreakDecider decider(internal);
  EXPECT_EQ(scn_.frame()->FindDriveReferenceLineInfo(), nullptr);
  EXPECT_FALSE(decider.Process(scn_.frame()));
}

TEST_F(LaneBreakDeciderEntryTest, Process_AfterLaneFollow_Succeeds) {
  auto scenario = scn_.Make(pnc::ScenarioType::LANE_FOLLOW);
  ASSERT_NE(scenario, nullptr);
  ASSERT_EQ(scenario->Process(scn_.frame(), &trajectory_), Scenario::Status::PROCESSING);
  auto internal = scn_.internal();
  LaneBreakDecider decider(internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
}

TEST_F(LaneBreakDeciderEntryTest, Process_EmergencyLaneAndBlockingObstacles) {
  // Exercise emergency lane check, stop decision, static obstacle, and moving
  // obstacle within min_distance_to_static_obstacle in LaneBreakDecider.
  auto cur = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(cur, nullptr);
  cur->set_drivable(true);
  cur->set_cost(0.0);
  auto internal = scn_.internal();
  LaneBreakDecider decider(internal);

  // 1) Emergency lane -> sets status = FOLLOW
  ScnStage::MutableLine(cur)->set_is_emergency_lane(true);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(internal->planning_status().lane_break_decider_status().status(),
            LaneBreakDeciderStatus::FOLLOW);

  // 2) Normal lane with stop decision on path_decision
  ScnStage::MutableLine(cur)->set_is_emergency_lane(false);
  const double ego_end_s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), cur, 98001, ego_end_s + 20.0, 0.0, 0.0, 0.0,
      0.0, true, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(scn_.Build());
  cur = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(cur, nullptr);
  cur->set_drivable(true);
  cur->set_cost(0.0);
  ScnStage::PushObstaclesOffLanes(scn_.frame(), {"98001"});
  auto* obs = cur->path_decision()->Find("98001");
  ASSERT_NE(obs, nullptr);
  ObjectDecisionType stop_dec;
  stop_dec.mutable_stop();
  cur->path_decision()->SetLongitudinalDecision("98001", stop_dec);
  cur->mutable_st_graph_data()->LoadData(
      {&obs->st_boundary()}, scn_.frame()->planning_start_point(),
      SpeedLimit(), {"98001"}, 20.0, 100.0);
  for (int i = 0; i <= 55; ++i) {
    EXPECT_TRUE(decider.Process(scn_.frame()));
  }
  EXPECT_EQ(internal->planning_status().lane_break_decider_status().status(),
            LaneBreakDeciderStatus::FOLLOW);

  // 3) Moving obstacle inside min_distance_to_static_obstacle -> false
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), cur, 98002, ego_end_s + 15.0, 0.0, 10.0, 0.0,
      0.0, false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(scn_.Build());
  cur = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(cur, nullptr);
  cur->set_drivable(true);
  cur->set_cost(0.0);
  ScnStage::PushObstaclesOffLanes(scn_.frame(), {"98002"});
  auto* mov_obs = cur->path_decision()->Find("98002");
  ASSERT_NE(mov_obs, nullptr);
  cur->path_decision()->SetLongitudinalDecision("98002", stop_dec);
  cur->mutable_st_graph_data()->LoadData(
      {&mov_obs->st_boundary()}, scn_.frame()->planning_start_point(),
      SpeedLimit(), {"98002"}, 20.0, 100.0);
  EXPECT_TRUE(decider.Process(scn_.frame()));
}

class LaneChangeSpeedDeciderTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scn_.Warm(8));
    ASSERT_TRUE(scn_.Build());
    ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
        FLAGS_lane_decider_default_config_file, &config_));
  }

  using State = std::array<double, 3>;
  using Obs = std::pair<State, double>;

  ScnStage scn_;
  LaneDeciderConfig config_;
};

TEST_F(LaneDeciderEntryTest, Process_WithoutSpeedGate_WalksLaterChecks) {
  // A held paddle jumps straight to LANE_CHANGE and skips the later checks.
  scn_.view()->lane_change_by_paddle->lane_change_trigger = false;
  scn_.view()->lane_change_by_paddle->lane_change_command_from_panel = 0;
  ASSERT_TRUE(scn_.Build());
  LaneDeciderConfig config;
  ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
      FLAGS_lane_decider_default_config_file, &config));
  config.set_enable_lane_change_ego_speed(false);
  config.set_enable_lane_change_traffic_light(false);
  config.set_enable_lane_change_reference_line_short(false);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  auto* status = internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));

  // Prepare with an old timestamp reaches the space search when a change is wanted.
  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  status->set_path_id(scn_.frame()->ego_lane_id());
  LaneDecider prepare(config, internal);
  EXPECT_TRUE(prepare.Process(scn_.frame()));
}

TEST_F(LaneDeciderEntryTest, Process_PrepareStatus_SelectsOrReturns) {
  auto internal = scn_.internal();
  auto* status = internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  status->set_path_id(scn_.frame()->ego_lane_id());
  LaneDecider decider(internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  const auto after = status->status();
  EXPECT_TRUE(after == LaneChangeStatus::LANE_FOLLOW ||
              after == LaneChangeStatus::LANE_CHANGE_PREPARE ||
              after == LaneChangeStatus::LANE_CHANGE);
}

TEST_F(LaneDeciderEntryTest, Process_ChangeStatus_ChecksSpace) {
  auto internal = scn_.internal();
  auto* status = internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE);
  status->set_timestamp(pnc::Time::NowInSeconds());
  status->set_path_id("not-the-ego-lane");
  LaneDecider decider(internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
}

TEST_F(LaneChangeSpeedDeciderTest, EmptyTargetLane_Accepts) {
  LaneChangeSpeedDecider decider(config_);
  State feasible{0.0, 0.0, 0.0};
  EXPECT_TRUE(decider.Process(scn_.frame(), {}, Obs{{0.0, 0.0, 0.0}, 0.0},
                              State{50.0, 20.0, 0.0}, &feasible, false));
}

TEST_F(LaneChangeSpeedDeciderTest, ClearGap_AcceptsASample) {
  // A short vehicle far behind leaves a gap, so a sample is costed and kept.
  LaneChangeSpeedDecider decider(config_);
  const State init{100.0, 15.0, 0.0};
  std::vector<Obs> target{{State{20.0, 15.0, 0.0}, 5.0}};
  const Obs no_front{State{0.0, 0.0, 0.0}, 0.0};
  State feasible{0.0, 0.0, 0.0};
  EXPECT_TRUE(decider.Process(scn_.frame(), target, no_front, init, &feasible, true));
}

TEST_F(LaneChangeSpeedDeciderTest, OverlappingFastObstacle_Rejects) {
  // A long vehicle sitting on the ego blocks every sample. Its speed is
  // well above the static-obstacle threshold, so the forced slow-down
  // does not turn the reject into an accept.
  LaneChangeSpeedDecider decider(config_);
  const State init{80.0, 20.0, 0.0};
  std::vector<Obs> target{{State{init[0] + 1.0, 20.0, 0.0}, 80.0}};
  const Obs front{State{init[0] + 40.0, 15.0, 0.0}, 5.0};
  State feasible{0.0, 0.0, 0.0};
  EXPECT_FALSE(decider.Process(scn_.frame(), target, front, init, &feasible, false));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
