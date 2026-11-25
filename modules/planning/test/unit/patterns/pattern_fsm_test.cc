#include "patterns/pattern_fsm.h"

#include <memory>

#include "gtest/gtest.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "support/d_replay_driver.h"
#include "support/d_scene.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// PlatoonFsm / LevelTwoPlusFsm are plain state machines: no Planning needed.
class PlatoonFsmTest : public ::testing::Test {
 protected:
  void SetUp() override {
    internal_ = std::make_shared<PlanningInternal>();
    fsm_.Init(internal_, PlatoonFsmConfig());
  }

  PlatoonMode Step(pnc::PlatoonState::State state) {
    pnc::PlatoonState platoon_state;
    platoon_state.set_state(state);
    EXPECT_TRUE(fsm_.Update(platoon_state));
    return fsm_.platoon_mode();
  }

  std::shared_ptr<PlanningInternal> internal_;
  PlatoonFsm fsm_;
};

TEST_F(PlatoonFsmTest, DefaultsToFollowMode) {
  EXPECT_EQ(fsm_.platoon_mode(), PlatoonMode::FOLLOW_MODE);
}

TEST_F(PlatoonFsmTest, FollowModeStaysOnPlatooning) {
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PlatoonMode::FOLLOW_MODE);
}

TEST_F(PlatoonFsmTest, FollowModeIgnoresUnrelatedStates) {
  EXPECT_EQ(Step(pnc::PlatoonState::READY), PlatoonMode::FOLLOW_MODE);
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_JOIN_FAILURE), PlatoonMode::FOLLOW_MODE);
}

TEST_F(PlatoonFsmTest, JoinManoeuvreEntersTailJoiningUntilPlatooning) {
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE), PlatoonMode::TAIL_JOINING);
  // Other states do not end the joining phase.
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_JOIN_OPERATION), PlatoonMode::TAIL_JOINING);
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PlatoonMode::FOLLOW_MODE);
}

TEST_F(PlatoonFsmTest, LeaveManoeuvreOrOperationEntersTailDeparture) {
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE), PlatoonMode::TAIL_DEPARTURE);
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_LEAVE_OPERATION), PlatoonMode::TAIL_DEPARTURE);
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PlatoonMode::FOLLOW_MODE);
}

TEST_F(PlatoonFsmTest, LeaveOperationEntersTailDepartureDirectly) {
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_LEAVE_OPERATION), PlatoonMode::TAIL_DEPARTURE);
}

TEST_F(PlatoonFsmTest, TailDepartureReturnsToFollowOnLeaveFailure) {
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE), PlatoonMode::TAIL_DEPARTURE);
  EXPECT_EQ(Step(pnc::PlatoonState::READY), PlatoonMode::TAIL_DEPARTURE);
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_LEAVE_FAILURE), PlatoonMode::FOLLOW_MODE);
}

TEST(LevelTwoPlusFsmTest, StaysInIcaMode) {
  LevelTwoPlusFsm fsm;
  fsm.Init(std::make_shared<PlanningInternal>(), LevelTwoPlusFsmConfig());
  EXPECT_EQ(fsm.level_two_plus_mode(), LevelTwoPlusMode::ICA);
  EXPECT_TRUE(fsm.Update());
  EXPECT_EQ(fsm.level_two_plus_mode(), LevelTwoPlusMode::ICA);
}

// PatternFsm is a singleton shared with Planning; warm up with a few replay
// frames so LeadVehicle holds a valid leader.
class PatternFsmTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(driver_.Init("replay/l4_37376_lc_cancel.rec.gz"));
    ASSERT_EQ(driver_.Run(5, nullptr, nullptr), 5);
    ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
    fsm_ = PatternFsm::Instance();
  }

  PatternType Step(pnc::PlatoonState::State state) {
    pnc::PlatoonState platoon_state;
    platoon_state.set_state(state);
    EXPECT_TRUE(fsm_->Update(platoon_state, lead_vehicles_));
    return fsm_->pattern_type();
  }

  DReplayDriver driver_;
  PatternFsm* fsm_ = nullptr;
  pnc::LeadVehicles lead_vehicles_;
};

TEST_F(PatternFsmTest, FollowerWithValidLeaderEntersPlatoon) {
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE), PatternType::PLATOON);
}

TEST_F(PatternFsmTest, FollowerWithoutLeaderStaysAutonomy) {
  LeadVehicle::Instance()->reset();
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PatternType::AUTONOMY);
}

TEST_F(PatternFsmTest, AutonomyIgnoresReadyAndLeaderStates) {
  EXPECT_EQ(Step(pnc::PlatoonState::READY), PatternType::AUTONOMY);
  EXPECT_EQ(Step(pnc::PlatoonState::LEADER_PLATOONING), PatternType::AUTONOMY);
}

TEST_F(PatternFsmTest, PlatoonFallsBackToAutonomyOnTerminalStates) {
  for (auto state : {pnc::PlatoonState::READY, pnc::PlatoonState::FOLLOW_JOIN_OPERATION,
                     pnc::PlatoonState::FOLLOW_JOIN_FAILURE, pnc::PlatoonState::FAILURE}) {
    ASSERT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PatternType::PLATOON);
    EXPECT_EQ(Step(state), PatternType::AUTONOMY) << "state " << state;
  }
}

TEST_F(PatternFsmTest, PlatoonFallsBackWhenLeaderLost) {
  ASSERT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PatternType::PLATOON);
  LeadVehicle::Instance()->reset();
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PatternType::AUTONOMY);
}

TEST_F(PatternFsmTest, LeaveOperationKeepsPlatoonEvenWithoutLeader) {
  ASSERT_EQ(Step(pnc::PlatoonState::FOLLOW_PLATOONING), PatternType::PLATOON);
  LeadVehicle::Instance()->reset();
  EXPECT_EQ(Step(pnc::PlatoonState::FOLLOW_LEAVE_OPERATION), PatternType::PLATOON);
  EXPECT_EQ(fsm_->platoon_mode(), PlatoonMode::TAIL_DEPARTURE);
}

TEST_F(PatternFsmTest, PlatoonModeFollowsPlatoonStateOnlyInPlatoonPattern) {
  // Autonomy pattern does not advance the platoon sub state machine.
  LeadVehicle::Instance()->reset();
  ASSERT_EQ(Step(pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE), PatternType::AUTONOMY);
  EXPECT_EQ(fsm_->platoon_mode(), PlatoonMode::FOLLOW_MODE);
}

TEST_F(PatternFsmTest, LevelTwoPlusModeIsIca) {
  EXPECT_EQ(fsm_->level_two_plus_mode(), LevelTwoPlusMode::ICA);
}

TEST_F(PatternFsmTest, DistanceToFirstLeaderUsesLeaderId99990) {
  auto internal = std::make_shared<PlanningInternal>();
  ASSERT_TRUE(fsm_->Init(internal));
  const auto ego = pnc::TruckStateProvider::GetTruckState().tractor_state();
  auto* leader = lead_vehicles_.add_lead_vehicles();
  leader->set_id(99990);
  leader->mutable_global_localize_state()->set_x(ego.x() + 30.0);
  leader->mutable_global_localize_state()->set_y(ego.y() + 40.0);
  // A follower in the list must not be taken as the first leader.
  auto* other = lead_vehicles_.add_lead_vehicles();
  other->set_id(99991);
  other->mutable_global_localize_state()->set_x(ego.x() + 1.0);
  other->mutable_global_localize_state()->set_y(ego.y());
  fsm_->CalculateDistanceToFirstLeader(lead_vehicles_);
  EXPECT_NEAR(internal->planning_status().platooning_status()
                  .join_platoon_status().distance_to_leader(), 50.0, 1e-6);
}

TEST_F(PatternFsmTest, DistanceToFirstLeaderIsZeroWithoutLeader99990) {
  auto internal = std::make_shared<PlanningInternal>();
  ASSERT_TRUE(fsm_->Init(internal));
  auto* other = lead_vehicles_.add_lead_vehicles();
  other->set_id(99991);
  other->mutable_global_localize_state()->set_x(1000.0);
  fsm_->CalculateDistanceToFirstLeader(lead_vehicles_);
  EXPECT_NEAR(internal->planning_status().platooning_status()
                  .join_platoon_status().distance_to_leader(), 0.0, 1e-6);
}

TEST_F(PatternFsmTest, InitFailsOnMissingConfig) {
  const std::string saved = FLAGS_pattern_fsm_config_file;
  FLAGS_pattern_fsm_config_file = "/nonexistent/pattern_fsm.pb.txt";
  EXPECT_FALSE(fsm_->Init(std::make_shared<PlanningInternal>()));
  FLAGS_pattern_fsm_config_file = saved;
  EXPECT_TRUE(fsm_->Init(std::make_shared<PlanningInternal>()));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
