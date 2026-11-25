#include "patterns/pattern_fsm.h"

#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/plt_platoon_fixture.h"

namespace deepway {
namespace planning {
namespace test {

// PatternFsm only reads LeadVehicle::is_valided(). planning.cc resets the
// leader when vehicle_pos is 0 before Update; these tests do the same.
class PatternFsmPairs : public PlatoonFixture {
 protected:
  void SetUp() override {
    PlatoonFixture::SetUp();
    fsm_ = PatternFsm::Instance();
    ASSERT_TRUE(fsm_->Init(internal_));
    ASSERT_EQ(fsm_->pattern_type(), PatternType::AUTONOMY);
  }

  LeaderSample Fresh(int vehicle_pos, int id) {
    LeaderSample sample;
    sample.t = t_;
    t_ += 0.1;
    sample.vehicle_pos = vehicle_pos;
    sample.has_vehicle_pos = true;
    sample.id = id;
    return sample;
  }

  // Valid leader at the reserved id for vehicle_pos, then one fsm step.
  void PushValid(const LeaderSample& sample) {
    PushLeader(sample, CaptureFlags());
    ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  }

  void Step(const LeaderSample& sample, pnc::PlatoonState::State state, bool leader_on) {
    if (leader_on) {
      PushValid(sample);
    } else if (sample.vehicle_pos == 0) {
      ASSERT_TRUE(ApplyEgo(sample, CaptureFlags()));
      LeadVehicle::Instance()->reset();
    } else {
      LeaderSample missing = sample;
      missing.with_leader = false;
      PushLeader(missing, CaptureFlags());
      ASSERT_FALSE(LeadVehicle::Instance()->is_valided());
    }
    pnc::PlatoonState platoon_state = MakePlatoonState(sample);
    platoon_state.set_state(state);
    ASSERT_TRUE(fsm_->Update(platoon_state, MakeLeadVehicles(sample)));
  }

  // FOLLOW_PLATOONING plus a valid pos-1 leader enters platoon and follow mode.
  void EnterPlatoon() {
    Step(Fresh(1, 99990), pnc::PlatoonState::FOLLOW_PLATOONING, true);
    ASSERT_EQ(fsm_->pattern_type(), PatternType::PLATOON);
    ASSERT_EQ(fsm_->platoon_mode(), PlatoonMode::FOLLOW_MODE);
  }

  void ForceAutonomy() {
    if (fsm_->pattern_type() != PatternType::PLATOON) {
      return;
    }
    // READY is a terminal state and is not FOLLOW_LEAVE_OPERATION.
    Step(Fresh(1, 99990), pnc::PlatoonState::READY, true);
    ASSERT_EQ(fsm_->pattern_type(), PatternType::AUTONOMY);
  }

  static bool EntersPlatoon(pnc::PlatoonState::State state, bool leader_on) {
    const bool joining = state == pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE ||
                         state == pnc::PlatoonState::FOLLOW_PLATOONING;
    return joining && leader_on;
  }

  static bool LeavesPlatoon(pnc::PlatoonState::State state, bool leader_on) {
    const bool terminal = state == pnc::PlatoonState::READY ||
                          state == pnc::PlatoonState::FOLLOW_JOIN_OPERATION ||
                          state == pnc::PlatoonState::FOLLOW_JOIN_FAILURE ||
                          state == pnc::PlatoonState::FAILURE || !leader_on;
    return terminal && state != pnc::PlatoonState::FOLLOW_LEAVE_OPERATION;
  }

  PatternFsm* fsm_ = nullptr;
  double t_ = 10.0;
};

// vehicle_pos 0 drops the leader, so a follow state cannot enter platoon.
TEST_F(PatternFsmPairs, VehiclePosZeroKeepsAutonomy) {
  Step(Fresh(0, 99990), pnc::PlatoonState::FOLLOW_PLATOONING, false);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
  EXPECT_EQ(fsm_->pattern_type(), PatternType::AUTONOMY);
  EXPECT_EQ(fsm_->platoon_mode(), PlatoonMode::FOLLOW_MODE);
}

// vehicle_pos 1 selects id 99990. A matching leader enters platoon.
TEST_F(PatternFsmPairs, VehiclePosOneMatchingLeaderEntersPlatoon) {
  Step(Fresh(1, 99990), pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE, true);
  EXPECT_EQ(fsm_->pattern_type(), PatternType::PLATOON);
  EXPECT_EQ(fsm_->platoon_mode(), PlatoonMode::TAIL_JOINING);
}

// The other join arm: FOLLOW_PLATOONING with a valid leader also enters.
TEST_F(PatternFsmPairs, PlatooningWithValidLeaderEntersPlatoon) {
  Step(Fresh(1, 99990), pnc::PlatoonState::FOLLOW_PLATOONING, true);
  EXPECT_EQ(fsm_->pattern_type(), PatternType::PLATOON);
}

// Join manoeuvre without a leader stays in autonomy (valid-leader arm is false).
TEST_F(PatternFsmPairs, JoinManoeuvreWithoutLeaderStaysAutonomy) {
  Step(Fresh(1, 99990), pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE, false);
  EXPECT_EQ(fsm_->pattern_type(), PatternType::AUTONOMY);
}

// vehicle_pos 2 selects 99991. 99990 is in range but is the wrong slot, so
// PushValid must not run: that id is not a valid leader.
TEST_F(PatternFsmPairs, VehiclePosTwoRejectsFirstReservedId) {
  LeaderSample wrong = Fresh(2, 99990);
  PushLeader(wrong, CaptureFlags());
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
  pnc::PlatoonState platoon_state = MakePlatoonState(wrong);
  platoon_state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  ASSERT_TRUE(fsm_->Update(platoon_state, MakeLeadVehicles(wrong)));
  EXPECT_EQ(fsm_->pattern_type(), PatternType::AUTONOMY);

  LeaderSample match = Fresh(2, 99991);
  PushLeader(match, CaptureFlags());
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  platoon_state = MakePlatoonState(match);
  platoon_state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  ASSERT_TRUE(fsm_->Update(platoon_state, MakeLeadVehicles(match)));
  EXPECT_EQ(fsm_->pattern_type(), PatternType::PLATOON);
}

// Every platoon state, with and without a leader, from autonomy.
TEST_F(PatternFsmPairs, AutonomyDecisionCoversEachState) {
  const pnc::PlatoonState::State states[] = {
      pnc::PlatoonState::OFF,
      pnc::PlatoonState::REJECT,
      pnc::PlatoonState::READY,
      pnc::PlatoonState::LEADER_JOIN_INVITATION,
      pnc::PlatoonState::LEADER_JOIN_COMMAND,
      pnc::PlatoonState::LEADER_JOIN_COMPLETE,
      pnc::PlatoonState::LEADER_PLATOONING,
      pnc::PlatoonState::LEADER_JOIN_FAILURE,
      pnc::PlatoonState::LEADER_LEAVE_MANOEUVRE,
      pnc::PlatoonState::LEADER_LEAVE_OPERATION,
      pnc::PlatoonState::LEADER_LEAVE_FAILURE,
      pnc::PlatoonState::FOLLOW_JOIN_OPERATION,
      pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE,
      pnc::PlatoonState::FOLLOW_PLATOONING,
      pnc::PlatoonState::FOLLOW_JOIN_FAILURE,
      pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE,
      pnc::PlatoonState::FOLLOW_LEAVE_OPERATION,
      pnc::PlatoonState::FOLLOW_LEAVE_FAILURE,
      pnc::PlatoonState::FAILURE,
  };
  for (bool leader_on : {true, false}) {
    for (auto state : states) {
      ForceAutonomy();
      Step(Fresh(1, 99990), state, leader_on);
      const PatternType expect =
          EntersPlatoon(state, leader_on) ? PatternType::PLATOON : PatternType::AUTONOMY;
      EXPECT_EQ(fsm_->pattern_type(), expect)
          << "state " << state << " leader " << leader_on;
    }
  }
}

// Every platoon state, with and without a leader, starting from platoon.
TEST_F(PatternFsmPairs, PlatoonDecisionCoversEachState) {
  const pnc::PlatoonState::State states[] = {
      pnc::PlatoonState::OFF,
      pnc::PlatoonState::REJECT,
      pnc::PlatoonState::READY,
      pnc::PlatoonState::LEADER_JOIN_INVITATION,
      pnc::PlatoonState::LEADER_JOIN_COMMAND,
      pnc::PlatoonState::LEADER_JOIN_COMPLETE,
      pnc::PlatoonState::LEADER_PLATOONING,
      pnc::PlatoonState::LEADER_JOIN_FAILURE,
      pnc::PlatoonState::LEADER_LEAVE_MANOEUVRE,
      pnc::PlatoonState::LEADER_LEAVE_OPERATION,
      pnc::PlatoonState::LEADER_LEAVE_FAILURE,
      pnc::PlatoonState::FOLLOW_JOIN_OPERATION,
      pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE,
      pnc::PlatoonState::FOLLOW_PLATOONING,
      pnc::PlatoonState::FOLLOW_JOIN_FAILURE,
      pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE,
      pnc::PlatoonState::FOLLOW_LEAVE_OPERATION,
      pnc::PlatoonState::FOLLOW_LEAVE_FAILURE,
      pnc::PlatoonState::FAILURE,
  };
  for (bool leader_on : {true, false}) {
    for (auto state : states) {
      EnterPlatoon();
      Step(Fresh(1, 99990), state, leader_on);
      const PatternType expect =
          LeavesPlatoon(state, leader_on) ? PatternType::AUTONOMY : PatternType::PLATOON;
      EXPECT_EQ(fsm_->pattern_type(), expect)
          << "state " << state << " leader " << leader_on;
    }
  }
}

// Leave manoeuvre keeps platoon while the leader is valid, and the sub-mode
// becomes tail departure. Losing the leader on that state does leave platoon.
TEST_F(PatternFsmPairs, LeaveManoeuvreDependsOnLeader) {
  EnterPlatoon();
  Step(Fresh(1, 99990), pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE, true);
  EXPECT_EQ(fsm_->pattern_type(), PatternType::PLATOON);
  EXPECT_EQ(fsm_->platoon_mode(), PlatoonMode::TAIL_DEPARTURE);

  EnterPlatoon();
  Step(Fresh(1, 99990), pnc::PlatoonState::FOLLOW_LEAVE_MANOEUVRE, false);
  EXPECT_EQ(fsm_->pattern_type(), PatternType::AUTONOMY);
}

// Leave operation keeps platoon even when vehicle_pos 0 has cleared the leader.
TEST_F(PatternFsmPairs, LeaveOperationKeepsPlatoonAtPosZero) {
  EnterPlatoon();
  LeaderSample sample = Fresh(0, 99990);
  ASSERT_TRUE(ApplyEgo(sample, CaptureFlags()));
  LeadVehicle::Instance()->reset();
  pnc::PlatoonState platoon_state = MakePlatoonState(sample);
  platoon_state.set_state(pnc::PlatoonState::FOLLOW_LEAVE_OPERATION);
  platoon_state.set_vehicle_pos(0);
  ASSERT_TRUE(fsm_->Update(platoon_state, MakeLeadVehicles(sample)));
  EXPECT_EQ(fsm_->pattern_type(), PatternType::PLATOON);
  EXPECT_EQ(fsm_->platoon_mode(), PlatoonMode::TAIL_DEPARTURE);
}

// AUTONOMY_MODE, EMERGENCY_MODE, MID_JOINING, EXTERNAL_JOINING and MID_DEPARTURE
// have no assignment in PlatoonFsm::Update, so the switch default is unreachable.
// LevelTwoPlusFsm never leaves ICA, so its ACC, IPA and default arms are too.
// PatternFsm never assigns L2_PLUS, so that Update arm is unreachable.

}  // namespace test
}  // namespace planning
}  // namespace deepway
