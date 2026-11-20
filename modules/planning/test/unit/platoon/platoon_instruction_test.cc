#include <cmath>
#include <memory>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"
#include "support/plt_platoon_fixture.h"
#include "vehicle_signal.pb.h"

namespace deepway {
namespace planning {
namespace test {

class PlatoonInstructionTest : public PlatoonFixture {
 protected:
  void SetUp() override {
    PlatoonFixture::SetUp();
    // v2v extra headway ramps 0.01 per Update and survives across tests.
    LeadVehicle::Instance()->reset();
    LeaderSample ego;
    ego.t = 1.0;
    ego.ego_speed = 0.0;
    ASSERT_TRUE(ApplyEgo(ego, CaptureFlags()));
    pnc::PlatoonState state;
    state.set_state(pnc::PlatoonState::OFF);
    pnc::LeadVehicles leads;
    for (int i = 0; i < 120; ++i) {
      PlatoonInstruction::Instance()->Update(state, leads, internal_);
    }
  }

  // Three samples so the speed median filter settles on this value.
  static void SetSpeed(double speed_mps) {
    for (int i = 0; i < 3; ++i) {
      LeaderSample ego;
      ego.t = 5.0 + 0.1 * i;
      ego.ego_speed = speed_mps;
      ASSERT_TRUE(ApplyEgo(ego, CaptureFlags()));
    }
  }

  static pnc::LeadVehicle* AddBody(pnc::LeadVehicles* leads, int id) {
    pnc::LeadVehicle* leader = leads->add_lead_vehicles();
    leader->set_id(id);
    return leader;
  }
};

TEST_F(PlatoonInstructionTest, OffState_IsInvalidAndUsesDefaults) {
  SetSpeed(0.0);
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::OFF);
  state.set_target_speed(0.0);
  state.set_time_headway(1.0);
  state.set_toll_gate_control_req(pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  pnc::LeadVehicles leads;
  PlatoonInstruction::Instance()->Update(state, leads, internal_);

  EXPECT_FALSE(PlatoonInstruction::Instance()->is_valid());
  EXPECT_EQ(PlatoonInstruction::Instance()->command().toll_gate_control_req(),
            PlatoonCommand::TOLL_GATE_CONTROL_NONE);
  EXPECT_FALSE(PlatoonInstruction::Instance()->command().manual_emergency_brake());
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(),
              ExpectedTimeHeadway(0.0, 1.0, false, 0.0), 1e-9);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().min_safe_following_distance(),
              ExpectedMinDistance(false), 1e-9);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().target_speed(),
              FLAGS_default_cruise_speed, 1e-9);
}

TEST_F(PlatoonInstructionTest, ActiveStates_AreValidTerminalStatesAreNot) {
  pnc::LeadVehicles leads;
  const pnc::PlatoonState::State inactive[] = {
      pnc::PlatoonState::OFF, pnc::PlatoonState::REJECT, pnc::PlatoonState::READY,
      pnc::PlatoonState::FAILURE};
  for (auto state_value : inactive) {
    pnc::PlatoonState state;
    state.set_state(state_value);
    PlatoonInstruction::Instance()->Update(state, leads, internal_);
    EXPECT_FALSE(PlatoonInstruction::Instance()->is_valid()) << state_value;
  }
  const pnc::PlatoonState::State active[] = {
      pnc::PlatoonState::FOLLOW_PLATOONING, pnc::PlatoonState::LEADER_PLATOONING,
      pnc::PlatoonState::FOLLOW_JOIN_MANOEUVRE};
  for (auto state_value : active) {
    pnc::PlatoonState state;
    state.set_state(state_value);
    PlatoonInstruction::Instance()->Update(state, leads, internal_);
    EXPECT_TRUE(PlatoonInstruction::Instance()->is_valid()) << state_value;
  }
}

TEST_F(PlatoonInstructionTest, TollGateCommand_NoneCreepStopAndUnknown) {
  pnc::LeadVehicles leads;
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);

  state.set_toll_gate_control_req(pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().toll_gate_control_req(),
            PlatoonCommand::TOLL_GATE_CONTROL_NONE);

  state.set_toll_gate_control_req(pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().toll_gate_control_req(),
            PlatoonCommand::TOLL_GATE_CONTROL_CREEP);

  state.set_toll_gate_control_req(pnc::PlatoonState::TOLL_GATE_CONTROL_STOP);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().toll_gate_control_req(),
            PlatoonCommand::TOLL_GATE_CONTROL_STOP);
}

TEST_F(PlatoonInstructionTest, ManualEmergencyBrake_RoundTrips) {
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_vehicle_pos(1);
  pnc::LeadVehicles off;
  AddBody(&off, 99990)->mutable_vehicle_body_info()->set_manual_emergency_brake(
      false);
  PlatoonInstruction::Instance()->Update(state, off, internal_);
  EXPECT_FALSE(PlatoonInstruction::Instance()->command().manual_emergency_brake());

  pnc::LeadVehicles on;
  AddBody(&on, 99990)->mutable_vehicle_body_info()->set_manual_emergency_brake(
      true);
  PlatoonInstruction::Instance()->Update(state, on, internal_);
  EXPECT_TRUE(PlatoonInstruction::Instance()->command().manual_emergency_brake());
}

TEST_F(PlatoonInstructionTest, TimeHeadwayAndMinDistance_FollowDocumentedPolicy) {
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_time_headway(1.0);
  state.set_target_speed(72.0);
  pnc::LeadVehicles leads;

  SetSpeed(36.0 / 3.6);
  const double cruise = pnc::TruckStateProvider::speed();
  ASSERT_GT(cruise * 3.6, 10.0);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(),
              ExpectedTimeHeadway(cruise, 1.0, false, 0.0), 1e-6);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().min_safe_following_distance(),
              ExpectedMinDistance(false), 1e-9);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().target_speed(), 20.0, 1e-9);

  // Below 10 kph the headway term is zero; distance stays the default.
  SetSpeed(5.0 / 3.6);
  ASSERT_LT(pnc::TruckStateProvider::speed() * 3.6, 10.0);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(), 0.0, 1e-9);

  // Configured headway is clamped into [min, max] before the +1.2 offset.
  SetSpeed(36.0 / 3.6);
  const double cruise_again = pnc::TruckStateProvider::speed();
  state.set_time_headway(0.1);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(),
              ExpectedTimeHeadway(cruise_again, 0.1, false, 0.0), 1e-6);
  state.set_time_headway(10.0);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(),
              ExpectedTimeHeadway(cruise_again, 10.0, false, 0.0), 1e-6);

  // Ego speed is clamped to 90 kph before the headway slope.
  SetSpeed(120.0 / 3.6);
  state.set_time_headway(1.0);
  const double fast = pnc::TruckStateProvider::speed();
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(),
              ExpectedTimeHeadway(fast, 1.0, false, 0.0), 1e-6);

  internal_->mutable_planning_status()->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::PLATOON_TOLL_GATE);
  SetSpeed(36.0 / 3.6);
  const double toll_speed = pnc::TruckStateProvider::speed();
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().min_safe_following_distance(),
              ExpectedMinDistance(true), 1e-9);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(),
              ExpectedTimeHeadway(toll_speed, 1.0, true, 0.0), 1e-6);

  internal_->mutable_planning_status()->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::LANE_FOLLOW);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().min_safe_following_distance(),
              ExpectedMinDistance(false), 1e-9);
}

TEST_F(PlatoonInstructionTest, ModifySafeDistance_OverridesComputedValue) {
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  pnc::LeadVehicles leads;
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().min_safe_following_distance(),
              ExpectedMinDistance(false), 1e-9);
  PlatoonInstruction::Instance()->modify_safe_following_distance(12.5);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().min_safe_following_distance(),
              12.5, 1e-9);
}

TEST_F(PlatoonInstructionTest, ReservedLeader_PositionalIdBeatsFallback) {
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_vehicle_pos(2);

  pnc::LeadVehicles only_fallback;
  AddBody(&only_fallback, 99990)
      ->mutable_vehicle_body_info()
      ->set_manual_emergency_brake(true);
  AddBody(&only_fallback, 99992)
      ->mutable_vehicle_body_info()
      ->set_manual_emergency_brake(false);
  PlatoonInstruction::Instance()->Update(state, only_fallback, internal_);
  // 99991 is missing, so the code falls back to 99990.
  EXPECT_TRUE(PlatoonInstruction::Instance()->command().manual_emergency_brake());

  pnc::LeadVehicles positional;
  AddBody(&positional, 99990)
      ->mutable_vehicle_body_info()
      ->set_manual_emergency_brake(true);
  AddBody(&positional, 99991)
      ->mutable_vehicle_body_info()
      ->set_manual_emergency_brake(false);
  PlatoonInstruction::Instance()->Update(state, positional, internal_);
  EXPECT_FALSE(PlatoonInstruction::Instance()->command().manual_emergency_brake());

  pnc::LeadVehicles neither;
  AddBody(&neither, 99992)
      ->mutable_vehicle_body_info()
      ->set_manual_emergency_brake(true);
  PlatoonInstruction::Instance()->Update(state, neither, internal_);
  EXPECT_FALSE(PlatoonInstruction::Instance()->command().manual_emergency_brake());
  EXPECT_EQ(PlatoonInstruction::Instance()->command().lane_change_direction(),
            PlatoonCommand::FORWARD);
}

TEST_F(PlatoonInstructionTest, BodyLights_RoundTrip) {
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_vehicle_pos(1);
  pnc::LeadVehicles leads;
  auto* body = AddBody(&leads, 99990)->mutable_vehicle_body_info();
  body->set_left_turn_signal(true);
  body->set_right_turn_signal(false);
  body->set_emergency_light_signal(true);
  body->set_low_beam_signal(true);
  body->set_high_beam_signal(false);
  body->set_front_fog_light(true);
  body->set_wiper(static_cast<uint32_t>(pnc::WIPER_MANUAL_LOW));
  body->set_wiper_valid(true);
  body->set_horn(static_cast<uint32_t>(pnc::HORN_AIR));
  body->set_ipts_leadveh_weight_learn_set(true);
  body->set_ipts_flw_vehrnd_set(pnc::GEAR_D);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  const PlatoonCommand& command = PlatoonInstruction::Instance()->command();
  EXPECT_EQ(command.lane_change_direction(), PlatoonCommand::LEFT);
  EXPECT_TRUE(command.emergency_light());
  EXPECT_TRUE(command.low_beam());
  EXPECT_FALSE(command.high_beam());
  EXPECT_FALSE(command.overtake_light());
  EXPECT_TRUE(command.front_fog_light());
  EXPECT_EQ(command.wiper(), pnc::WIPER_MANUAL_LOW);
  EXPECT_TRUE(command.wiper_valid());
  EXPECT_EQ(command.horn(), pnc::HORN_AIR);
  EXPECT_TRUE(command.ipts_leadveh_weight_learn_set());
  EXPECT_EQ(command.gear_request(), pnc::GEAR_D);

  body->set_left_turn_signal(false);
  body->set_right_turn_signal(true);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().lane_change_direction(),
            PlatoonCommand::RIGHT);

  body->set_left_turn_signal(false);
  body->set_right_turn_signal(false);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().lane_change_direction(),
            PlatoonCommand::FORWARD);
}

// Both turn signals are an illegal combination. LeadVehicle forces TURN_NONE.
// PlatoonInstruction has no branch for it and keeps the previous direction.
TEST_F(PlatoonInstructionTest, DISABLED_BothTurnSignals_ClearLaneChange) {
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_vehicle_pos(1);
  pnc::LeadVehicles leads;
  auto* body = AddBody(&leads, 99990)->mutable_vehicle_body_info();
  body->set_left_turn_signal(true);
  body->set_right_turn_signal(false);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  ASSERT_EQ(PlatoonInstruction::Instance()->command().lane_change_direction(),
            PlatoonCommand::LEFT);

  body->set_left_turn_signal(true);
  body->set_right_turn_signal(true);
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  // Input: left and right signals both true after a LEFT command.
  // Expected: FORWARD (no lane change), matching LeadVehicle TURN_NONE.
  // Actual: the previous LEFT is left unchanged.
  EXPECT_EQ(PlatoonInstruction::Instance()->command().lane_change_direction(),
            PlatoonCommand::FORWARD);
}

TEST_F(PlatoonInstructionTest, TollModeAndEpb_RoundTrip) {
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  pnc::LeadVehicles leads;
  const pnc::PlatoonState::PlatoonTollStationModeSet modes[] = {
      pnc::PlatoonState::MODE_NULL, pnc::PlatoonState::MODE_MANUAL,
      pnc::PlatoonState::MODE_CARD, pnc::PlatoonState::MODE_ETC,
      pnc::PlatoonState::MODE_NO, pnc::PlatoonState::MODE_UNKNOWN};
  const PlatoonCommand::PlatoonTollStationModeSet expect_modes[] = {
      PlatoonCommand::MODE_NULL, PlatoonCommand::MODE_MANUAL,
      PlatoonCommand::MODE_CARD, PlatoonCommand::MODE_ETC,
      PlatoonCommand::MODE_NO, PlatoonCommand::MODE_UNKNOWN};
  for (int i = 0; i < 6; ++i) {
    state.set_platoon_toll_station_mode_set(modes[i]);
    PlatoonInstruction::Instance()->Update(state, leads, internal_);
    EXPECT_EQ(PlatoonInstruction::Instance()->command().platoon_toll_station_mode_set(),
              expect_modes[i]);
  }

  const pnc::PlatoonState::PlatoonEpbMode epb[] = {
      pnc::PlatoonState::EPB_NULL, pnc::PlatoonState::EPB_PARKING,
      pnc::PlatoonState::EPB_RELEASE_PARKING, pnc::PlatoonState::EPB_RESERVED};
  const PlatoonCommand::PlatoonEpbMode expect_epb[] = {
      PlatoonCommand::EPB_NULL, PlatoonCommand::EPB_PARKING,
      PlatoonCommand::EPB_RELEASE_PARKING, PlatoonCommand::EPB_RESERVED};
  for (int i = 0; i < 4; ++i) {
    state.set_platoon_epb_mode_req(epb[i]);
    PlatoonInstruction::Instance()->Update(state, leads, internal_);
    EXPECT_EQ(PlatoonInstruction::Instance()->command().platoon_epb_mode_req(),
              expect_epb[i]);
  }
}

TEST_F(PlatoonInstructionTest, NegativeTargetSpeed_UsesDefaultCruise) {
  SetSpeed(0.0);
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_target_speed(-5.0);
  state.set_vehicle_id("ego-7");
  state.set_vehicle_pos(3);
  pnc::LeadVehicles leads;
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().target_speed(),
              FLAGS_default_cruise_speed, 1e-9);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().ego_vehicle_id(), "ego-7");
  EXPECT_EQ(PlatoonInstruction::Instance()->command().ego_position_in_platoon(), 3);
}

TEST_F(PlatoonInstructionTest, V2vLost_RampsExtraHeadway) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 3; ++i) {
    LeaderSample lost;
    lost.t = 5.0 + 0.1 * i;
    lost.lead_acc = -99.0;
    lost.ego_speed = 36.0 / 3.6;
    PushLeader(lost, flags);
  }
  ASSERT_TRUE(LeadVehicle::Instance()->is_v2v_lost());
  const double speed = pnc::TruckStateProvider::speed();
  ASSERT_GT(speed * 3.6, 10.0);

  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_time_headway(1.0);
  pnc::LeadVehicles leads;
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  // One frame moves the extra headway by at most 0.01 s.
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(),
              ExpectedTimeHeadway(speed, 1.0, false, 0.01), 1e-6);
}

// At exactly 10 kph the comment keeps T_hw at 0 and lets min distance cover
// the gap. The code only special-cases v < 10, so real headway goes negative.
TEST_F(PlatoonInstructionTest, DISABLED_Exactly10Kph_TimeHeadwayStaysZero) {
  SetSpeed(10.0 / 3.6);
  pnc::PlatoonState state;
  state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
  state.set_time_headway(1.0);
  pnc::LeadVehicles leads;
  PlatoonInstruction::Instance()->Update(state, leads, internal_);
  // Input: ego speed = 10 kph, cfg headway 1.0, no toll, v2v connected.
  // Expected: 0, same as every speed at or below 10 kph.
  // Actual: 0 - d_min / (10/3.6), which is negative.
  EXPECT_NEAR(PlatoonInstruction::Instance()->command().time_headway(), 0.0, 1e-6);
}

class PlatoonHornTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(runner_.Init("replay/l4_37376_lc_cancel.rec.gz"));
    ASSERT_EQ(runner_.Run(nullptr, 6), 6);
    ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
    ASSERT_NE(LeadVehicle::Instance()->obstacle_ptr(), nullptr);
    ASSERT_TRUE(snapshot_.Build(runner_.feeder()->local_view()));
    leader_ = snapshot_.frame()->GetPlatoonLeaderReferenceLineInfo();
    ASSERT_NE(leader_, nullptr);
    internal_ = std::make_shared<PlanningInternal>();
  }

  void SetEgoSpeed(double speed_mps) {
    const double t = PlanningTestEnv::SimTime();
    const auto pose = pnc::TruckStateProvider::localize_pose();
    for (int i = 0; i < 3; ++i) {
      ATruckStateHelper::Ego ego;
      ego.x = pose.x;
      ego.y = pose.y;
      ego.heading = pose.heading;
      ego.speed = speed_mps;
      ego.timestamp = t;
      ASSERT_TRUE(ATruckStateHelper::Apply(ego));
    }
    PlanningTestEnv::SetSimTime(t);
  }

  void SetLeaderHorn(pnc::HornType horn) {
    pnc::PlatoonState state;
    state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
    state.set_vehicle_pos(1);
    state.set_time_headway(1.0);
    pnc::LeadVehicles leads;
    auto* body = leads.add_lead_vehicles()->mutable_vehicle_body_info();
    leads.mutable_lead_vehicles(0)->set_id(99990);
    body->set_horn(static_cast<uint32_t>(horn));
    PlatoonInstruction::Instance()->Update(state, leads, internal_);
  }

  Obstacle* AddCutIn(const std::string& id, int perception_id,
                     pnc::PerceptionObstacle::Type type, double speed,
                     double start_l, double end_l, bool occ,
                     double start_s = -1.0e5, double end_s = 1.0e5) {
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.set_type(type);
    perception.mutable_position()->set_x(20.0);
    perception.mutable_position()->set_y(start_l);
    perception.set_heading(0.0);
    perception.mutable_velocity()->set_x(speed);
    perception.mutable_velocity()->set_y(0.0);
    perception.set_length(4.0);
    perception.set_width(2.0);
    perception.set_height(1.5);
    perception.set_is_debug_obstacle(1);
    Obstacle obstacle(id, perception, false, false, occ);
    Obstacle* stored = leader_->path_decision()->AddObstacle(obstacle);
    planning::SLBoundary boundary;
    boundary.set_start_s(start_s);
    boundary.set_end_s(end_s);
    boundary.set_start_l(start_l);
    boundary.set_end_l(end_l);
    stored->set_sl_boundary(boundary);
    return stored;
  }

  // Same s split UpdateHornRequest uses: gap is ahead of ego, parallel overlaps ego.
  void GapS(double* ego_rear, double* ego_front, double* leader_start) {
    const auto& tractor_sl = leader_->tractor_sl_boundary();
    *ego_front = tractor_sl.end_s();
    *ego_rear = leader_->trailer_sl_boundary_vailed()
                    ? leader_->trailer_sl_boundary().start_s()
                    : tractor_sl.start_s();
    pnc::Vec2d leader_xy(LeadVehicle::Instance()->current_path_point().x(),
                         LeadVehicle::Instance()->current_path_point().y());
    pnc::SLPoint leader_sl;
    leader_->reference_line().XYToSL(leader_xy, &leader_sl);
    planning::SLBoundary box;
    if (leader_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(), &box)) {
      *leader_start = box.start_s();
    } else {
      *leader_start = leader_sl.s() + LeadVehicle::Instance()->length() / 2.0;
    }
  }

  // Update() reloads the leader horn. A bare horn request would merge with
  // the previous cut-in result still stored on the command.
  void Request(const PlanningStatus& status, pnc::HornType leader_horn) {
    SetLeaderHorn(leader_horn);
    PlatoonInstruction::Instance()->UpdateHornRequest(snapshot_.frame(), status);
  }

  PlanningReplayRunner runner_;
  FrameSnapshot snapshot_;
  std::shared_ptr<ReferenceLineInfo> leader_;
  std::shared_ptr<PlanningInternal> internal_;
};

TEST_F(PlatoonHornTest, InactiveOrFarObstacle_DoesNotHonk) {
  SetLeaderHorn(pnc::HORN_OFF);
  PlanningStatus status;
  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::LANE_FOLLOW);
  SetEgoSpeed(20.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);

  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  SetEgoSpeed(1.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);

  SetEgoSpeed(20.0);
  AddCutIn("slow", 11, pnc::PerceptionObstacle::VEHICLE, 0.1, 0.2, 1.0, false);
  AddCutIn("fast", 12, pnc::PerceptionObstacle::VEHICLE, 40.0, 0.2, 1.0, false);
  AddCutIn("occ", 13, pnc::PerceptionObstacle::VEHICLE, 10.0, 0.2, 1.0, true);
  AddCutIn("-1", -1, pnc::PerceptionObstacle::VEHICLE, 10.0, 0.2, 1.0, false);
  AddCutIn("sign", 14, pnc::PerceptionObstacle::SIGN, 0.0, 0.2, 1.0, false);
  const double half =
      pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;
  const double outside = half + 0.6 + 5.0;
  AddCutIn("far", 15, pnc::PerceptionObstacle::VEHICLE, 10.0, outside,
           outside + 1.0, false);
  // Negative l uses the other side of the lateral distance.
  AddCutIn("far_right", 16, pnc::PerceptionObstacle::VEHICLE, 10.0,
           -outside - 1.0, -outside, false);
  const double t0 = PlanningTestEnv::SimTime();
  PlanningTestEnv::SetSimTime(t0 + 2.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);

  SetLeaderHorn(pnc::HORN_OFF);
  PlatoonInstruction::Instance()->UpdateHornRequest(nullptr, status);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);
}

TEST_F(PlatoonHornTest, CutInAndParallel_MergeWithLeaderHorn) {
  PlanningStatus status;
  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  // 5 m/s is above the 10 kph cut-in floor and below the 30 kph air-horn floor.
  SetEgoSpeed(5.0);
  AddCutIn("car", 21, pnc::PerceptionObstacle::VEHICLE, 4.0, 0.2, 1.2, false);
  const double t0 = PlanningTestEnv::SimTime();
  PlanningTestEnv::SetSimTime(t0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);

  PlanningTestEnv::SetSimTime(t0 + 1.2);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_ELECTRIC);

  // 6 s cut-in of a vehicle is an air horn. The 1 s horn expires after 3 s.
  PlanningTestEnv::SetSimTime(t0 + 6.5);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_AIR);

  PlanningTestEnv::SetSimTime(t0 + 6.6);
  Request(status, pnc::HORN_ELECTRIC);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_BOTH);

  PlanningTestEnv::SetSimTime(t0 + 6.7);
  Request(status, pnc::HORN_BOTH);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_BOTH);
}

TEST_F(PlatoonHornTest, PedestrianAndBicycle_UseElectricHorn) {
  PlanningStatus status;
  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  SetEgoSpeed(20.0);
  AddCutIn("person", 31, pnc::PerceptionObstacle::PEDESTRIAN, 1.5, 0.3, 0.8,
           false);
  const double t0 = PlanningTestEnv::SimTime();
  PlanningTestEnv::SetSimTime(t0 + 1.5);
  Request(status, pnc::HORN_OFF);
  // First observation starts the timer, so one call is not enough.
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);
  PlanningTestEnv::SetSimTime(t0 + 3.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_ELECTRIC);

  // Park the pedestrian outside the gap so the parallel bicycle is the only track.
  planning::SLBoundary away;
  away.set_start_s(-1.0e5);
  away.set_end_s(1.0e5);
  away.set_start_l(40.0);
  away.set_end_l(42.0);
  leader_->path_decision()->Find("person")->set_sl_boundary(away);

  double ego_rear = 0.0;
  double ego_front = 0.0;
  double leader_start = 0.0;
  GapS(&ego_rear, &ego_front, &leader_start);
  ASSERT_GT(ego_front, ego_rear + 0.5);
  // End at the ego front so the box overlaps the body but not the gap ahead.
  const double beside_s0 = ego_rear + 0.2;
  const double beside_s1 = ego_front;
  ASSERT_FALSE(beside_s0 < leader_start && beside_s1 > ego_front);
  const double half =
      pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;
  const double bicycle_buffer = 1.5;
  const double lateral = half + bicycle_buffer + 0.1;
  AddCutIn("bike", 32, pnc::PerceptionObstacle::BICYCLE, 8.0, lateral,
           lateral + 0.5, false, beside_s0, beside_s1);
  SetEgoSpeed(20.0);
  const double t1 = t0 + 4.0;
  PlanningTestEnv::SetSimTime(t1);
  Request(status, pnc::HORN_OFF);
  PlanningTestEnv::SetSimTime(t1 + 21.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_AIR);
  // The 3 s horn has expired and the parallel track already honked.
  PlanningTestEnv::SetSimTime(t1 + 25.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);
}

TEST_F(PlatoonHornTest, LostTrack_DoesNotReuseOldCutInTimer) {
  PlanningStatus status;
  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  SetEgoSpeed(20.0);
  Obstacle* car =
      AddCutIn("car", 41, pnc::PerceptionObstacle::VEHICLE, 10.0, 0.2, 1.0, false);
  const double t0 = PlanningTestEnv::SimTime();
  PlanningTestEnv::SetSimTime(t0);
  Request(status, pnc::HORN_OFF);
  PlanningTestEnv::SetSimTime(t0 + 1.2);
  Request(status, pnc::HORN_OFF);
  EXPECT_NE(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);

  planning::SLBoundary away;
  away.set_start_s(-1.0e5);
  away.set_end_s(1.0e5);
  away.set_start_l(50.0);
  away.set_end_l(52.0);
  car->set_sl_boundary(away);
  PlanningTestEnv::SetSimTime(t0 + 12.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);

  planning::SLBoundary back;
  back.set_start_s(-1.0e5);
  back.set_end_s(1.0e5);
  back.set_start_l(0.2);
  back.set_end_l(1.0);
  car->set_sl_boundary(back);
  Request(status, pnc::HORN_OFF);
  // A cleaned track starts again. An uncleared 6 s timer would honk immediately.
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);
}

TEST_F(PlatoonHornTest, PedestrianCutIn_SecondHornIsElectric) {
  PlanningStatus status;
  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  SetEgoSpeed(5.0);
  AddCutIn("person6", 51, pnc::PerceptionObstacle::PEDESTRIAN, 1.2, 0.2, 0.6,
           false);
  // A box that crosses l = 0 has zero lateral distance. Park it before the
  // 6 s check so only the pedestrian horn remains.
  Obstacle* astride =
      AddCutIn("astride", 53, pnc::PerceptionObstacle::VEHICLE, 4.0, -0.3, 0.3,
               false);
  const double t0 = PlanningTestEnv::SimTime();
  PlanningTestEnv::SetSimTime(t0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);
  planning::SLBoundary away;
  away.set_start_s(-1.0e5);
  away.set_end_s(1.0e5);
  away.set_start_l(40.0);
  away.set_end_l(42.0);
  astride->set_sl_boundary(away);
  // Past 6 s the pedestrian cut-in uses the electric horn.
  PlanningTestEnv::SetSimTime(t0 + 6.5);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_ELECTRIC);
}

TEST_F(PlatoonHornTest, ParallelBelow60Kph_DoesNotHonk) {
  PlanningStatus status;
  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  SetEgoSpeed(10.0);
  double ego_rear = 0.0;
  double ego_front = 0.0;
  double leader_start = 0.0;
  GapS(&ego_rear, &ego_front, &leader_start);
  const double half =
      pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;
  const double lateral = half + 0.6 + 0.1;
  AddCutIn("beside", 52, pnc::PerceptionObstacle::VEHICLE, 8.0, lateral,
           lateral + 0.4, false, ego_rear + 0.2, ego_front);
  const double t0 = PlanningTestEnv::SimTime();
  PlanningTestEnv::SetSimTime(t0);
  Request(status, pnc::HORN_OFF);
  PlanningTestEnv::SetSimTime(t0 + 21.0);
  Request(status, pnc::HORN_OFF);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);
}

TEST_F(PlatoonHornTest, InvalidOrNullFrame_DoesNotHonk) {
  PlanningStatus status;
  status.mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  pnc::PlatoonState off;
  off.set_state(pnc::PlatoonState::OFF);
  pnc::LeadVehicles leads;
  PlatoonInstruction::Instance()->Update(off, leads, internal_);
  EXPECT_FALSE(PlatoonInstruction::Instance()->is_valid());
  PlatoonInstruction::Instance()->UpdateHornRequest(snapshot_.frame(), status);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);

  SetLeaderHorn(pnc::HORN_OFF);
  EXPECT_TRUE(PlatoonInstruction::Instance()->is_valid());
  PlatoonInstruction::Instance()->UpdateHornRequest(nullptr, status);
  EXPECT_EQ(PlatoonInstruction::Instance()->command().horn(), pnc::HORN_OFF);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
