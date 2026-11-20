#include <functional>

#include "gtest/gtest.h"
#include "support/d_replay_driver.h"
#include "support/d_scene.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Toll-gate stage handoff. Scenario entry of a far / offset stop line is
// covered by the replay fixture below; these cases run the stage itself.
class TollGateStageTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(12)); }

  void SetMode(bool etc) {
    scn_.view()->platoon_state->set_platoon_toll_station_mode_set(
        etc ? pnc::PlatoonState::MODE_ETC : pnc::PlatoonState::MODE_MANUAL);
  }

  Scenario::Status Run(Scenario* scenario) {
    return scenario->Process(scn_.frame(), &trajectory_);
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
};

TEST_F(TollGateStageTest, StopCommand_EntersStopStage) {
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_STOP);
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON_TOLL_GATE);
  ASSERT_NE(scenario, nullptr);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::TOLL_GATE_CREEP_STAGE);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::TOLL_GATE_STOP_STAGE);
}

TEST_F(TollGateStageTest, CreepCommand_StaysCreep) {
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP);
  DScene::AddTollStopLine(scn_.view(), 25.0, 0.0);
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON_TOLL_GATE);
  ASSERT_NE(scenario, nullptr);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::TOLL_GATE_CREEP_STAGE);
}

TEST_F(TollGateStageTest, NearStopLine_EntersStopStage) {
  SetMode(false);
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  DScene::AddTollStopLine(scn_.view(), 25.0, 0.0);
  DScene::SetTollGate(scn_.view(), 1, 1);
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON_TOLL_GATE);
  ASSERT_NE(scenario, nullptr);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::TOLL_GATE_STOP_STAGE);
}

TEST_F(TollGateStageTest, EtcRaisedBarrier_StaysCreep) {
  // ETC stops only while the barrier is lowered. A raised arm is a pass.
  SetMode(true);
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  DScene::AddTollStopLine(scn_.view(), 25.0, 0.0);
  DScene::SetTollGate(scn_.view(), 1, 1);
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON_TOLL_GATE);
  ASSERT_NE(scenario, nullptr);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::TOLL_GATE_CREEP_STAGE);
}

TEST_F(TollGateStageTest, EtcLoweredBarrier_EntersStopStage) {
  SetMode(true);
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  DScene::AddTollStopLine(scn_.view(), 25.0, 0.0);
  DScene::SetTollGate(scn_.view(), 1, 0);
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON_TOLL_GATE);
  ASSERT_NE(scenario, nullptr);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::TOLL_GATE_STOP_STAGE);
}

TEST_F(TollGateStageTest, LateralStopLine_StaysCreep) {
  SetMode(false);
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  DScene::AddTollStopLine(scn_.view(), 25.0, 12.0);
  ASSERT_TRUE(scn_.Build());
  auto scenario = scn_.Make(pnc::ScenarioType::PLATOON_TOLL_GATE);
  ASSERT_NE(scenario, nullptr);

  EXPECT_EQ(Run(scenario.get()), Scenario::Status::PROCESSING);
  EXPECT_EQ(scenario->current_stage_type(), pnc::StageType::TOLL_GATE_CREEP_STAGE);
}

TEST_F(TollGateStageTest, StopStage_StopCommand_StaysStop) {
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_STOP);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::TOLL_GATE_STOP_STAGE);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::PROCESSING);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::TOLL_GATE_STOP_STAGE);
}

TEST_F(TollGateStageTest, StopStage_CreepCommand_FinishesToCreep) {
  scn_.view()->platoon_state->set_toll_gate_control_req(
      pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP);
  ASSERT_TRUE(scn_.Build());
  auto stage = scn_.Open(pnc::StageType::TOLL_GATE_STOP_STAGE);
  ASSERT_NE(stage, nullptr);
  EXPECT_EQ(stage->Process(scn_.frame(), &trajectory_), Stage::Status::FINISHED);
  EXPECT_EQ(stage->next_stage_type(), pnc::StageType::TOLL_GATE_CREEP_STAGE);
}

class TollGateEntryTest : public ::testing::Test {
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

TEST_F(TollGateEntryTest, NearStopLine_EntersTollScenario) {
  auto trace = Run(40, [](int frame, LocalView* view) {
    if (frame >= 15) DScene::AddTollStopLine(view, frame < 30 ? 25.0 : 90.0, 0.0);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 17, 29))
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 33, 40)) << trace.Summary();
}

TEST_F(TollGateEntryTest, LateralStopLine_DoesNotEnterTollScenario) {
  auto trace = Run(30, [](int frame, LocalView* view) {
    if (frame >= 10) DScene::AddTollStopLine(view, 25.0, 12.0);
  });
  EXPECT_EQ(trace.FirstScenario(pnc::ScenarioType::PLATOON_TOLL_GATE), -1)
      << trace.Summary();
}

TEST_F(TollGateEntryTest, StopCommand_EntersStopStage) {
  auto trace = Run(40, [](int frame, LocalView* view) {
    view->platoon_state->set_toll_gate_control_req(
        frame >= 12 && frame < 30 ? pnc::PlatoonState::TOLL_GATE_CONTROL_STOP
                                  : pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 14, 30))
      << trace.Summary();
  EXPECT_GE(trace.FirstStage(pnc::StageType::TOLL_GATE_STOP_STAGE, 12), 12)
      << trace.Summary();
}

TEST_F(TollGateEntryTest, CreepCommand_DoesNotEnterStopStage) {
  auto trace = Run(30, [](int frame, LocalView* view) {
    view->platoon_state->set_toll_gate_control_req(
        frame >= 12 ? pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP
                    : pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 14, 30))
      << trace.Summary();
  EXPECT_EQ(trace.FirstStage(pnc::StageType::TOLL_GATE_STOP_STAGE, 12), -1)
      << trace.Summary();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
