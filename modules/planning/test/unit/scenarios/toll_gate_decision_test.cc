#include "gtest/gtest.h"
#include "scenarios/platoon_toll_gate/toll_gate_util.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

using toll_gate::BuildStopDecisionAtStopLine;
using toll_gate::TollGateContext;
using toll_gate::UpdateEtcPassCreepSpeed;
using toll_gate::UpdateTollGateStopDecision;

pnc::ScenarioConfig TollConfig() {
  pnc::ScenarioConfig config;
  auto* toll = config.mutable_platoon_toll_gate_scenario_config();
  toll->set_target_creep_speed(1.67);
  toll->set_etc_pass_creep_speed(1.3);
  toll->set_etc_stop_line_offset(2.2);
  toll->set_non_etc_stop_line_offset(-0.64);
  toll->set_non_etc_min_stop_duration(20.0);
  toll->set_non_etc_confirm_stop_duration(5.0);
  return config;
}

// Stop and creep decisions built from a filled toll-gate context.
class TollGateDecisionTest : public ::testing::Test {};

TEST_F(TollGateDecisionTest, ForceCreep_Passes) {
  TollGateContext context;
  context.force_creep = true;
  context.has_stop_line = true;
  context.stop_line_s = 20.0;
  context.ego_front_edge_s = 10.0;
  PlatoonTollGateStatus status;
  EXPECT_FALSE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
}

TEST_F(TollGateDecisionTest, Etc_LoweredBarrier_Stops) {
  TollGateContext context;
  context.is_etc = true;
  context.barrier_lowered = true;
  context.has_stop_line = true;
  context.stop_line_s = 30.0;
  context.ego_front_edge_s = 10.0;
  context.stop_line_offset = 2.2;
  PlatoonTollGateStatus status;
  EXPECT_TRUE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
}

TEST_F(TollGateDecisionTest, Etc_RaisedBarrier_Passes) {
  TollGateContext context;
  context.is_etc = true;
  context.barrier_lowered = false;
  context.barrier_raised = true;
  context.has_stop_line = true;
  context.stop_line_s = 30.0;
  context.ego_front_edge_s = 10.0;
  context.stop_line_offset = 2.2;
  PlatoonTollGateStatus status;
  EXPECT_FALSE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
}

TEST_F(TollGateDecisionTest, NonEtc_NoStopLine_Passes) {
  TollGateContext context;
  context.is_etc = false;
  context.has_stop_line = false;
  PlatoonTollGateStatus status;
  EXPECT_FALSE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
}

TEST_F(TollGateDecisionTest, NonEtc_Approaching_Stops) {
  // Still moving, and not yet at the stop target: keep the stop decision.
  TollGateContext context;
  context.is_etc = false;
  context.has_stop_line = true;
  context.stop_line_s = 40.0;
  context.stop_line_offset = -0.64;
  context.ego_front_edge_s = 10.0;
  context.ego_speed = 5.0;
  PlatoonTollGateStatus status;
  EXPECT_TRUE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
  EXPECT_FALSE(status.has_non_etc_stop_start_time());
}

TEST_F(TollGateDecisionTest, NonEtc_JustStopped_KeepsWaiting) {
  // Stopped on the target, but the raised-barrier confirm time has not elapsed.
  TollGateContext context;
  context.is_etc = false;
  context.has_stop_line = true;
  context.stop_line_s = 40.0;
  context.stop_line_offset = -0.64;
  context.ego_front_edge_s = context.target_stop_s();
  context.ego_speed = 0.0;
  context.barrier_lowered = false;
  PlatoonTollGateStatus status;
  EXPECT_TRUE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
  EXPECT_TRUE(status.has_non_etc_stop_start_time());
  EXPECT_TRUE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
  EXPECT_FALSE(status.non_etc_stop_finished());
}

TEST_F(TollGateDecisionTest, NonEtc_WaitedLongEnough_Releases) {
  // Stopped long enough with the barrier raised the whole time: release.
  TollGateContext context;
  context.is_etc = false;
  context.has_stop_line = true;
  context.stop_line_s = 40.0;
  context.stop_line_offset = -0.64;
  context.ego_front_edge_s = context.target_stop_s();
  context.ego_speed = 0.0;
  context.barrier_lowered = false;
  PlatoonTollGateStatus status;
  // The test clock can still be near zero, so the wait has to start in the past.
  status.set_non_etc_stop_start_time(-100.0);
  status.set_non_etc_barrier_raised_start_time(-100.0);
  EXPECT_FALSE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
  EXPECT_TRUE(status.non_etc_stop_finished());
}

TEST_F(TollGateDecisionTest, NonEtc_AlreadyFinished_Passes) {
  TollGateContext context;
  context.is_etc = false;
  context.has_stop_line = true;
  context.stop_line_s = 40.0;
  context.ego_front_edge_s = 10.0;
  context.ego_speed = 5.0;
  PlatoonTollGateStatus status;
  status.set_non_etc_stop_finished(true);
  EXPECT_FALSE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
}

TEST_F(TollGateDecisionTest, NonEtc_BarrierBackDown_Restops) {
  // Released, still inside the barrier zone, and the barrier has been down
  // longer than the confirm time: a new stop offset is written.
  TollGateContext context;
  context.is_etc = false;
  context.barrier_lowered = true;
  context.has_stop_line = true;
  context.stop_line_s = 10.0;
  context.stop_line_offset = -0.64;
  context.ego_front_edge_s = 12.0;
  context.ego_speed = 2.0;
  PlatoonTollGateStatus status;
  status.set_non_etc_stop_finished(true);
  status.set_non_etc_release_lowered_start_time(-100.0);
  EXPECT_TRUE(UpdateTollGateStopDecision(&context, TollConfig(), &status));
  EXPECT_TRUE(status.has_non_etc_restop_offset());
  EXPECT_GT(context.stop_line_offset, 0.0);
}

TEST_F(TollGateDecisionTest, EtcCreep_BeforeLine_UsesTarget) {
  TollGateContext context;
  context.is_etc = true;
  context.barrier_raised = false;
  context.barrier_lowered = true;
  context.has_stop_line = true;
  context.stop_line_s = 40.0;
  context.ego_front_edge_s = 10.0;
  PlatoonTollGateStatus status;
  EXPECT_DOUBLE_EQ(UpdateEtcPassCreepSpeed(context, TollConfig(), &status),
                   1.67);
  EXPECT_FALSE(status.etc_passed_stop_line());
}

TEST_F(TollGateDecisionTest, EtcCreep_PastLine_UsesPassSpeed) {
  TollGateContext context;
  context.is_etc = true;
  context.barrier_raised = false;
  context.barrier_lowered = true;
  context.has_stop_line = true;
  context.stop_line_s = 10.0;
  context.ego_front_edge_s = 14.0;
  PlatoonTollGateStatus status;
  EXPECT_DOUBLE_EQ(UpdateEtcPassCreepSpeed(context, TollConfig(), &status),
                   1.3);
  EXPECT_TRUE(status.etc_passed_stop_line());
}

TEST_F(TollGateDecisionTest, StopWall_NullFrame_Fails) {
  TollGateContext context;
  EXPECT_EQ(BuildStopDecisionAtStopLine(context, "toll_wall", nullptr, nullptr),
            -1);
}

class TollGateWallTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(6)); }

  ScnStage scn_;
};

TEST_F(TollGateWallTest, StopWall_NoLine_Skips) {
  ASSERT_TRUE(scn_.Build());
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  TollGateContext context;
  context.has_stop_line = false;
  EXPECT_EQ(BuildStopDecisionAtStopLine(context, "toll_wall", scn_.frame(),
                                        current),
            0);
}

TEST_F(TollGateWallTest, StopWall_OffTheLine_Skips) {
  ASSERT_TRUE(scn_.Build());
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  TollGateContext context;
  context.has_stop_line = true;
  context.stop_line_s = current->reference_line().length() + 50.0;
  EXPECT_EQ(BuildStopDecisionAtStopLine(context, "toll_wall", scn_.frame(),
                                        current),
            0);
}

TEST_F(TollGateWallTest, StopWall_OnTheLine_Builds) {
  ASSERT_TRUE(scn_.Build());
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  TollGateContext context;
  context.has_stop_line = true;
  context.stop_line_s = ScnStage::EgoEndS(scn_.frame()) + 20.0;
  context.stop_line_offset = 0.0;
  EXPECT_GE(BuildStopDecisionAtStopLine(context, "toll_wall", scn_.frame(),
                                        current),
            0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
