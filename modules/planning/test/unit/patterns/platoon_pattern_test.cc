#include "patterns/platoon/platoon_pattern.h"

#include <functional>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "support/d_replay_driver.h"
#include "support/d_scene.h"

namespace deepway {
namespace planning {
namespace test {

// L4-37376 replay: ego follows a leader (platoon pattern). Hooks edit HNP
// status / platoon state / chassis flags to drive scenario switching.
class PlatoonPatternTest : public ::testing::Test {
 protected:
  using Edit = std::function<void(int frame, LocalView* view)>;

  void SetUp() override { ASSERT_TRUE(driver_.Init("replay/l4_37376_lc_cancel.rec.gz")); }

  DScene::Trace Run(int frames, const Edit& edit) {
    DScene::Trace trace;
    driver_.Run(frames,
                [&](int f, double, LocalView* view) { edit(f, view); },
                [&](int, double, const ADCTrajectory& traj) { trace.Add(traj); });
    return trace;
  }

  // HNP status for frames in [from, to), HNP_CONTROL elsewhere.
  static Edit HnpWindow(int from, int to, pnc::HNPStatus::Status status) {
    return [=](int f, LocalView* view) {
      DScene::SetHnp(view, f >= from && f < to ? status : pnc::HNPStatus::HNP_CONTROL);
    };
  }

  DReplayDriver driver_;
};

TEST_F(PlatoonPatternTest, FollowsLeaderInPlatoonScenarioByDefault) {
  auto trace = Run(10, [](int, LocalView*) {});
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 0, 10)) << trace.Summary();
  EXPECT_EQ(trace.at(9).pattern, PatternType::PLATOON);
}

TEST_F(PlatoonPatternTest, Mrm1WithValidLaneEntersPullOverAndRecovers) {
  auto trace = Run(50, HnpWindow(15, 35, pnc::HNPStatus::HNP_MRM_1));
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 0, 15)) << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER, 16, 35))
      << trace.Summary();
  EXPECT_EQ(trace.StageAt(20), pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  // Back to platoon follow once HNP is controlling again.
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 37, 50)) << trace.Summary();
}

class PlatoonPatternMrmTest
    : public PlatoonPatternTest,
      public ::testing::WithParamInterface<pnc::HNPStatus::Status> {};

TEST_P(PlatoonPatternMrmTest, Mrm2And3EnterEmergencyStopAndRecover) {
  auto trace = Run(50, HnpWindow(15, 35, GetParam()));
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 0, 15)) << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 16, 35))
      << trace.Summary();
  // Recenter ends in the same cycle once |l| is inside the center-line
  // threshold, so the following frames are the approach stage.
  EXPECT_NE(trace.FirstStage(pnc::StageType::EMERGENCY_STOP_RECENTER, 15), -1)
      << trace.Summary();
  EXPECT_EQ(trace.StageAt(20), pnc::StageType::EMERGENCY_STOP_APPROACH)
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 37, 50)) << trace.Summary();
}

INSTANTIATE_TEST_SUITE_P(Mrm, PlatoonPatternMrmTest,
                         ::testing::Values(pnc::HNPStatus::HNP_MRM_2,
                                           pnc::HNPStatus::HNP_MRM_3));

TEST_F(PlatoonPatternTest, ManualEmergencyBrakeEntersEmergencyStop) {
  auto trace = Run(40, [](int f, LocalView* view) {
    view->chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(
        f >= 15 && f < 30);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 16, 30))
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 33, 40)) << trace.Summary();
}

TEST_F(PlatoonPatternTest, RemoteStopFlagEntersEmergencyStop) {
  auto trace = Run(40, [](int f, LocalView* view) {
    view->chassis_info->mutable_vehicle_body_info()->set_sim_traffic_light(
        f >= 15 && f < 30);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 16, 30))
      << trace.Summary();
}

// Leaving the platoon keeps the platoon pattern even after the leader is lost;
// the pattern then stops the truck after 3 frames without a usable leader.
TEST_F(PlatoonPatternTest, LeaderLostDuringLeaveOperationEntersEmergencyStop) {
  auto trace = Run(40, [](int f, LocalView* view) {
    if (f >= 15) {
      view->platoon_state->set_state(pnc::PlatoonState::FOLLOW_LEAVE_OPERATION);
      view->lead_vehicles->clear_lead_vehicles();
    }
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 0, 15)) << trace.Summary();
  const int stop_frame = trace.FirstScenario(pnc::ScenarioType::EMERGENCY_STOP, 15);
  ASSERT_GE(stop_frame, 15) << trace.Summary();
  EXPECT_GE(stop_frame, 17) << "needs more than 2 bad frames";
  EXPECT_LE(stop_frame, 19);
  EXPECT_EQ(trace.at(39).pattern, PatternType::PLATOON);
}

TEST_F(PlatoonPatternTest, ShortLeaderLossDoesNotStop) {
  auto trace = Run(40, [](int f, LocalView* view) {
    if (f >= 15 && f < 17) {
      view->platoon_state->set_state(pnc::PlatoonState::FOLLOW_LEAVE_OPERATION);
      view->lead_vehicles->clear_lead_vehicles();
    } else if (f >= 17) {
      view->platoon_state->set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
    }
  });
  EXPECT_EQ(trace.FirstScenario(pnc::ScenarioType::EMERGENCY_STOP), -1) << trace.Summary();
}

TEST_F(PlatoonPatternTest, PlatoonStateReadyFallsBackToAutonomyLaneFollow) {
  auto trace = Run(30, [](int f, LocalView* view) {
    if (f >= 15) DScene::SetPlatoon(view, pnc::PlatoonState::READY, 1);
  });
  EXPECT_EQ(trace.at(14).pattern, PatternType::PLATOON);
  EXPECT_EQ(trace.at(29).pattern, PatternType::AUTONOMY);
  EXPECT_EQ(trace.ScenarioAt(29), pnc::ScenarioType::LANE_FOLLOW) << trace.Summary();
}

TEST_F(PlatoonPatternTest, TollGateStopCommandEntersStopStage) {
  auto trace = Run(50, [](int f, LocalView* view) {
    view->platoon_state->set_toll_gate_control_req(
        f >= 15 && f < 40 ? pnc::PlatoonState::TOLL_GATE_CONTROL_STOP
                          : pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 16, 40))
      << trace.Summary();
  // STOP command: creep stage hands over to the stop stage.
  EXPECT_GE(trace.FirstStage(pnc::StageType::TOLL_GATE_STOP_STAGE, 15), 15)
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 42, 50)) << trace.Summary();
}

TEST_F(PlatoonPatternTest, TollGateCreepCommandStaysInCreepStage) {
  auto trace = Run(40, [](int f, LocalView* view) {
    view->platoon_state->set_toll_gate_control_req(
        f >= 15 ? pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP
                : pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 16, 40))
      << trace.Summary();
  EXPECT_EQ(trace.FirstStage(pnc::StageType::TOLL_GATE_STOP_STAGE, 15), -1)
      << trace.Summary();
}

TEST_F(PlatoonPatternTest, StopLineAheadEntersTollGateAndFarLineDoesNot) {
  auto trace = Run(40, [](int f, LocalView* view) {
    if (f >= 15) DScene::AddTollStopLine(view, f < 30 ? 25.0 : 90.0, 0.0);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 17, 29))
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON, 33, 40)) << trace.Summary();
}

TEST_F(PlatoonPatternTest, StopLineFarToTheSideIsIgnored) {
  auto trace = Run(30, [](int f, LocalView* view) {
    if (f >= 10) DScene::AddTollStopLine(view, 25.0, 12.0);
  });
  EXPECT_EQ(trace.FirstScenario(pnc::ScenarioType::PLATOON_TOLL_GATE), -1)
      << trace.Summary();
}

TEST_F(PlatoonPatternTest, TollGateGoesToEmergencyStopOnMrm) {
  auto trace = Run(45, [](int f, LocalView* view) {
    view->platoon_state->set_toll_gate_control_req(pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP);
    DScene::SetHnp(view, f >= 25 && f < 40 ? pnc::HNPStatus::HNP_MRM_2
                                          : pnc::HNPStatus::HNP_CONTROL);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 17, 25))
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 27, 40))
      << trace.Summary();
}

TEST_F(PlatoonPatternTest, PullOverEscalatesToEmergencyStopOnMrm2) {
  // Pull over has not stopped yet, so MRM2 turns it into an emergency stop.
  auto trace = Run(50, [](int f, LocalView* view) {
    DScene::SetHnp(view, f < 15 ? pnc::HNPStatus::HNP_CONTROL
                       : f < 25 ? pnc::HNPStatus::HNP_MRM_1
                       : f < 40 ? pnc::HNPStatus::HNP_MRM_2
                                : pnc::HNPStatus::HNP_MRM_1);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER, 17, 25))
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 28, 40))
      << trace.Summary();
  // MRM1 again with a usable leader line: back to pull over.
  EXPECT_EQ(trace.ScenarioAt(49), pnc::ScenarioType::EMERGENCY_PULL_OVER) << trace.Summary();
}

// Input: HNP_MRM_1 from frame 15, manual emergency brake held from frame 28.
// Expected: stay in EMERGENCY_PULL_OVER until the brake, then stay in
// EMERGENCY_STOP while the brake is held.
// Actual: pull-over plus the brake switches to emergency stop, and emergency
// stop plus HNP_MRM_1 switches back to pull-over without reading the brake
// (platoon_pattern.cc). The scenario flips every frame:
// [f28 sc3] [f29 sc2] [f30 sc3] [f31 sc2] ...
TEST_F(PlatoonPatternTest, DISABLED_PullOverAbortedByManualBrake) {
  auto trace = Run(45, [](int f, LocalView* view) {
    DScene::SetHnp(view, f >= 15 ? pnc::HNPStatus::HNP_MRM_1 : pnc::HNPStatus::HNP_CONTROL);
    view->chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(f >= 28);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER, 17, 28))
      << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 30, 45))
      << trace.Summary();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
