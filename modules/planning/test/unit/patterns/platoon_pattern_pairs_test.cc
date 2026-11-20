#include <functional>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "support/d_replay_driver.h"
#include "support/d_scene.h"

namespace deepway {
namespace planning {
namespace test {

// Arms of PlatoonPattern that the recorded platoon tests do not enter:
// the lane-follow case itself, an invalid lane mark, and a toll exit into
// autonomy. L4-37376, hooks edit the view before each cycle.
class PlatoonPatternPairs : public ::testing::Test {
 protected:
  using Edit = std::function<void(int frame, LocalView* view)>;

  void SetUp() override {
    saved_mark_ = FLAGS_set_current_lane_mark_invalid;
    ASSERT_TRUE(driver_.Init("replay/l4_37376_lc_cancel.rec.gz"));
  }

  void TearDown() override { FLAGS_set_current_lane_mark_invalid = saved_mark_; }

  DScene::Trace Run(int frames, const Edit& edit) {
    DScene::Trace trace;
    driver_.Run(frames,
                [&](int f, double, LocalView* view) { edit(f, view); },
                [&](int, double, const ADCTrajectory& traj) { trace.Add(traj); });
    return trace;
  }

  static void Control(LocalView* view) {
    DScene::SetHnp(view, pnc::HNPStatus::HNP_CONTROL);
    view->chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(false);
    view->chassis_info->mutable_vehicle_body_info()->set_sim_traffic_light(false);
  }

  DReplayDriver driver_;
  bool saved_mark_ = false;
};

// Still in lane follow on the first cycle: MRM 2/3, the brake and the remote
// flag each select emergency stop. MRM 1 selects pull-over instead.
TEST_F(PlatoonPatternPairs, LaneFollowMrm2EntersEmergencyStop) {
  auto trace = Run(6, [](int, LocalView* view) {
    DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_2);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 0, 6)) << trace.Summary();
}

TEST_F(PlatoonPatternPairs, LaneFollowMrm3EntersEmergencyStop) {
  auto trace = Run(6, [](int, LocalView* view) {
    DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_3);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 0, 6)) << trace.Summary();
}

TEST_F(PlatoonPatternPairs, LaneFollowManualBrakeEntersEmergencyStop) {
  auto trace = Run(6, [](int, LocalView* view) {
    Control(view);
    view->chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(true);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 0, 6)) << trace.Summary();
}

TEST_F(PlatoonPatternPairs, LaneFollowRemoteStopEntersEmergencyStop) {
  auto trace = Run(6, [](int, LocalView* view) {
    Control(view);
    view->chassis_info->mutable_vehicle_body_info()->set_sim_traffic_light(true);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 0, 6)) << trace.Summary();
}

TEST_F(PlatoonPatternPairs, LaneFollowMrm1EntersPullOver) {
  auto trace = Run(6, [](int, LocalView* view) {
    DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER, 0, 6)) << trace.Summary();
}

// Once the scenario is platoon, MRM 1 with a bad lane mark stops instead of
// pulling over. The same mark, already in pull-over, also escalates to stop.
TEST_F(PlatoonPatternPairs, Mrm1WithInvalidMarkingEntersEmergencyStop) {
  auto trace = Run(16, [](int f, LocalView* view) {
    Control(view);
    if (f >= 8) {
      FLAGS_set_current_lane_mark_invalid = true;
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(7), pnc::ScenarioType::PLATOON) << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 8, 16)) << trace.Summary();
}

TEST_F(PlatoonPatternPairs, PullOverInvalidMarkingEscalatesToEmergencyStop) {
  auto trace = Run(20, [](int f, LocalView* view) {
    Control(view);
    if (f >= 6) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
    }
    FLAGS_set_current_lane_mark_invalid = f >= 12;
  });
  EXPECT_EQ(trace.ScenarioAt(8), pnc::ScenarioType::EMERGENCY_PULL_OVER) << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 12, 20)) << trace.Summary();
}

// Emergency stop plus MRM 1 stays there while the lane mark is invalid.
TEST_F(PlatoonPatternPairs, EstopMrm1WithInvalidMarkingStaysEmergencyStop) {
  auto trace = Run(18, [](int f, LocalView* view) {
    Control(view);
    if (f < 8) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_2);
    } else {
      FLAGS_set_current_lane_mark_invalid = true;
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(4), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 8, 18)) << trace.Summary();
}

// Clearing the toll command while the fsm is already autonomy selects lane
// follow. Control after pull-over does the same once the pattern is autonomy.
TEST_F(PlatoonPatternPairs, TollExitWithReadyEntersLaneFollow) {
  auto trace = Run(24, [](int f, LocalView* view) {
    Control(view);
    view->platoon_state->set_toll_gate_control_req(
        f < 12 ? pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP
               : pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
    if (f >= 12) {
      DScene::SetPlatoon(view, pnc::PlatoonState::READY, 1);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(8), pnc::ScenarioType::PLATOON_TOLL_GATE) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(16), pnc::ScenarioType::LANE_FOLLOW) << trace.Summary();
  EXPECT_EQ(trace.at(16).pattern, PatternType::AUTONOMY);
}

TEST_F(PlatoonPatternPairs, PullOverReturnsToLaneFollowWhenAutonomy) {
  auto trace = Run(22, [](int f, LocalView* view) {
    Control(view);
    if (f >= 6 && f < 14) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
    }
    if (f >= 14) {
      DScene::SetPlatoon(view, pnc::PlatoonState::READY, 1);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(10), pnc::ScenarioType::EMERGENCY_PULL_OVER) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(18), pnc::ScenarioType::LANE_FOLLOW) << trace.Summary();
}

// A stop line behind the truck is skipped. One that is only behind does not
// open the toll scenario.
TEST_F(PlatoonPatternPairs, StopLineBehindEgoDoesNotEnterToll) {
  auto trace = Run(12, [](int f, LocalView* view) {
    Control(view);
    if (f >= 6) {
      DScene::AddTollStopLine(view, -40.0, 0.0);
    }
  });
  EXPECT_EQ(trace.FirstScenario(pnc::ScenarioType::PLATOON_TOLL_GATE), -1) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(8), pnc::ScenarioType::PLATOON) << trace.Summary();
}

// Leave-operation drops the leader line. A stop line on the current line is
// still inside the toll window, so the scenario enters the toll gate.
TEST_F(PlatoonPatternPairs, StopLineDuringLeaveUsesCurrentLine) {
  auto trace = Run(16, [](int f, LocalView* view) {
    Control(view);
    if (f >= 8) {
      view->platoon_state->set_state(pnc::PlatoonState::FOLLOW_LEAVE_OPERATION);
      view->lead_vehicles->clear_lead_vehicles();
      DScene::AddTollStopLine(view, 25.0, 0.0);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(7), pnc::ScenarioType::PLATOON) << trace.Summary();
  const int toll = trace.FirstScenario(pnc::ScenarioType::PLATOON_TOLL_GATE, 8);
  EXPECT_GE(toll, 8) << trace.Summary();
  EXPECT_LE(toll, 11) << trace.Summary();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
