#include <functional>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "perception_obstacle.pb.h"
#include "support/d_replay_driver.h"
#include "support/d_scene.h"

namespace deepway {
namespace planning {
namespace test {

// AutonomyPattern on L4-37376 with the leader removed. Lane-follow, vehicle
// follow, pull-over and emergency stop are paired in both directions.
class AutonomyPatternPairs : public ::testing::Test {
 protected:
  using Edit = std::function<void(int frame, LocalView* view)>;

  void SetUp() override {
    saved_mark_ = FLAGS_set_current_lane_mark_invalid;
    saved_follow_ = FLAGS_enable_vehicle_follow_scenario;
    ASSERT_TRUE(driver_.Init("replay/l4_37376_lc_cancel.rec.gz"));
  }

  void TearDown() override {
    FLAGS_set_current_lane_mark_invalid = saved_mark_;
    FLAGS_enable_vehicle_follow_scenario = saved_follow_;
  }

  DScene::Trace Run(int frames, const Edit& edit) {
    DScene::Trace trace;
    driver_.Run(frames,
                [&](int f, double, LocalView* view) { edit(f, view); },
                [&](int, double, const ADCTrajectory& traj) { trace.Add(traj); });
    return trace;
  }

  // No leader and no front vehicle, so a bad lane cannot become vehicle follow.
  static void Free(LocalView* view) {
    DScene::DropLeader(view);
    DScene::ClearVehicles(view);
    DScene::SetHnp(view, pnc::HNPStatus::HNP_CONTROL);
    view->chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(false);
    view->chassis_info->mutable_vehicle_body_info()->set_sim_traffic_light(false);
  }

  static void AddFrontTruck(LocalView* view) {
    DScene::AddVehicle(view, 51, 30.0, 0.0, 0.0, 10.0, 12.0, 2.5,
                       pnc::PerceptionObstacle::ST_FREIGHT_HAULER);
  }

  DReplayDriver driver_;
  bool saved_mark_ = false;
  bool saved_follow_ = true;
};

// A valid lane with nothing in front stays in lane follow.
TEST_F(AutonomyPatternPairs, ValidLaneStaysInLaneFollow) {
  auto trace = Run(8, [](int, LocalView* view) { Free(view); });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::LANE_FOLLOW, 0, 8)) << trace.Summary();
  EXPECT_EQ(trace.at(4).pattern, PatternType::AUTONOMY);
}

// The stop counter passes 2 on the third bad frame. Two bad frames do not.
TEST_F(AutonomyPatternPairs, InvalidLaneWithoutTargetStopsOnThirdFrame) {
  auto trace = Run(10, [](int f, LocalView* view) {
    Free(view);
    FLAGS_set_current_lane_mark_invalid = f >= 4;
  });
  EXPECT_EQ(trace.ScenarioAt(5), pnc::ScenarioType::LANE_FOLLOW) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(6), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, TwoInvalidFramesDoNotStop) {
  auto trace = Run(10, [](int f, LocalView* view) {
    Free(view);
    FLAGS_set_current_lane_mark_invalid = f >= 4 && f < 6;
  });
  EXPECT_EQ(trace.FirstScenario(pnc::ScenarioType::EMERGENCY_STOP), -1) << trace.Summary();
}

// A truck ahead on a bad lane enters vehicle follow on the first bad frame.
// With the scenario flag off, the same input stops after three frames.
TEST_F(AutonomyPatternPairs, InvalidLaneWithTargetEntersVehicleFollow) {
  auto trace = Run(6, [](int, LocalView* view) {
    Free(view);
    AddFrontTruck(view);
    FLAGS_set_current_lane_mark_invalid = true;
    FLAGS_enable_vehicle_follow_scenario = true;
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::VEHICLE_FOLLOW, 0, 6)) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, VehicleFollowDisabledStopsInstead) {
  auto trace = Run(8, [](int, LocalView* view) {
    Free(view);
    AddFrontTruck(view);
    FLAGS_set_current_lane_mark_invalid = true;
    FLAGS_enable_vehicle_follow_scenario = false;
  });
  EXPECT_EQ(trace.FirstScenario(pnc::ScenarioType::VEHICLE_FOLLOW), -1) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(2), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

// Turning the vehicle-follow flag off leaves the counter free to pass 2,
// so vehicle follow becomes an emergency stop on the third bad frame.
TEST_F(AutonomyPatternPairs, VehicleFollowFlagOffStopsOnThirdFrame) {
  auto trace = Run(12, [](int f, LocalView* view) {
    Free(view);
    AddFrontTruck(view);
    FLAGS_set_current_lane_mark_invalid = true;
    FLAGS_enable_vehicle_follow_scenario = f < 4;
  });
  EXPECT_EQ(trace.ScenarioAt(1), pnc::ScenarioType::VEHICLE_FOLLOW) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(5), pnc::ScenarioType::VEHICLE_FOLLOW) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(6), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

// Vehicle follow goes back to lane follow once the lane is valid again.
TEST_F(AutonomyPatternPairs, VehicleFollowReturnsToLaneFollow) {
  auto trace = Run(12, [](int f, LocalView* view) {
    Free(view);
    AddFrontTruck(view);
    FLAGS_enable_vehicle_follow_scenario = true;
    FLAGS_set_current_lane_mark_invalid = f < 6;
  });
  EXPECT_EQ(trace.ScenarioAt(2), pnc::ScenarioType::VEHICLE_FOLLOW) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(8), pnc::ScenarioType::LANE_FOLLOW) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, Mrm1EntersPullOverAndRecovers) {
  auto trace = Run(16, [](int f, LocalView* view) {
    Free(view);
    if (f >= 4 && f < 10) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(6), pnc::ScenarioType::EMERGENCY_PULL_OVER) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(12), pnc::ScenarioType::LANE_FOLLOW) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, Mrm2EntersEmergencyStop) {
  auto trace = Run(8, [](int f, LocalView* view) {
    Free(view);
    if (f >= 2) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_2);
    }
  });
  EXPECT_TRUE(trace.AllScenario(pnc::ScenarioType::EMERGENCY_STOP, 2, 8)) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, Mrm3EntersEmergencyStop) {
  auto trace = Run(6, [](int, LocalView* view) {
    Free(view);
    DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_3);
  });
  EXPECT_EQ(trace.ScenarioAt(1), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, ManualBrakeEntersEmergencyStop) {
  auto trace = Run(6, [](int, LocalView* view) {
    Free(view);
    view->chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(true);
  });
  EXPECT_EQ(trace.ScenarioAt(1), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, RemoteStopEntersEmergencyStop) {
  auto trace = Run(6, [](int, LocalView* view) {
    Free(view);
    view->chassis_info->mutable_vehicle_body_info()->set_sim_traffic_light(true);
  });
  EXPECT_EQ(trace.ScenarioAt(1), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

// From vehicle follow, MRM 1 pulls over and MRM 2 stops.
TEST_F(AutonomyPatternPairs, VehicleFollowMrm1EntersPullOver) {
  auto trace = Run(10, [](int f, LocalView* view) {
    Free(view);
    AddFrontTruck(view);
    FLAGS_set_current_lane_mark_invalid = true;
    FLAGS_enable_vehicle_follow_scenario = true;
    if (f >= 3) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(1), pnc::ScenarioType::VEHICLE_FOLLOW) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(4), pnc::ScenarioType::EMERGENCY_PULL_OVER) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, VehicleFollowMrm2EntersEmergencyStop) {
  auto trace = Run(10, [](int f, LocalView* view) {
    Free(view);
    AddFrontTruck(view);
    FLAGS_set_current_lane_mark_invalid = true;
    FLAGS_enable_vehicle_follow_scenario = true;
    if (f >= 3) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_2);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(4), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

// Pull-over that has not reached approach/standby escalates on MRM 2.
TEST_F(AutonomyPatternPairs, PullOverMrm2EscalatesWhenNotStopping) {
  auto trace = Run(14, [](int f, LocalView* view) {
    Free(view);
    if (f < 8) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_1);
    } else {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_2);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(2), pnc::ScenarioType::EMERGENCY_PULL_OVER) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(10), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

// Emergency stop returns to lane follow on a valid lane.
TEST_F(AutonomyPatternPairs, EstopRecoversToLaneFollow) {
  auto trace = Run(12, [](int f, LocalView* view) {
    Free(view);
    if (f < 6) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_2);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(4), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(8), pnc::ScenarioType::LANE_FOLLOW) << trace.Summary();
}

// A bad lane with a target leaves emergency stop into vehicle follow.
TEST_F(AutonomyPatternPairs, EstopRecoversToVehicleFollow) {
  auto trace = Run(12, [](int f, LocalView* view) {
    Free(view);
    AddFrontTruck(view);
    FLAGS_enable_vehicle_follow_scenario = true;
    FLAGS_set_current_lane_mark_invalid = true;
    if (f < 4) {
      DScene::SetHnp(view, pnc::HNPStatus::HNP_MRM_2);
    }
  });
  EXPECT_EQ(trace.ScenarioAt(2), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(6), pnc::ScenarioType::VEHICLE_FOLLOW) << trace.Summary();
}

// A bad lane and no target never leaves emergency stop.
TEST_F(AutonomyPatternPairs, EstopStaysWithoutLaneOrTarget) {
  auto trace = Run(10, [](int, LocalView* view) {
    Free(view);
    FLAGS_set_current_lane_mark_invalid = true;
  });
  EXPECT_EQ(trace.ScenarioAt(4), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
  EXPECT_EQ(trace.ScenarioAt(8), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

// MRM 1 from emergency stop pulls over only while the lane is usable.
TEST_F(AutonomyPatternPairs, EstopMrm1EntersPullOverWhenLaneValid) {
  auto trace = Run(10, [](int f, LocalView* view) {
    Free(view);
    DScene::SetHnp(view, f < 4 ? pnc::HNPStatus::HNP_MRM_2 : pnc::HNPStatus::HNP_MRM_1);
  });
  EXPECT_EQ(trace.ScenarioAt(6), pnc::ScenarioType::EMERGENCY_PULL_OVER) << trace.Summary();
}

TEST_F(AutonomyPatternPairs, EstopMrm1StaysWhenLaneInvalid) {
  auto trace = Run(10, [](int f, LocalView* view) {
    Free(view);
    FLAGS_set_current_lane_mark_invalid = true;
    DScene::SetHnp(view, f < 4 ? pnc::HNPStatus::HNP_MRM_2 : pnc::HNPStatus::HNP_MRM_1);
  });
  EXPECT_EQ(trace.ScenarioAt(6), pnc::ScenarioType::EMERGENCY_STOP) << trace.Summary();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
