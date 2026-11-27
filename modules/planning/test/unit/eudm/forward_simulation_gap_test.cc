/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// Unit tests for forward_simulation_gap.cc: FindGapVehicles, ApplyGapBasedPlanning
// and related helper functions.

#include "tasks/deciders/eudm/eudm.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <cmath>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"

namespace deepway {
namespace planning {
namespace test {

class ForwardSimulationGapTest : public ::testing::Test {
 protected:
  static constexpr double kEgoSpeed = 8.0;

  // Run EUDM with platoon mode - basic version
  static bool RunPlatoon(BScene* scene, int lead_id, double lead_x,
                         double lead_v, std::string* why) {
    scene->ClearObstacles();
    E2Scene::AddCar(scene, lead_id, lead_x, 0.0, lead_v);
    E2Scene::PrimeSpeed(scene, kEgoSpeed);
    E2Scene::UsePlatoon(scene);
    LeadVehicle::Instance()->reset();

    const pnc::TaskConfig config = E2Scene::EudmConfig(true);
    EUDM eudm(config, scene->internal_ptr());
    eudm.Init(config);
    auto line = E2Scene::EgoLine(scene);
    if (line == nullptr) {
      *why = "no ego line";
      return false;
    }
    if (!eudm.Process(line, scene->frame())) {
      *why = "process failed";
      return false;
    }
    return true;
  }

  // Run with additional social vehicles
  static bool RunWithSocialVehicles(BScene* scene, int lead_id, double lead_x,
                                    double lead_v, std::string* why) {
    E2Scene::PrimeSpeed(scene, kEgoSpeed);
    E2Scene::UsePlatoon(scene);
    LeadVehicle::Instance()->reset();

    const pnc::TaskConfig config = E2Scene::EudmConfig(true);
    EUDM eudm(config, scene->internal_ptr());
    eudm.Init(config);
    auto line = E2Scene::EgoLine(scene);
    if (line == nullptr) {
      *why = "no ego line";
      return false;
    }
    if (!eudm.Process(line, scene->frame())) {
      *why = "process failed";
      return false;
    }
    return true;
  }
};

// Test: Basic platoon following without gap vehicles
// Input: ego at 8 m/s, lead 30m ahead at same speed
// Expected: simulation completes successfully
TEST_F(ForwardSimulationGapTest, PlatoonBasic_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  std::string why;
  ASSERT_TRUE(RunPlatoon(&scene, 901, 30.0, kEgoSpeed, &why)) << why;
  SUCCEED() << "Basic platoon simulation completed";
}

// Test: Cut-in vehicle between ego and lead
// Input: lead 40m ahead, cut-in vehicle 20m ahead in adjacent lane
// Expected: simulation exercises gap front reassignment logic
TEST_F(ForwardSimulationGapTest, CutInBetweenEgoAndLead_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 40.0, 0.0, 6.0);   // Lead
  E2Scene::AddCar(&scene, 902, 20.0, 3.6, 5.0);   // Cut-in in left lane
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 40.0, 6.0, &why)) << why;
  SUCCEED() << "Cut-in scenario completed";
}

// Test: Static vehicle blocking ego lane
// Input: lead 50m ahead, static vehicle 25m ahead in ego lane
// Expected: exercises static blocking relaxation logic
TEST_F(ForwardSimulationGapTest, StaticBlocking_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 50.0, 0.0, 8.0);   // Lead
  E2Scene::AddCar(&scene, 902, 25.0, 0.0, 0.0);   // Static blocking
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 50.0, 8.0, &why)) << why;
  SUCCEED() << "Static blocking scenario completed";
}

// Test: Gap rear vehicle blocking merge
// Input: lead 30m ahead, vehicle in adjacent lane behind ego
// Expected: exercises gap rear detection logic
TEST_F(ForwardSimulationGapTest, GapRearBlocking_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 30.0, 0.0, 8.0);   // Lead
  E2Scene::AddCar(&scene, 902, -10.0, 3.6, 7.0);  // Gap rear in left lane
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 30.0, 8.0, &why)) << why;
  SUCCEED() << "Gap rear scenario completed";
}

// Test: Fast cut-in from adjacent lane
// Input: lead 35m ahead, fast cut-in at 15m ahead, moving faster
// Expected: exercises catch-up check logic
TEST_F(ForwardSimulationGapTest, FastCutIn_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 35.0, 0.0, 6.0);   // Lead
  E2Scene::AddCar(&scene, 902, 15.0, 3.6, 12.0);  // Fast cut-in
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 35.0, 6.0, &why)) << why;
  SUCCEED() << "Fast cut-in scenario completed";
}

// Test: Multiple vehicles in gap scenario
// Input: lead, cut-in, and gap rear all present
// Expected: complex gap assignment logic exercised
TEST_F(ForwardSimulationGapTest, MultipleVehicles_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 40.0, 0.0, 6.0);   // Lead
  E2Scene::AddCar(&scene, 902, 18.0, 3.6, 5.0);   // Cut-in front
  E2Scene::AddCar(&scene, 903, -8.0, 3.6, 7.0);   // Gap rear
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 40.0, 6.0, &why)) << why;
  SUCCEED() << "Complex gap scenario completed";
}

// Test: Slow lead vehicle triggering gap pressure
// Input: lead 25m ahead moving slowly, ego at higher speed
// Expected: exercises slow lead pressure logic
TEST_F(ForwardSimulationGapTest, SlowLeadGapPressure_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 25.0, 0.0, 3.0);   // Slow lead
  E2Scene::AddCar(&scene, 902, 12.0, 3.6, 2.0);   // Social vehicle in left lane
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 25.0, 3.0, &why)) << why;
  SUCCEED() << "Slow lead gap pressure scenario completed";
}

// Test: Lead vehicle in adjacent lane (lane change scenario)
// Input: lead in left lane, ego following
// Expected: exercises gap lookup for lane change
TEST_F(ForwardSimulationGapTest, LeadInAdjacentLane_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 30.0, 3.6, 7.0);   // Lead in left lane
  E2Scene::AddCar(&scene, 902, 20.0, 0.0, 6.0);   // Social vehicle in ego lane
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 30.0, 7.0, &why)) << why;
  SUCCEED() << "Lead in adjacent lane scenario completed";
}

// Test: Gap rear on right side
// Input: lead ahead, gap rear in right lane
// Expected: exercises right side gap rear detection
TEST_F(ForwardSimulationGapTest, GapRearRightSide_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 35.0, 0.0, 8.0);   // Lead
  E2Scene::AddCar(&scene, 902, -5.0, -3.6, 7.0);  // Gap rear in right lane
  E2Scene::AddCar(&scene, 903, 15.0, -3.6, 6.0);  // Social vehicle in right lane
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 35.0, 8.0, &why)) << why;
  SUCCEED() << "Gap rear right side scenario completed";
}

// Test: Multiple cut-in vehicles
// Input: lead ahead, multiple vehicles cutting in from left
// Expected: exercises multiple cut-in handling
TEST_F(ForwardSimulationGapTest, MultipleCutIns_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 45.0, 0.0, 7.0);   // Lead
  E2Scene::AddCar(&scene, 902, 25.0, 3.6, 6.0);   // First cut-in
  E2Scene::AddCar(&scene, 903, 15.0, 3.6, 5.0);   // Second cut-in (closer)
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 45.0, 7.0, &why)) << why;
  SUCCEED() << "Multiple cut-ins scenario completed";
}

// Test: Gap with pedestrian
// Input: lead ahead, pedestrian near gap
// Expected: exercises pedestrian handling in gap logic
TEST_F(ForwardSimulationGapTest, GapWithPedestrian_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 30.0, 0.0, 6.0);   // Lead
  
  // Add pedestrian near the gap
  BScene::Obs ped;
  ped.id = 902;
  ped.x = 18.0;
  ped.y = 2.0;
  ped.speed = 1.0;
  ped.is_static = false;
  ped.type = pnc::PerceptionObstacle::PEDESTRIAN;
  ped.sub_type = pnc::PerceptionObstacle::ST_PEDESTRIAN;
  ped.length = 0.6;
  ped.width = 0.6;
  scene.AddObstacle(ped);
  
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 30.0, 6.0, &why)) << why;
  SUCCEED() << "Gap with pedestrian scenario completed";
}

// Test: Gap with static cone
// Input: lead ahead, static cone in gap area
// Expected: exercises static obstacle handling in gap logic
TEST_F(ForwardSimulationGapTest, GapWithCone_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 35.0, 0.0, 7.0);   // Lead
  
  // Add static cone
  BScene::Obs cone;
  cone.id = 902;
  cone.x = 20.0;
  cone.y = 1.5;
  cone.speed = 0.0;
  cone.is_static = true;
  cone.type = pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE;
  cone.sub_type = pnc::PerceptionObstacle::ST_TRAFFIC_CONE;
  cone.length = 0.5;
  cone.width = 0.5;
  scene.AddObstacle(cone);
  
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 35.0, 7.0, &why)) << why;
  SUCCEED() << "Gap with cone scenario completed";
}

// Test: Very close lead vehicle
// Input: lead very close (10m), same speed
// Expected: exercises tight gap handling
TEST_F(ForwardSimulationGapTest, VeryCloseLead_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 10.0, 0.0, kEgoSpeed);   // Very close lead
  std::string why;
  ASSERT_TRUE(RunPlatoon(&scene, 901, 10.0, kEgoSpeed, &why)) << why;
  SUCCEED() << "Very close lead scenario completed";
}

// Test: Lead accelerating away
// Input: lead ahead and accelerating
// Expected: exercises gap widening scenario
TEST_F(ForwardSimulationGapTest, LeadAccelerating_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 30.0, 0.0, 12.0);   // Fast lead
  E2Scene::AddCar(&scene, 902, 20.0, 3.6, 5.0);    // Social vehicle
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 30.0, 12.0, &why)) << why;
  SUCCEED() << "Lead accelerating scenario completed";
}

// Test: Both sides have social vehicles
// Input: lead ahead, vehicles in both left and right lanes
// Expected: exercises both-sides gap detection
TEST_F(ForwardSimulationGapTest, BothSidesVehicles_Completes) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 901, 40.0, 0.0, 7.0);    // Lead
  E2Scene::AddCar(&scene, 902, 22.0, 3.6, 6.0);    // Left lane vehicle
  E2Scene::AddCar(&scene, 903, 18.0, -3.6, 5.0);   // Right lane vehicle
  E2Scene::AddCar(&scene, 904, -5.0, 3.6, 7.0);    // Left rear
  std::string why;
  ASSERT_TRUE(RunWithSocialVehicles(&scene, 901, 40.0, 7.0, &why)) << why;
  SUCCEED() << "Both sides vehicles scenario completed";
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
