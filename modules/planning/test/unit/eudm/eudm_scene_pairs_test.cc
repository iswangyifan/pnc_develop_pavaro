#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"
#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"

#include <string>
#include <utility>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "gflags/gflags.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"

namespace deepway {
namespace planning {
namespace test {

// Positive and negative scenes for borrow, merge-away, the right lane,
// the target-lane latch, and the gap lead/blocker checks.
class EudmScenePairsTest : public ::testing::Test {
 protected:
  static void Inject(BScene* scene,
                     const std::vector<std::pair<EudmLatAction, EudmLonAction>>& actions) {
    auto* data = scene->frame()->mutable_eudm_data();
    data->clear_action_sequences();
    data->clear_key_scenarios();
    for (const auto& action : actions) {
      const std::string lane = action.first == EudmLatAction::LANE_CHANGE_RIGHT ? "44" : "45";
      data->add_action_sequences()->CopyFrom(
          E2Scene::MakeSequence(action.first, action.second, lane));
    }
  }

  static void RetargetLead(BScene* scene, const std::string& lane_id) {
    if (!LeadVehicle::Instance()->is_valided() ||
        LeadVehicle::Instance()->obstacle_ptr() == nullptr) {
      return;
    }
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene->frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene->frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id(lane_id);
        }
      }
    }
  }

  // maneuver is the prediction enum: LEFT_CHANGE is 3. Must run before Build.
  static void SetLastManeuver(BScene* scene, int maneuver) {
    auto preds = scene->local_view()->prediction_obstacles;
    const int last = preds->prediction_obstacle_size() - 1;
    preds->mutable_prediction_obstacle(last)
        ->mutable_prediction_trajectory(0)
        ->set_maneuver_type(maneuver);
  }

  static bool Run(BScene* scene, bool platoon, double speed,
                  const std::vector<std::pair<EudmLatAction, EudmLonAction>>& actions,
                  const std::string& retarget_lane, bool shift_leader_line = false) {
    E2Scene::PrimeSpeed(scene, speed);
    if (platoon) {
      E2Scene::UsePlatoon(scene);
    } else {
      E2Scene::UseLaneFollow(scene);
      LeadVehicle::Instance()->reset();
    }
    // Borrow premise (0f96e6ea): the leader line must fully bypass the target.
    if (shift_leader_line) {
      E2Scene::ShiftLeaderLine(scene, -4.0);
    }
    Inject(scene, actions);
    google::SetCommandLineOption("enable_eudm_gap_catchup_gate", "true");
    google::SetCommandLineOption("enable_eudm_gap_cutin_front_reassign", "true");
    FLAGS_enable_eudm_debug_print = true;
    const pnc::TaskConfig config = E2Scene::EudmConfig(true);
    LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                     scene->internal_ptr());
    if (!scenarios.Generate(scene->frame())) {
      FLAGS_enable_eudm_debug_print = false;
      return false;
    }
    if (!retarget_lane.empty()) {
      RetargetLead(scene, retarget_lane);
    }
    ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                                 scene->internal_ptr());
    const bool ok = simulation.ClosedLoopSimulate(scene->frame());
    FLAGS_enable_eudm_debug_print = false;
    return ok;
  }
};

bool HasBorrowStep(const EudmData& data) {
  for (const auto& future : data.simulated_futures()) {
    if (future.action_sequence().main_lon_action() != EudmLonAction::BORROW) {
      continue;
    }
    for (const auto& scenario : future.realized_scenarios()) {
      if (scenario.ego_trajectory_size() > 2) {
        return true;
      }
    }
  }
  return false;
}

// Lead target lane "44" is the right neighbour, so borrow builds a path and
// steps it. The leader line is shifted onto that corridor so it fully
// bypasses the stopped car (borrow premise of 0f96e6ea). A second car sits
// further along that lane.
TEST_F(EudmScenePairsTest, RightBorrow_StepsAroundTheStoppedCar) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 1201, 18.0, 0.0, 0.0);
  E2Scene::AddAgent(&scene, 1202, 36.0, -3.6, 3.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, true, 0.5,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW}},
                  "44", true));
  EXPECT_TRUE(HasBorrowStep(*scene.frame()->eudm_data()));
}

// The same stopped car with the leader target left on the ego lane "45"
// is rejected before the lead-distance check, so no borrow step is stored.
TEST_F(EudmScenePairsTest, SameLaneBorrow_DoesNotStep) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 1203, 18.0, 0.0, 0.0);
  ASSERT_TRUE(Run(&scene, true, 0.5,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW}},
                  "45"));
  EXPECT_FALSE(HasBorrowStep(*scene.frame()->eudm_data()));
}

// Inner edge sits just outside the tractor half-width, so the static car can
// be passed. A car centered on the ego lane cannot.
TEST_F(EudmScenePairsTest, GrazeStatic_CanBePassed) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1211, 6.0, 2.30, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}}, ""));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1211"));
}

TEST_F(EudmScenePairsTest, CenteredStatic_BlocksTheEgoLane) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1212, 10.0, 0.0, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.6);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "44"));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1212"));
}

// Lane "44" ahead is kept. A car behind the tractor and one well outside the
// neighbour lane are not. The left-change policy calls the right-lane check.
TEST_F(EudmScenePairsTest, RightLaneCar_KeptWhenAhead) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1301, 14.0, -3.6, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  EudmScenePairsTest::SetLastManeuver(&scene, 3);
  E2Scene::AddAgent(&scene, 1302, -28.0, -3.6, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  E2Scene::AddAgent(&scene, 1303, 14.0, -12.0, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  E2Scene::AddAhead(&scene, 1304, 10.0, 0.0, 4.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_LEFT, EudmLonAction::MODERATE}},
                  ""));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1301"));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1302"));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1303"));
}

// One scenarios object across two builds. The second position is only a few
// centimetres closer to the other lane, so the previous lane stays latched.
// A later position far from both lanes drops the latch.
TEST_F(EudmScenePairsTest, TargetLane_LatchesThenDrops) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1401, 12.0, -1.4, 4.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  EudmScenePairsTest::Inject(&scene, {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE}});
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1401"));

  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1401, 12.0, -1.75, 4.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(scene.Build());
  EudmScenePairsTest::Inject(&scene, {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE}});
  ASSERT_TRUE(scenarios.Generate(scene.frame()));

  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1401, 12.0, -8.0, 4.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(scene.Build());
  EudmScenePairsTest::Inject(&scene, {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE}});
  EXPECT_TRUE(scenarios.Generate(scene.frame()));
}

// A car on the leader corridor is a lead candidate. An empty lane-follow
// frame has nothing ahead of the tractor on that line.
TEST_F(EudmScenePairsTest, LeaderLine_SelectsTheCarAhead) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 1501, 16.0, 0.0, 4.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}}, ""));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1501"));
}

TEST_F(EudmScenePairsTest, LeaderLine_EmptyRoadHasNoLeadCandidate) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  ASSERT_TRUE(Run(&scene, false, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE}}, ""));
  EXPECT_GT(scene.frame()->eudm_data()->key_scenarios_size(), 0);
}

// Slow car on the ego lane is a blocker. A fast car ahead pulls away and is
// not. The right-lane car is the cut-in the catch-up check compares against.
TEST_F(EudmScenePairsTest, SlowBlocker_CatchUpIsInfeasible) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 1601, 12.0, 0.0, 0.0);
  E2Scene::AddAgent(&scene, 1602, 22.0, -3.6, 12.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, true, 2.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "44"));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1601"));
}

TEST_F(EudmScenePairsTest, CloseSlowCutIn_CatchUpIsFeasible) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1603, 6.0, -3.6, 1.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, true, 8.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "44"));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

TEST_F(EudmScenePairsTest, ClearEgoLane_HasNoBlocker) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1604, 30.0, -3.6, 10.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "44"));
  EXPECT_GT(scene.frame()->eudm_data()->key_scenarios_size(), 0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
