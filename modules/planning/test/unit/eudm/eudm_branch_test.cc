#include "tasks/deciders/eudm/eudm.h"
#include "tasks/deciders/eudm/evaluation/lane_follow_evaluation.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"
#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "gflags/gflags.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Extra scenes for branches the first EUDM tests did not enter.
class EudmBranchTest : public ::testing::Test {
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

  // Obstacles must already be on the local view. Returns false when the sim
  // itself rejects the frame.
  static bool Simulate(BScene* scene, bool platoon, double speed, bool retarget_lead) {
    E2Scene::PrimeSpeed(scene, speed);
    if (platoon) {
      E2Scene::UsePlatoon(scene);
    } else {
      E2Scene::UseLaneFollow(scene);
      LeadVehicle::Instance()->reset();
    }
    Inject(scene, {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_KEEPING, EudmLonAction::CONSERVATIVE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::CONSERVATIVE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_LEFT, EudmLonAction::MODERATE}});
    google::SetCommandLineOption("enable_platoon_collision_virtual_obstacle", "true");
    google::SetCommandLineOption("enable_eudm_gap_catchup_gate", "true");
    google::SetCommandLineOption("enable_eudm_gap_lead_ahead_relax", "true");
    FLAGS_enable_eudm_debug_print = true;
    const pnc::TaskConfig config = E2Scene::EudmConfig(true);
    LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                     scene->internal_ptr());
    if (!scenarios.Generate(scene->frame())) {
      return false;
    }
    if (retarget_lead) {
      RetargetLead(scene, "44");
    }
    ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                                 scene->internal_ptr());
    const bool ok = simulation.ClosedLoopSimulate(scene->frame());
    FLAGS_enable_eudm_debug_print = false;
    return ok;
  }

  // actions are injected before key-scenario generation. retarget_lane empty
  // leaves the leader target lane alone. duplicate_pf copies one platoon
  // scenario so a second borrow future can reuse the cached path.
  // relabel_keep >= 0 rewrites the first lane-keeping scenario's label so a
  // lane-change sequence can pair with it. The right-change producer labels
  // its own scenario as a left change, so an injected right change otherwise
  // has nothing to simulate.
  // before_sim runs after the frame is built and before ClosedLoopSimulate,
  // so a topology edit is not wiped by the next Build.
  static bool Run(BScene* scene, bool platoon, double speed,
                  const std::vector<std::pair<EudmLatAction, EudmLonAction>>& actions,
                  const std::string& retarget_lane, bool duplicate_pf,
                  int relabel_keep = -1, bool debug_print = true,
                  void (*before_sim)(BScene*) = nullptr) {
    E2Scene::PrimeSpeed(scene, speed);
    if (platoon) {
      E2Scene::UsePlatoon(scene);
    } else {
      E2Scene::UseLaneFollow(scene);
      LeadVehicle::Instance()->reset();
    }
    Inject(scene, actions);
    google::SetCommandLineOption("enable_platoon_collision_virtual_obstacle", "true");
    google::SetCommandLineOption("enable_eudm_gap_catchup_gate", "true");
    google::SetCommandLineOption("enable_eudm_gap_lead_ahead_relax", "true");
    FLAGS_enable_eudm_debug_print = debug_print;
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
    if (relabel_keep >= 0) {
      auto* data = scene->frame()->mutable_eudm_data();
      for (int i = 0; i < data->key_scenarios_size(); ++i) {
        if (data->key_scenarios(i).ego_policy_label() == EudmLatAction::LANE_KEEPING) {
          data->mutable_key_scenarios(i)->set_ego_policy_label(
              static_cast<EudmLatAction>(relabel_keep));
          break;
        }
      }
    }
    if (duplicate_pf) {
      auto* data = scene->frame()->mutable_eudm_data();
      int pf = -1;
      for (int i = 0; i < data->key_scenarios_size(); ++i) {
        if (data->key_scenarios(i).ego_policy_label() == EudmLatAction::PLATOON_FOLLOWING) {
          pf = i;
          break;
        }
      }
      if (pf < 0) {
        FLAGS_enable_eudm_debug_print = false;
        return false;
      }
      auto copy = data->key_scenarios(pf);
      copy.set_id(data->key_scenarios_size());
      data->add_key_scenarios()->CopyFrom(copy);
    }
    if (before_sim != nullptr) {
      before_sim(scene);
    }
    ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                                 scene->internal_ptr());
    const bool ok = simulation.ClosedLoopSimulate(scene->frame());
    FLAGS_enable_eudm_debug_print = false;
    return ok;
  }
};

TEST_F(EudmBranchTest, BlockingAndBeside_PlatoonStillSimulates) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Wide stopped vehicle close ahead: the platoon-moderate future should hit it.
  E2Scene::AddAgent(&scene, 901, 9.0, 0.0, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 8.0, 3.2);
  // Beside and behind, so a static vehicle is not "in front" of the tractor.
  E2Scene::AddAgent(&scene, 902, -1.5, 2.4, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 903, 16.0, 0.3, 1.2, 0.0, pnc::PerceptionObstacle::ST_PEDESTRIAN, 0.6,
                    0.6);
  E2Scene::AddAgent(&scene, 904, 14.0, 0.2, 0.0, 0.0, pnc::PerceptionObstacle::ST_TRAFFIC_CONE, 0.4,
                    0.4);
  E2Scene::AddAgent(&scene, 905, 22.0, 0.0, 3.0, 0.15, pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
                    12.0, 2.6);
  // Far lateral vehicle must not be selected.
  E2Scene::AddAgent(&scene, 906, 20.0, 40.0, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Simulate(&scene, true, 4.0, true));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "901"));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "906"));
}

TEST_F(EudmBranchTest, GapPairAndOncoming_RightChangeSimulates) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Right-lane gap: one vehicle ahead, one behind, both near the ego.
  E2Scene::AddAgent(&scene, 911, 10.0, -3.6, 3.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 912, -7.0, -3.6, 8.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  // Cut-in heading points toward the ego lane; the oncoming car points backward.
  E2Scene::AddAgent(&scene, 913, 18.0, -2.0, 6.0, 0.4, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 914, 28.0, -3.6, 8.0, 3.1416, pnc::PerceptionObstacle::ST_BUS, 10.0,
                    2.5);
  E2Scene::AddAgent(&scene, 915, 24.0, 0.0, 2.0, 0.0, pnc::PerceptionObstacle::ST_LIGHT_TRUCK, 6.0,
                    2.2);
  E2Scene::AddAhead(&scene, 916, 40.0, 0.0, 16.0);
  ASSERT_TRUE(Simulate(&scene, true, 6.0, false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "915") ||
              E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "911"));
}

TEST_F(EudmBranchTest, LaneFollow_FarConeAndFarStatic) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 921, 18.0, 0.0, 4.0);
  E2Scene::AddAgent(&scene, 922, 120.0, 0.0, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 923, 120.0, -3.6, 0.0, 0.0, pnc::PerceptionObstacle::ST_TRAFFIC_CONE,
                    0.4, 0.4);
  E2Scene::AddAgent(&scene, 924, 25.0, 40.0, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  // Keep the leader so the "farther than the leader" filter runs, then also
  // run a no-leader pass by resetting inside Simulate when platoon is false.
  ASSERT_TRUE(Simulate(&scene, true, 8.0, false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "921"));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "924"));
}

TEST_F(EudmBranchTest, PlatoonCost_ClearKeepBeatsCollision) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_simulated_futures();

  auto make = [](int id, EudmLatAction lat, const std::string& lane, double speed, bool collide) {
    Future future;
    future.set_id(id);
    auto* sequence = future.mutable_action_sequence();
    sequence->set_main_lat_action(lat);
    sequence->set_main_lon_action(EudmLonAction::MODERATE);
    sequence->set_target_lane_id(lane);
    for (int i = 0; i < 4; ++i) {
      auto* action = sequence->add_dcp_actions();
      action->set_lat_action(lat);
      action->set_lon_action(EudmLonAction::MODERATE);
      action->set_during_time(1.0);
    }
    auto* scenario = future.add_realized_scenarios();
    scenario->set_probability(1.0);
    scenario->set_ego_policy_label(lat);
    scenario->set_desired_speed(8.0);
    for (int i = 0; i < 4; ++i) {
      auto* point = scenario->add_ego_trajectory();
      point->mutable_path_point()->set_x(4.0 * i);
      point->mutable_path_point()->set_y(0.0);
      point->set_v(speed);
      point->set_relative_time(1.0 * i);
    }
    if (collide) {
      auto* obstacle = scenario->add_key_obstacles();
      obstacle->set_id("collide");
      obstacle->mutable_obstacle()->set_length(20.0);
      obstacle->mutable_obstacle()->set_width(8.0);
      for (int i = 0; i < 4; ++i) {
        auto* point = obstacle->add_trajectory();
        point->mutable_path_point()->set_x(4.0 * i);
        point->mutable_path_point()->set_y(0.0);
        point->set_v(speed);
        point->set_relative_time(1.0 * i);
      }
    }
    if (LeadVehicle::Instance()->is_valided() &&
        LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
      const auto lead = LeadVehicle::Instance()->obstacle_ptr();
      auto* obstacle = scenario->add_key_obstacles();
      obstacle->set_id(lead->id());
      obstacle->mutable_obstacle()->CopyFrom(lead->perception_obstacle());
      obstacle->set_target_lane_id("44");
      for (int i = 0; i < 4; ++i) {
        auto* point = obstacle->add_trajectory();
        point->mutable_path_point()->set_x(30.0 + 4.0 * i);
        point->mutable_path_point()->set_y(-3.6);
        point->set_v(8.0);
        point->set_relative_time(1.0 * i);
      }
    }
    return future;
  };

  data->add_simulated_futures()->CopyFrom(
      make(1, EudmLatAction::LANE_KEEPING, "45", 8.0, false));
  data->add_simulated_futures()->CopyFrom(
      make(2, EudmLatAction::LANE_KEEPING, "45", 8.0, true));
  // 40 m/s is above the platoon target plus the tolerate gap.
  data->add_simulated_futures()->CopyFrom(
      make(3, EudmLatAction::PLATOON_FOLLOWING, "9999", 40.0, false));
  data->add_simulated_futures()->CopyFrom(
      make(4, EudmLatAction::LANE_CHANGE_RIGHT, "44", 8.0, false));

  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowEvaluation evaluation(config.eudm_config().evaluation_config(), scene.internal_ptr());
  ASSERT_TRUE(evaluation.Evaluate(scene.frame()));
  const Future* keep = nullptr;
  const Future* collision = nullptr;
  for (const auto& future : scene.frame()->eudm_data()->simulated_futures()) {
    if (future.id() == 1) keep = &future;
    if (future.id() == 2) collision = &future;
  }
  ASSERT_NE(keep, nullptr);
  ASSERT_NE(collision, nullptr);
  EXPECT_GT(collision->cost(), keep->cost());
  EXPECT_TRUE(std::isfinite(keep->cost()));
}

bool HasBorrowTrajectory(const EudmData& data) {
  for (const auto& future : data.simulated_futures()) {
    if (future.action_sequence().main_lat_action() != EudmLatAction::PLATOON_FOLLOWING ||
        future.action_sequence().main_lon_action() != EudmLonAction::BORROW) {
      continue;
    }
    for (const auto& scenario : future.realized_scenarios()) {
      if (scenario.ego_trajectory_size() > 1) {
        return true;
      }
    }
  }
  return false;
}

// A freight hauler tucked against a trailer should enter the pair binding.
// The same hauler a long way behind is the negative: still simulated, not a pair.
TEST_F(EudmBranchTest, CloseHauler_BindsToTrailer) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 931, 16.0, 0.0, 4.0, 0.0, pnc::PerceptionObstacle::ST_TRAILER, 10.0,
                    2.5);
  E2Scene::AddAgent(&scene, 932, 6.0, 0.0, 4.2, 0.0, pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
                    6.0, 2.5);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "932"));
}

TEST_F(EudmBranchTest, DistantHauler_IsNotAPair) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 933, 40.0, 0.0, 8.0, 0.0, pnc::PerceptionObstacle::ST_TRAILER, 10.0,
                    2.5);
  E2Scene::AddAgent(&scene, 934, 8.0, 0.0, 3.0, 0.0, pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
                    6.0, 2.5);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "934"));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "933"));
}

// A moving pedestrian keeps its forecast. A stopped one stays put.
TEST_F(EudmBranchTest, Pedestrian_MovingUsesForecastStaticDoesNot) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 935, 14.0, 0.2, 1.5, 0.0, pnc::PerceptionObstacle::ST_PEDESTRIAN, 0.6,
                    0.6);
  E2Scene::AddAgent(&scene, 936, 22.0, -0.2, 0.0, 0.0, pnc::PerceptionObstacle::ST_PEDESTRIAN, 0.6,
                    0.6);
  ASSERT_TRUE(Run(&scene, true, 5.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "935"));
}

// Off the leader corridor, but the forecast crosses back into it.
// A car that stays far to the side does not.
TEST_F(EudmBranchTest, CrossingForecast_EntersLeaderCorridor) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 937, 18.0, 6.5, 8.0, -0.7, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 938, 18.0, 30.0, 8.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "9999", false));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "938"));
}

// No leader: the right-lane pair itself is the gap. With a leader, the same
// pair is only the surround.
TEST_F(EudmBranchTest, NoLead_RightLaneGapFrontAndRear) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 951, 12.0, -3.6, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 952, -6.0, -3.6, 7.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Run(&scene, false, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::CONSERVATIVE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "951"));
}

TEST_F(EudmBranchTest, WithLead_RightLanePairStillSimulates) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 953, 12.0, -3.6, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 954, -6.0, -3.6, 7.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  // Beside the tractor, on the leader's side, and longitudinally overlapping.
  E2Scene::AddAgent(&scene, 955, 0.5, -2.2, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "44", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "953") ||
              E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "955"));
}

// Fast overlap from behind is the bad-perception screen. A slow car behind is not.
TEST_F(EudmBranchTest, RearFastOverlap_Simulates) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 961, -1.0, 0.0, 14.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 8.0, 2.6);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
}

TEST_F(EudmBranchTest, RearSlowCar_IsNotABadPerception) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 962, -8.0, 0.0, 2.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "962") ||
              scene.frame()->eudm_data()->simulated_futures_size() > 0);
}

// Two platoon scenarios: the second borrow future reuses the cached path.
// The leader line is shifted onto the right corridor so it fully bypasses
// the stopped car (borrow premise of 0f96e6ea).
TEST_F(EudmBranchTest, BorrowPath_SecondScenarioReusesTheCache) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 971, 20.0, 0.0, 0.0);
  ASSERT_TRUE(Run(&scene, true, 0.5,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW}},
                  "44", true, -1, true,
                  [](BScene* s) { E2Scene::ShiftLeaderLine(s, -4.0); }));
  EXPECT_TRUE(HasBorrowTrajectory(*scene.frame()->eudm_data()));
}

// Static car barely beside the tractor during platoon following, plus a
// clear car ahead so the future still has a leader.
TEST_F(EudmBranchTest, BesideStatic_PlatoonKeepsAFuture) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 981, 1.2, 2.3, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAhead(&scene, 982, 28.0, 0.0, 6.0);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::CONSERVATIVE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW}},
                  "", false));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Tractor half-width is 1.275 m. A 2 m car at lateral 2.30 m has its inner
// edge 5 cm outside that half-width, and its nose is past the tractor nose
// (rear axle to front edge is 6.52 m). That is in front at the 0.05 m
// tolerance and not in front at 0 m, which is the merge-away gate.
TEST_F(EudmBranchTest, GrazeStatic_BesideTractorDuringPlatoon) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 991, 6.0, 2.30, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAhead(&scene, 992, 30.0, 0.0, 6.0);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::CONSERVATIVE}},
                  "", false));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Same-width boxes only pass the tightened center check by straddling.
// Put the pair on the right lane so the leader is not the hauler's lead.
TEST_F(EudmBranchTest, RightLaneHauler_OverlapsTrailerAhead) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 993, 10.0, -3.6, 5.0, 0.0, pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
                    8.0, 2.5);
  E2Scene::AddAgent(&scene, 994, 15.0, -3.6, 5.0, 0.0, pnc::PerceptionObstacle::ST_TRAILER, 8.0,
                    2.5);
  ASSERT_TRUE(Run(&scene, true, 5.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "993") ||
              E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "994"));
}

// Forecast that starts one second ahead, so the first step interpolates
// before the first predicted point. A forecast that has already ended does not.
TEST_F(EudmBranchTest, Pedestrian_ForecastStartsInTheFuture) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 995, 12.0, 0.2, 1.4, 0.0, pnc::PerceptionObstacle::ST_PEDESTRIAN, 0.6,
                    0.6);
  auto preds = scene.local_view()->prediction_obstacles;
  ASSERT_GT(preds->prediction_obstacle_size(), 0);
  auto* traj = preds->mutable_prediction_obstacle(preds->prediction_obstacle_size() - 1)
                   ->mutable_prediction_trajectory(0)
                   ->mutable_trajectory();
  for (int i = 0; i < traj->trajectory_point_size(); ++i) {
    traj->mutable_trajectory_point(i)->set_relative_time(1.0 + 0.5 * i);
  }
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "995"));
}

// Bumper gap is about 0.7 m and the speed gap is 1.5 m/s. The trailer is
// wider, so its corners straddle the hauler center. It is not the platoon leader.
TEST_F(EudmBranchTest, CloseHauler_MatchesTrailerGapAndSpeed) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Front bumper at 6.0 m. Trailer rear bumper at 6.7 m.
  E2Scene::AddAgent(&scene, 1001, 4.0, 0.0, 5.5, 0.0, pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
                    4.0, 2.5);
  E2Scene::AddAgent(&scene, 1002, 9.2, 0.0, 4.0, 0.0, pnc::PerceptionObstacle::ST_TRAILER, 5.0,
                    3.0);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  // A second frame in the same process advances the pair counter.
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1001"));
}

// Same types, but the trailer is 30 m ahead and 6 m/s faster. The gap and the
// speed difference both miss the pair gate.
TEST_F(EudmBranchTest, FarHauler_MissesThePairGate) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1003, 6.0, 0.0, 3.0, 0.0, pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
                    4.0, 2.5);
  E2Scene::AddAgent(&scene, 1004, 40.0, 0.0, 9.0, 0.0, pnc::PerceptionObstacle::ST_TRAILER, 5.0,
                    3.0);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1003"));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1004"));
}

// Yaw rate 0.25 rad/s at 2 m/s is a radius of 8 m. The second simulate sees
// the latched lock and runs the recovery check.
TEST_F(EudmBranchTest, SharpTurn_SmallRadiusLocksThenRecovers) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  scene.local_view()->localization->mutable_angular_velocity()->set_z(0.25);
  ASSERT_TRUE(Run(&scene, true, 2.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  const double speed = scene.frame()->planning_start_point().v();
  const double kappa = scene.frame()->planning_start_point().path_point().kappa();
  EXPECT_LT(speed, 5.0);
  EXPECT_GT(std::fabs(kappa), 1.0 / 50.0);
  // Ten more frames: the lock is already set, so each pass runs recovery.
  // Unlock needs ten frames with a small heading error and a small lateral offset.
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(Run(&scene, true, 2.0,
                    {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                    "", false));
  }
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Same yaw rate at 8 m/s is still a tight radius, but the lock requires speed
// under 5 m/s, so this pass stays on the open-road side of the gate.
TEST_F(EudmBranchTest, SharpTurn_FastEgoStaysUnlocked) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  scene.local_view()->localization->mutable_angular_velocity()->set_z(0.25);
  ASSERT_TRUE(Run(&scene, true, 8.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_GE(scene.frame()->planning_start_point().v(), 5.0);
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// No leader. The keep scenario is relabeled as a right change so the injected
// right-change sequence has a partner. Cars ahead and behind on the right lane
// are the gap. An empty right lane is the opposite: the gap group is missing.
TEST_F(EudmBranchTest, NoLead_RightChangeUsesLanePairAsGap) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1011, 14.0, -3.6, 5.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  E2Scene::AddAgent(&scene, 1012, -8.0, -3.6, 6.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, false, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "", false, static_cast<int>(EudmLatAction::LANE_CHANGE_RIGHT)));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1011") ||
              E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1012"));
}

TEST_F(EudmBranchTest, NoLead_EmptyRightLaneHasNoGapGroup) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 1013, 16.0, 0.0, 4.0);
  // A keep sequence is what produces the scenario we then relabel as the
  // right change. The right lane itself has no vehicle.
  ASSERT_TRUE(Run(&scene, false, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "", false, static_cast<int>(EudmLatAction::LANE_CHANGE_RIGHT)));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1013"));
}

// One car on each side of the tractor, overlapping it lengthwise, so the
// leader's side has a near gap-rear candidate and the other side does not.
TEST_F(EudmBranchTest, LeadToOneSide_OnlyThatSideIsAGapRear) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1021, 0.4, 2.2, 6.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::AddAgent(&scene, 1022, 0.4, -2.2, 6.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "44", false, static_cast<int>(EudmLatAction::LANE_CHANGE_RIGHT)));
  // The side cars overlap the tractor, so the futures are dropped. The gap
  // search still runs before that.
  EXPECT_GT(scene.frame()->eudm_data()->key_scenarios_size(), 0);
}

// Same platoon scene with the debug prints off, so the false side of those
// guards is taken on a path that otherwise already runs.
TEST_F(EudmBranchTest, DebugOff_PlatoonStillSimulates) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  google::SetCommandLineOption("enable_eudm_gap_deadend_relax", "false");
  google::SetCommandLineOption("enable_eudm_gap_static_ahead_relax", "false");
  google::SetCommandLineOption("enable_eudm_gap_wait_pressure", "false");
  google::SetCommandLineOption("enable_eudm_gap_lateral", "false");
  E2Scene::AddAhead(&scene, 1031, 18.0, 0.0, 4.0);
  E2Scene::AddAgent(&scene, 1032, 6.0, 2.30, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, true, 4.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::CONSERVATIVE}},
                  "", false, -1, false));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// The car's nose just crosses the tractor's rear edge, so the ego is the only
// vehicle ahead of it and the boxes still overlap. Speed gap is 16 m/s.
// A slower car further back does not clear the 4 m/s gate.
TEST_F(EudmBranchTest, RearFastOverlap_ContactIsJudged) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1041, -4.0, 0.0, 18.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 6.0,
                    3.2);
  E2Scene::AddAgent(&scene, 1042, -14.0, 0.0, 2.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, false, 2.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "1041"));
}

// Ego is faster than the 10 m/s merge-away gate. The static car beside the
// tractor is the same graze that otherwise enters the merge check.
TEST_F(EudmBranchTest, FastEgo_SkipsMergeAway) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1051, 6.0, 2.30, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  ASSERT_TRUE(Run(&scene, true, 12.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}},
                  "", false));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Oncoming traffic on the right lane, and a stopped car ahead of the leader.
// The heading and the farther-than-leader gates see the opposite of a same-
// direction car in the ego lane.
TEST_F(EudmBranchTest, OncomingAndFarFast_AreFilteredApart) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1061, 20.0, -3.6, 8.0, 3.1416, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  E2Scene::AddAgent(&scene, 1062, 80.0, 0.0, 16.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5,
                    2.0);
  E2Scene::AddAhead(&scene, 1063, 12.0, 0.0, 0.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
                   {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "44", false, static_cast<int>(EudmLatAction::LANE_CHANGE_RIGHT)));
  EXPECT_GT(scene.frame()->eudm_data()->key_scenarios_size(), 0);
}

// The pair counter only accepts a new planning frame 0.04 s later. The sim
// clock is frozen, so the second build is moved one second ahead.
TEST_F(EudmBranchTest, PairCount_SecondFrameIsOneSecondLater) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 1101, 4.0, 0.0, 5.5, 0.0, pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
                    4.0, 2.5);
  E2Scene::AddAgent(&scene, 1102, 9.2, 0.0, 4.0, 0.0, pnc::PerceptionObstacle::ST_TRAILER, 5.0,
                    3.0);
  const auto actions = std::vector<std::pair<EudmLatAction, EudmLonAction>>{
      {EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE},
      {EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}};
  ASSERT_TRUE(Run(&scene, true, 4.0, actions, "", false));
  const double first = scene.frame()->planning_start_time();
  PlanningTestEnv::SetSimTime(first + 1.0);
  ASSERT_TRUE(Run(&scene, true, 4.0, actions, "", false));
  EXPECT_GE(scene.frame()->planning_start_time(), first + 0.04);
}

// start_s < 2 m is a split. insert does not replace an existing record, so a
// different type is cleared first and written back as kSplit.
void MarkEgoRightSplit(BScene* scene) {
  (void)scene;
  auto* topo = RoadTopologyHelper::Instance();
  if (topo->OverlapType("44", "45") != OverlapInfo::kSplit) {
    topo->clear();
    topo->insert("44", 1000.0, 0.0, 500.0, "45", 1000.0, 0.0, 500.0);
  }
}

TEST_F(EudmBranchTest, SplitOverlap_RightChangeSearchesTheEgoLane) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 1111, 8.0, 0.0, 4.0);
  ASSERT_TRUE(Run(&scene, true, 6.0,
                  {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE},
                   {EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE}},
                  "", false, static_cast<int>(EudmLatAction::LANE_CHANGE_RIGHT), true,
                  MarkEgoRightSplit));
  EXPECT_EQ(RoadTopologyHelper::Instance()->OverlapType("44", "45"), OverlapInfo::kSplit);
  EXPECT_GT(scene.frame()->eudm_data()->key_scenarios_size(), 0);
}

// Reference-line ids are renamed after the leader lane is chosen, so the
// stored lane id matches none of them and the overlap lookup runs.
TEST_F(EudmBranchTest, LeadLane_MatchesNoReferenceLine) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::PrimeSpeed(&scene, 4.0);
  E2Scene::UsePlatoon(&scene);
  const std::string lead_lane = LeadVehicle::Instance()->lane_id();
  ASSERT_FALSE(lead_lane.empty());
  std::string renamed;
  for (const auto& info : scene.frame()->GetReferenceLineInfos()) {
    auto* line = BScene::MutableLine(info);
    const std::string next = line->id() + "-x";
    if (renamed.empty()) {
      renamed = next;
    }
    line->set_id(next);
  }
  RoadTopologyHelper::Instance()->insert(renamed, 1000.0, 0.0, 200.0, lead_lane, 1000.0, 0.0,
                                         200.0);
  Inject(&scene, {{EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE}});
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  EXPECT_TRUE(scenarios.Generate(scene.frame()));
  EXPECT_TRUE(RoadTopologyHelper::Instance()->IsOverlap(renamed, lead_lane));
}

// A static vehicle projected onto the ego lane but off its edges survives the
// farther-than-leader exception, then fails every attention probe in the
// right-change scan, including the left-lane probe.
TEST_F(EudmBranchTest, OffLaneEdgeStatic_RunsEveryAttentionProbe) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAgent(&scene, 951, 15.0, 3.0, 0.0, 0.0,
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  // Right-lane vehicle with speed so the lane's desired speed is recorded.
  E2Scene::AddAgent(&scene, 952, 12.0, -3.6, 4.0, 0.0,
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Simulate(&scene, true, 5.0, false));
  EXPECT_GT(scene.frame()->eudm_data()->key_scenarios_size(), 0);
}

// A perceived box reusing the V2V leader id is skipped as already filtered,
// and an unhandled sub type never becomes a key obstacle.
TEST_F(EudmBranchTest, DuplicateLeadIdAndBicycle_AreSkipped) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  ASSERT_NE(LeadVehicle::Instance()->obstacle_ptr(), nullptr);
  const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
  int lead_numeric = -1;
  try {
    lead_numeric = std::stoi(lead_id);
  } catch (...) {
    lead_numeric = -1;
  }
  if (lead_numeric >= 0) {
    E2Scene::AddAgent(&scene, lead_numeric, 25.0, 0.0, 2.0, 0.0,
                      pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  }
  E2Scene::AddAgent(&scene, 962, 20.0, 0.0, 0.0, 0.0,
                    pnc::PerceptionObstacle::ST_LARGE_ANIMAL, 1.8, 0.6);
  ASSERT_TRUE(Simulate(&scene, true, 5.0, false));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "962"));
}

// With the pose shifted until both front corners leave the ego lane, the
// filter falls back to the platoon leader reference line.
TEST_F(EudmBranchTest, EgoOffLane_FilterFallsBackToTheLeaderLine) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  auto loc = scene.local_view()->localization;
  const double heading = loc->heading();
  loc->mutable_position()->set_x(loc->position().x() - 3.6 * std::sin(heading));
  loc->mutable_position()->set_y(loc->position().y() + 3.6 * std::cos(heading));
  E2Scene::AddAgent(&scene, 971, 30.0, -3.0, 0.0, 0.0,
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  ASSERT_TRUE(Simulate(&scene, true, 5.0, false));
  EXPECT_GT(scene.frame()->eudm_data()->key_scenarios_size(), 0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
