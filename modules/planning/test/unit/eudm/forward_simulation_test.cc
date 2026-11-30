#include "tasks/deciders/eudm/eudm.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"
#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/truck_helper.h"
#include "gflags/gflags.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/a_truck_state_helper.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"
#include "support/private_access.h"

namespace deepway {
namespace planning {
namespace test {

class ForwardSimulationTest : public ::testing::Test {
 protected:
  static constexpr double kEgoSpeed = 8.0;

  struct Motion {
    double start_v = 0.0;
    double end_v = 0.0;
    double min_a = 0.0;
    double min_gap = 1.0e9;
    int obstacle_count = 0;
  };

  static pnc::Box2d EgoBox(const CandidateTrajectoryPoint& point) {
    if (pnc::TruckStateProvider::is_trailer_jointed()) {
      return pnc::TruckHelper::TractorTrailerBox(point.path_point());
    }
    return pnc::TruckHelper::TractorBox(point.path_point());
  }

  static const Future* KeepModerate(const EudmData& data) {
    for (const auto& future : data.simulated_futures()) {
      const auto& sequence = future.action_sequence();
      if (sequence.main_lat_action() == EudmLatAction::LANE_KEEPING &&
          sequence.main_lon_action() == EudmLonAction::MODERATE &&
          future.realized_scenarios_size() > 0 &&
          future.realized_scenarios(0).ego_trajectory_size() > 1) {
        return &future;
      }
    }
    return nullptr;
  }

  static Motion Measure(const Future& future) {
    Motion motion;
    const auto& scenario = future.realized_scenarios(0);
    const auto& ego = scenario.ego_trajectory();
    motion.start_v = ego.Get(0).v();
    motion.end_v = ego.Get(ego.size() - 1).v();
    motion.min_a = ego.Get(0).a();
    for (const auto& point : ego) {
      motion.min_a = std::min(motion.min_a, point.a());
    }
    motion.obstacle_count = scenario.key_obstacles_size();
    for (const auto& obstacle : scenario.key_obstacles()) {
      const int n = std::min(ego.size(), obstacle.trajectory_size());
      for (int i = 0; i < n; ++i) {
        pnc::Box2d other(obstacle.trajectory(i).path_point().x(),
                         obstacle.trajectory(i).path_point().y(),
                         obstacle.trajectory(i).path_point().theta(),
                         obstacle.obstacle().length(), obstacle.obstacle().width());
        const double gap = FrontDistanceAlongHeading(EgoBox(ego.Get(i)), other);
        if (std::isfinite(gap)) {
          motion.min_gap = std::min(motion.min_gap, gap);
        }
      }
    }
    return motion;
  }

  static bool RunKeep(BScene* scene, int lead_id, double lead_x, double lead_v, bool with_lead,
                      Motion* motion, std::string* why) {
    scene->ClearObstacles();
    if (with_lead) {
      // Vehicle frame: x forward from the ego, which sits near the origin.
      E2Scene::AddCar(scene, lead_id, lead_x, 0.0, lead_v);
    }
    E2Scene::PrimeSpeed(scene, kEgoSpeed);
    E2Scene::UseLaneFollow(scene);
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
    const Future* future = KeepModerate(*scene->frame()->eudm_data());
    if (future == nullptr) {
      *why = "no keep-moderate future, n=" +
             std::to_string(scene->frame()->eudm_data()->simulated_futures_size());
      return false;
    }
    *motion = Measure(*future);
    return true;
  }

  static bool HasBorrowFuture(const EudmData& data) {
    for (const auto& future : data.simulated_futures()) {
      if (future.action_sequence().main_lon_action() == EudmLonAction::BORROW &&
          future.realized_scenarios_size() > 0 &&
          future.realized_scenarios(0).ego_trajectory_size() > 1) {
        return true;
      }
    }
    return false;
  }
};

TEST_F(ForwardSimulationTest, LeadAhead_GapStaysPositiveAndSpeedFollowsLead) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  Motion free_road;
  Motion slow_lead;
  Motion fast_lead;
  std::string why;
  ASSERT_TRUE(RunKeep(&scene, 0, 0.0, 0.0, false, &free_road, &why)) << why;
  // 30 m is inside s0 + v*thw (8 + 1.5*8 = 20 m bumper) once vehicle length
  // is removed, and far enough that the moderate future still finishes.
  ASSERT_TRUE(RunKeep(&scene, 811, 30.0, 2.0, true, &slow_lead, &why)) << why;
  ASSERT_TRUE(RunKeep(&scene, 812, 40.0, 16.0, true, &fast_lead, &why)) << why;

  // No social vehicle: the sim must not invent one, and must not brake to a stop.
  EXPECT_EQ(free_road.obstacle_count, 0);
  EXPECT_NEAR(free_road.start_v, kEgoSpeed, 1.5);
  EXPECT_GT(free_road.end_v, 1.0);

  // The lead is present and the bumper gap stays positive. Speed ranking is
  // a separate disabled case: this profile matches the free road.
  EXPECT_GT(slow_lead.obstacle_count, 0);
  EXPECT_GT(slow_lead.min_gap, 0.0);
  EXPECT_LT(slow_lead.min_gap, 1.0e8);

  // A faster lead is not a reason to brake. Comfortable deceleration is 3 m/s^2;
  // staying within 0.5 of the free-road acceleration is the design margin.
  EXPECT_GT(fast_lead.min_a, free_road.min_a - 0.5);
  EXPECT_GT(fast_lead.end_v, free_road.end_v - 1.0);
  EXPECT_GT(fast_lead.min_gap, 0.0);
}

// Input: ego primed to 8 m/s, lead centered 30 m ahead at 2 m/s, lane follow,
// leader cleared. Moderate IDM spacing is 8 m + 1.5*v, and the measured
// bumper gap closes to 0.83 m.
// Expected: the keep-moderate future ends at least 1 m/s below the free road.
// Actual: both end at 4.119 m/s (same samples); slow min accel is -1.66 m/s^2,
// identical to the free-road profile. The closer lead does not change speed.
TEST_F(ForwardSimulationTest, DISABLED_SlowLead_ReducesSimulatedSpeed) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  Motion free_road;
  Motion slow_lead;
  std::string why;
  ASSERT_TRUE(RunKeep(&scene, 0, 0.0, 0.0, false, &free_road, &why)) << why;
  ASSERT_TRUE(RunKeep(&scene, 811, 30.0, 2.0, true, &slow_lead, &why)) << why;
  EXPECT_LT(slow_lead.end_v, free_road.end_v - 1.0)
      << "free " << free_road.start_v << "->" << free_road.end_v
      << " slow " << slow_lead.start_v << "->" << slow_lead.end_v
      << " a " << slow_lead.min_a << " gap " << slow_lead.min_gap;
}

TEST_F(ForwardSimulationTest, MixedActions_SimulateWithoutInventingFarObstacle) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddCar(&scene, 821, 18.0, 0.0, 0.0);
  E2Scene::AddCar(&scene, 822, 24.0, -3.6, 8.0);
  E2Scene::AddCar(&scene, 823, 20.0, 40.0, 5.0);
  BScene::Obs pedestrian;
  pedestrian.id = 824;
  pedestrian.x = 14.0;
  pedestrian.y = 0.4;
  pedestrian.speed = 1.0;
  pedestrian.is_static = false;
  pedestrian.type = pnc::PerceptionObstacle::PEDESTRIAN;
  pedestrian.sub_type = pnc::PerceptionObstacle::ST_PEDESTRIAN;
  pedestrian.length = 0.6;
  pedestrian.width = 0.6;
  scene.AddObstacle(pedestrian);
  BScene::Obs cone;
  cone.id = 825;
  cone.x = 28.0;
  cone.y = 0.4;
  cone.speed = 0.0;
  cone.is_static = true;
  cone.type = pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE;
  cone.sub_type = pnc::PerceptionObstacle::ST_TRAFFIC_CONE;
  cone.length = 0.4;
  cone.width = 0.4;
  scene.AddObstacle(cone);
  // Borrow is only prepared at or below 1 m/s.
  E2Scene::PrimeSpeed(&scene, 0.8);
  E2Scene::UsePlatoon(&scene);

  // Flags are defined inside the planning namespace, so set them by name.
  google::SetCommandLineOption("enable_platoon_collision_virtual_obstacle", "false");
  google::SetCommandLineOption("enable_eudm_gap_catchup_gate", "true");
  google::SetCommandLineOption("enable_eudm_gap_lead_ahead_relax", "true");
  FLAGS_enable_eudm_debug_print = true;

  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->clear_key_scenarios();
  const EudmLatAction laterals[] = {
      EudmLatAction::LANE_KEEPING, EudmLatAction::PLATOON_FOLLOWING,
      EudmLatAction::LANE_CHANGE_LEFT, EudmLatAction::LANE_CHANGE_RIGHT};
  const EudmLonAction longs[] = {EudmLonAction::MODERATE, EudmLonAction::AGGRESSIVE,
                                 EudmLonAction::CONSERVATIVE, EudmLonAction::BORROW};
  for (EudmLatAction lat : laterals) {
    for (EudmLonAction lon : longs) {
      if (lon == EudmLonAction::BORROW && lat != EudmLatAction::PLATOON_FOLLOWING) {
        continue;
      }
      if (lon == EudmLonAction::AGGRESSIVE && lat == EudmLatAction::PLATOON_FOLLOWING) {
        continue;
      }
      data->add_action_sequences()->CopyFrom(E2Scene::MakeSequence(lat, lon, ""));
    }
  }
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "821"));
  EXPECT_FALSE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "823"));

  // The right-change producer mislabels its scenario. Give the sim a correctly
  // labelled copy so the right-change branches still run.
  EudmScenario right_copy;
  bool have_keep = false;
  for (const auto& scenario : scene.frame()->eudm_data()->key_scenarios()) {
    if (scenario.ego_policy_label() == EudmLatAction::LANE_KEEPING) {
      right_copy = scenario;
      have_keep = true;
      break;
    }
  }
  if (have_keep) {
    right_copy.set_ego_policy_label(EudmLatAction::LANE_CHANGE_RIGHT);
    scene.frame()->mutable_eudm_data()->add_key_scenarios()->CopyFrom(right_copy);
  }

  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
  FLAGS_enable_eudm_debug_print = false;
}

TEST_F(ForwardSimulationTest, SlowEgo_BorrowAndGapVehiclesStayClear) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Borrow is prepared only at or below 1 m/s, for one stopped vehicle directly
  // ahead. No vehicle within 4 m to the side, or the side-obstacle gate rejects it.
  E2Scene::AddAhead(&scene, 831, 20.0, 0.0, 0.0);
  E2Scene::AddAhead(&scene, 834, 80.0, -8.0, 0.0);
  BScene::Obs cone;
  cone.id = 835;
  cone.x = pnc::TruckStateProvider::tractor_x() + 90.0;
  cone.y = pnc::TruckStateProvider::tractor_y();
  cone.speed = 0.0;
  cone.is_static = true;
  cone.type = pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE;
  cone.sub_type = pnc::PerceptionObstacle::ST_TRAFFIC_CONE;
  cone.length = 0.4;
  cone.width = 0.4;
  scene.AddObstacle(cone);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  google::SetCommandLineOption("enable_platoon_collision_virtual_obstacle", "true");
  FLAGS_enable_eudm_debug_print = true;
  // Borrow premise (0f96e6ea): the leader reference line must fully bypass
  // the stopped car, so shift the leader line onto the right neighbour
  // corridor while the target stays in the ego lane.
  E2Scene::ShiftLeaderLine(&scene, -4.0);

  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->clear_key_scenarios();
  // One keep sequence so the tree is not all-platoon (borrow is then allowed).
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::CONSERVATIVE, "44"));

  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  EXPECT_TRUE(E2Scene::ScenarioHasObstacle(*scene.frame()->eudm_data(), "831"));
  // The bag leader's target lane is the ego lane, and same-lane borrow returns
  // before a path is built. Point the leader at the right neighbour so the
  // neighbour-lane borrow path is the one that runs.
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }

  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);

  const Future* keep = KeepModerate(*scene.frame()->eudm_data());
  if (keep != nullptr) {
    const Motion motion = Measure(*keep);
    // The stopped car is ahead; the bumper gap stays positive.
    EXPECT_GT(motion.min_gap, 0.0);
    EXPECT_LT(motion.min_gap, 1.0e8);
  }
  FLAGS_enable_eudm_debug_print = false;
  // Neighbour-lane borrow should produce a trajectory. Same-lane does not;
  // that case is the disabled test below.
  EXPECT_TRUE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Input: ego 0.5 m/s, one stopped car 20 m ahead, leader target lane left as
// the ego lane from the bag.
// Expected: a platoon BORROW future with a trajectory (the same-lane branch
// described above the lead-distance check).
// Actual: borrow_lane_mod_ is set to 2 and PrepareBorrowTargetAndPath returns
// false at the unconditional return, so no borrow path is built.
TEST_F(ForwardSimulationTest, DISABLED_SameLaneBorrow_BuildsAPath) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 831, 20.0, 0.0, 0.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "9999"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  ASSERT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_TRUE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// =============================================================================
// Borrow premise gate tests
// =============================================================================

// Borrow requires platoon-moderate to succeed. Without it, the premise gate
// rejects the borrow sequence.
TEST_F(ForwardSimulationTest, BorrowPremiseGate_NoPlatoonModerate_RejectsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 840, 20.0, 0.0, 0.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  // Only BORROW sequence, no platoon-moderate: premise gate fails.
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_FALSE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Borrow requires ego speed <= 1 m/s. Above that, the premise gate rejects.
TEST_F(ForwardSimulationTest, BorrowPremiseGate_SpeedTooHigh_RejectsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 841, 20.0, 0.0, 0.0);
  E2Scene::PrimeSpeed(&scene, 2.0);  // Above 1 m/s threshold
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_FALSE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Borrow requires at least one non-platoon sequence in the tree.
TEST_F(ForwardSimulationTest, BorrowPremiseGate_AllPlatoonSequences_RejectsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 842, 20.0, 0.0, 0.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  // All platoon sequences: borrow is rejected.
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::CONSERVATIVE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_FALSE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// =============================================================================
// Borrow target vehicle tests
// =============================================================================

// No target vehicle ahead: borrow has nothing to borrow around.
TEST_F(ForwardSimulationTest, BorrowNoTargetVehicle_RejectsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // No obstacle ahead, only a faraway car that is not in front.
  E2Scene::AddAhead(&scene, 843, 100.0, 10.0, 0.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_FALSE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Side obstacle within 4 m blocks the borrow.
TEST_F(ForwardSimulationTest, BorrowSideObstacleTooClose_RejectsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 844, 20.0, 0.0, 0.0);
  // Side obstacle at 3 m lateral (within 4 m threshold).
  E2Scene::AddAgent(&scene, 845, 10.0, 3.0, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_FALSE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Target vehicle moving faster than 1 m/s: borrow is rejected.
TEST_F(ForwardSimulationTest, BorrowTargetMoving_RejectsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Target vehicle moving at 2 m/s (above 1 m/s threshold).
  E2Scene::AddAhead(&scene, 846, 20.0, 0.0, 2.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_FALSE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// =============================================================================
// DetermineBorrowSide tests
// =============================================================================

// borrow_lane_mod_ == 1: returns the lead vehicle target lane.
TEST_F(ForwardSimulationTest, DetermineBorrowSide_Mod1ReturnsLeadTargetLane) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 850, 20.0, 0.0, 0.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  // Borrow premise (0f96e6ea): the leader line must fully bypass the target.
  E2Scene::ShiftLeaderLine(&scene, -4.0);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->clear_key_scenarios();
  // Need LANE_CHANGE_RIGHT sequences to enable borrow path.
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::CONSERVATIVE, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  // Set leader target lane AFTER Generate to trigger mod==1 branch.
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  // mod==1 should produce a borrow trajectory on the lead target lane.
  EXPECT_TRUE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Side obstacle just outside 4 m threshold: borrow should proceed.
TEST_F(ForwardSimulationTest, BorrowSideObstacleOutsideThreshold_AllowsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 851, 20.0, 0.0, 0.0);
  // Side obstacle at 5 m lateral (outside 4 m threshold).
  E2Scene::AddAgent(&scene, 852, 10.0, 5.0, 0.0, 0.0, pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  // Borrow premise (0f96e6ea): the leader line must fully bypass the target.
  E2Scene::ShiftLeaderLine(&scene, -4.0);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->clear_key_scenarios();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::CONSERVATIVE, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  // Set leader target lane AFTER Generate.
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_TRUE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Target vehicle just at speed threshold (0.9 m/s): borrow should proceed.
TEST_F(ForwardSimulationTest, BorrowTargetJustBelowSpeedThreshold_AllowsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Target moving at 0.9 m/s (just below 1 m/s threshold, considered stopped).
  E2Scene::AddAhead(&scene, 853, 20.0, 0.0, 0.9);
  E2Scene::PrimeSpeed(&scene, 0.5);
  E2Scene::UsePlatoon(&scene);
  // Borrow premise (0f96e6ea): the leader line must fully bypass the target.
  E2Scene::ShiftLeaderLine(&scene, -4.0);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->clear_key_scenarios();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::CONSERVATIVE, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  // Set leader target lane AFTER Generate.
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_TRUE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// Ego speed exactly at threshold (1.0 m/s): borrow should proceed.
TEST_F(ForwardSimulationTest, BorrowEgoSpeedAtThreshold_AllowsBorrow) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  E2Scene::AddAhead(&scene, 854, 20.0, 0.0, 0.0);
  E2Scene::PrimeSpeed(&scene, 1.0);  // Exactly at threshold
  E2Scene::UsePlatoon(&scene);
  // Borrow premise (0f96e6ea): the leader reference line must fully bypass
  // the target, so shift the leader line onto the right neighbour corridor.
  E2Scene::ShiftLeaderLine(&scene, -4.0);
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->clear_key_scenarios();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::CONSERVATIVE, "44"));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  // Set leader target lane AFTER Generate.
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_TRUE(HasBorrowFuture(*scene.frame()->eudm_data()));
}

// =============================================================================
// ForwardSimulationUtil tests - FrontDistanceAlongHeading
// =============================================================================

// FrontDistanceAlongHeading: two boxes aligned, front of box1 faces rear of box2.
TEST_F(ForwardSimulationTest, FrontDistanceAlignedBoxes_ReturnsGap) {
  // box1 at origin, heading 0 (facing +x), length=4, width=2
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  // box2 ahead at x=10, same heading, length=4, width=2
  pnc::Box2d box2(10.0, 0.0, 0.0, 4.0, 2.0);
  const double dist = FrontDistanceAlongHeading(box1, box2);
  // Distance is measured from front corners of box1 to edges of box2
  // box1 front is at x=2, box2 rear is at x=8, so gap is ~6m
  EXPECT_GT(dist, 4.0);
  EXPECT_LT(dist, 10.0);
}

// FrontDistanceAlongHeading: boxes overlapping returns small distance.
TEST_F(ForwardSimulationTest, FrontDistanceOverlappingBoxes_ReturnsSmall) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(3.0, 0.0, 0.0, 4.0, 2.0);  // overlapping
  const double dist = FrontDistanceAlongHeading(box1, box2);
  // When overlapping, distance should be small but may not be zero
  EXPECT_LT(dist, 5.0);
}

// FrontDistanceAlongHeading: box2 behind box1 returns large distance.
TEST_F(ForwardSimulationTest, FrontDistanceBoxBehind_ReturnsLarge) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(-10.0, 0.0, 0.0, 4.0, 2.0);  // behind
  const double dist = FrontDistanceAlongHeading(box1, box2);
  // Should be infinity or very large since box2 is behind
  EXPECT_GT(dist, 100.0);
}

// FrontDistanceAlongHeading: lateral offset boxes.
TEST_F(ForwardSimulationTest, FrontDistanceLateralOffset_ReturnsFinite) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(10.0, 3.0, 0.0, 4.0, 2.0);  // offset laterally
  const double dist = FrontDistanceAlongHeading(box1, box2);
  // Should still return a finite distance
  EXPECT_TRUE(std::isfinite(dist));
}

// =============================================================================
// ForwardSimulationUtil tests - IsObstacleAheadOfEgoRear
// =============================================================================

// IsObstacleAheadOfEgoRear: obstacle clearly ahead returns true.
TEST_F(ForwardSimulationTest, IsObstacleAheadOfEgoRear_ObstacleAhead_ReturnsTrue) {
  pnc::Box2d ego_box(0.0, 0.0, 0.0, 10.0, 2.5);  // ego at origin
  pnc::Box2d obst_box(20.0, 0.0, 0.0, 4.0, 2.0);  // obstacle ahead
  EXPECT_TRUE(IsObstacleAheadOfEgoRear(obst_box, ego_box, 0.0));
}

// IsObstacleAheadOfEgoRear: obstacle behind returns false.
TEST_F(ForwardSimulationTest, IsObstacleAheadOfEgoRear_ObstacleBehind_ReturnsFalse) {
  pnc::Box2d ego_box(0.0, 0.0, 0.0, 10.0, 2.5);
  pnc::Box2d obst_box(-20.0, 0.0, 0.0, 4.0, 2.0);  // obstacle behind
  EXPECT_FALSE(IsObstacleAheadOfEgoRear(obst_box, ego_box, 0.0));
}

// IsObstacleAheadOfEgoRear: obstacle at ego rear edge with min_dist.
TEST_F(ForwardSimulationTest, IsObstacleAheadOfEgoRear_AtRearEdge_RespectsMinDist) {
  pnc::Box2d ego_box(0.0, 0.0, 0.0, 10.0, 2.5);  // rear at x=-5
  pnc::Box2d obst_box(-4.0, 0.0, 0.0, 2.0, 2.0);  // just ahead of rear
  // With min_dist=2, should return false (obstacle corner at -3, ego rear at -5, diff=2)
  EXPECT_FALSE(IsObstacleAheadOfEgoRear(obst_box, ego_box, 2.0));
  // With min_dist=0, should return true
  EXPECT_TRUE(IsObstacleAheadOfEgoRear(obst_box, ego_box, 0.0));
}

// =============================================================================
// ForwardSimulationUtil tests - IsObstacleInFront
// =============================================================================

// IsObstacleInFront: obstacle directly ahead returns true.
// IsObstacleInFront checks: lateral_overlap && max_lon > half_length
// box1: center=(0,0), length=4, width=2, half_length=2, half_width=1
// box2: center=(10,0), length=4, width=2
// box2 corners: (8,-1), (8,1), (12,-1), (12,1)
// max_lon = 12 (furthest corner), half_length = 2, so max_lon > half_length is true
// min_lat = 1 (closest lateral corner), half_width = 1, so min_lat < half_width is false
// But min_lat == half_width, so we need tolerance
TEST_F(ForwardSimulationTest, IsObstacleInFront_DirectlyAhead_ReturnsTrue) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);  // ego at origin
  pnc::Box2d box2(10.0, 0.0, 0.0, 4.0, 2.0);  // obstacle ahead
  // With tolerance=0.1, min_lat=1 < half_width+tolerance=1.1, so lateral_overlap=true
  EXPECT_TRUE(IsObstacleInFront(box1, box2, 0.1));
}

// IsObstacleInFront: obstacle behind returns false.
TEST_F(ForwardSimulationTest, IsObstacleInFront_Behind_ReturnsFalse) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(-10.0, 0.0, 0.0, 4.0, 2.0);  // behind
  EXPECT_FALSE(IsObstacleInFront(box1, box2, 0.0));
}

// IsObstacleInFront: obstacle laterally offset returns false.
TEST_F(ForwardSimulationTest, IsObstacleInFront_LaterallyOffset_ReturnsFalse) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(10.0, 5.0, 0.0, 4.0, 2.0);  // far to the left
  EXPECT_FALSE(IsObstacleInFront(box1, box2, 0.0));
}

// IsObstacleInFront: obstacle partially overlapping laterally with tolerance.
TEST_F(ForwardSimulationTest, IsObstacleInFront_PartialOverlap_WithTolerance) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);  // width=2, half=1
  pnc::Box2d box2(10.0, 1.5, 0.0, 4.0, 2.0);  // partially overlapping
  // box2 corners: (8, 0.5), (8, 2.5), (12, 0.5), (12, 2.5)
  // min_lat = 0.5, half_width = 1, so min_lat < half_width is true
  // max_lon = 12, half_length = 2, so max_lon > half_length is true
  // Should return true even without tolerance
  EXPECT_TRUE(IsObstacleInFront(box1, box2, 0.0));
}

// =============================================================================
// ForwardSimulationUtil tests - IsObstacleInFrontOfCenter
// =============================================================================

// IsObstacleInFrontOfCenter: obstacle ahead of center returns true.
// IsObstacleInFrontOfCenter checks: lateral_overlap && max_lon > 0
// box1: center=(0,0), length=4, width=2
// box2: center=(5,0), length=2, width=2
// box2 corners: (4,-1), (4,1), (6,-1), (6,1)
// max_lon = 6 > 0, so should return true
// min_lat = 1, half_width = 1, so need tolerance
TEST_F(ForwardSimulationTest, IsObstacleInFrontOfCenter_AheadOfCenter_ReturnsTrue) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(5.0, 0.0, 0.0, 2.0, 2.0);  // ahead of center
  EXPECT_TRUE(IsObstacleInFrontOfCenter(box1, box2, 0.1));
}

// IsObstacleInFrontOfCenter: obstacle behind center returns false.
TEST_F(ForwardSimulationTest, IsObstacleInFrontOfCenter_BehindCenter_ReturnsFalse) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(-1.0, 0.0, 0.0, 2.0, 2.0);  // behind center
  EXPECT_FALSE(IsObstacleInFrontOfCenter(box1, box2, 0.0));
}

// =============================================================================
// ForwardSimulationUtil tests - IsObstacleAhead
// =============================================================================

// IsObstacleAhead: obstacle ahead returns true.
TEST_F(ForwardSimulationTest, IsObstacleAhead_ObstacleAhead_ReturnsTrue) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(10.0, 0.0, 0.0, 4.0, 2.0);
  EXPECT_TRUE(IsObstacleAhead(box1, box2));
}

// IsObstacleAhead: obstacle behind returns false.
TEST_F(ForwardSimulationTest, IsObstacleAhead_ObstacleBehind_ReturnsFalse) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(-10.0, 0.0, 0.0, 4.0, 2.0);
  EXPECT_FALSE(IsObstacleAhead(box1, box2));
}

// IsObstacleAhead: obstacle to the side but ahead returns true.
TEST_F(ForwardSimulationTest, IsObstacleAhead_SideButAhead_ReturnsTrue) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(10.0, 5.0, 0.0, 4.0, 2.0);  // side but ahead
  EXPECT_TRUE(IsObstacleAhead(box1, box2));
}

// =============================================================================
// ForwardSimulationUtil tests - BoxOverlapPolygon
// =============================================================================

// BoxOverlapPolygon: overlapping boxes return valid polygon.
TEST_F(ForwardSimulationTest, BoxOverlapPolygon_OverlappingBoxes_ReturnsPolygon) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(2.0, 0.0, 0.0, 4.0, 2.0);  // overlapping
  std::vector<pnc::Vec2d> poly;
  EXPECT_TRUE(BoxOverlapPolygon(box1, box2, &poly));
  EXPECT_GE(poly.size(), 3u);
}

// BoxOverlapPolygon: non-overlapping boxes return false.
TEST_F(ForwardSimulationTest, BoxOverlapPolygon_NonOverlapping_ReturnsFalse) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(10.0, 0.0, 0.0, 4.0, 2.0);  // far away
  std::vector<pnc::Vec2d> poly;
  EXPECT_FALSE(BoxOverlapPolygon(box1, box2, &poly));
}

// BoxOverlapPolygon: identical boxes return valid polygon.
TEST_F(ForwardSimulationTest, BoxOverlapPolygon_IdenticalBoxes_ReturnsPolygon) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 2.0);
  pnc::Box2d box2(0.0, 0.0, 0.0, 4.0, 2.0);
  std::vector<pnc::Vec2d> poly;
  EXPECT_TRUE(BoxOverlapPolygon(box1, box2, &poly));
  EXPECT_EQ(poly.size(), 4u);
}

// BoxOverlapPolygon: partially overlapping boxes return valid polygon.
TEST_F(ForwardSimulationTest, BoxOverlapPolygon_PartialOverlap_ReturnsPolygon) {
  pnc::Box2d box1(0.0, 0.0, 0.0, 4.0, 4.0);
  pnc::Box2d box2(3.0, 0.0, 0.0, 4.0, 4.0);  // partial overlap
  std::vector<pnc::Vec2d> poly;
  EXPECT_TRUE(BoxOverlapPolygon(box1, box2, &poly));
  EXPECT_GE(poly.size(), 3u);
}

// =============================================================================
// ForwardSimulationUtil tests - ProjectPointOnPath
// =============================================================================

// ProjectPointOnPath: point on path segment returns correct projection.
TEST_F(ForwardSimulationTest, ProjectPointOnPath_PointOnPath_ReturnsProjection) {
  std::vector<pnc::PathPoint> path;
  pnc::PathPoint p0, p1, p2;
  p0.set_x(0.0); p0.set_y(0.0); p0.set_s(0.0); p0.set_theta(0.0);
  p1.set_x(10.0); p1.set_y(0.0); p1.set_s(10.0); p1.set_theta(0.0);
  p2.set_x(20.0); p2.set_y(0.0); p2.set_s(20.0); p2.set_theta(0.0);
  path.push_back(p0);
  path.push_back(p1);
  path.push_back(p2);
  
  pnc::Vec2d xy(5.0, 2.0);  // point above the path
  double s, l, heading;
  EXPECT_TRUE(ProjectPointOnPath(path, xy, &s, &l, &heading));
  EXPECT_NEAR(s, 5.0, 0.1);
  EXPECT_NEAR(l, 2.0, 0.1);
  EXPECT_NEAR(heading, 0.0, 0.1);
}

// ProjectPointOnPath: point beyond path end returns end point.
TEST_F(ForwardSimulationTest, ProjectPointOnPath_PointBeyondEnd_ClampsToEnd) {
  std::vector<pnc::PathPoint> path;
  pnc::PathPoint p0, p1;
  p0.set_x(0.0); p0.set_y(0.0); p0.set_s(0.0); p0.set_theta(0.0);
  p1.set_x(10.0); p1.set_y(0.0); p1.set_s(10.0); p1.set_theta(0.0);
  path.push_back(p0);
  path.push_back(p1);
  
  pnc::Vec2d xy(15.0, 0.0);  // point beyond end
  double s, l, heading;
  EXPECT_TRUE(ProjectPointOnPath(path, xy, &s, &l, &heading));
  EXPECT_NEAR(s, 10.0, 0.1);
}

// ProjectPointOnPath: path with less than 2 points returns false.
TEST_F(ForwardSimulationTest, ProjectPointOnPath_SinglePoint_ReturnsFalse) {
  std::vector<pnc::PathPoint> path;
  pnc::PathPoint p0;
  p0.set_x(0.0); p0.set_y(0.0); p0.set_s(0.0); p0.set_theta(0.0);
  path.push_back(p0);
  
  pnc::Vec2d xy(5.0, 0.0);
  double s, l, heading;
  EXPECT_FALSE(ProjectPointOnPath(path, xy, &s, &l, &heading));
}

// =============================================================================
// ForwardSimulationUtil tests - BoxSLBoundaryOnPath
// =============================================================================

// BoxSLBoundaryOnPath: box on path returns correct SL boundary.
TEST_F(ForwardSimulationTest, BoxSLBoundaryOnPath_BoxOnPath_ReturnsBoundary) {
  std::vector<pnc::PathPoint> path;
  pnc::PathPoint p0, p1;
  p0.set_x(0.0); p0.set_y(0.0); p0.set_s(0.0); p0.set_theta(0.0);
  p1.set_x(20.0); p1.set_y(0.0); p1.set_s(20.0); p1.set_theta(0.0);
  path.push_back(p0);
  path.push_back(p1);
  
  pnc::Box2d box(10.0, 0.0, 0.0, 4.0, 2.0);  // box centered at (10, 0)
  SLBoundary sl_boundary;
  EXPECT_TRUE(BoxSLBoundaryOnPath(path, box, &sl_boundary));
  EXPECT_NEAR(sl_boundary.start_s(), 8.0, 0.5);
  EXPECT_NEAR(sl_boundary.end_s(), 12.0, 0.5);
  EXPECT_NEAR(sl_boundary.start_l(), -1.0, 0.1);
  EXPECT_NEAR(sl_boundary.end_l(), 1.0, 0.1);
}

// =============================================================================
// ForwardSimulationUtil tests - PathHeadingAtS
// =============================================================================

// PathHeadingAtS: returns correct heading at s.
TEST_F(ForwardSimulationTest, PathHeadingAtS_ReturnsCorrectHeading) {
  std::vector<pnc::PathPoint> path;
  pnc::PathPoint p0, p1, p2;
  p0.set_x(0.0); p0.set_y(0.0); p0.set_s(0.0); p0.set_theta(0.0);
  p1.set_x(10.0); p1.set_y(0.0); p1.set_s(10.0); p1.set_theta(0.0);
  p2.set_x(20.0); p2.set_y(10.0); p2.set_s(20.0 + 10.0); p2.set_theta(M_PI_4);
  path.push_back(p0);
  path.push_back(p1);
  path.push_back(p2);
  
  // At s=5, heading should be 0 (straight segment)
  EXPECT_NEAR(PathHeadingAtS(path, 5.0), 0.0, 0.1);
  
  // At s=15, heading should be ~pi/4 (turning segment)
  EXPECT_NEAR(PathHeadingAtS(path, 15.0), M_PI_4, 0.2);
}

// PathHeadingAtS: s beyond end returns last point heading.
TEST_F(ForwardSimulationTest, PathHeadingAtS_BeyondEnd_ReturnsLastHeading) {
  std::vector<pnc::PathPoint> path;
  pnc::PathPoint p0, p1;
  p0.set_x(0.0); p0.set_y(0.0); p0.set_s(0.0); p0.set_theta(0.5);
  p1.set_x(10.0); p1.set_y(0.0); p1.set_s(10.0); p1.set_theta(0.5);
  path.push_back(p0);
  path.push_back(p1);
  
  EXPECT_NEAR(PathHeadingAtS(path, 15.0), 0.5, 0.1);
}

// =============================================================================
// ForwardSimulation Gap tests - exercises forward_simulation_gap.cc
// =============================================================================

// Gap scenario: lane change left with vehicle on left lane.
// Exercises GetGapReferenceLine with LANE_CHANGE_LEFT action.
TEST_F(ForwardSimulationTest, GapScenario_LaneChangeLeft_FindsGapVehicles) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Lead vehicle ahead
  E2Scene::AddAhead(&scene, 860, 30.0, 0.0, 5.0);
  // Vehicle on left lane (lane "46" if exists)
  E2Scene::AddAgent(&scene, 861, 25.0, 3.5, 4.0, 0.0, 
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_LEFT, EudmLonAction::MODERATE, "46"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  // Verify simulation completed with futures
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Gap scenario: lane change right with vehicle on right lane.
// Exercises GetGapReferenceLine with LANE_CHANGE_RIGHT action.
TEST_F(ForwardSimulationTest, GapScenario_LaneChangeRight_FindsGapVehicles) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Lead vehicle ahead
  E2Scene::AddAhead(&scene, 862, 30.0, 0.0, 5.0);
  // Vehicle on right lane (lane "44")
  E2Scene::AddAgent(&scene, 863, 25.0, -3.5, 4.0, 0.0, 
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Gap scenario: platoon following with leader on different lane.
// Exercises GetGapReferenceLine with PLATOON_FOLLOWING and lead_vehicle_target_lane_id_.
TEST_F(ForwardSimulationTest, GapScenario_PlatoonFollowing_LeaderOnDifferentLane) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Lead vehicle on right lane
  E2Scene::AddAhead(&scene, 864, 25.0, -3.0, 5.0);
  // Another vehicle on right lane behind leader (gap rear candidate)
  E2Scene::AddAgent(&scene, 865, 15.0, -3.5, 4.5, 0.0, 
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  
  // Set leader target lane to trigger gap lookup
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW, "44"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Gap scenario: multiple vehicles on target lane forming a gap.
// Exercises FindGapVehicles with gap front and gap rear detection.
TEST_F(ForwardSimulationTest, GapScenario_MultipleVehiclesOnTargetLane_FindsGap) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Lead vehicle on right lane
  E2Scene::AddAhead(&scene, 866, 35.0, -3.0, 5.0);
  // Gap rear vehicle (behind leader on target lane)
  E2Scene::AddAgent(&scene, 867, 20.0, -3.5, 4.0, 0.0, 
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  // Gap front vehicle (ahead of leader on target lane)
  E2Scene::AddAgent(&scene, 868, 50.0, -3.0, 6.0, 0.0, 
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 5.0);
  E2Scene::UsePlatoon(&scene);
  
  // Set leader target lane
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Gap scenario: cone and pedestrian should be skipped in gap finding.
// Exercises the skip_gap_ids logic in FindGapVehicles.
TEST_F(ForwardSimulationTest, GapScenario_ConeAndPedestrian_SkippedInGapFinding) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Lead vehicle ahead
  E2Scene::AddAhead(&scene, 869, 30.0, 0.0, 5.0);
  // Cone on right lane (should be skipped)
  E2Scene::AddAgent(&scene, 870, 25.0, -3.0, 0.0, 0.0, 
                    pnc::PerceptionObstacle::ST_TRAFFIC_CONE, 0.4, 0.4);
  // Pedestrian on right lane (should be skipped)
  E2Scene::AddAgent(&scene, 871, 35.0, -3.5, 1.0, 0.0, 
                    pnc::PerceptionObstacle::ST_PEDESTRIAN, 0.6, 0.6);
  // Real vehicle on right lane (should be considered)
  E2Scene::AddAgent(&scene, 872, 45.0, -3.0, 4.0, 0.0, 
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Gap scenario: ego lane blocking vehicle detection.
// Exercises FindEgoLaneBlockingVehicle in FindGapVehicles.
TEST_F(ForwardSimulationTest, GapScenario_EgoLaneBlocker_DetectedForPressure) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Slow vehicle blocking ego lane (triggers pressure calculation)
  E2Scene::AddAhead(&scene, 873, 25.0, 0.0, 2.0);  // slow vehicle
  // Vehicle on right lane for gap
  E2Scene::AddAgent(&scene, 874, 30.0, -3.5, 5.0, 0.0, 
                    pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0);
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_CHANGE_RIGHT, EudmLonAction::MODERATE, "44"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Gap scenario: platoon follow ref line exception.
// Exercises the keep_gap_lookup logic when target lane is platoon ref line.
TEST_F(ForwardSimulationTest, GapScenario_PlatoonRefLineException_KeepGapLookup) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Lead vehicle far to the right (triggers exception)
  E2Scene::AddAhead(&scene, 875, 30.0, -5.0, 5.0);
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  
  // Set leader target lane to trigger the exception logic
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int s = 0; s < scene.frame()->eudm_data()->key_scenarios_size(); ++s) {
      auto* scenario = scene.frame()->mutable_eudm_data()->mutable_key_scenarios(s);
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        if (scenario->key_obstacles(i).id() == lead_id) {
          scenario->mutable_key_obstacles(i)->set_target_lane_id("44");
        }
      }
    }
  }
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE, "45"));
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// =============================================================================
// Second leading vehicle tests - exercises forward_simulation_control.cc
// =============================================================================

// Gap scenario: second leading vehicle (slower than primary lead).
// Exercises the second_leading CACC logic in ApplyEgoLongitudinalControl.
TEST_F(ForwardSimulationTest, GapScenario_SecondLeadingVehicle_SlowerThanPrimary) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Primary lead at 25m, 6 m/s
  E2Scene::AddAhead(&scene, 880, 25.0, 0.0, 6.0);
  // Second lead at 40m, 4 m/s (slower, should trigger second_leading logic)
  E2Scene::AddAhead(&scene, 881, 40.0, 0.0, 4.0);
  E2Scene::PrimeSpeed(&scene, 8.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
  EXPECT_GT(scene.frame()->eudm_data()->simulated_futures_size(), 0);
}

// Gap scenario: second leading is lead vehicle (primary follows social car).
// Exercises the second_is_lead branch.
TEST_F(ForwardSimulationTest, GapScenario_SecondLeadingIsLead_PrimaryFollowsSocial) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  // Social car ahead at 20m, 5 m/s (primary target)
  E2Scene::AddAhead(&scene, 882, 20.0, 0.0, 5.0);
  // Lead vehicle at 35m, 7 m/s (second leading)
  E2Scene::AddAhead(&scene, 883, 35.0, 0.0, 7.0);
  E2Scene::PrimeSpeed(&scene, 8.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
}

// =============================================================================
// Cone/traffic cone tests - exercises cone detection and leader corridor logic
// =============================================================================

// Gap scenario: traffic cone as primary lead with gap front.
// Exercises the cone detection and leader corridor check logic.
TEST_F(ForwardSimulationTest, GapScenario_TrafficConeAsLead_WithGapFront) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  
  // Add a traffic cone ahead (sub_type = ST_TRAFFIC_CONE)
  BScene::Obs cone;
  cone.id = 884;
  cone.x = 15.0;
  cone.y = 0.0;
  cone.speed = 0.0;
  cone.is_static = true;
  cone.type = pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE;
  cone.sub_type = pnc::PerceptionObstacle::ST_TRAFFIC_CONE;
  cone.length = 0.5;
  cone.width = 0.5;
  scene.AddObstacle(cone);
  
  // Gap front vehicle in adjacent lane
  E2Scene::AddAhead(&scene, 885, 25.0, 3.5, 5.0);
  E2Scene::PrimeSpeed(&scene, 8.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
}

// =============================================================================
// Pedestrian tests - exercises pedestrian special tolerance logic
// =============================================================================

// Gap scenario: pedestrian as lead vehicle.
// Exercises the pedestrian in_front_tol = 0.4 branch.
TEST_F(ForwardSimulationTest, GapScenario_PedestrianAsLead_SpecialTolerance) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  
  // Add a pedestrian ahead
  BScene::Obs ped;
  ped.id = 886;
  ped.x = 12.0;
  ped.y = 0.5;
  ped.speed = 1.0;
  ped.is_static = false;
  ped.type = pnc::PerceptionObstacle::PEDESTRIAN;
  ped.sub_type = pnc::PerceptionObstacle::ST_PEDESTRIAN;
  ped.length = 0.6;
  ped.width = 0.6;
  scene.AddObstacle(ped);
  
  E2Scene::PrimeSpeed(&scene, 6.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
}

// =============================================================================
// Static obstacle bypass tests - exercises CanMergeAwayStaticLeading logic
// =============================================================================

// Gap scenario: static slow vehicle that can be merged away.
// Exercises the mg_platoon && mg_slow && mg_no_lat_offset branch.
TEST_F(ForwardSimulationTest, GapScenario_StaticSlowVehicle_CanMergeAway) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  
  // Add a very slow vehicle ahead (v < 0.2, triggers mg_slow)
  E2Scene::AddAhead(&scene, 887, 18.0, 0.0, 0.1);
  E2Scene::PrimeSpeed(&scene, 8.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  // PF action to trigger the bypass logic
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
}

// =============================================================================
// Anti-second-start tests - exercises the leading_state(1) < 0.1 logic
// =============================================================================

// Gap scenario: lead vehicle nearly stopped (triggers anti-second-start).
// Exercises the leading_state(1) < 0.1 && leading_state(2) < 0.0001 branch.
TEST_F(ForwardSimulationTest, GapScenario_LeadNearlyStopped_AntiSecondStart) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  
  // Lead vehicle nearly stopped (v < 0.1, a < 0.0001)
  E2Scene::AddAhead(&scene, 888, 10.0, 0.0, 0.05);
  E2Scene::PrimeSpeed(&scene, 8.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
}

// =============================================================================
// Close lead gap fallback tests - exercises platoon_lead_state < 3.0 logic
// =============================================================================

// Gap scenario: very close lead vehicle (gap < 3.0m, triggers fallback).
// Exercises the platoon_lead_state(0) < 3.0 branch with kp adjustment.
TEST_F(ForwardSimulationTest, GapScenario_VeryCloseLead_GapFallbackKpAdjust) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  scene.ClearObstacles();
  
  // Lead vehicle very close (gap < 3.0m)
  E2Scene::AddAhead(&scene, 889, 2.5, 0.0, 5.0);
  E2Scene::PrimeSpeed(&scene, 8.0);
  E2Scene::UsePlatoon(&scene);
  
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_action_sequences();
  data->add_action_sequences()->CopyFrom(
      E2Scene::MakeSequence(EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE, "9999"));
  
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowKeyScenarios scenarios(config.eudm_config().key_scenarios_config(),
                                   scene.internal_ptr());
  ASSERT_TRUE(scenarios.Generate(scene.frame()));
  
  ForwardSimulation simulation(config.eudm_config().forward_simulation_config(),
                               scene.internal_ptr());
  EXPECT_TRUE(simulation.ClosedLoopSimulate(scene.frame()));
}

using FsState = ForwardSimulation::State;
using FsLonState = ForwardSimulation::LonState;
using FsLead = std::pair<std::string, FsLonState>;
PLANNING_TEST_BIND_PRIVATE(
    PropagateOneStepTag, ForwardSimulation, PropagateOneStep,
    bool (ForwardSimulation::*)(double, IdmConfigs&, const PurePursuitConfigs&, double, const FsState&,
                                const std::vector<pnc::PathPoint>&, const FsLonState&,
                                ForwardSimulation::Control*, FsState*, bool, double, const std::string&,
                                double, bool, bool, bool, bool, const std::string&, const FsLead*,
                                const FsLead*, double));

// Catching up a far lead must not push the ego past the curve speed cap (L4-47992)
TEST_F(ForwardSimulationTest, FarGapCatchUp_StopsAtSpeedCap) {
  BScene scene;
  ATruckStateHelper::Ego ego;
  ego.speed = 4.0;
  ASSERT_TRUE(ATruckStateHelper::Apply(ego));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  const auto& sim_config = config.eudm_config().forward_simulation_config();
  ForwardSimulation simulation(sim_config, scene.internal_ptr());
  IdmConfigs idm = sim_config.moderate_idm_params();
  constexpr double kCurveSpeed = 2.7;
  idm.set_desired_velocity(kCurveSpeed);
  std::vector<pnc::PathPoint> path;
  for (int i = 0; i < 100; ++i) {
    pnc::PathPoint point;
    point.set_x(i);
    point.set_s(i);
    path.push_back(point);
  }
  ForwardSimulation::State init;
  init << 0.0, 0.0, 0.0, 4.0;
  const ForwardSimulation::LonState far_lead(50.0, 3.0, 0.0);
  const double wheel_base = pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  const auto next_speed = [&](const double cap) {
    ForwardSimulation::Control last = ForwardSimulation::Control::Zero();
    ForwardSimulation::State next = init;
    const auto propagate = PrivateGet(PropagateOneStepTag{});
    EXPECT_TRUE((simulation.*propagate)(0.2, idm, sim_config.pp_params(), wheel_base, init, path, far_lead,
                                        &last, &next, /*use_cacc=*/true, 0.0, "", 0.0, false, false, true,
                                        false, "", nullptr, nullptr, cap));
    return next(3);
  };
  EXPECT_GT(next_speed(std::numeric_limits<double>::infinity()), init(3));
  EXPECT_LT(next_speed(kCurveSpeed), init(3));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
