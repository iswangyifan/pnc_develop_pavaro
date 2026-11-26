/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/debug/debug_frame_builder.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(
    bool drop_radar_only = true) {
  SafetyGuardianConfig config;
  config.prediction_obstacle_processing.static_speed_threshold_mps = 0.2;
  config.prediction_obstacle_processing
      .static_prediction_displacement_threshold_m = 0.5;
  config.prediction_obstacle_processing.drop_radar_only = drop_radar_only;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

WorldModelObstacle MakeObstacle(uint32_t id, double length, double width,
                                bool is_static) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.length = length;
  obstacle.width = width;
  obstacle.is_static = is_static;
  obstacle.vx = is_static ? 0.0 : 1.0;
  // Camera bit so dimension tests are not dropped as unset fusion.
  obstacle.fusion_state = 32;
  return obstacle;
}

void TestOncomingVehicleDisplayAttribute() {
  using Type = WorldModelObstacle::ObstacleType;
  struct Case {
    const char* name;
    double body_deg;
    double motion_deg;
    double speed;
    Type type;
    bool valid_ego;
    double threshold_deg;
    bool expected;
  };
  const Case cases[] = {
      {"body cue", 160, 90, 5, Type::VEHICLE, true, 150, true},
      {"motion cue", 148, -152, 5, Type::VEHICLE, true, 150, true},
      {"same direction", 0, 0, 5, Type::VEHICLE, true, 150, false},
      {"crossing", 90, 90, 5, Type::VEHICLE, true, 150, false},
      {"stopped", 180, 180, 0, Type::VEHICLE, true, 150, false},
      {"below speed gate", 180, 180, 0.5, Type::VEHICLE, true, 150, false},
      {"non vehicle", 180, 180, 5, Type::PEDESTRIAN, true, 150, false},
      {"missing ego", 180, 180, 5, Type::VEHICLE, false, 150, false},
      {"configured angle", 148, -152, 5, Type::VEHICLE, true, 170, false},
  };
  for (const auto& test : cases) {
    auto injector = MakeInjector();
    auto config = injector->internal()->config();
    config.prediction_obstacle_collision.obstacle_direction_source =
        ObstacleDirectionSource::kNative;
    config.classified_risk.wrong_way_vehicle.min_speed_mps = 1.0;
    config.classified_risk.wrong_way_vehicle.min_heading_diff_deg =
        test.threshold_deg;
    // The display attribute is independent of alarm enable/upgrade switches.
    config.classified_risk.wrong_way_vehicle.enabled = false;
    config.classified_risk.wrong_way_vehicle.upgrade_enabled = false;
    injector->internal()->set_config(config);
    Frame frame;
    frame.Init(1, 10.0, InputSnapshot{});
    auto* ego = frame.mutable_ego_model();
    ego->has_state = test.valid_ego;
    ego->state.valid = test.valid_ego;
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = true;
    auto obstacle = MakeObstacle(42, 4.0, 2.0, false);
    obstacle.type = test.type;
    obstacle.x = 20.0;
    obstacle.heading = test.body_deg * M_PI / 180.0;
    obstacle.vx = test.speed * std::cos(test.motion_deg * M_PI / 180.0);
    obstacle.vy = test.speed * std::sin(test.motion_deg * M_PI / 180.0);
    world->prediction_obstacles.push_back(obstacle);
    PredictionObstacleProcessTask task(injector);
    GuardianOutput output;
    const std::string name = test.name;
    ExpectTrue(task.Execute(&frame, &output), name + " process executes");
    ExpectTrue(world->processed_prediction_obstacles.size() == 1,
               name + " keeps processed obstacle");
    if (world->processed_prediction_obstacles.size() != 1) continue;
    ExpectTrue(world->processed_prediction_obstacles[0].is_oncoming_vehicle ==
                   test.expected,
               name + " preprocessing marks oncoming");
    const auto debug = BuildSafetyGuardianDebugFrame(1, frame, config, output);
    ExpectTrue(debug.prediction_obstacles.size() == 1,
               name + " keeps debug obstacle");
    if (debug.prediction_obstacles.size() != 1) continue;
    ExpectTrue(debug.prediction_obstacles[0].is_oncoming_vehicle == test.expected,
               name + " debug copies processed attribute");
    ExpectTrue(DebugFrameToJson(debug).find(
                   std::string("\"is_oncoming_vehicle\":") +
                   (test.expected ? "true" : "false")) != std::string::npos,
               name + " JSONL carries oncoming attribute");
  }
}

void TestNativePredictionWithoutEgoEnrichment() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* world = frame.mutable_world_model();
  world->has_prediction_obstacles = true;
  auto obstacle = MakeObstacle(36737, 11.760439, 2.790323, false);
  obstacle.x = 9.350401;
  obstacle.y = 7.220993;
  obstacle.vx = 8.111773;
  obstacle.vy = -0.384497;
  obstacle.has_acceleration = true;
  obstacle.ax = -5.236367;
  world->prediction_obstacles.push_back(obstacle);
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, nullptr), "native fallback without ego executes");
  ExpectTrue(world->processed_prediction_obstacles.size() == 1,
             "native fallback keeps obstacle without ego enrichment");
  if (world->processed_prediction_obstacles.size() != 1) return;
  const auto& processed = world->processed_prediction_obstacles.front();
  ExpectTrue(processed.native_vx == obstacle.vx &&
                 processed.native_vy == obstacle.vy,
             "raw velocity snapshot exists even when enrichment is skipped");
  ExpectTrue(!processed.collision_prediction_trajectories.empty(),
             "native fallback trajectory exists without ego enrichment");
  if (processed.collision_prediction_trajectories.empty()) return;
  const auto& last =
      processed.collision_prediction_trajectories.front().points.back();
  ExpectTrue(std::fabs(last.x - obstacle.x -
                       obstacle.vx * last.relative_time) < 1e-9 &&
                 std::fabs(last.y - obstacle.y -
                           obstacle.vy * last.relative_time) < 1e-9 &&
                 last.a == 0.0,
             "fallback keeps native CV despite input acceleration");
}

void TestFiltersInvalidDimensionsAndPreservesActualSize() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(1, 0.11, 0.11, true));
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(2, 4.0, 2.0, false));
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(3, 0.0, 2.0, true));
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(4, 4.0, -1.0, true));
  world_model->prediction_obstacles.emplace_back(MakeObstacle(
      5, std::numeric_limits<double>::quiet_NaN(), 2.0, true));
  world_model->prediction_obstacles.emplace_back(MakeObstacle(
      6, 4.0, std::numeric_limits<double>::infinity(), true));
  world_model->prediction_obstacles.emplace_back(
      MakeObstacle(7, 0.1, 2.0, true));

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask execute");

  ExpectTrue(world_model->prediction_obstacles.size() == 7,
             "raw prediction obstacles should remain unchanged");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 2,
             "only valid prediction obstacles should be processed");
  ExpectTrue(world_model->processed_prediction_obstacles[0].id == 1 &&
                 world_model->processed_prediction_obstacles[1].id == 2,
             "processed prediction order should match raw order");
  ExpectTrue(world_model->processed_prediction_obstacles[0].length == 0.11 &&
                 world_model->processed_prediction_obstacles[0].width == 0.11,
             "small valid dimensions should not be enlarged");
  ExpectTrue(world_model->processed_prediction_obstacles[0].is_static,
             "valid static obstacle should keep is_static");
  ExpectTrue(world_model->processed_prediction_obstacles[0].collision_prediction_cached &&
                 world_model->processed_prediction_obstacles[0].collision_prediction_trajectories.empty(),
             "static obstacle skips dynamic trajectory generation");
  ExpectTrue(!world_model->processed_prediction_obstacles[1].is_static,
             "valid dynamic obstacle should keep is_static false");
  ExpectTrue(world_model->issues.size() == 5,
             "each invalid dimension should create a model issue");
}

void TestRejectsOversizedDimensionsAndKeepsDiagnostics() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* world = frame.mutable_world_model();
  world->has_prediction_obstacles = true;
  world->prediction_obstacles = {
      MakeObstacle(6017, 2616123981824.0, 5.948473930358887, false),
      MakeObstacle(2, 4.0, 40.01, false),
      MakeObstacle(3, 40.01, 2.0, true),
      MakeObstacle(4, std::numeric_limits<double>::max(), 2.0, false),
      MakeObstacle(5, 25.0, 3.0, false),
      MakeObstacle(6, 40.0, 40.0, true)};
  PredictionObstacleProcessTask task(MakeInjector());
  ASSERT_TRUE(task.Execute(&frame, nullptr));
  ASSERT_EQ(world->prediction_obstacles.size(), 6U);
  ASSERT_EQ(world->processed_prediction_obstacles.size(), 2U);
  EXPECT_EQ(world->processed_prediction_obstacles[0].id, 5U);
  EXPECT_DOUBLE_EQ(world->processed_prediction_obstacles[0].length, 25.0);
  EXPECT_EQ(world->processed_prediction_obstacles[1].id, 6U);
  EXPECT_DOUBLE_EQ(world->processed_prediction_obstacles[1].width, 40.0);
  ASSERT_EQ(world->issues.size(), 4U);
  EXPECT_EQ(world->issues[0].code, "PREDICTION_OBSTACLE_LENGTH_INVALID");
  EXPECT_EQ(world->issues[0].target_id, "6017");
  EXPECT_DOUBLE_EQ(world->issues[0].metric_value, 2616123981824.0);
  EXPECT_EQ(world->issues[1].code, "PREDICTION_OBSTACLE_WIDTH_INVALID");
  EXPECT_EQ(world->issues[2].target_id, "3");
  // A corrupt observation must not poison the next valid sample of this ID.
  world->prediction_obstacles = {MakeObstacle(6017, 4.0, 2.0, false)};
  ASSERT_TRUE(task.Execute(&frame, nullptr));
  ASSERT_EQ(world->processed_prediction_obstacles.size(), 1U);
  EXPECT_EQ(world->processed_prediction_obstacles[0].id, 6017U);
}

void TestClearsProcessedOutputWhenRawInputIsEmpty() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.emplace_back(
      MakeObstacle(1, 4.0, 2.0, true));

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask execute without raw input");
  ExpectTrue(!world_model->HasProcessedPredictionObstacles(),
             "processed prediction output should be cleared");
}

void TestClassifiesPredictionMotionInsteadOfTrajectoryPresence() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;

  auto parked = MakeObstacle(10, 4.0, 2.0, false);
  parked.vx = 0.05;
  WorldModelObstacle::PredictionTrajectory parked_trajectory;
  WorldModelObstacle::TrajectoryPoint parked_point;
  parked_point.x = 0.2;
  parked_point.relative_time = 5.0;
  parked_trajectory.points.emplace_back(parked_point);
  parked_trajectory.maneuver_type = 4;
  parked.prediction_trajectories.emplace_back(parked_trajectory);
  world_model->prediction_obstacles.emplace_back(parked);

  auto moving = parked;
  moving.id = 11;
  moving.prediction_trajectories.front().points.front().x = 1.0;
  world_model->prediction_obstacles.emplace_back(moving);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask motion classification");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 2,
             "both motion-classified obstacles should be processed");
  ExpectTrue(world_model->processed_prediction_obstacles[0].id == 10 &&
                 world_model->processed_prediction_obstacles[0].is_static,
             "small prediction displacement should remain static");
  ExpectTrue(world_model->processed_prediction_obstacles[1].id == 11 &&
                 !world_model->processed_prediction_obstacles[1].is_static,
             "large prediction displacement should be dynamic");
}

void TestInvalidRawObstacleDoesNotReachCollisionRisk() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  world_model->has_prediction_obstacles = true;
  WorldModelObstacle obstacle = MakeObstacle(7, 0.0, 0.0, true);
  obstacle.x = 5.0;
  obstacle.y = 0.0;
  world_model->prediction_obstacles.emplace_back(obstacle);

  auto* primary_driver = frame.mutable_primary_driver_model();
  primary_driver->has_planning_behavior = true;
  primary_driver->planning.valid = true;
  WorldModelTrajectoryPoint point;
  point.x = 0.0;
  point.y = 0.0;
  point.s = 0.0;
  primary_driver->planning.trajectory.emplace_back(point);
  auto* ego = frame.mutable_ego_model();
  ego->ego_predicted_trajectory.source = EgoPredictedTrajectorySource::PLANNING;
  EgoPredictedPathPoint path_point;
  path_point.x = point.x;
  path_point.y = point.y;
  path_point.theta = point.theta;
  path_point.kappa = point.kappa;
  path_point.s = point.s;
  ego->ego_predicted_trajectory.path_points.emplace_back(path_point);
  ego->ego_predicted_trajectory.path_valid = true;

  GuardianOutput output;
  auto injector = MakeInjector();
  PredictionObstacleProcessTask process_task(injector);
  PredictionObstacleCollisionTask collision_task(injector);
  ExpectTrue(process_task.Execute(&frame, &output),
             "processing invalid raw prediction obstacle");
  ExpectTrue(collision_task.Execute(&frame, &output),
             "collision task with empty processed prediction input");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "collision task must not fall back to invalid raw obstacle");
}

void TestDropsRadarOnlyFromProcessedAndKeepsRaw() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;

  auto radar_only = MakeObstacle(4727, 4.0, 1.6, true);
  radar_only.fusion_state = 2;
  radar_only.is_debug_obstacle = 2;
  world_model->prediction_obstacles.emplace_back(radar_only);

  auto radar_only_primary = MakeObstacle(2647, 4.9, 1.9, false);
  radar_only_primary.fusion_state = 2;
  radar_only_primary.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(radar_only_primary);

  auto radar_and_camera = MakeObstacle(10, 4.0, 2.0, false);
  radar_and_camera.fusion_state = 2 | 32;
  world_model->prediction_obstacles.emplace_back(radar_and_camera);

  auto lod_only = MakeObstacle(11, 4.0, 2.0, false);
  lod_only.fusion_state = 4;
  lod_only.is_debug_obstacle = 2;
  world_model->prediction_obstacles.emplace_back(lod_only);

  auto unset_fusion = MakeObstacle(12, 4.0, 2.0, false);
  unset_fusion.fusion_state = 0;
  unset_fusion.is_debug_obstacle = 2;
  world_model->prediction_obstacles.emplace_back(unset_fusion);

  auto unset_fusion_primary = MakeObstacle(13, 4.0, 2.0, false);
  unset_fusion_primary.fusion_state = 0;
  unset_fusion_primary.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(unset_fusion_primary);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask radar-only drop");
  ExpectTrue(world_model->prediction_obstacles.size() == 6,
             "raw prediction obstacles should keep radar-only tracks");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 4,
             "fusion_state 2 or 0 should drop only when is_debug!=1");
  ExpectTrue(world_model->processed_prediction_obstacles[0].id == 2647 &&
                 world_model->processed_prediction_obstacles[1].id == 10 &&
                 world_model->processed_prediction_obstacles[2].id == 11 &&
                 world_model->processed_prediction_obstacles[3].id == 13,
             "processed should keep debug1 radar-only, fused, lod-only "
             "debug2, and debug1 unset fusion");
  ExpectTrue(world_model->issues.empty(),
             "radar-only skip is a policy drop, not a model issue");
}

void TestDropsOccOnlyFusionAsUnprocessed() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;

  auto occ_only = MakeObstacle(80, 4.0, 1.6, true);
  occ_only.fusion_state = 8;
  occ_only.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(occ_only);

  auto occ_radar = MakeObstacle(83, 4.0, 1.6, true);
  occ_radar.fusion_state = 8 | 2;  // 10
  occ_radar.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(occ_radar);

  auto occ_and_camera = MakeObstacle(81, 4.0, 1.6, false);
  occ_and_camera.fusion_state = 8 | 32;
  world_model->prediction_obstacles.emplace_back(occ_and_camera);

  auto tiny = MakeObstacle(82, 0.001, 2.0, true);
  world_model->prediction_obstacles.emplace_back(tiny);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask occ-consumed drop");
  ExpectTrue(world_model->prediction_obstacles.size() == 4,
             "raw prediction obstacles should keep occ-consumed tracks");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 1 &&
                 world_model->processed_prediction_obstacles[0].id == 81,
             "fusion_state 8 and 10 should leave processed; 8|32 should stay");
  ExpectTrue(world_model->issues.size() == 1,
             "length 0.001 m should record one invalid-dimension issue");
}

InputSnapshot MakeInputWithHnp(int hnp_work_status) {
  InputSnapshot input;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
      hnp_work_status);
  return input;
}

void SeedLeadAndSocialObstacles(WorldModel* world_model) {
  auto social = MakeObstacle(90, 4.0, 1.6, false);
  social.message_source = 0;
  social.fusion_state = 32;
  social.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(social);

  auto lead_v2v = MakeObstacle(91, 4.0, 1.6, false);
  lead_v2v.message_source = 1;
  lead_v2v.fusion_state = 32;
  lead_v2v.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(lead_v2v);

  auto lead_both = MakeObstacle(92, 4.0, 1.6, false);
  lead_both.message_source = 2;
  lead_both.fusion_state = 32;
  lead_both.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(lead_both);
}

void TestDropsLeadMessageSourceFromProcessedUnderHnpControl() {
  Frame frame;
  frame.Init(1, 0.0, MakeInputWithHnp(3));  // HNP_CONTROL
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  SeedLeadAndSocialObstacles(world_model);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask lead message_source drop");
  ExpectTrue(world_model->prediction_obstacles.size() == 3,
             "raw prediction keeps lead message_source tracks");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 1 &&
                 world_model->processed_prediction_obstacles[0].id == 90,
             "HNP_CONTROL: message_source 1/2 leave processed; 0 stays");
}

void TestKeepsLeadMessageSourceWhenNotHnpControl() {
  // HNP_REJECT (1) matches the non-CONTROL case that must keep lead tracks in
  // social FCW / collision processing.
  Frame frame;
  frame.Init(1, 0.0, MakeInputWithHnp(1));  // HNP_REJECT
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  SeedLeadAndSocialObstacles(world_model);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask keep lead outside HNP_CONTROL");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 3,
             "HNP!=CONTROL: message_source 1/2 stay in processed with social");
}

void TestRadarOnlyPassThroughWhenDropDisabled() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  auto radar_only = MakeObstacle(4727, 4.0, 1.6, true);
  radar_only.fusion_state = 2;
  world_model->prediction_obstacles.emplace_back(radar_only);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector(/*drop_radar_only=*/false));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask radar-only pass through");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 1 &&
                 world_model->processed_prediction_obstacles[0].id == 4727,
             "drop_radar_only=false should keep fusion_state==2 in processed");
}

void TestKeepsVirtualObstacleMixedWithReal() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_prediction_obstacles = true;
  auto real = MakeObstacle(17, 4.0, 2.0, false);
  real.is_debug_obstacle = 1;
  world_model->prediction_obstacles.emplace_back(real);
  auto virtual_obs = MakeObstacle(900001, 4.5, 1.8, false);
  virtual_obs.is_virtual = true;
  virtual_obs.is_debug_obstacle = 1;
  virtual_obs.x = 40.0;
  world_model->prediction_obstacles.emplace_back(virtual_obs);

  GuardianOutput output;
  PredictionObstacleProcessTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleProcessTask virtual mix execute");
  ExpectTrue(world_model->processed_prediction_obstacles.size() == 2,
             "virtual obstacle should enter processed with real tracks");
  bool kept_virtual = false;
  bool kept_real = false;
  for (const auto& obstacle : world_model->processed_prediction_obstacles) {
    if (obstacle.id == 900001) {
      kept_virtual = obstacle.is_virtual;
    }
    if (obstacle.id == 17) {
      kept_real = !obstacle.is_virtual;
    }
  }
  ExpectTrue(kept_virtual && kept_real,
             "processed list should keep virtual flag and real track");
}

void ExpectNear(double value, double expected, double tol,
                const std::string& message) {
  ExpectTrue(std::abs(value - expected) <= tol, message);
}

void TestShadowFitDoesNotChangeProductionKinematics() {
  auto enabled = MakeInjector(false);
  auto disabled = MakeInjector(false);
  auto config = enabled->internal()->config();
  config.prediction_obstacle_processing.frenet_fit_debug_enabled = true;
  enabled->internal()->set_config(config);
  PredictionObstacleProcessTask shadow(enabled), baseline(disabled);
  for (unsigned i = 0; i < 12; ++i) {
    const double t = 10.0 + i * 0.1;
    InputSnapshot input;
    input.reference_line_snapshot.has_message = true;
    input.reference_line_snapshot.timestamp_sec = t;
    LaneLineSnapshot reference;
    reference.id = "lane";
    reference.type = "REFERENCE_LINE_LANE";
    for (int x = -30; x <= 100; ++x) {
      LanePointSnapshot p;
      p.x = x; p.y = i * 0.02;
      reference.points.push_back(p);
    }
    input.reference_line_snapshot.lines.push_back(reference);
    Frame a, b;
    a.Init(i + 1, t, input); b.Init(i + 1, t, input);
    for (auto* f : {&a, &b}) {
      auto* ego = f->mutable_ego_model();
      ego->has_state = true;
      ego->state.valid = true;
      ego->state.world_x = i;
      ego->state.speed_mps = 10;
      auto obstacle = MakeObstacle(901, 6, 2.5, false);
      obstacle.x = 20; obstacle.y = 3.75; obstacle.vx = 10;
      f->mutable_world_model()->has_prediction_obstacles = true;
      f->mutable_world_model()->prediction_obstacles.push_back(obstacle);
    }
    GuardianOutput oa, ob;
    ExpectTrue(shadow.Execute(&a, &oa) && baseline.Execute(&b, &ob),
               "shadow and baseline execute");
    const auto& pa = a.world_model().processed_prediction_obstacles.front();
    const auto& pb = b.world_model().processed_prediction_obstacles.front();
    ExpectNear(pa.vx, pb.vx, 1e-12, "shadow preserves vx");
    ExpectNear(pa.vy, pb.vy, 1e-12, "shadow preserves vy");
    ExpectNear(pa.ax, pb.ax, 1e-12, "shadow preserves ax");
    ExpectNear(pa.ay, pb.ay, 1e-12, "shadow preserves ay");
    ExpectNear(pa.sl_coordinate.SL_l_dot, pb.sl_coordinate.SL_l_dot, 1e-12,
               "shadow preserves production Frenet rate");
    ExpectTrue(pa.is_static == pb.is_static &&
               pa.direction_source == pb.direction_source &&
               pa.prediction_trajectories.size() == pb.prediction_trajectories.size(),
               "shadow preserves classification and prediction source");
    if (i >= 7) {
      ExpectTrue(pa.frenet_fit.valid, "shadow fit is exposed on processed track");
      ExpectNear(pa.frenet_fit.l_dot, 0, 1e-8, "changing line creates no lateral motion");
      SafetyGuardianDebugFrame debug;
      DebugObstacle debug_obstacle;
      debug_obstacle.frenet_fit = pa.frenet_fit;
      debug.prediction_obstacles.push_back(debug_obstacle);
      const auto json = DebugFrameToJson(debug);
      ExpectTrue(json.find("\"frenet_fit\":{\"valid\":true") != std::string::npos &&
                 json.find("\"reference_type\":\"REFERENCE_LINE_LANE\"") != std::string::npos,
                 "JSONL contains independent shadow fit");
    }
  }
}

void TestHighResidualHistoryReachesFrenetPrediction() {
  auto injector = MakeInjector(false);
  auto config = injector->internal()->config();
  config.prediction_obstacle_processing.frenet_fit_debug_enabled = true;
  config.prediction_obstacle_collision.obstacle_direction_source =
      ObstacleDirectionSource::kFitted;
  injector->internal()->set_config(config);
  PredictionObstacleProcessTask task(injector);
  for (unsigned i = 0; i <= 10; ++i) {
    const double t = 10.0 + i * 0.1;
    InputSnapshot input;
    input.reference_line_snapshot.has_message = true;
    input.reference_line_snapshot.timestamp_sec = t;
    LaneLineSnapshot reference;
    reference.id = "lane";
    reference.type = "REFERENCE_LINE_LANE";
    for (int x = -30; x <= 100; ++x) {
      LanePointSnapshot p;
      p.x = x;
      reference.points.push_back(p);
    }
    input.reference_line_snapshot.lines.push_back(reference);
    Frame frame;
    frame.Init(i + 1, t, input);
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.speed_mps = 10.0;
    auto obstacle = MakeObstacle(902, 6.0, 2.5, false);
    obstacle.x = 20.0 + 0.2 * i + (i == 10 ? 2.0 : 0.0);
    obstacle.y = 2.5 + (i == 10 ? 2.0 : 0.0);
    obstacle.vx = 10.0;
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = true;
    world->prediction_obstacles.push_back(obstacle);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "high-residual process executes");
    if (i != 10) continue;
    const auto& result = world->processed_prediction_obstacles.front();
    ExpectTrue(result.has_fitted_direction && result.history_motion_valid &&
                   result.history_fit_residual_m > 0.3,
               "high-residual XY regression retains direction and speed evidence");
    ExpectTrue(result.frenet_fit.valid && !result.frenet_fit.prediction.empty() &&
                   result.frenet_fit.s_residual_m > 0.3 &&
                   result.frenet_fit.l_residual_m > 0.3,
               "high residuals do not indirectly cancel the Frenet prediction");
    ExpectNear(std::hypot(result.vx, result.vy), 10.0, 1.0e-8,
               "high-residual fitted direction retains native speed");
  }
}

void TestFrenetRearRangeAndLowEgoSpeed() {
  auto injector = MakeInjector(false);
  auto config = injector->internal()->config();
  config.prediction_obstacle_collision.obstacle_trajectory_source = "history_fit";
  config.ego_geometry.ego_rear_offset_m = 2.0;
  injector->internal()->set_config(config);
  PredictionObstacleProcessTask task(injector);
  for (unsigned i = 0; i < 12; ++i) {
    const double t = 10.0 + i * 0.1;
    InputSnapshot input;
    input.reference_line_snapshot.has_message = true;
    input.reference_line_snapshot.timestamp_sec = t;
    LaneLineSnapshot reference;
    reference.id = "lane";
    reference.type = "REFERENCE_LINE_LANE";
    for (int x = -80; x <= 100; ++x) {
      LanePointSnapshot p;
      p.x = x;
      reference.points.push_back(p);
    }
    input.reference_line_snapshot.lines.push_back(reference);
    Frame frame;
    frame.Init(i + 1, t, input);
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.world_x = i;
    ego->state.speed_mps = i == 8 ? 0.0 : i == 9 ? 1.735026 :
                           i == 10 ? 2.0 : 10.0 / 3.6;
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = true;
    for (int id = 1; id <= 2; ++id) {
      auto obstacle = MakeObstacle(id, 4.0, 2.0, false);
      obstacle.x = id == 1 ? -15.0 : -45.0;
      obstacle.vx = 10.0;
      world->prediction_obstacles.push_back(obstacle);
    }
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "rear-range processing executes");
    const auto& near = world->processed_prediction_obstacles[0];
    const auto& far = world->processed_prediction_obstacles[1];
    if (i < 7) continue;
    ExpectTrue(near.frenet_fit.valid && near.frenet_fit.in_roi &&
                   near.collision_prediction_source == "history_frenet",
               "Frenet remains usable at zero and below 10kph ego speeds");
    ExpectTrue(!far.frenet_fit.in_roi && !far.frenet_fit.valid,
               "beyond rear 20m remains outside Frenet ROI");
  }
}

void TestProcessTaskFittedVelocityFollowsWorldMotion() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_processing.drop_radar_only = false;
  config.prediction_obstacle_collision.obstacle_direction_source =
      ObstacleDirectionSource::kFitted;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  PredictionObstacleProcessTask task(injector);

  WorldModelObstacle last;
  for (int i = 0; i < 5; ++i) {
    const double t = 0.25 * static_cast<double>(i);
    Frame frame;
    frame.Init(static_cast<uint64_t>(i + 1), t, InputSnapshot{});
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.world_x = 10.0 * t;
    ego->state.speed_mps = 10.0;
    auto* world_model = frame.mutable_world_model();
    world_model->has_prediction_obstacles = true;
    auto obstacle = MakeObstacle(80, 4.0, 2.0, false);
    obstacle.x = 20.0;
    obstacle.y = 0.0;
    obstacle.vx = 0.0;
    obstacle.vy = 4.0;
    world_model->prediction_obstacles.emplace_back(obstacle);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output),
               "fitted velocity process-task execute");
    last = world_model->processed_prediction_obstacles.front();
    if (i < 3) {
      ExpectTrue(!last.has_fitted_direction && last.direction_source == "native",
                 "insufficient history uses raw velocity in process task");
      ExpectNear(last.vx, 0.0, 1.0e-9, "process-task fallback raw vx");
      ExpectNear(last.vy, 4.0, 1.0e-9, "process-task fallback raw vy");
      ExpectNear(world_model->prediction_obstacles.front().vy, 4.0, 1.0e-9,
                 "processed fallback does not overwrite raw obstacle");
    }
  }
  ExpectTrue(last.has_fitted_direction, "process task should expose fitted v");
  ExpectNear(last.vx, 4.0, 0.3, "process-task native speed with fitted direction");
  ExpectNear(last.vy, 0.0, 0.3, "process-task fitted vy");
  ExpectTrue(last.direction_source == "fitted", "process-task source fitted");
}

// Exercise asynchronous input timestamps and ego compensation without relying
// on the selected obstacle velocity to decide the legacy static branch.
class MotionHistoryHarness {
 public:
  explicit MotionHistoryHarness(bool include_moving_target = false)
      : injector_(MakeInjector(false)),
        task_(injector_),
        include_moving_target_(include_moving_target) {
    auto config = injector_->internal()->config();
    // Keep these short fixtures focused on motion-state confirmation and
    // timestamp handling rather than the production minimum history span.
    config.prediction_obstacle_processing.fitted_min_dt_sec = 0.3;
    config.prediction_obstacle_collision.obstacle_direction_source =
        ObstacleDirectionSource::kNative;
    injector_->internal()->set_config(config);
  }

  WorldModelObstacle Sample(double prediction_t, double localization_t,
                            double target_world_x = 20.0,
                            bool legacy_static = false, double yaw_rate = 0.0,
                            bool include_target = true,
                            double target_length = 4.0,
                            double target_width = 2.0,
                            bool localization_timestamp_valid = true) {
    InputSnapshot input;
    input.prediction.received = true;
    input.localization.received = true;
    input.prediction_snapshot.mutable_header()->set_timestamp_sec(100.0 +
                                                                  prediction_t);
    input.localization_snapshot.mutable_header()->set_timestamp_sec(
        localization_timestamp_valid ? 100.0 + localization_t : 0.0);
    Frame frame;
    // Deliberately duplicate planning/frame timestamps: these are not samples.
    frame.Init(++sequence_, 100.0, input);
    auto pose_at = [yaw_rate](double t) {
      EgoState pose;
      pose.valid = true;
      pose.speed_mps = 3.0;
      pose.yaw_rate = yaw_rate;
      pose.world_heading = yaw_rate * t;
      pose.world_x = std::abs(yaw_rate) > 1.0e-8
                         ? 3.0 * std::sin(yaw_rate * t) / yaw_rate
                         : 3.0 * t;
      pose.world_y = std::abs(yaw_rate) > 1.0e-8
                         ? 3.0 * (1.0 - std::cos(yaw_rate * t)) / yaw_rate
                         : 0.0;
      return pose;
    };
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state = pose_at(localization_t);
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = include_target;
    if (include_target) {
      auto obstacle =
          MakeObstacle(901, target_length, target_width, legacy_static);
      const auto measurement_pose = pose_at(prediction_t);
      const double dx = target_world_x - measurement_pose.world_x;
      const double dy = -6.0 - measurement_pose.world_y;
      const double h = measurement_pose.world_heading;
      obstacle.x = dx * std::cos(h) + dy * std::sin(h);
      obstacle.y = -dx * std::sin(h) + dy * std::cos(h);
      // Deliberately wrong radar/native velocity, with a moving prediction.
      obstacle.vx = 4.0;
      WorldModelObstacle::PredictionTrajectory trajectory;
      WorldModelObstacle::TrajectoryPoint point;
      point.x = obstacle.x + 4.0;
      point.y = obstacle.y;
      trajectory.points.push_back(point);
      obstacle.prediction_trajectories.push_back(trajectory);
      world->prediction_obstacles.push_back(obstacle);
      if (include_moving_target_) {
        auto moving = obstacle;
        moving.id = 902;
        moving.is_static = false;
        moving.x += 2.0 * prediction_t * std::cos(h);
        moving.y -= 2.0 * prediction_t * std::sin(h);
        world->prediction_obstacles.push_back(moving);
      }
    }
    GuardianOutput output;
    ExpectTrue(task_.Execute(&frame, &output), "motion-history task execute");
    if (include_target && include_moving_target_ &&
        !world->processed_prediction_obstacles.empty()) {
      moving_target_ = world->processed_prediction_obstacles.back();
    }
    return include_target && !world->processed_prediction_obstacles.empty()
        ? world->processed_prediction_obstacles.front() : WorldModelObstacle{};
  }

  PredictionObstacleProcessTask& task() { return task_; }
  const WorldModelObstacle& moving_target() const { return moving_target_; }

 private:
  std::shared_ptr<DependencyInjector> injector_;
  PredictionObstacleProcessTask task_;
  uint64_t sequence_ = 0;
  bool include_moving_target_ = false;
  WorldModelObstacle moving_target_;
};

void TestTargetsHaveIndependentMotionStates() {
  MotionHistoryHarness harness(true);
  WorldModelObstacle parked;
  for (int i = 0; i <= 7; ++i) {
    const double t = 0.1 * i;
    parked = harness.Sample(t, t + 0.08);
  }
  ExpectTrue(parked.history_is_static && parked.is_static,
             "first target independently confirms parked state");
  const auto& moving = harness.moving_target();
  ExpectTrue(moving.history_motion_state == "moving" && !moving.is_static,
             "second target independently confirms moving state");
  ExpectNear(moving.history_speed_mps, 2.0, 1.0e-8,
             "second target history does not mix first target positions");
}

void TestHistoryStaticOverridesSpuriousNativeMotion() {
  MotionHistoryHarness harness;
  WorldModelObstacle last;
  for (int i = 0; i <= 7; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08);
    if (i < 5)
      ExpectTrue(!last.history_is_static,
                 "static requires three independent valid windows");
  }
  ExpectTrue(
      last.history_motion_valid && last.history_is_static && last.is_static,
      "parked world position overrides wrong moving radar and prediction");
  ExpectTrue(!last.legacy_is_static,
             "history static branch is independent of legacy branch");
  ExpectNear(last.history_speed_mps, 0.0, 1.0e-8,
             "matched ego pose cancels ego motion");
  ExpectNear(last.history_timestamp_sec, 100.7, 1.0e-8,
             "sample uses prediction timestamp");
  ExpectNear(last.history_span_sec, 0.7, 1.0e-8,
             "duplicate frame times do not shorten history");
  ExpectTrue(!last.has_fitted_direction,
             "static estimate does not require fitted displacement gate");
  // Original static classification must always win even after confirmed motion.
  for (int i = 8; i <= 28; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.0 + 2.0 * (t - 0.7), i == 28);
    if (i == 8)
      ExpectTrue(last.history_is_static,
                 "one start-up sample cannot release static state");
    if (i == 27)
      ExpectTrue(!last.is_static && last.history_motion_state == "moving",
                 "sustained real movement releases history static state");
  }
  ExpectTrue(
      last.history_motion_state == "static" && last.legacy_is_static &&
          last.is_static && last.history_motion_state_source == "legacy",
      "legacy static evidence immediately refreshes confirmed target state");
  for (int i = 29; i <= 50; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 24.2);
  }
  ExpectTrue(last.history_motion_state == "static" && last.is_static &&
                 !last.legacy_is_static,
             "a moving target can stop and re-enter confirmed history static");
}

void TestDuplicatePredictionsDoNotAdvanceMotionState() {
  MotionHistoryHarness harness;
  WorldModelObstacle last;
  for (int i = 0; i <= 3; ++i) last = harness.Sample(0.1 * i, 0.1 * i + 0.08);
  const auto count = last.history_ego_frame.size();
  for (int i = 0; i < 10; ++i) last = harness.Sample(0.3, 0.39 + 0.01 * i);
  ExpectTrue(!last.history_is_static && last.history_ego_frame.size() == count,
             "reprocessing same prediction does not add history or "
             "confirmation counts");
  last = harness.Sample(0.4, 0.49);
  ExpectTrue(!last.history_is_static,
             "second independent evidence still unconfirmed");
  last = harness.Sample(0.5, 0.58);
  ExpectTrue(last.history_is_static,
             "third independent evidence confirms static");
  last = harness.Sample(0.5, 1.2);
  ExpectTrue(
      !last.history_is_static && last.history_motion_state == "unknown",
      "stale prediction expires history state despite repeated execution");
}

void TestHistoryResetAndPoseAlignmentFailure() {
  MotionHistoryHarness harness;
  WorldModelObstacle last;
  for (int i = 0; i <= 6; ++i) last = harness.Sample(0.1 * i, 0.1 * i + 0.08);
  ExpectTrue(last.history_is_static, "setup has confirmed parked state");
  last = harness.Sample(2.0, 2.08);
  ExpectTrue(!last.history_is_static && last.history_ego_frame.size() == 1,
             "measurement gap resets target state and samples");
  for (int i = 1; i <= 6; ++i)
    last = harness.Sample(2.0 + 0.1 * i, 2.08 + 0.1 * i);
  ExpectTrue(last.history_is_static, "state can be re-established after a gap");
  last = harness.Sample(2.7, 3.4);
  ExpectTrue(!last.history_motion_valid && !last.history_is_static &&
                 last.history_ego_frame.empty(),
             "unmatched pose does not produce a false static estimate");
  // A localization time rollback also clears all tracks.
  last = harness.Sample(0.0, 0.08);
  ExpectTrue(!last.history_is_static && last.history_ego_frame.size() == 1,
             "time rollback resets state");
  for (int i = 1; i <= 6; ++i) last = harness.Sample(0.1 * i, 0.1 * i + 0.08);
  harness.Sample(0.7, 0.78, 20.0, false, 0.0, false);
  last = harness.Sample(0.8, 0.88);
  ExpectTrue(!last.history_is_static && last.history_ego_frame.size() == 1,
             "disappeared track cannot inherit old static state");
  harness.task().Reset();
  last = harness.Sample(0.9, 0.98);
  ExpectTrue(last.history_motion_state == "unknown",
             "explicit reset clears motion state");
}

void TestLegacyStaticSurvivesUncertainSpeedAndReleasesOnRealMotion() {
  MotionHistoryHarness harness;
  auto last = harness.Sample(0.0, 0.08, 20.0, true);
  ExpectTrue(last.history_is_static && last.is_static &&
                 last.history_motion_state_source == "legacy",
             "legacy static seeds target state before history is available");
  for (int i = 1; i <= 15; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.0 + 0.3 * t);
    ExpectTrue(
        last.is_static && last.history_is_static && !last.legacy_is_static,
        "continuous uncertain speed cannot expire confirmed static");
  }
  ExpectTrue(last.history_motion_valid,
             "middle speed remains valid position evidence");
  ExpectNear(last.history_speed_mps, 0.3, 1.0e-8, "middle-band history speed");
  for (int i = 16; i <= 35; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.45 + 2.0 * (t - 1.5));
  }
  ExpectTrue(!last.is_static && last.history_motion_state == "moving" &&
                 last.history_motion_state_source == "history",
             "sustained reliable motion releases legacy-seeded static state");
}

void TestHighResidualHistoryCanConfirmMotion() {
  MotionHistoryHarness harness;
  WorldModelObstacle last;
  for (int i = 0; i <= 6; ++i) last = harness.Sample(0.1 * i, 0.1 * i + 0.08);
  for (int i = 7; i <= 25; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.0 + 2.0 * t + 0.7 * (i % 2));
    if (i >= 9) {
      ExpectTrue(!last.is_static && !last.history_is_static &&
                     last.history_motion_state == "moving",
                 "three moving histories can release static despite high residuals");
    }
  }
  ExpectTrue(last.history_motion_valid && last.history_fit_residual_m > 0.3,
             "high-residual motion evidence remains available for state confirmation");
}

void TestGradualDimensionChangesBlockMotionConfirmation() {
  MotionHistoryHarness harness;
  auto last = harness.Sample(0.0, 0.08, 20.0, true, 0.0, true, 10.3);
  for (int i = 1; i <= 15; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.0 + t, false, 0.0, true,
                          10.3 + 0.28 * i);
    ExpectTrue(last.is_static,
               "gradual box growth cannot release static state");
    if (i >= 4) {
      ExpectTrue(!last.history_dimensions_stable &&
                     !last.history_motion_valid && !last.has_fitted_direction,
                 "whole-window dimension change rejects fit and confirmation");
    }
  }
  for (int i = 16; i <= 35; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.0 + t, false, 0.0, true, 14.5);
  }
  ExpectTrue(last.history_dimensions_stable && last.history_motion_valid &&
                 last.history_motion_state == "moving" && !last.is_static,
             "motion confirmation recovers when dimensions stabilize");
}

void TestFreshPoseMismatchOmitsBodyAndDoesNotAdvanceMotion() {
  MotionHistoryHarness harness;
  WorldModelObstacle last;
  for (int i = 0; i <= 6; ++i) last = harness.Sample(0.1 * i, 0.1 * i + 0.08);
  for (int i = 7; i <= 16; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.0, false, 0.0, true, 4.0, 2.0, false);
    ExpectTrue(last.id == 0 &&
                   !last.history_motion_valid && last.history_ego_frame.empty(),
               "unmatched observations do not expose stale body geometry");
  }
  last = harness.Sample(2.5, 2.58);
  ExpectTrue(!last.history_is_static && last.history_motion_state == "unknown",
             "actual observation gap still resets held static state");
}

void Test4537ObservedHistoryRetainsLegacyStatic() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.obstacle_direction_source =
      ObstacleDirectionSource::kFitted;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  PredictionObstacleProcessTask task(injector);
  // Frame 161 history already transformed to one common ego frame. Replaying
  // it with a stationary ego preserves the measured inter-sample displacement.
  const double samples[][7] = {
      {0.000000, 7.533054, -6.923819, 11.778187, 2.858083, 0.557721, -0.168042},
      {0.112716, 7.860401, -6.927229, 12.294070, 2.907225, 0.555619, -0.156597},
      {0.188139, 7.774311, -6.924776, 12.683861, 2.943724, 0.753296, -0.152630},
      {0.313768, 7.902800, -6.966428, 12.896298, 2.952432, 0.886034, -0.129447},
      {0.402005, 8.047852, -6.956215, 13.032875, 2.949893, 1.007939, -0.125608},
      {0.503452, 8.069558, -6.900297, 13.224737, 2.947057, 1.175377, -0.075621},
      {0.608917, 7.888519, -6.919675, 13.379870, 2.950601, 1.221148, -0.054764},
      {0.705957, 7.842734, -6.895961, 13.399356, 2.965607, 1.372115, -0.028148},
      {0.801844, 7.420170, -6.834978, 13.181859, 2.981152, 1.385636, 0.026506},
      {0.906335, 6.833907, -6.759747, 12.829183, 2.970677, 1.091538, 0.083598},
  };
  WorldModelObstacle last;
  uint64_t sequence = 0;
  for (const auto& sample : samples) {
    InputSnapshot input;
    input.prediction.received = true;
    input.localization.received = true;
    input.prediction_snapshot.mutable_header()->set_timestamp_sec(100.0 +
                                                                  sample[0]);
    input.localization_snapshot.mutable_header()->set_timestamp_sec(100.0 +
                                                                    sample[0]);
    Frame frame;
    frame.Init(++sequence, 100.0, input);
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    auto* world = frame.mutable_world_model();
    world->has_prediction_obstacles = true;
    auto obstacle = MakeObstacle(4537, sample[3], sample[4], sequence <= 2);
    obstacle.fusion_state = 3;
    obstacle.x = sample[1];
    obstacle.y = sample[2];
    obstacle.vx = sample[5];
    obstacle.vy = sample[6];
    world->prediction_obstacles.push_back(obstacle);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output),
               "4537 observed-history replay executes");
    last = world->processed_prediction_obstacles.front();
    ExpectTrue(
        last.is_static && last.history_is_static,
        "4537 stays static after legacy flag drops amid unreliable positions");
  }
  ExpectTrue(
      !last.legacy_is_static && !last.history_motion_valid &&
          !last.history_dimensions_stable &&
          last.history_motion_state_source == "legacy",
      "4537 static is retained state, not a fabricated valid history fit");
  ExpectTrue(last.direction_source == "native",
             "4537 invalid fit falls back to raw");
  ExpectNear(last.vx, 1.091538, 1.0e-9, "4537 raw fallback vx");
  ExpectNear(last.vy, 0.083598, 1.0e-9, "4537 raw fallback vy");
}

void TestTurningEgoDoesNotInventObstacleMotion() {
  MotionHistoryHarness harness;
  WorldModelObstacle last;
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.1 * i;
    last = harness.Sample(t, t + 0.08, 20.0, false, 0.3);
  }
  ExpectTrue(
      last.history_motion_valid && last.history_is_static && last.is_static,
      "timestamped pose compensation handles a parked object on a curve");
  ExpectNear(last.history_speed_mps, 0.0, 0.02,
             "turning ego produces near-zero target speed");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

using namespace deepway::safety_guardian;

namespace {
class prediction_obstacle_process_task_unit_test_Fixture : public ::testing::Test {
 protected:
  void SetUp() override {
    {
    EgoState ego;
    ego.valid = true;
    std::vector<WorldModelTrajectoryPoint> path;
    for (int x = 0; x <= 200; ++x) {
    WorldModelTrajectoryPoint p;
    p.x = p.s = x;
    path.push_back(p);
    }
    PredictionObstacleEnrichmentOptions options;
    options.fit_lead_s = 30.0;
    ObstacleHistoryBuffer history;
    for (int i = 0; i < 12; ++i) {
    WorldModelObstacle obstacle;
    obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
    obstacle.x = 51.0;
    obstacle.length = 4.0;
    obstacle.width = 2.0;
    obstacle.vx = 7.0;
    EnrichPredictionObstacle(ego, 0, 10.0 + i * 0.1, path, nullptr,
    options, nullptr, nullptr, &obstacle, nullptr, &history);
    ExpectTrue(obstacle.history_fit_skipped && !obstacle.has_fitted_direction &&
    obstacle.vx == 7.0 && obstacle.direction_source == "native",
    "vehicle ahead of leader skips fit and keeps native velocity");
    }
    ExpectTrue(history.samples.size() >= 4, "skipped fit still retains history");
    for (int variant = 0; variant < 3; ++variant) {
    WorldModelObstacle obstacle;
    obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
    obstacle.x = variant == 0 ? 50.0 : 51.0;
    obstacle.heading = variant == 1 ? M_PI : 0.0;
    obstacle.length = 4.0;
    obstacle.width = 2.0;
    if (variant == 2) options.fit_lead_s.reset();
    EnrichPredictionObstacle(ego, 0, 12.0, path, nullptr, options,
    nullptr, nullptr, &obstacle);
    ExpectTrue(!obstacle.history_fit_skipped,
    "20m boundary, opposing vehicle and missing leader retain fitting");
    }
    }
  }
};
}  // namespace

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestHighResidualHistoryReachesFrenetPrediction) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighResidualHistoryReachesFrenetPrediction();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestFrenetRearRangeAndLowEgoSpeed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetRearRangeAndLowEgoSpeed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestOncomingVehicleDisplayAttribute) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingVehicleDisplayAttribute();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestNativePredictionWithoutEgoEnrichment) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNativePredictionWithoutEgoEnrichment();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestShadowFitDoesNotChangeProductionKinematics) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestShadowFitDoesNotChangeProductionKinematics();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestFiltersInvalidDimensionsAndPreservesActualSize) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFiltersInvalidDimensionsAndPreservesActualSize();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture,
       TestRejectsOversizedDimensionsAndKeepsDiagnostics) {
  deepway::safety_guardian::TestRejectsOversizedDimensionsAndKeepsDiagnostics();
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture,
       RejectsInvalidRawHeadingsAndRetainsDiagnostics) {
  using namespace deepway::safety_guardian;
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* world = frame.mutable_world_model();
  world->has_prediction_obstacles = true;
  const double headings[] = {
      0.0, -M_PI, M_PI, -2.0 * M_PI, 2.0 * M_PI,
      -2.0 * M_PI - 0.5e-6, 2.0 * M_PI + 0.5e-6,
      -2.0 * M_PI - 2.0e-6, 2.0 * M_PI + 2.0e-6,
      -1e20, 1e20, std::numeric_limits<double>::max(),
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity()};
  for (std::size_t i = 0; i < sizeof(headings) / sizeof(headings[0]); ++i) {
    auto obstacle = MakeObstacle(static_cast<uint32_t>(i + 1), 4.0, 2.0, false);
    obstacle.heading = headings[i];
    world->prediction_obstacles.push_back(obstacle);
  }
  PredictionObstacleProcessTask task(MakeInjector());
  ASSERT_TRUE(task.Execute(&frame, nullptr));
  ASSERT_EQ(world->prediction_obstacles.size(), 15U);
  ASSERT_EQ(world->processed_prediction_obstacles.size(), 7U);
  for (std::size_t i = 0; i < 7; ++i) {
    EXPECT_EQ(world->processed_prediction_obstacles[i].id, i + 1);
  }
  ASSERT_EQ(world->issues.size(), 8U);
  for (std::size_t i = 0; i < world->issues.size(); ++i) {
    const auto& issue = world->issues[i];
    EXPECT_EQ(issue.code, "PREDICTION_OBSTACLE_HEADING_INVALID");
    EXPECT_EQ(issue.target_id, std::to_string(i + 8));
    EXPECT_EQ(issue.metric_name, "heading");
    EXPECT_EQ(issue.metric_unit, "rad");
    if (std::isnan(headings[i + 7])) {
      EXPECT_TRUE(std::isnan(issue.metric_value));
    } else {
      EXPECT_DOUBLE_EQ(issue.metric_value, headings[i + 7]);
    }
  }
  EXPECT_DOUBLE_EQ(world->prediction_obstacles[10].heading, 1e20);
  // The same ID must recover on a subsequent valid observation.
  auto recovered = MakeObstacle(11, 4.0, 2.0, false);
  recovered.heading = 0.3;
  world->prediction_obstacles = {recovered};
  ASSERT_TRUE(task.Execute(&frame, nullptr));
  ASSERT_EQ(world->processed_prediction_obstacles.size(), 1U);
  EXPECT_EQ(world->processed_prediction_obstacles.front().id, 11U);
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture,
       RejectsRawHeadingBeforePoseAlignment) {
  using namespace deepway::safety_guardian;
  InputSnapshot input;
  input.prediction.received = true;
  Frame frame;
  frame.Init(1, 1.0, input);
  frame.mutable_ego_model()->has_state = true;
  frame.mutable_ego_model()->state.valid = true;
  auto* world = frame.mutable_world_model();
  world->has_prediction_obstacles = true;
  auto obstacle = MakeObstacle(6017, 4.0, 2.0, false);
  obstacle.heading = 1e20;
  world->prediction_obstacles = {obstacle};
  PredictionObstacleProcessTask task(MakeInjector());
  ASSERT_TRUE(task.Execute(&frame, nullptr));
  ASSERT_EQ(world->prediction_obstacles.size(), 1U);
  EXPECT_DOUBLE_EQ(world->prediction_obstacles.front().heading, 1e20);
  EXPECT_TRUE(world->processed_prediction_obstacles.empty());
  ASSERT_EQ(world->issues.size(), 1U);
  EXPECT_EQ(world->issues.front().code, "PREDICTION_OBSTACLE_HEADING_INVALID");
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestClearsProcessedOutputWhenRawInputIsEmpty) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestClearsProcessedOutputWhenRawInputIsEmpty();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestClassifiesPredictionMotionInsteadOfTrajectoryPresence) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestClassifiesPredictionMotionInsteadOfTrajectoryPresence();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestInvalidRawObstacleDoesNotReachCollisionRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInvalidRawObstacleDoesNotReachCollisionRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestDropsRadarOnlyFromProcessedAndKeepsRaw) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDropsRadarOnlyFromProcessedAndKeepsRaw();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestDropsOccOnlyFusionAsUnprocessed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDropsOccOnlyFusionAsUnprocessed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestDropsLeadMessageSourceFromProcessedUnderHnpControl) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDropsLeadMessageSourceFromProcessedUnderHnpControl();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestKeepsLeadMessageSourceWhenNotHnpControl) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKeepsLeadMessageSourceWhenNotHnpControl();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestRadarOnlyPassThroughWhenDropDisabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRadarOnlyPassThroughWhenDropDisabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestKeepsVirtualObstacleMixedWithReal) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKeepsVirtualObstacleMixedWithReal();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestProcessTaskFittedVelocityFollowsWorldMotion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestProcessTaskFittedVelocityFollowsWorldMotion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestHistoryStaticOverridesSpuriousNativeMotion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHistoryStaticOverridesSpuriousNativeMotion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestDuplicatePredictionsDoNotAdvanceMotionState) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDuplicatePredictionsDoNotAdvanceMotionState();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestHistoryResetAndPoseAlignmentFailure) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHistoryResetAndPoseAlignmentFailure();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestTurningEgoDoesNotInventObstacleMotion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTurningEgoDoesNotInventObstacleMotion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestTargetsHaveIndependentMotionStates) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTargetsHaveIndependentMotionStates();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestLegacyStaticSurvivesUncertainSpeedAndReleasesOnRealMotion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLegacyStaticSurvivesUncertainSpeedAndReleasesOnRealMotion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestHighResidualHistoryCanConfirmMotion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighResidualHistoryCanConfirmMotion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestGradualDimensionChangesBlockMotionConfirmation) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestGradualDimensionChangesBlockMotionConfirmation();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, TestFreshPoseMismatchOmitsBodyAndDoesNotAdvanceMotion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFreshPoseMismatchOmitsBodyAndDoesNotAdvanceMotion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST_F(prediction_obstacle_process_task_unit_test_Fixture, Test4537ObservedHistoryRetainsLegacyStatic) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::Test4537ObservedHistoryRetainsLegacyStatic();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

