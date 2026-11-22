/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <unordered_map>

#include "perception_obstacle.pb.h"
#include "virtual_scene/virtual_scene_engine.h"
#include "virtual_scene/virtual_scene_publish.h"
#include "virtual_scene.pb.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectNear(double actual, double expected, double tol,
                const std::string& message) {
  if (!std::isfinite(actual) || std::fabs(actual - expected) > tol) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

VirtualSceneLibrary MakeLibrary(VirtualSceneMotion::Type motion,
                                VirtualSceneShape::Kind kind, double x_m,
                                double y_m, double delta_mps) {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("unit");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(kind);
  object->mutable_shape()->set_type(1);
  object->mutable_shape()->set_sub_type(1);
  object->mutable_shape()->set_length(4.5);
  object->mutable_shape()->set_width(1.8);
  object->mutable_spawn()->set_x_m(x_m);
  object->mutable_spawn()->set_y_m(y_m);
  object->mutable_speed()->set_mode(VirtualSceneSpeed::EGO_PLUS_DELTA);
  object->mutable_speed()->set_delta_mps(delta_mps);
  object->mutable_motion()->set_type(motion);
  object->mutable_motion()->set_target_y_m(0.0);
  object->mutable_motion()->set_duration_sec(2.0);
  object->set_lifetime_sec(20.0);
  return library;
}

VirtualSceneEgoInput MakeEgo(double t, double speed, bool hazard) {
  VirtualSceneEgoInput ego;
  ego.loc_valid = true;
  ego.timestamp_sec = t;
  ego.world_x = 0.0;
  ego.world_y = 0.0;
  ego.world_heading = 0.0;
  ego.speed_mps = speed;
  ego.hazard_on = hazard;
  return ego;
}

VirtualSceneEgoInput MakeMovingEgo(double t, double speed) {
  VirtualSceneEgoInput ego = MakeEgo(t, speed, false);
  ego.world_x = speed * t;
  return ego;
}

void TestOnTimeSpawnsConstantVelocity() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CONSTANT_VELOCITY,
                                     VirtualSceneShape::PREDICTION, 40.0, 0.0,
                                     -3.0),
                         1, VirtualSceneTrigger::ON_TIME, &error),
             "init on_time scenario: " + error);
  const auto tick0 = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectTrue(tick0.running, "ON_TIME delay 0 should start immediately");
  ExpectTrue(tick0.prediction.prediction_obstacle_size() == 1,
             "one virtual prediction obstacle");
  ExpectNear(tick0.prediction.prediction_obstacle(0).perception_obstacle()
                 .position()
                 .x(),
             40.0, 1.0e-3, "spawn x=40");
  ExpectTrue(tick0.prediction.prediction_obstacle(0).perception_obstacle().id() ==
                 99991,
             "auto id starts at 99991");
  ExpectTrue(tick0.prediction.prediction_obstacle(0).perception_obstacle()
                 .tracking_times() == 1,
             "first virtual observation has tracking count one");
  const auto repeated = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectTrue(repeated.prediction.prediction_obstacle(0).perception_obstacle()
                 .tracking_times() == 1,
             "duplicate virtual observation time does not increase count");
  const auto tick1 = engine.Tick(MakeEgo(2.0, 10.0, false));
  ExpectNear(tick1.prediction.prediction_obstacle(0).perception_obstacle()
                 .position()
                 .x(),
             47.0, 1.0e-2, "v=7 m/s for 1s from x=40");
  ExpectTrue(tick1.prediction.prediction_obstacle(0).perception_obstacle()
                 .tracking_times() == 2,
             "second virtual observation remains below the upgrade gate");
  const auto tick2 = engine.Tick(MakeEgo(3.0, 10.0, false));
  perception_em_msgs::msg::PredictionObstacles published;
  FillVirtualPredictionMsg(tick2, 3, &published);
  ExpectTrue(published.prediction_obstacle(0).perception_obstacle()
                 .tracking_times() == 3,
             "third virtual observation publishes the upstream tracking count");
}

void TestHazardRisingEdge() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CONSTANT_VELOCITY,
                                     VirtualSceneShape::PREDICTION, 30.0, 0.0,
                                     0.0),
                         1, VirtualSceneTrigger::HAZARD_RISING, &error),
             "init hazard scenario: " + error);
  const auto off = engine.Tick(MakeEgo(1.0, 8.0, false));
  ExpectTrue(!off.running && off.prediction.prediction_obstacle_size() == 0,
             "no spawn before hazard");
  const auto on = engine.Tick(MakeEgo(1.1, 8.0, true));
  ExpectTrue(on.running && on.prediction.prediction_obstacle_size() == 1,
             "rising edge should spawn");
}

void TestHazardRisingResetsAndRespawns() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("hazard_repeat");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(40.0);
  object->mutable_spawn()->set_y_m(0.0);
  auto* move = object->add_action();
  move->set_type(VirtualSceneMotion::MOVE_TO);
  move->set_target_x_m(50.0);
  move->set_target_y_m(0.0);
  move->set_duration_sec(1.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::HAZARD_RISING, &error),
             "init hazard repeat: " + error);
  ExpectTrue(engine.Tick(MakeEgo(1.0, 8.0, true)).running,
             "first rising edge starts the scene");
  const auto gone = engine.Tick(MakeEgo(2.1, 8.0, true));
  ExpectTrue(!gone.running && gone.prediction.prediction_obstacle_size() == 0,
             "scene ends after the last action");
  ExpectTrue(!engine.Tick(MakeEgo(2.2, 8.0, false)).running,
             "hazard off after finish");
  const auto again = engine.Tick(MakeEgo(2.3, 8.0, true));
  ExpectTrue(again.running && again.prediction.prediction_obstacle_size() == 1,
             "next rising edge respawns after finish");
  ExpectNear(again.prediction.prediction_obstacle(0)
                 .perception_obstacle()
                 .position()
                 .x(),
             40.0, 1.0e-2, "respawn returns to the spawn pose");
  ExpectTrue(engine.Tick(MakeEgo(2.4, 8.0, false)).running,
             "scene keeps running after hazard drops");
  const auto restart = engine.Tick(MakeEgo(2.5, 8.0, true));
  ExpectTrue(restart.running && restart.prediction.prediction_obstacle_size() == 1,
             "rising edge during a live scene resets it");
  ExpectNear(restart.prediction.prediction_obstacle(0)
                 .perception_obstacle()
                 .position()
                 .x(),
             40.0, 1.0e-2, "in-scene rising edge also returns to spawn");
}

void TestCutInMovesTowardLane() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CUT_IN,
                                     VirtualSceneShape::PREDICTION, 35.0, 3.75,
                                     0.0),
                         1, VirtualSceneTrigger::ON_TIME, &error),
             "init cut-in: " + error);
  engine.Tick(MakeEgo(0.0, 10.0, false));
  const auto mid = engine.Tick(MakeEgo(1.0, 10.0, false));
  const double y_mid =
      mid.prediction.prediction_obstacle(0).perception_obstacle().position().y();
  ExpectTrue(y_mid > 0.2 && y_mid < 3.75,
             "cut-in should be between spawn l and 0 at mid duration");
  const auto end = engine.Tick(MakeEgo(2.0, 10.0, false));
  ExpectNear(end.prediction.prediction_obstacle(0).perception_obstacle()
                 .position()
                 .y(),
             0.0, 1.0e-2, "cut-in should finish at target y=0");
}

void TestPerceptionAttributesPassThrough() {
  VirtualSceneLibrary library = MakeLibrary(
      VirtualSceneMotion::CONSTANT_VELOCITY, VirtualSceneShape::PREDICTION,
      30.0, 0.0, 0.0);
  auto* object = library.mutable_scenario(0)->mutable_object(0);
  object->mutable_shape()->set_type(5);
  object->mutable_shape()->set_sub_type(19);
  object->mutable_shape()->set_length(0.6);
  object->mutable_shape()->set_width(0.6);
  object->mutable_shape()->set_height(1.7);
  object->mutable_shape()->set_fusion_state(32);
  object->mutable_shape()->set_is_debug_obstacle(1);
  object->set_is_static(false);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init pedestrian attrs: " + error);
  const auto tick = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectTrue(tick.prediction.prediction_obstacle_size() == 1,
             "one pedestrian obstacle");
  const auto& obstacle =
      tick.prediction.prediction_obstacle(0).perception_obstacle();
  ExpectTrue(obstacle.type() == pnc::PerceptionObstacle::PEDESTRIAN,
             "type PEDESTRIAN");
  ExpectTrue(obstacle.sub_type() == pnc::PerceptionObstacle::ST_PEDESTRIAN,
             "sub_type ST_PEDESTRIAN");
  ExpectNear(obstacle.length(), 0.6, 1.0e-6, "length");
  ExpectNear(obstacle.width(), 0.6, 1.0e-6, "width");
  ExpectTrue(obstacle.fusion_state() == 32, "fusion_state camera");
  ExpectTrue(obstacle.is_debug_obstacle() == 1, "is_debug_obstacle primary");
  ExpectTrue(!tick.prediction.prediction_obstacle(0).is_static(),
             "is_static override false");
}

void TestOccKindIsSkipped() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::STATIC_WORLD,
                                     VirtualSceneShape::OCC, 25.0, 0.0, 0.0),
                         1, VirtualSceneTrigger::ON_TIME, &error),
             "init occ: " + error);
  const auto tick = engine.Tick(MakeEgo(1.0, 5.0, false));
  ExpectTrue(tick.prediction.prediction_obstacle_size() == 0,
             "OCC kind is not generated as prediction");
}

void TestActionSequenceCutInAfterCruise() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("seq");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(40.0);
  object->mutable_spawn()->set_y_m(3.5);
  object->mutable_speed()->set_mode(VirtualSceneSpeed::EGO_PLUS_DELTA);
  object->mutable_speed()->set_delta_mps(0.0);
  object->set_lifetime_sec(20.0);
  auto* cruise = object->add_action();
  cruise->set_type(VirtualSceneMotion::CONSTANT_VELOCITY);
  cruise->set_duration_sec(1.0);
  auto* cut_in = object->add_action();
  cut_in->set_type(VirtualSceneMotion::CUT_IN);
  cut_in->set_target_y_m(0.0);
  cut_in->set_duration_sec(2.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init action sequence: " + error);
  engine.Tick(MakeEgo(0.0, 10.0, false));
  const auto at_one = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectNear(at_one.prediction.prediction_obstacle(0)
                 .perception_obstacle()
                 .position()
                 .y(),
             3.5, 1.0e-2, "still at spawn l after first action");
  const auto at_two = engine.Tick(MakeEgo(2.0, 10.0, false));
  const double y_mid = at_two.prediction.prediction_obstacle(0)
                           .perception_obstacle()
                           .position()
                           .y();
  ExpectTrue(y_mid > 1.2 && y_mid < 2.3,
             "cut-in mid should be near 1.75");
  const auto at_three = engine.Tick(MakeEgo(3.0, 10.0, false));
  ExpectNear(at_three.prediction.prediction_obstacle(0)
                 .perception_obstacle()
                 .position()
                 .y(),
             0.0, 1.0e-2, "cut-in finishes at target y=0");
}

void TestSceneIdsStartAt99991AndIncrement() {
  VirtualSceneLibrary library = MakeLibrary(
      VirtualSceneMotion::CONSTANT_VELOCITY, VirtualSceneShape::PREDICTION,
      40.0, 0.0, 0.0);
  auto* first = library.mutable_scenario(0)->mutable_object(0);
  first->set_id(99991);
  auto* second = library.mutable_scenario(0)->add_object();
  second->CopyFrom(*first);
  second->clear_id();
  second->mutable_spawn()->set_x_m(50.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init ids: " + error);
  const auto tick = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectTrue(tick.prediction.prediction_obstacle_size() == 2, "two objects");
  ExpectTrue(tick.prediction.prediction_obstacle(0).perception_obstacle().id() ==
                 99991,
             "first id 99991");
  ExpectTrue(tick.prediction.prediction_obstacle(1).perception_obstacle().id() ==
                 99992,
             "second auto id 99992");
}

void TestPredictionTrajectoryUsesVelocity() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CONSTANT_VELOCITY,
                                     VirtualSceneShape::PREDICTION, 40.0, 0.0,
                                     -3.0),
                         1, VirtualSceneTrigger::ON_TIME, &error),
             "init traj: " + error);
  const auto tick = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectTrue(tick.prediction.prediction_obstacle_size() == 1, "one obstacle");
  const auto& po = tick.prediction.prediction_obstacle(0);
  const auto& obstacle = po.perception_obstacle();
  ExpectTrue(po.prediction_trajectory_size() == 1, "one prediction trajectory");
  const auto& points = po.prediction_trajectory(0).trajectory();
  ExpectTrue(points.trajectory_point_size() >= 3, "trajectory has samples");
  for (int i = 0; i < points.trajectory_point_size(); ++i) {
    const auto& point = points.trajectory_point(i);
    ExpectNear(point.path_point().x(),
               obstacle.position().x() +
                   obstacle.velocity().x() * point.relative_time(),
               1.0e-3, "traj x from vx");
    ExpectNear(point.path_point().y(),
               obstacle.position().y() +
                   obstacle.velocity().y() * point.relative_time(),
               1.0e-3, "traj y from vy");
  }
}

void TestMoveToActionLine() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("move_to");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(40.0);
  object->mutable_spawn()->set_y_m(3.5);
  object->mutable_speed()->set_mode(VirtualSceneSpeed::EGO_PLUS_DELTA);
  object->mutable_speed()->set_delta_mps(0.0);
  object->set_lifetime_sec(20.0);
  auto* move = object->add_action();
  move->set_type(VirtualSceneMotion::MOVE_TO);
  move->set_target_x_m(50.0);
  move->set_target_y_m(0.0);
  move->set_duration_sec(2.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init MOVE_TO: " + error);
  engine.Tick(MakeMovingEgo(0.0, 10.0));
  const auto mid = engine.Tick(MakeMovingEgo(1.0, 10.0));
  ExpectNear(mid.prediction.prediction_obstacle(0).perception_obstacle().position().x(),
             45.0, 1.0e-2, "MOVE_TO mid x is relative to spawn-frozen virtual ego");
  ExpectNear(mid.prediction.prediction_obstacle(0).perception_obstacle().position().y(),
             1.75, 1.0e-2, "MOVE_TO mid l");
  ExpectNear(mid.prediction.prediction_obstacle(0).perception_obstacle().velocity().x(),
             15.0, 1.0e-2, "MOVE_TO mid vx is ghost speed plus relative");
  ExpectNear(mid.prediction.prediction_obstacle(0).perception_obstacle().heading(),
             std::atan2(-1.75, 15.0), 1.0e-3,
             "heading follows (vx, vy)");
  const auto end = engine.Tick(MakeMovingEgo(2.0, 10.0));
  ExpectNear(end.prediction.prediction_obstacle(0).perception_obstacle().position().x(),
             50.0, 1.0e-2, "MOVE_TO end x is relative to spawn-frozen virtual ego");
  ExpectNear(end.prediction.prediction_obstacle(0).perception_obstacle().position().y(),
             0.0, 1.0e-2, "MOVE_TO end l");
}

void TestStaticWorldRecedesWithMovingEgo() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("static_world");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(30.0);
  object->mutable_spawn()->set_y_m(0.0);
  object->set_lifetime_sec(20.0);
  auto* freeze = object->add_action();
  freeze->set_type(VirtualSceneMotion::STATIC_WORLD);
  freeze->set_duration_sec(10.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init STATIC_WORLD: " + error);
  engine.Tick(MakeMovingEgo(0.0, 10.0));
  const auto tick = engine.Tick(MakeMovingEgo(1.0, 10.0));
  ExpectNear(tick.prediction.prediction_obstacle(0).perception_obstacle().position().x(),
             20.0, 1.0e-2, "STATIC_WORLD recedes in vehicle frame");
  ExpectNear(tick.prediction.prediction_obstacle(0).perception_obstacle().velocity().x(),
             0.0, 1.0e-2, "STATIC_WORLD vx is 0");
}

void TestBrakeActionLine() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("brake");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(30.0);
  object->mutable_spawn()->set_y_m(0.0);
  object->mutable_speed()->set_mode(VirtualSceneSpeed::EGO_PLUS_DELTA);
  object->mutable_speed()->set_delta_mps(0.0);
  object->set_lifetime_sec(20.0);
  auto* brake = object->add_action();
  brake->set_type(VirtualSceneMotion::BRAKE);
  brake->set_decelerate_mps2(2.0);
  brake->set_duration_sec(10.0);
  brake->set_target_speed_mps(0.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init BRAKE: " + error);
  engine.Tick(MakeEgo(0.0, 10.0, false));
  const auto tick = engine.Tick(MakeEgo(1.0, 10.0, false));
  const auto& obstacle = tick.prediction.prediction_obstacle(0).perception_obstacle();
  ExpectNear(obstacle.position().x(), 39.0, 1.0e-2, "BRAKE s after 1s");
  ExpectNear(obstacle.velocity().x(), 8.0, 1.0e-2, "BRAKE vx after 1s");
}

void TestOnTimeDoesNotRespawnAfterLastAction() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("once");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(40.0);
  object->mutable_spawn()->set_y_m(0.0);
  auto* move = object->add_action();
  move->set_type(VirtualSceneMotion::MOVE_TO);
  move->set_target_x_m(50.0);
  move->set_target_y_m(0.0);
  move->set_duration_sec(1.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init one-shot ON_TIME: " + error);
  const auto spawn = engine.Tick(MakeEgo(0.0, 10.0, false));
  ExpectTrue(spawn.running && spawn.prediction.prediction_obstacle_size() == 1,
             "ON_TIME starts once");
  const auto still = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectTrue(still.running && still.prediction.prediction_obstacle_size() == 1,
             "visible at last action end");
  const auto gone = engine.Tick(MakeEgo(1.01, 10.0, false));
  ExpectTrue(!gone.running && gone.prediction.prediction_obstacle_size() == 0,
             "gone after last action");
  const auto later = engine.Tick(MakeEgo(2.0, 10.0, false));
  ExpectTrue(!later.running && later.prediction.prediction_obstacle_size() == 0,
             "ON_TIME must not respawn after the scene ends");
}

void TestMoveToDoesNotChaseWhenEgoYaws() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("no_chase");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(20.0);
  object->mutable_spawn()->set_y_m(3.0);
  object->set_lifetime_sec(20.0);
  auto* move = object->add_action();
  move->set_type(VirtualSceneMotion::MOVE_TO);
  move->set_target_x_m(20.0);
  move->set_target_y_m(3.0);
  move->set_duration_sec(5.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init yaw MOVE_TO: " + error);
  engine.Tick(MakeEgo(0.0, 0.0, false));
  VirtualSceneEgoInput yawed = MakeEgo(1.0, 0.0, false);
  yawed.world_heading = 30.0 * std::acos(-1.0) / 180.0;
  const auto tick = engine.Tick(yawed);
  ExpectTrue(tick.prediction.prediction_obstacle_size() == 1,
             "yawed MOVE_TO still visible");
  const double y =
      tick.prediction.prediction_obstacle(0).perception_obstacle().position().y();
  ExpectTrue(std::fabs(y - 3.0) > 1.0,
             "MOVE_TO must not keep live-frame y when ego yaws");
}

void TestOnTimeWaitsDelay() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CONSTANT_VELOCITY,
                                     VirtualSceneShape::PREDICTION, 40.0, 0.0,
                                     0.0),
                         1, VirtualSceneTrigger::ON_TIME, 2.0, &error),
             "init ON_TIME delay: " + error);
  // First loc-valid tick latches origin at t=1; spawn at origin+delay.
  const auto too_early = engine.Tick(MakeEgo(1.0, 10.0, false));
  ExpectTrue(!too_early.running &&
                 too_early.prediction.prediction_obstacle_size() == 0,
             "no spawn before delay");
  const auto still_early = engine.Tick(MakeEgo(2.9, 10.0, false));
  ExpectTrue(!still_early.running &&
                 still_early.prediction.prediction_obstacle_size() == 0,
             "still waiting at origin+1.9");
  const auto on_time = engine.Tick(MakeEgo(3.0, 10.0, false));
  ExpectTrue(on_time.running &&
                 on_time.prediction.prediction_obstacle_size() == 1,
             "spawn at origin+delay");
}

void TestOnTimeDelayRestartsAfterTimestampRewind() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CONSTANT_VELOCITY,
                                     VirtualSceneShape::PREDICTION, 40.0, 0.0,
                                     0.0),
                         1, VirtualSceneTrigger::ON_TIME, 2.0, &error),
             "init ON_TIME rewind: " + error);
  // Wall/pre-clock stamp, then bag time jumps backward — must re-anchor delay.
  ExpectTrue(!engine.Tick(MakeEgo(1.0e9, 10.0, false)).running,
             "no spawn at first origin");
  ExpectTrue(engine.Tick(MakeEgo(1.0e9 + 3.0, 10.0, false)).running,
             "spawn after first delay");
  // Bag starts earlier: rewind clears agents and restarts delay.
  ExpectTrue(!engine.Tick(MakeEgo(100.0, 10.0, false)).running,
             "rewind clears and re-latches origin without immediate spawn");
  ExpectTrue(!engine.Tick(MakeEgo(101.5, 10.0, false)).running,
             "still waiting after rewind");
  ExpectTrue(engine.Tick(MakeEgo(102.0, 10.0, false)).running,
             "spawn after delay from rewound origin");
}

void TestOnTimeIgnoresInvalidLocBeforeOrigin() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CONSTANT_VELOCITY,
                                     VirtualSceneShape::PREDICTION, 40.0, 0.0,
                                     0.0),
                         1, VirtualSceneTrigger::ON_TIME, 2.0, &error),
             "init ON_TIME invalid-loc: " + error);
  VirtualSceneEgoInput invalid = MakeEgo(0.0, 10.0, false);
  invalid.loc_valid = false;
  invalid.timestamp_sec = 0.0;
  ExpectTrue(!engine.Tick(invalid).running, "no origin without loc");
  // First valid loc latches origin; must still wait delay (not treat 0-origin).
  ExpectTrue(!engine.Tick(MakeEgo(10.0, 10.0, false)).running,
             "first valid loc only latches origin");
  ExpectTrue(!engine.Tick(MakeEgo(11.9, 10.0, false)).running,
             "waiting after late loc attach");
  ExpectTrue(engine.Tick(MakeEgo(12.0, 10.0, false)).running,
             "spawn origin+delay after loc attach");
}

void TestLiveYawDoesNotKeepRelativeY() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("ghost_yaw");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(20.0);
  object->mutable_spawn()->set_y_m(3.0);
  object->mutable_speed()->set_mode(VirtualSceneSpeed::EGO_PLUS_DELTA);
  object->mutable_speed()->set_delta_mps(0.0);
  object->set_lifetime_sec(20.0);
  auto* cruise = object->add_action();
  cruise->set_type(VirtualSceneMotion::CONSTANT_VELOCITY);
  cruise->set_duration_sec(5.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init ghost yaw: " + error);
  engine.Tick(MakeMovingEgo(0.0, 10.0));
  VirtualSceneEgoInput yawed = MakeMovingEgo(1.0, 10.0);
  yawed.world_heading = 30.0 * std::acos(-1.0) / 180.0;
  const auto tick = engine.Tick(yawed);
  ExpectTrue(tick.prediction.prediction_obstacle_size() == 1,
             "ghost-relative object still visible");
  const double y =
      tick.prediction.prediction_obstacle(0).perception_obstacle().position().y();
  ExpectTrue(std::fabs(y - 3.0) > 1.0,
             "relative y must follow spawn-frozen virtual ego, not live yaw");
}

void TestYawedVelocityMatchesHeading() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("vel_heading");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(20.0);
  object->mutable_spawn()->set_y_m(-3.0);
  object->mutable_speed()->set_mode(VirtualSceneSpeed::EGO_PLUS_DELTA);
  object->mutable_speed()->set_delta_mps(0.0);
  auto* cruise = object->add_action();
  cruise->set_type(VirtualSceneMotion::CONSTANT_VELOCITY);
  cruise->set_duration_sec(5.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init vel/heading: " + error);
  engine.Tick(MakeMovingEgo(0.0, 10.0));
  VirtualSceneEgoInput yawed = MakeMovingEgo(1.0, 10.0);
  yawed.world_heading = 20.0 * std::acos(-1.0) / 180.0;
  const auto tick = engine.Tick(yawed);
  ExpectTrue(tick.prediction.prediction_obstacle_size() == 1,
             "yawed cruise still visible");
  const auto& obstacle = tick.prediction.prediction_obstacle(0).perception_obstacle();
  const double vx = obstacle.velocity().x();
  const double vy = obstacle.velocity().y();
  const double speed = std::hypot(vx, vy);
  ExpectNear(speed, 10.0, 1.0e-2, "ground speed stays spawn ego speed");
  ExpectNear(obstacle.heading(), std::atan2(vy, vx), 1.0e-6,
             "heading must follow (vx, vy) after live yaw");
  const double world_vx =
      vx * std::cos(yawed.world_heading) - vy * std::sin(yawed.world_heading);
  const double world_vy =
      vx * std::sin(yawed.world_heading) + vy * std::cos(yawed.world_heading);
  ExpectNear(std::atan2(world_vy, world_vx), 0.0, 1.0e-3,
             "world velocity must stay along spawn heading");
}

void TestLiveBrakeDoesNotSlowSpawnMotion() {
  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(MakeLibrary(VirtualSceneMotion::CONSTANT_VELOCITY,
                                     VirtualSceneShape::PREDICTION, 40.0, 0.0,
                                     0.0),
                         1, VirtualSceneTrigger::ON_TIME, &error),
             "init freeze speed: " + error);
  engine.Tick(MakeEgo(0.0, 10.0, false));
  VirtualSceneEgoInput braked = MakeEgo(1.0, 0.0, false);
  const auto tick = engine.Tick(braked);
  ExpectNear(tick.prediction.prediction_obstacle(0).perception_obstacle()
                 .position()
                 .x(),
             50.0, 1.0e-2,
             "virtual ego keeps spawn speed so relative 40m becomes x=50 vs stopped live ego");
  ExpectNear(tick.prediction.prediction_obstacle(0).perception_obstacle()
                 .velocity()
                 .x(),
             10.0, 1.0e-2, "obstacle world speed stays at spawn ego speed");
}

void TestWorldMoveToIndependentOfEgoCoast() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("world_move_to");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(40.0);
  object->mutable_spawn()->set_y_m(0.0);
  object->set_lifetime_sec(20.0);
  auto* move = object->add_action();
  move->set_type(VirtualSceneMotion::MOVE_TO);
  move->set_frame(VirtualSceneMotion::WORLD);
  move->set_target_x_m(50.0);
  move->set_target_y_m(0.0);
  move->set_duration_sec(2.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init WORLD MOVE_TO: " + error);
  engine.Tick(MakeMovingEgo(0.0, 10.0));
  const auto mid = engine.Tick(MakeMovingEgo(1.0, 10.0));
  ExpectNear(mid.prediction.prediction_obstacle(0).perception_obstacle().position().x(),
             35.0, 1.0e-2, "WORLD MOVE_TO mid recedes vs moving ego");
  ExpectNear(mid.prediction.prediction_obstacle(0).perception_obstacle().velocity().x(),
             5.0, 1.0e-2, "WORLD MOVE_TO vx is world speed only");
  const auto end = engine.Tick(MakeMovingEgo(2.0, 10.0));
  ExpectNear(end.prediction.prediction_obstacle(0).perception_obstacle().position().x(),
             30.0, 1.0e-2, "WORLD MOVE_TO end stays on world line");
}

void TestWorldConstantVelocityAbsolute() {
  VirtualSceneLibrary library;
  auto* scene = library.add_scenario();
  scene->set_id(1);
  scene->set_name("world_cv");
  auto* object = scene->add_object();
  object->mutable_shape()->set_kind(VirtualSceneShape::PREDICTION);
  object->mutable_shape()->set_type(1);
  object->mutable_spawn()->set_x_m(40.0);
  object->mutable_spawn()->set_y_m(0.0);
  object->mutable_speed()->set_mode(VirtualSceneSpeed::ABSOLUTE);
  object->mutable_speed()->set_absolute_mps(5.0);
  object->set_lifetime_sec(20.0);
  auto* cruise = object->add_action();
  cruise->set_type(VirtualSceneMotion::CONSTANT_VELOCITY);
  cruise->set_frame(VirtualSceneMotion::WORLD);
  cruise->set_duration_sec(5.0);

  VirtualSceneEngine engine;
  std::string error;
  ExpectTrue(engine.Init(library, 1, VirtualSceneTrigger::ON_TIME, &error),
             "init WORLD CV: " + error);
  engine.Tick(MakeMovingEgo(0.0, 10.0));
  const auto tick = engine.Tick(MakeMovingEgo(1.0, 10.0));
  ExpectNear(tick.prediction.prediction_obstacle(0).perception_obstacle().position().x(),
             35.0, 1.0e-2, "WORLD CV at 5 m/s vs ego 10 m/s");
  ExpectNear(tick.prediction.prediction_obstacle(0).perception_obstacle().velocity().x(),
             5.0, 1.0e-2, "WORLD CV vx is absolute 5");
}

}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {

void AddSubscribedObstacle(pnc::PredictionObstacles* msg, int32_t id) {
  auto* obstacle = msg->add_prediction_obstacle();
  obstacle->mutable_perception_obstacle()->set_id(id);
}

void TestAppendSubscribedVirtualObstacles() {
  pnc::PredictionObstacles input;
  input.mutable_header()->set_timestamp_sec(12.5);
  AddSubscribedObstacle(&input, 99991);
  AddSubscribedObstacle(&input, 800123);
  AddSubscribedObstacle(&input, 99990);  // view-only shifted lead
  AddSubscribedObstacle(&input, std::numeric_limits<int32_t>::max());

  pnc::PredictionObstacles dest;
  std::unordered_map<uint32_t, double> times;
  times[99991] = 3.0;  // locally made obstacle stays untouched
  AddSubscribedObstacle(&dest, 99991);
  const int appended = AppendSubscribedVirtualObstacles(input, &dest, &times);

  ExpectTrue(appended == 2, "skip shifted lead and overflowing id");
  ExpectTrue(dest.prediction_obstacle_size() == 3,
             "subscribed obstacles appended after local ones");
  ExpectTrue(dest.prediction_obstacle(1).perception_obstacle().id() == 1099991,
             "subscribed scene id offset by 1000000");
  ExpectTrue(dest.prediction_obstacle(2).perception_obstacle().id() == 1800123,
             "subscribed lateral-offset id offset by 1000000");
  ExpectNear(times[1099991], 12.5, 1.0e-9,
             "subscribed measurement time from message header");
  ExpectNear(times[99991], 3.0, 1.0e-9, "local measurement time kept");
}

void TestPublishedModuleNameTag() {
  VirtualSceneTick tick;
  perception_em_msgs::msg::PredictionObstacles published;
  FillVirtualPredictionMsg(tick, 1, &published, "virtual_scene@1_2");
  ExpectTrue(published.common_header().module_name() == "virtual_scene@1_2",
             "publisher tag written to module_name");
  FillVirtualPredictionMsg(tick, 2, &published);
  ExpectTrue(published.common_header().module_name() == "virtual_scene",
             "default module_name unchanged");
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(virtual_scene_engine_unit_test, TestOnTimeSpawnsConstantVelocity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOnTimeSpawnsConstantVelocity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestHazardRisingEdge) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHazardRisingEdge();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestHazardRisingResetsAndRespawns) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHazardRisingResetsAndRespawns();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestCutInMovesTowardLane) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCutInMovesTowardLane();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestPerceptionAttributesPassThrough) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPerceptionAttributesPassThrough();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestOccKindIsSkipped) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccKindIsSkipped();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestActionSequenceCutInAfterCruise) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestActionSequenceCutInAfterCruise();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestSceneIdsStartAt99991AndIncrement) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSceneIdsStartAt99991AndIncrement();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestPredictionTrajectoryUsesVelocity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPredictionTrajectoryUsesVelocity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestMoveToActionLine) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMoveToActionLine();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestStaticWorldRecedesWithMovingEgo) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStaticWorldRecedesWithMovingEgo();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestBrakeActionLine) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBrakeActionLine();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestOnTimeDoesNotRespawnAfterLastAction) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOnTimeDoesNotRespawnAfterLastAction();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestMoveToDoesNotChaseWhenEgoYaws) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMoveToDoesNotChaseWhenEgoYaws();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestOnTimeWaitsDelay) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOnTimeWaitsDelay();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestOnTimeDelayRestartsAfterTimestampRewind) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOnTimeDelayRestartsAfterTimestampRewind();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestOnTimeIgnoresInvalidLocBeforeOrigin) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOnTimeIgnoresInvalidLocBeforeOrigin();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestLiveYawDoesNotKeepRelativeY) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLiveYawDoesNotKeepRelativeY();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestYawedVelocityMatchesHeading) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawedVelocityMatchesHeading();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestLiveBrakeDoesNotSlowSpawnMotion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLiveBrakeDoesNotSlowSpawnMotion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestWorldMoveToIndependentOfEgoCoast) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWorldMoveToIndependentOfEgoCoast();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestWorldConstantVelocityAbsolute) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWorldConstantVelocityAbsolute();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestAppendSubscribedVirtualObstacles) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAppendSubscribedVirtualObstacles();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(virtual_scene_engine_unit_test, TestPublishedModuleNameTag) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPublishedModuleNameTag();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

