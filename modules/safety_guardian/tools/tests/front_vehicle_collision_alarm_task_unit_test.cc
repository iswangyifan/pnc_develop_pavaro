/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/ego/planning_path_collision.h"
#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"
#include "tasks/risk/collision/front_vru_collision_alarm_task.h"
#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"
#include "tasks/risk/collision/side_squeeze_alarm_task.h"
#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"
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

const RiskEvidence* FindClassified(const Frame& frame, RiskType type) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type == type) {
      return &evidence;
    }
  }
  return nullptr;
}

std::shared_ptr<DependencyInjector> MakeInjector(
    const SafetyGuardianConfig& config) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

SafetyGuardianConfig MakeConfig() {
  SafetyGuardianConfig config;
  auto* alarm = &config.classified_risk.front_vehicle_collision;
  alarm->enabled = true;
  alarm->ttc_sec = 3.0;
  alarm->hard_brake_decel_mps2 = 3.0;
  alarm->hard_brake_distance_m = 40.0;
  alarm->imminent_ttc_sec = 2.5;
  alarm->consecutive_frames = 3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.ego_geometry.ego_half_width_m = 1.3;
  config.lon_brake.decel_gain = 1.0;
  config.lon_brake.safety_dist_speed_kph = {0.0, 10.0, 20.0, 40.0, 60.0, 80.0};
  config.lon_brake.safety_dist_m = {3.0, 3.0, 3.0, 3.0, 4.0, 4.5};
  return config;
}

Frame MakeFrame(double ego_speed_mps = 20.0) {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = ego_speed_mps;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  return frame;
}

void AddLead(InputSnapshot* input, int32_t id, double center_x, double center_y,
             double length, double speed_mps = -1.0) {
  input->lead_vehicles.received = true;
  input->lead_vehicles.last_receive_time_sec = 1.0;
  auto* lead = input->lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(id);
  lead->mutable_position()->set_x(center_x);
  lead->mutable_position()->set_y(center_y);
  lead->mutable_position()->set_theta(0.0);
  lead->set_length(length);
  lead->set_width(2.55);
  if (speed_mps >= 0.0) {
    lead->set_speed(speed_mps);
  }
}

Frame MakeFrameWithLead(double lead_center_x, double lead_length,
                        double lead_speed_mps = -1.0) {
  InputSnapshot input;
  AddLead(&input, 99990, lead_center_x, 0.0, lead_length, lead_speed_mps);
  Frame frame;
  frame.Init(1, 1.0, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 20.0;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  return frame;
}

WorldModelObstacle MakeVehicle(uint32_t id) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.heading = 0.0;
  obstacle.ttc_sec = 25.0;
  obstacle.thw_sec = 25.0;
  // Camera bit so rear-fast fixtures are not treated as radar-only/unset.
  obstacle.fusion_state = 32;
  return obstacle;
}

void AddProcessedRaw(Frame* frame, const WorldModelObstacle& obstacle) {
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

void AddProcessed(Frame* frame, WorldModelObstacle obstacle) {
  if (obstacle.is_debug_obstacle == 0) {
    obstacle.is_debug_obstacle = 1;
  }
  AddProcessedRaw(frame, obstacle);
}

void SetBodyCollision(WorldModelObstacle* obstacle,
                      CollisionContactRegion region, double ttc_sec,
                      double path_s = 8.0) {
  obstacle->collision_info.evaluated = true;
  obstacle->collision_info.has_collision = true;
  obstacle->collision_info.contact_region = region;
  obstacle->collision_info.ttc_sec = ttc_sec;
  obstacle->collision_info.path_s = path_s;
  obstacle->collision_info.collision_x = 4.0;
  obstacle->collision_info.collision_y = 0.0;
  obstacle->collision_info.contact_body = "TRACTOR";
}

bool AlarmActive(const Frame& frame) {
  return frame.safety_codriver_model()
      .alarms.front_veh_collision_warn.active;
}

bool RunTimes(FrontVehicleCollisionAlarmTask* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
}

void TestDrivingTtcLatchesAfterThreeFrames() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(11);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 0.4;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  obstacle.vx = 20.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "driving ttc execute 2");
  ExpectTrue(!AlarmActive(frame), "driving ttc should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr,
             "driving ttc should not write ledger before the warning latches");
  ExpectTrue(RunTimes(&task, &frame, 1), "driving ttc execute 3");
  ExpectTrue(AlarmActive(frame), "driving ttc should latch on frame 3");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) != nullptr,
             "driving ttc should write classified evidence");
  const auto* evidence =
      FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "collision ttc=2.5s grades IMMINENT even without required decel");
}

void TestSkipsWhenEgoSpeedNotAboveMin() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(0.2);
  auto obstacle = MakeVehicle(11);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 0.4;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "stopped ego execute");
  ExpectTrue(!AlarmActive(frame),
             "ego speed at min_ego_speed_mps should not latch FCW");
}

void TestCrossingSoftTtcDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(12);
  obstacle.region.left_crossing_area = true;
  obstacle.ttc_sec = 1.0;
  obstacle.sl_coordinate.SL_l = 4.0;
  obstacle.sl_coordinate.SL_l_dot = -0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing soft without lat execute");
  ExpectTrue(!AlarmActive(frame),
             "crossing soft TTC without body collision must not alarm");
}

void TestCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(25);
  obstacle.region.left_crossing_area = true;
  obstacle.ttc_sec = 1.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 2.0;
  obstacle.sl_coordinate.SL_l_dot = -1.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing soft+lat execute");
  ExpectTrue(!AlarmActive(frame),
             "crossing soft TTC with lateral arrival must not alarm");
}

void TestCrossingCollisionTtcLatches() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(24);
  obstacle.heading = M_PI / 2.0;
  obstacle.region.left_crossing_area = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 5.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 15.0);
  obstacle.vx = 20.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing coll ttc execute");
  ExpectTrue(AlarmActive(frame), "FRONT contact in crossing area should latch");
  const auto* evidence =
      FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "collision ttc=1.0s grades IMMINENT even without required decel");
}

void TestCollisionTtcJustAboveImminentStaysWarning() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(26);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 0.4;
  obstacle.vx = 20.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.6);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc 2.6 execute");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "collision ttc=2.6s without required decel stays WARNING");
}

void TestTtcAndDecelRaisesImminent() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(30);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  obstacle.vel_x_rel = -18.0;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc+decel execute");
  const auto* evidence =
      FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT &&
                 evidence->suggested_action.lon_not_action ==
                     LonNotAction::NONE &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NONE,
             "ttc below warning and required decel grades IMMINENT");
  const auto* collision =
      evidence == nullptr
          ? nullptr
          : std::get_if<ObstacleCollisionDetails>(&evidence->details);
  ExpectTrue(collision != nullptr && collision->d_rss_m > 0.0 &&
                 collision->d_rss_m < 1.0e8,
             "FRONT collision fills finite d_rss_m");
}

void TestNonPrimaryDebugObstacleFrontCappedToWarning() {
  for (const uint32_t debug_flag : {0u, 2u}) {
    FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
    Frame frame = MakeFrame();
    auto obstacle = MakeVehicle(300 + debug_flag);
    obstacle.region.front_driving_area = true;
    obstacle.is_static = true;
    obstacle.ttc_sec = 25.0;
    obstacle.sl_coordinate.SL_s = 20.0;
    obstacle.sl_coordinate.SL_l = 0.0;
    obstacle.sl_coordinate.SL_l_dot = 0.0;
    obstacle.vel_x_rel = -18.0;
    obstacle.vx = 0.0;
    obstacle.vy = 0.0;
    obstacle.is_debug_obstacle = debug_flag;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
    AddProcessedRaw(&frame, obstacle);

    ExpectTrue(RunTimes(&task, &frame, 3),
               "non-primary debug front execute");
    const auto* evidence =
        FindClassified(frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::WARNING,
               "is_debug_obstacle 0/2 capped to WARNING by default");
    const auto* collision =
        evidence != nullptr
            ? std::get_if<ObstacleCollisionDetails>(&evidence->details)
            : nullptr;
    ExpectTrue(collision != nullptr && collision->capped &&
                   collision->cap_reason == "non_primary",
               "is_debug 0/2 stamps collision capped=non_primary");
  }
}

void TestNonPrimaryDebugObstacleKeepsFrontGradeWhenAllowed() {
  for (const uint32_t debug_flag : {0u, 2u}) {
    auto config = MakeConfig();
    config.classified_risk.allow_non_primary_imminent_control = true;
    FrontVehicleCollisionAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto obstacle = MakeVehicle(310 + debug_flag);
    obstacle.region.front_driving_area = true;
    obstacle.is_static = true;
    obstacle.ttc_sec = 25.0;
    obstacle.sl_coordinate.SL_s = 20.0;
    obstacle.sl_coordinate.SL_l = 0.0;
    obstacle.sl_coordinate.SL_l_dot = 0.0;
    obstacle.vel_x_rel = -18.0;
    obstacle.vx = 0.0;
    obstacle.vy = 0.0;
    obstacle.is_debug_obstacle = debug_flag;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
    AddProcessedRaw(&frame, obstacle);

    ExpectTrue(RunTimes(&task, &frame, 3),
               "non-primary debug front execute with switch");
    const auto* evidence =
        FindClassified(frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::IMMINENT,
               "switch allows is_debug 0/2 Grade IMMINENT");
  }
}

void TestOccOnlyFusionFrontCappedToWarning() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(308);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  obstacle.vel_x_rel = -18.0;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  obstacle.fusion_state = 8;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "occ-only fusion front execute");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "fusion_state==8 capped to WARNING by default");
  const auto* collision =
      evidence != nullptr
          ? std::get_if<ObstacleCollisionDetails>(&evidence->details)
          : nullptr;
  ExpectTrue(collision != nullptr && collision->capped &&
                 collision->cap_reason == "non_primary",
             "fusion_state==8 stamps collision capped=non_primary");
}

void TestOccOnlyFusionKeepsFrontGradeWhenAllowed() {
  auto config = MakeConfig();
  config.classified_risk.allow_non_primary_imminent_control = true;
  FrontVehicleCollisionAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(309);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  obstacle.vel_x_rel = -18.0;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  obstacle.fusion_state = 8;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3),
             "occ-only fusion front execute with switch");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "switch allows fusion_state==8 Grade IMMINENT");
}

void TestHardBrakeNeedsProximityGate() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(13);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 25.0;  // no collision TTC; hard-brake path only
  obstacle.sl_coordinate.SL_s = 80.0;
  obstacle.vel_x_rel = -30.0;
  obstacle.vx = 5.0;
  obstacle.vy = 0.0;
  obstacle.ax = 0.0;
  obstacle.ay = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "far hard brake execute");
  ExpectTrue(!AlarmActive(frame), "far hard brake should not alarm");
}

void TestHardBrakeWithDistanceGate() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(14);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 25.0;  // no collision TTC; hard-brake path only
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.vel_x_rel = -18.0;
  obstacle.vx = 5.0;
  obstacle.vy = 0.0;
  obstacle.ax = 0.0;
  obstacle.ay = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "near hard brake execute");
  ExpectTrue(AlarmActive(frame),
             "required braking above threshold qualifies without collision TTC or near gap");
}

void TestHardBrakeNeedsClosing() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(26);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 3.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.vel_x_rel = 0.0;  // not approaching
  obstacle.vx = 20.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "no closing execute");
  ExpectTrue(!AlarmActive(frame),
             "hard brake without closing should not alarm");
}

void TestCrossingIgnoresHardBrake() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(15);
  obstacle.region.right_crossing_area = true;
  obstacle.ttc_sec = 10.0;
  obstacle.thw_sec = 1.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = -4.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  obstacle.vel_x_rel = -18.0;
  obstacle.vx = 5.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing hard brake execute");
  ExpectTrue(!AlarmActive(frame), "crossing hard brake should not alarm");
}

void TestNonVehicleIgnored() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(16);
  obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  obstacle.region.front_driving_area = true;
  obstacle.ttc_sec = 0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "pedestrian execute");
  ExpectTrue(!AlarmActive(frame), "non-vehicle should not alarm");
}

void TestMissedFrameResetsCount() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(17);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "pre-drop execute");
  ExpectTrue(!AlarmActive(frame), "pre-drop should not latch");

  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  frame.mutable_world_model()->has_processed_prediction_obstacles = false;
  ExpectTrue(RunTimes(&task, &frame, 1), "drop execute");

  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&task, &frame, 2), "post-drop execute");
  ExpectTrue(!AlarmActive(frame), "count should reset after a miss");
}

void TestCollisionTtcPreferredOverGapTtc() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(18);
  obstacle.region.front_driving_area = true;
  obstacle.ttc_sec = 10.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "collision ttc execute");
  ExpectTrue(AlarmActive(frame), "body-overlap ttc should latch");
}

void TestFrontCollisionWithoutRegion() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(19);
  obstacle.ttc_sec = 25.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "front collision no region execute");
  ExpectTrue(AlarmActive(frame),
             "FRONT overlap TTC should latch without corridor/crossing");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "FRONT overlap ttc=2.0s should grade IMMINENT");
}

void TestRearOriginFrontContactDoesNotPullIntoCorridor() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(31);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.region.ego_rear_area = true;
  obstacle.region.front_driving_area = false;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 2.6, 32.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear-origin FRONT_LEFT execute");
  ExpectTrue(!AlarmActive(frame),
             "rear-origin target must not enter FCW via future FRONT_* contact");
}

void TestSideOriginFrontContactDoesNotPullIntoCorridor() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(33);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.region.ego_right_area = true;
  obstacle.region.right_crossing_area = true;
  obstacle.region.front_blind_area = true;
  obstacle.region.front_driving_area = false;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_RIGHT, 2.2, 30.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side-origin FRONT_RIGHT execute");
  ExpectTrue(!AlarmActive(frame),
             "adjacent-lane graze must not enter FCW via future FRONT_* contact");
}

void TestCrossingOriginFrontContactWithOverlapTtcFires() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(35);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.region.right_crossing_area = true;
  obstacle.region.front_driving_area = false;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_RIGHT, 2.2, 30.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing FRONT_RIGHT execute");
  ExpectTrue(AlarmActive(frame),
             "FRONT overlap TTC should latch even from crossing origin");
}

void TestSideOriginStillFiresWhenAlreadyInCorridor() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(34);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.region.ego_right_area = true;
  obstacle.region.front_driving_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_RIGHT, 2.2, 30.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side+front FRONT_RIGHT execute");
  ExpectTrue(AlarmActive(frame),
             "FRONT_* contact still classifies corridor if already in front");
}

void TestFrontContactStillFiresWhenAlreadyInCorridor() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(32);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.region.ego_rear_area = true;
  obstacle.region.front_driving_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 2.6, 32.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear+front FRONT_LEFT execute");
  ExpectTrue(AlarmActive(frame),
             "FRONT_* contact still classifies corridor if already in front");
}

void TestRearCollisionDoesNotTriggerFront() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(20);
  obstacle.region.front_driving_area = true;
  obstacle.ttc_sec = 1.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR, 0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear collision execute");
  ExpectTrue(!AlarmActive(frame), "REAR contact should not fire front warning");
}

void TestLateralCollisionDoesNotTriggerFront() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(21);
  obstacle.ttc_sec = 0.0;
  obstacle.region.ego_body_area = true;
  obstacle.region.ego_rear_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 0.0);
  obstacle.collision_info.contact_body = "TRAILER";
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "lateral collision execute");
  ExpectTrue(!AlarmActive(frame),
             "LEFT trailer overlap is not a front collision");
}

void TestLateralCollisionInCrossingAreaStillFires() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(23);
  obstacle.heading = M_PI / 2.0;
  obstacle.ttc_sec = 2.0;
  obstacle.region.left_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing lateral execute");
  ExpectTrue(AlarmActive(frame),
             "LEFT contact in crossing area should enter crossing FCW");
}

void TestParallelHeadingInCrossingAreaDoesNotFire() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(47);
  obstacle.heading = 0.0;  // parallel to ego
  obstacle.ttc_sec = 2.0;
  obstacle.region.left_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "parallel crossing execute");
  ExpectTrue(!AlarmActive(frame),
             "parallel heading in crossing area must not enter crossing FCW");
}

void TestCrossingCollisionPastLeadAtTtcDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear now at x=2; speed=10, ttc=1 → rear at ttc at x=12.
  // Collision at x=14 is past the TTC rear.
  Frame frame =
      MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0,
                        /*lead_speed_mps=*/10.0);
  auto obstacle = MakeVehicle(40);
  obstacle.heading = M_PI / 2.0;
  obstacle.region.left_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 14.0);
  obstacle.collision_info.collision_x = 14.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing past lead ttc execute");
  ExpectTrue(!AlarmActive(frame),
             "crossing collision past lead rear at TTC must not alarm");
}

void TestCrossingCollisionWithinLeadStillFires() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear now at x=20. Collision at x=8 is still before the rear.
  Frame frame = MakeFrameWithLead(/*lead_center_x=*/25.0, /*lead_length=*/10.0);
  auto obstacle = MakeVehicle(41);
  obstacle.heading = M_PI / 2.0;
  obstacle.region.left_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 8.0);
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing within lead execute");
  ExpectTrue(AlarmActive(frame),
             "crossing collision before lead rear should still fire");
}

void TestCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear now at x=2; speed=10, ttc=1 → rear at ttc at x=12.
  // Collision at x=8 is past current rear but before TTC rear.
  Frame frame =
      MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0,
                        /*lead_speed_mps=*/10.0);
  auto obstacle = MakeVehicle(45);
  obstacle.heading = M_PI / 2.0;
  obstacle.region.left_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 8.0);
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing before ttc rear execute");
  ExpectTrue(AlarmActive(frame),
             "crossing past current rear but before TTC rear should fire");
}

void TestCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // No lead speed → crossing gate degenerates to current rear (x=2).
  Frame frame = MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0);
  auto obstacle = MakeVehicle(46);
  obstacle.heading = M_PI / 2.0;
  obstacle.region.left_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 8.0);
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing no lead speed execute");
  ExpectTrue(!AlarmActive(frame),
             "crossing past current rear with no lead speed must not alarm");
}

void TestCorridorCollisionPastLeadDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Corridor uses current rear only (x=2). Collision at x=8 is past it.
  // Lead speed must not relax the corridor gate.
  Frame frame =
      MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0,
                        /*lead_speed_mps=*/10.0);
  auto obstacle = MakeVehicle(42);
  obstacle.region.front_driving_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 8.0);
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "corridor past lead execute");
  ExpectTrue(!AlarmActive(frame),
             "corridor collision past the lead rear must not alarm");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr,
             "corridor past the lead rear must not write the ledger");
}

void TestCorridorCollisionWithinLeadStillFires() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear at x=20. Collision at x=8 is still before the rear.
  Frame frame = MakeFrameWithLead(/*lead_center_x=*/25.0, /*lead_length=*/10.0);
  auto obstacle = MakeVehicle(43);
  obstacle.region.front_driving_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 8.0);
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "corridor within lead execute");
  ExpectTrue(AlarmActive(frame),
             "corridor collision before lead rear should still fire");
}

void TestCorridorGapInsideSafetyDistFiresWithLead() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrameWithLead(/*lead_center_x=*/25.0, /*lead_length=*/10.0);
  auto obstacle = MakeVehicle(44);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 7.5;
  obstacle.sl_coordinate.SL_l = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "corridor gap with lead execute");
  ExpectTrue(AlarmActive(frame),
             "gap inside d_s should latch even with a lead and no intercept");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "gap inside d_s with large req grades IMMINENT with a lead present");
}

void TestAlreadyOverlappingFrontCollision() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(22);
  obstacle.region.front_driving_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 0.0, 0.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "zero ttc execute");
  ExpectTrue(AlarmActive(frame), "ttc=0 body overlap should latch");
}

void TestMovingCorridorWithoutCollisionTtcDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(27);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 1.3;
  obstacle.sl_coordinate.SL_s = 17.0;
  obstacle.sl_coordinate.SL_l = 0.9;
  obstacle.sl_coordinate.SL_l_dot = 10.0;
  obstacle.vel_x_rel = 0.0;
  obstacle.vx = frame.ego_model().state.speed_mps;
  obstacle.vy = 2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "moving corridor no coll ttc execute");
  ExpectTrue(!AlarmActive(frame),
             "soft TTC alone must not alarm without body collision or req");
}

void TestStaticCorridorSoftTtcDoesNotLatch() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(28);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 2.5;
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static corridor soft ttc execute");
  ExpectTrue(!AlarmActive(frame),
             "static corridor must not latch on soft TTC without collision");
}

void TestMovingHardBrakeWithoutInterceptDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(29);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 3.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 3.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  obstacle.vel_x_rel = -18.0;
  obstacle.vx = 5.0;
  obstacle.vy = 0.0;
  obstacle.ax = 0.0;
  obstacle.ay = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "moving hard brake execute");
  ExpectTrue(!AlarmActive(frame),
             "moving corridor cannot use hard-brake without intercept");
}

void TestCorridorFixedNearGapWithoutOverlapDoesNotLatch() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(49);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 7.5;  // bumper gap 1.5 m
  obstacle.sl_coordinate.SL_l = 8.0;
  obstacle.x = obstacle.sl_coordinate.SL_s;
  obstacle.y = 8.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "corridor fixed near gap execute");
  ExpectTrue(!AlarmActive(frame),
             "corridor bumper gap < 2 m without overlap must not latch");
}

void TestCorridorCloseLongitudinalLatchesImminent() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(50);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 7.5;  // bumper gap 1.5 m with offset 6.0
  obstacle.sl_coordinate.SL_l = 0.2;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "corridor near execute");
  ExpectTrue(AlarmActive(frame),
             "corridor bumper gap inside d_s should latch");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "gap inside d_s with large req grades IMMINENT without TTC");
}

void SetOpeningSpeed(WorldModelObstacle* obstacle, double longitudinal_mps) {
  obstacle->sl_coordinate.valid = true;
  obstacle->sl_coordinate.SL_s_dot = longitudinal_mps;
  obstacle->vx = longitudinal_mps;
  obstacle->vy = 0.0;
}

void TestFastOpeningGapBetweenMinAndDsDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(20.0);  // 72 kph → d_s = 4.3 m
  auto obstacle = MakeVehicle(60);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 9.0;  // bumper gap 3.0 m, 2.0 < gap < d_s
  obstacle.sl_coordinate.SL_l = 0.2;
  SetOpeningSpeed(&obstacle, 23.0);  // +3.0 m/s > 2.7
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "fast opening mid gap execute");
  ExpectTrue(!AlarmActive(frame),
             "faster-than-2.7 target with gap between 2 m and d_s must not latch");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr,
             "fast opening mid gap writes no evidence");
}

void TestFastOpeningGapBelowMinStillCorridorDs() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(20.0);
  auto obstacle = MakeVehicle(61);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 7.5;  // bumper gap 1.5 m < 2.0
  obstacle.sl_coordinate.SL_l = 0.2;
  SetOpeningSpeed(&obstacle, 23.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "fast opening close gap execute");
  ExpectTrue(AlarmActive(frame),
             "faster-than-2.7 target with gap < 2 m still latches corridor_ds");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "gap < 2 m still grades IMMINENT through unchanged gap_hit");
}

void TestOpeningBelowSpeedThresholdStillUsesDs() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(20.0);  // d_s = 4.3 m
  auto obstacle = MakeVehicle(62);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 9.0;  // bumper gap 3.0 m < d_s, >= 2.0
  obstacle.sl_coordinate.SL_l = 0.2;
  SetOpeningSpeed(&obstacle, 22.7);  // +2.7 m/s is not strictly greater
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "slow opening inside d_s execute");
  ExpectTrue(AlarmActive(frame),
             "speed delta <= 2.7 still alarms on gap < d_s");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "gap < d_s below the opening-speed gate still grades IMMINENT");
}

void TestBumperGapAtSafetyDistDoesNotLatch() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(5.0);  // 18 kph → d_s = 3.0 m
  auto obstacle = MakeVehicle(51);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 9.0;  // bumper gap 3.0 m == d_s
  obstacle.sl_coordinate.SL_l = 0.2;
  obstacle.vx = frame.ego_model().state.speed_mps;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "corridor gap==d_s execute");
  ExpectTrue(!AlarmActive(frame),
             "bumper gap == d_s must not latch without TTC or req");
}

void TestCrossingGapWithoutCollisionDoesNotLatch() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(5.0);
  auto obstacle = MakeVehicle(52);
  obstacle.region.left_crossing_area = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 7.5;  // gap 1.5 m < d_s 3.0
  obstacle.sl_coordinate.SL_l = 4.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing inside d_s execute");
  ExpectTrue(!AlarmActive(frame),
             "crossing longitudinal gap alone must not trigger front risk");
  ExpectTrue(
      FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr,
      "crossing gap without lateral overlap/collision writes no evidence");
}

void TestBumperGapInsideSafetyDistWithoutCorridorDoesNotLatch() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(5.0);  // 18 kph → d_s = 3.0 m
  auto obstacle = MakeVehicle(53);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 8.5;  // bumper gap 2.5 m < d_s
  obstacle.sl_coordinate.SL_l = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "no-corridor 2.5m execute");
  ExpectTrue(!AlarmActive(frame),
             "gap < d_s outside corridor must not latch without TTC");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr,
             "no-corridor inside_ds must write no evidence");
}

void TestCurrentLateralOverlapUsesCollisionBuffers() {
  const auto config = MakeConfig();  // ego half 1.3, ego buffer 0.2
  classified_alarm::TtcAndDecelProximityParams params;
  classified_alarm::ConfigureForwardGrade(config, &params);
  auto vehicle = MakeVehicle(61);
  vehicle.length = 4.0;
  vehicle.width = 2.0;
  vehicle.sl_coordinate.SL_l = 2.6;  // 0.3 m outside the bare body
  ExpectTrue(!classified_alarm::HasCurrentLateralOverlap(vehicle, 1.3, 0.0,
                                                         nullptr),
             "bare body overlap misses a 0.3 m side gap");
  ExpectTrue(classified_alarm::HasCurrentLateralOverlap(vehicle, params),
             "ego 0.2 + vehicle 0.2 buffers cover a 0.3 m side gap");
  vehicle.sl_coordinate.SL_l = 2.75;  // 0.45 m
  ExpectTrue(!classified_alarm::HasCurrentLateralOverlap(vehicle, params),
             "vehicle 0.45 m side gap is outside 0.4 m of buffers");
  auto truck = vehicle;
  truck.sub_type = WorldModelObstacle::ObstacleSubType::ST_TRAILER;
  ExpectTrue(classified_alarm::HasCurrentLateralOverlap(truck, params),
             "truck buffer 0.3 covers a 0.45 m side gap");
  auto pedestrian = vehicle;
  pedestrian.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  ExpectTrue(classified_alarm::HasCurrentLateralOverlap(pedestrian, params),
             "VRU buffer 0.3 covers a 0.45 m side gap");
}

void TestSideTargetGapAndDecelUpgradeWaitTtc() {
  auto config = MakeConfig();
  auto& alarm = config.classified_risk.front_vehicle_collision;
  alarm.ttc_sec = 3.5;
  alarm.side_upgrade_max_ttc_sec = 2.5;
  auto params = classified_alarm::MakeTtcAndDecelProximityParams(
      alarm, alarm.ttc_sec, &config.lon_brake.safety_dist_speed_kph,
      &config.lon_brake.safety_dist_m);
  classified_alarm::ConfigureForwardGrade(config, &params);
  params.side_upgrade_max_ttc_sec = alarm.side_upgrade_max_ttc_sec;
  // Below the side gate so TTC 2.4 s exercises the gap upgrade, not the TTC
  // branch.
  params.imminent_ttc_sec = 2.0;
  EgoState ego;
  ego.valid = true;
  ego.speed_mps = 5.0;  // d_s = 3.0 m
  const auto make = [](double l, double ttc) {
    auto obstacle = MakeVehicle(62);
    obstacle.length = 4.0;
    obstacle.width = 2.0;
    obstacle.sl_coordinate.SL_s = 6.0 + 2.0 + 1.0;  // bumper gap 1.0 m
    obstacle.sl_coordinate.SL_l = l;
    obstacle.x = obstacle.sl_coordinate.SL_s;
    obstacle.y = l;
    obstacle.vx = 5.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_RIGHT, ttc,
                     20.0);
    return obstacle;
  };
  const auto grade = [&](const WorldModelObstacle& obstacle) {
    return classified_alarm::GradeTtcAndDecelProximity(obstacle, ego, 6.0,
                                                       params);
  };
  ExpectTrue(grade(make(-4.0, 3.0)) == RiskSeverity::WARNING,
             "side target inside d_s stays WARNING while TTC > 2.5 s");
  ExpectTrue(grade(make(-4.0, 2.4)) == RiskSeverity::IMMINENT,
             "side target gap upgrade resumes once TTC <= 2.5 s");
  ExpectTrue(grade(make(-2.6, 3.0)) == RiskSeverity::IMMINENT,
             "target within buffered overlap ignores the side TTC gate");
  params.side_upgrade_max_ttc_sec = -1.0;
  ExpectTrue(grade(make(-4.0, 3.0)) == RiskSeverity::IMMINENT,
             "negative side TTC gate keeps the gap upgrade");
}

// Frame 578 (target 1712): a side target hit only by the ego yaw-rate
// trajectory at TTC 2.35 s warned but upgraded via side_ttc_ok + gap/decel.
// Yaw-rate hits upgrade only within collision.yaw_rate_upgrade_horizon_sec;
// main (PREDICTED) trajectory hits keep the old upgrade rule.
void TestYawRateTrajectoryCollisionUpgradesOnlyWithinHorizon() {
  auto config = MakeConfig();
  auto& alarm = config.classified_risk.front_vehicle_collision;
  alarm.ttc_sec = 3.5;
  alarm.side_upgrade_max_ttc_sec = 2.5;
  config.prediction_obstacle_collision.yaw_rate_upgrade_horizon_sec = 2.0;
  auto params = classified_alarm::MakeTtcAndDecelProximityParams(
      alarm, alarm.ttc_sec, &config.lon_brake.safety_dist_speed_kph,
      &config.lon_brake.safety_dist_m);
  classified_alarm::ConfigureForwardGrade(config, &params);
  params.side_upgrade_max_ttc_sec = alarm.side_upgrade_max_ttc_sec;
  params.imminent_ttc_sec = 2.0;
  EgoState ego;
  ego.valid = true;
  ego.speed_mps = 5.0;  // d_s = 3.0 m
  const auto make = [](double predicted_ttc, double yaw_rate_ttc) {
    auto obstacle = MakeVehicle(1712);
    obstacle.length = 4.0;
    obstacle.width = 2.0;
    obstacle.sl_coordinate.SL_s = 6.0 + 2.0 + 1.0;  // bumper gap 1.0 m
    obstacle.sl_coordinate.SL_l = -4.0;             // no lateral overlap
    obstacle.x = obstacle.sl_coordinate.SL_s;
    obstacle.y = -4.0;
    obstacle.vx = 5.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_RIGHT,
                     std::min(predicted_ttc, yaw_rate_ttc), 20.0);
    obstacle.collision_info.predicted_ttc_sec = predicted_ttc;
    obstacle.collision_info.yaw_rate_ttc_sec = yaw_rate_ttc;
    return obstacle;
  };
  const auto grade = [&](const WorldModelObstacle& obstacle) {
    return classified_alarm::GradeTtcAndDecelProximity(obstacle, ego, 6.0,
                                                       params);
  };
  constexpr double kNone = 1.0e9;
  ExpectTrue(grade(make(kNone, 2.35)) == RiskSeverity::WARNING,
             "yaw-rate-only hit beyond 2 s stays WARNING");
  ExpectTrue(grade(make(kNone, 1.9)) == RiskSeverity::IMMINENT,
             "yaw-rate-only hit within 2 s still upgrades");
  ExpectTrue(grade(make(2.35, kNone)) == RiskSeverity::IMMINENT,
             "main trajectory hit keeps the 2.5 s side upgrade");
  ExpectTrue(grade(make(2.45, 2.35)) == RiskSeverity::IMMINENT,
             "a later main trajectory hit still allows the upgrade");
  ExpectTrue(grade(make(3.0, 2.35)) == RiskSeverity::WARNING,
             "main hit beyond the side gate plus far yaw hit stays WARNING");
  config.prediction_obstacle_collision.yaw_rate_upgrade_horizon_sec = 2.5;
  ExpectTrue(grade(make(kNone, 2.35)) == RiskSeverity::IMMINENT,
             "horizon equal to the yaw search keeps the old behaviour");
}

WorldModelObstacle MakeRegressionVehicle(uint32_t id, double gap, double speed,
                                         double ttc) {
  auto obstacle = MakeVehicle(id);
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.sl_coordinate.SL_s = 6.0 + 2.0 + gap;
  obstacle.x = obstacle.sl_coordinate.SL_s;
  obstacle.vx = speed;
  obstacle.region.front_driving_area = true;
  obstacle.is_debug_obstacle = 1;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, ttc, gap);
  return obstacle;
}

void TestFrame479RequiredDecelWithoutCollision() {
  for (const bool vru : {false, true}) {
    auto config = MakeConfig();
    config.ego_geometry.ego_front_offset_m = 6.521;
    config.lon_brake.decel_gain = 1.2;
    config.lon_brake.response_time_sec = 0.5;
    config.classified_risk.front_vehicle_collision.consecutive_frames = 2;
    config.classified_risk.front_vru_collision.consecutive_frames = 2;
    // Prove the required-deceleration branch does not depend on fixed distance.
    config.classified_risk.front_vehicle_collision.hard_brake_distance_m = 1;
    config.classified_risk.front_vru_collision.hard_brake_distance_m = 1;
    auto injector = MakeInjector(config);
    FrontVehicleCollisionAlarmTask vehicle_task(injector);
    FrontVruCollisionAlarmTask vru_task(injector);
    auto frame = MakeFrameWithLead(42.892277, 7.775, 17.394259);
    frame.mutable_ego_model()->state.speed_mps = 17.482639;
    auto obstacle = MakeRegressionVehicle(817793, 29.82, 14.748999, 1.0e9);
    obstacle.x = 38.712558;
    obstacle.y = -0.990278;
    obstacle.heading = -0.007653;
    obstacle.vy = -0.246431;
    obstacle.length = vru ? 0.5 : 4.731997;
    obstacle.width = vru ? 0.5 : 1.911465;
    obstacle.type = vru ? WorldModelObstacle::ObstacleType::PEDESTRIAN
                        : WorldModelObstacle::ObstacleType::VEHICLE;
    obstacle.is_virtual = true;
    obstacle.sl_coordinate.valid = true;
    obstacle.sl_coordinate.SL_s = 38.712363;
    obstacle.sl_coordinate.SL_l = -0.959255;
    obstacle.sl_coordinate.SL_s_dot = 14.748944;
    obstacle.sl_coordinate.path_heading = 0.000220;
    obstacle.speed_accel_filter.valid = true;
    obstacle.speed_accel_filter.accel_mps2 = -2.378175;
    obstacle.has_acceleration = true;
    obstacle.collision_info = {};
    obstacle.collision_info.evaluated = true;
    obstacle.ttc_sec = 25;
    double req = 0;
    const auto compute_req = [&]() {
      return classified_alarm::ComputeGradeReqDecel(
          obstacle, frame.ego_model().State(), 6.521, &req,
          &config.lon_brake.safety_dist_speed_kph,
          &config.lon_brake.safety_dist_m, config.lon_brake.decel_gain,
          config.lon_brake.response_time_sec);
    };
    // Recorded -2.38: the lead stops first, so stopping distances need only
    // 2.39 * 1.2 = 2.87 (a_kin - a_lead overstated it as 3.03).
    ExpectTrue(compute_req() && req > 2.5 && req < 3,
               "frame479 recorded lead braking stays below the hard-brake gate");
    // Harder lead braking keeps the deceleration-only entry under test.
    obstacle.speed_accel_filter.accel_mps2 = -3.5;
    ExpectTrue(compute_req() && req >= 3 && req < 4,
        "frame479 harder lead braking exceeds 3 without a collision");
    AddProcessed(&frame, obstacle);
    GuardianOutput output;
    const auto type = vru ? RiskType::FRONT_VRU : RiskType::FRONT_VEHICLE;
    for (int hit = 1; hit <= 2; ++hit) {
      frame.set_sequence_num(hit);
      frame.mutable_safety_codriver_model()->risk_ledger.Clear();
      ExpectTrue(vru ? vru_task.Execute(&frame, &output)
                     : vehicle_task.Execute(&frame, &output), "deceleration-only risk executes");
      const auto* evidence = FindClassified(frame, type);
      ExpectTrue(hit == 1 ? evidence == nullptr
                         : evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
          "req>=3 alone confirms imminent after two hits");
      ExpectTrue(UpdateSearchFsm(frame, injector->internal().get()) ==
          (hit == 1 ? SearchFsmState::IDLE : SearchFsmState::ACTIVE),
          "deceleration-only evidence enters action on the second hit");
    }
    vehicle_task.Reset();
    vru_task.Reset();
    obstacle.sl_coordinate.SL_l = -3.959255;
    obstacle.y = -3.990278;
    frame.mutable_world_model()->processed_prediction_obstacles.clear();
    AddProcessed(&frame, obstacle);
    for (int hit = 3; hit <= 4; ++hit) {
      frame.set_sequence_num(hit);
      frame.mutable_safety_codriver_model()->risk_ledger.Clear();
      ExpectTrue(vru ? vru_task.Execute(&frame, &output)
                     : vehicle_task.Execute(&frame, &output), "adjacent target executes");
      ExpectTrue(FindClassified(frame, type) == nullptr,
                 "adjacent high-req target without lateral overlap does not trigger forward risk");
    }
  }
}

WorldModelObstacle MakeCrossingReqObstacle(bool vru, double collision_ttc) {
  auto obstacle = MakeRegressionVehicle(817794, 29.82, 14.748999, 1.0e9);
  obstacle.region.front_driving_area = false;
  obstacle.region.left_crossing_area = true;
  obstacle.region.ego_left_area = true;
  obstacle.x = 38.712558;
  obstacle.y = -0.990278;
  obstacle.heading = 0.0;
  obstacle.vy = -0.246431;
  obstacle.length = vru ? 0.5 : 4.731997;
  obstacle.width = vru ? 0.5 : 1.911465;
  obstacle.type = vru ? WorldModelObstacle::ObstacleType::PEDESTRIAN
                      : WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.is_virtual = true;
  obstacle.sl_coordinate.valid = true;
  obstacle.sl_coordinate.SL_s = 38.712363;
  obstacle.sl_coordinate.SL_l = -0.959255;
  obstacle.sl_coordinate.SL_s_dot = 14.748944;
  obstacle.sl_coordinate.path_heading = 0.000220;
  obstacle.speed_accel_filter.valid = true;
  obstacle.speed_accel_filter.accel_mps2 = -3.5;
  obstacle.has_acceleration = true;
  if (std::isfinite(collision_ttc) && collision_ttc < 1.0e8) {
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, collision_ttc);
    obstacle.collision_info.future_overlap_valid = true;
    obstacle.collision_info.future_lateral_overlap_m = 1.0;
  } else {
    obstacle.collision_info = {};
    obstacle.collision_info.evaluated = true;
    obstacle.ttc_sec = 25;
  }
  return obstacle;
}

void RunCrossingRequiredDecelCase(bool vru, double collision_ttc,
                                  bool expect_imminent, const char* message) {
  auto config = MakeConfig();
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.lon_brake.decel_gain = 1.2;
  config.lon_brake.response_time_sec = 0.5;
  config.classified_risk.front_vehicle_collision.consecutive_frames = 2;
  config.classified_risk.front_vru_collision.consecutive_frames = 2;
  config.classified_risk.front_vehicle_collision.ttc_sec = 3.0;
  config.classified_risk.front_vru_collision.ttc_sec = 3.0;
  config.classified_risk.front_vehicle_collision.hard_brake_distance_m = 1;
  config.classified_risk.front_vru_collision.hard_brake_distance_m = 1;
  auto injector = MakeInjector(config);
  FrontVehicleCollisionAlarmTask vehicle_task(injector);
  FrontVruCollisionAlarmTask vru_task(injector);
  auto frame = MakeFrameWithLead(42.892277, 7.775, 17.394259);
  frame.mutable_ego_model()->state.speed_mps = 17.482639;
  AddProcessed(&frame, MakeCrossingReqObstacle(vru, collision_ttc));
  GuardianOutput output;
  const auto type = vru ? RiskType::FRONT_VRU : RiskType::FRONT_VEHICLE;
  for (int hit = 1; hit <= 2; ++hit) {
    frame.set_sequence_num(hit);
    frame.mutable_safety_codriver_model()->risk_ledger.Clear();
    ExpectTrue(vru ? vru_task.Execute(&frame, &output)
                   : vehicle_task.Execute(&frame, &output),
               std::string(message) + " executes");
    const auto* evidence = FindClassified(frame, type);
    if (!expect_imminent) {
      ExpectTrue(evidence == nullptr, std::string(message) + " must not latch");
      continue;
    }
    ExpectTrue(hit == 1 ? evidence == nullptr
                       : evidence != nullptr &&
                             evidence->severity == RiskSeverity::IMMINENT,
               std::string(message) + " confirms IMMINENT");
  }
}

void TestCrossingRequiredDecelWithoutCollision() {
  for (const bool vru : {false, true}) {
    RunCrossingRequiredDecelCase(
        vru, 1.0e9, false, "crossing req without body TTC");
  }
}

void TestCrossingRequiredDecelNeedsWarningTtc() {
  for (const bool vru : {false, true}) {
    RunCrossingRequiredDecelCase(vru, 2.8, true,
                                 "crossing req with TTC below warning");
    RunCrossingRequiredDecelCase(vru, 3.2, false,
                                 "crossing req with TTC above warning");
  }
}

void TestCrossingRequiredDecelPredictedLateralOverlap() {
  for (const bool vru : {false, true}) {
    for (const bool use_predicted : {false, true}) {
      auto config = MakeConfig();
      config.ego_geometry.ego_front_offset_m = 6.521;
      config.lon_brake.decel_gain = 1.2;
      config.lon_brake.response_time_sec = 0.5;
      config.classified_risk.front_vehicle_collision.consecutive_frames = 2;
      config.classified_risk.front_vru_collision.consecutive_frames = 2;
      config.classified_risk.front_vehicle_collision.ttc_sec = 3.0;
      config.classified_risk.front_vru_collision.ttc_sec = 3.0;
      config.classified_risk.front_vehicle_collision
          .required_decel_use_current_lateral_overlap = use_predicted;
      config.classified_risk.front_vru_collision
          .required_decel_use_current_lateral_overlap = use_predicted;
      auto injector = MakeInjector(config);
      FrontVehicleCollisionAlarmTask vehicle_task(injector);
      FrontVruCollisionAlarmTask vru_task(injector);
      auto frame = MakeFrameWithLead(42.892277, 7.775, 17.394259);
      frame.mutable_ego_model()->state.speed_mps = 17.482639;
      auto obstacle = MakeCrossingReqObstacle(vru, 2.8);
      obstacle.sl_coordinate.SL_l = 8.0;
      obstacle.y = 8.0;
      obstacle.collision_info.future_overlap_valid = true;
      obstacle.collision_info.future_lateral_overlap_m = 1.0;
      AddProcessed(&frame, obstacle);
      GuardianOutput output;
      const auto type = vru ? RiskType::FRONT_VRU : RiskType::FRONT_VEHICLE;
      const char* message = use_predicted
                                ? "predicted overlap latches required_decel"
                                : "predicted overlap ignored when current-lat";
      for (int hit = 1; hit <= 2; ++hit) {
        frame.set_sequence_num(hit);
        frame.mutable_safety_codriver_model()->risk_ledger.Clear();
        ExpectTrue(vru ? vru_task.Execute(&frame, &output)
                       : vehicle_task.Execute(&frame, &output),
                   std::string(message) + " executes");
        const auto* evidence = FindClassified(frame, type);
        if (!use_predicted) {
          ExpectTrue(evidence == nullptr ||
                         evidence->severity != RiskSeverity::IMMINENT,
                     std::string(message) + " must not latch");
          continue;
        }
        ExpectTrue(hit == 1 ? evidence == nullptr
                            : evidence != nullptr &&
                                  evidence->severity == RiskSeverity::IMMINENT,
                   std::string(message) + " confirms IMMINENT");
      }
    }
  }
}

void TestFrame481RequiredDecelWithLead() {
  for (const bool vru : {false, true}) {
    auto config = MakeConfig();
    config.ego_geometry.ego_front_offset_m = 6.521;
    config.lon_brake.decel_gain = 1.2;
    config.lon_brake.response_time_sec = 0.5;
    config.classified_risk.front_vehicle_collision.consecutive_frames = 2;
    config.classified_risk.front_vru_collision.consecutive_frames = 2;
    // Isolate the ordinary req branch from collision-TTC entry.
    config.classified_risk.front_vru_collision.ttc_sec = 3.0;
    auto injector = MakeInjector(config);
    FrontVehicleCollisionAlarmTask vehicle_task(injector);
    FrontVruCollisionAlarmTask vru_task(injector);
    auto frame = MakeFrameWithLead(42.847962, 7.775, 17.35745);
    frame.mutable_ego_model()->state.speed_mps = 17.441406;
    auto obstacle = MakeRegressionVehicle(817793, 28.39, 14.068639, 3.35);
    obstacle.x = 37.28084;
    obstacle.y = -0.967833;
    obstacle.heading = -0.007476;
    obstacle.vy = -0.147129;
    obstacle.length = vru ? 0.5 : 4.732602;
    obstacle.width = vru ? 0.5 : 1.914037;
    obstacle.type = vru ? WorldModelObstacle::ObstacleType::PEDESTRIAN
                        : WorldModelObstacle::ObstacleType::VEHICLE;
    obstacle.sl_coordinate.valid = true;
    obstacle.sl_coordinate.SL_s = 37.279897;
    obstacle.sl_coordinate.SL_l = -0.958859;
    obstacle.sl_coordinate.SL_s_dot = 14.068487;
    obstacle.sl_coordinate.path_heading = 0.000990;
    obstacle.speed_accel_filter.valid = true;
    obstacle.speed_accel_filter.accel_mps2 = -3.234828;
    obstacle.has_acceleration = true;
    obstacle.collision_info.path_s = 57.174716;
    obstacle.collision_info.future_overlap_valid = true;
    obstacle.collision_info.future_lateral_overlap_m = 1.0;
    ExpectTrue(!classified_alarm::CrossingCollisionWithinLeadRear(
                   obstacle, frame.ego_model().State(), frame.input_snapshot(),
                   {}, 0.0),
               "future collision exceeds current lead rear in frame481");
    AddProcessed(&frame, obstacle);
    const auto type = vru ? RiskType::FRONT_VRU : RiskType::FRONT_VEHICLE;
    GuardianOutput output;
    for (int hit = 1; hit <= 2; ++hit) {
      frame.set_sequence_num(hit);
      frame.mutable_safety_codriver_model()->risk_ledger.Clear();
      ExpectTrue(vru ? vru_task.Execute(&frame, &output)
                     : vehicle_task.Execute(&frame, &output),
                 "frame481 required-deceleration branch executes");
      const auto* evidence = FindClassified(frame, type);
      ExpectTrue(hit == 1 ? evidence == nullptr
                         : evidence != nullptr &&
                               evidence->severity == RiskSeverity::IMMINENT,
                 "current target ahead of lead rear confirms req risk");
      ExpectTrue(UpdateSearchFsm(frame, injector->internal().get()) ==
                     (hit == 1 ? SearchFsmState::IDLE : SearchFsmState::ACTIVE),
                 "frame481 confirmed req activates action on second hit");
    }
    // Even with a front-region flag, a target beyond the lead remains excluded.
    vehicle_task.Reset();
    vru_task.Reset();
    obstacle.x = 50.0;
    obstacle.sl_coordinate.SL_s = 50.0;
    frame.mutable_world_model()->processed_prediction_obstacles.clear();
    AddProcessed(&frame, obstacle);
    for (int hit = 3; hit <= 4; ++hit) {
      frame.set_sequence_num(hit);
      frame.mutable_safety_codriver_model()->risk_ledger.Clear();
      ExpectTrue(vru ? vru_task.Execute(&frame, &output)
                     : vehicle_task.Execute(&frame, &output),
                 "target beyond lead executes");
      ExpectTrue(FindClassified(frame, type) == nullptr,
                 "req does not bypass the current lead boundary");
    }
  }
}

void TestTwoHitEvidenceActsImmediately() {
  auto config = MakeConfig();
  config.classified_risk.front_vehicle_collision.consecutive_frames =
      SafetyGuardianConfig{}.classified_risk.front_vehicle_collision.consecutive_frames;
  ExpectTrue(config.classified_risk.front_vehicle_collision.consecutive_frames == 2,
             "default front evidence confirmation is two hits");
  auto injector = MakeInjector(config);
  FrontVehicleCollisionAlarmTask task(injector);
  auto frame = MakeFrame();
  AddProcessed(&frame, MakeRegressionVehicle(280, 30.0, 10.0, 2.0));
  ExpectTrue(RunTimes(&task, &frame, 1), "first ordinary hit executes");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr,
             "first ordinary hit does not create evidence");
  ExpectTrue(UpdateSearchFsm(frame, injector->internal().get()) == SearchFsmState::IDLE,
             "action stays idle before evidence confirmation");
  frame.set_sequence_num(2);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  ExpectTrue(RunTimes(&task, &frame, 1), "second ordinary hit executes");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "second ordinary hit confirms imminent evidence");
  ExpectTrue(UpdateSearchFsm(frame, injector->internal().get()) == SearchFsmState::ACTIVE,
             "confirmed second hit activates action in the same frame");
}

void TestEscalationChoosesQualifiedWorstTarget() {
  for (bool reverse : {false, true}) {
    for (bool capped_first : {false, true}) {
      FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
      Frame frame = MakeFrame();
      auto weaker = MakeRegressionVehicle(201, 30.0, 20.0, 2.9);
      if (capped_first) {
        weaker = MakeRegressionVehicle(201, 10.0, 0.0, 0.1);
        weaker.is_debug_obstacle = 2;
      }
      auto urgent = MakeRegressionVehicle(202, 12.0, 0.0, 0.6);
      urgent.is_debug_obstacle = 1;
      AddProcessedRaw(&frame, reverse ? urgent : weaker);
      AddProcessedRaw(&frame, reverse ? weaker : urgent);
      ExpectTrue(RunTimes(&task, &frame, 3),
                 "worst-target confirmation execute");
      const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
      const auto* details =
          evidence == nullptr
              ? nullptr
              : std::get_if<ObstacleCollisionDetails>(&evidence->details);
      ExpectTrue(evidence != nullptr &&
                     evidence->severity == RiskSeverity::IMMINENT &&
                     details != nullptr && details->obstacle_id == 202,
                 "qualified IMMINENT must win independent of "
                 "order/source-capped candidate");
    }
  }
}

void TestEscalationPerTargetConfirmation() {
  auto config = MakeConfig();
  FrontVehicleCollisionAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto warning = MakeRegressionVehicle(210, 30.0, 20.0, 2.9);
  AddProcessed(&frame, warning);
  ExpectTrue(RunTimes(&task, &frame, 2), "two warning frames execute");
  frame.mutable_world_model()->processed_prediction_obstacles[0].id = 211;
  ExpectTrue(RunTimes(&task, &frame, 1), "different warning target execute");
  ExpectTrue(!AlarmActive(frame), "new ID cannot inherit confirmation");
  ExpectTrue(RunTimes(&task, &frame, 2), "new ID remaining confirmation");
  ExpectTrue(AlarmActive(frame), "same ID confirms after three hits");
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  frame.mutable_world_model()->processed_prediction_obstacles[0] =
      MakeRegressionVehicle(211, 12.0, 0.0, 0.3);
  ExpectTrue(RunTimes(&task, &frame, 1), "escalated IMMINENT after warning");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "confirmed WARNING cannot confirm the first IMMINENT hit");
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  ExpectTrue(RunTimes(&task, &frame, 1), "second IMMINENT hit execute");
  evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "IMMINENT confirmation respects three-frame configuration");
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  ExpectTrue(RunTimes(&task, &frame, 1), "third IMMINENT hit execute");
  evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "three consecutive IMMINENT hits confirm the upgrade");
}

// Frame 592: yaw-only TTC 1.55 -> WARNING; frame 593: TTC 1.5 ->
// raw IMMINENT; frame 594: no risk. The isolated upgrade must not activate.
void TestYawRateImminentNeedsTwoConsecutiveFrames() {
  auto config = MakeConfig();
  auto& alarm = config.classified_risk.front_vehicle_collision;
  alarm.consecutive_frames = 2;
  alarm.ttc_sec = 3.5;
  alarm.imminent_ttc_sec = 2.0;
  config.prediction_obstacle_collision.yaw_rate_upgrade_horizon_sec = 1.5;
  FrontVehicleCollisionAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame(4.656033);
  auto obstacle = MakeRegressionVehicle(1751, 7.658347, 0.191193, 1.55);
  obstacle.region = {};
  obstacle.sl_coordinate.SL_l = -5.12545;
  obstacle.y = -5.537048;
  obstacle.collision_info.predicted_ttc_sec = 1.0e9;
  obstacle.collision_info.yaw_rate_ttc_sec = 1.55;
  AddProcessed(&frame, obstacle);

  const auto step = [&](RiskSeverity expected, const std::string& label) {
    frame.mutable_safety_codriver_model()->risk_ledger.Clear();
    ExpectTrue(RunTimes(&task, &frame, 1), label + " execute");
    const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
    const auto actual = evidence == nullptr ? RiskSeverity::NONE
                                            : evidence->severity;
    ExpectTrue(actual == expected, label);
  };
  const auto set_ttc = [&](double ttc) {
    auto& collision = frame.mutable_world_model()
                          ->processed_prediction_obstacles[0].collision_info;
    collision.ttc_sec = ttc;
    collision.yaw_rate_ttc_sec = ttc;
  };

  step(RiskSeverity::NONE, "first WARNING hit waits for confirmation");
  step(RiskSeverity::WARNING, "frame 592 confirms WARNING");
  set_ttc(1.5);
  step(RiskSeverity::WARNING, "frame 593 first IMMINENT stays WARNING");
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  step(RiskSeverity::NONE, "frame 594 missing risk clears confirmation");

  obstacle.collision_info.ttc_sec = 1.5;
  obstacle.collision_info.yaw_rate_ttc_sec = 1.5;
  AddProcessed(&frame, obstacle);
  step(RiskSeverity::NONE, "reappearing target starts from first hit");
  step(RiskSeverity::IMMINENT, "two consecutive IMMINENT hits upgrade");

  set_ttc(1.55);
  step(RiskSeverity::WARNING, "WARNING immediately clears IMMINENT streak");
  set_ttc(1.5);
  step(RiskSeverity::WARNING, "interrupted IMMINENT streak restarts at one");
  set_ttc(1.55);
  step(RiskSeverity::WARNING, "second WARNING interruption");
  set_ttc(1.5);
  step(RiskSeverity::WARNING, "nonconsecutive IMMINENT hits cannot accumulate");
  step(RiskSeverity::IMMINENT, "second consecutive hit confirms again");

  frame.mutable_world_model()->processed_prediction_obstacles[0].id = 1752;
  step(RiskSeverity::NONE, "different ID cannot inherit IMMINENT confirmation");
  step(RiskSeverity::IMMINENT, "new ID confirms on its second IMMINENT hit");
  task.Reset();
  step(RiskSeverity::NONE, "task reset clears both confirmation counters");
}

void TestConfirmationTimeDiscontinuityAndMissingTarget() {
  TargetRiskConfirmation tracker;
  for (double next_time : {2.1, 0.9}) {
    tracker.Reset();
    tracker.BeginFrame(1.0, 1.0);
    ExpectTrue(!tracker.Observe(1, 3), "first target hit");
    tracker.EndFrame();
    tracker.BeginFrame(1.1, 1.0);
    ExpectTrue(!tracker.Observe(1, 3), "second target hit");
    tracker.EndFrame();
    tracker.BeginFrame(next_time, 0.5);
    ExpectTrue(!tracker.Observe(1, 3), "gap/backward time resets hits");
    tracker.EndFrame();
  }
  tracker.BeginFrame(1.0, 1.0);
  tracker.EndFrame();
  tracker.BeginFrame(1.1, 1.0);
  ExpectTrue(!tracker.Observe(1, 3), "missing target resets hits");
  ExpectTrue(!tracker.Observe(1, 3),
             "duplicate ID in one execution counts once");
  tracker.EndFrame();

  tracker.Reset();
  tracker.BeginFrame(2.0, 1.0);
  ExpectTrue(!tracker.Observe(1, 2), "first of two required frames");
  ExpectTrue(!tracker.Observe(1, 2),
             "duplicate ID in one execution still counts once");
  tracker.EndFrame();
  tracker.BeginFrame(2.1, 1.0);
  ExpectTrue(tracker.Observe(1, 2), "second consecutive frame confirms");
  tracker.EndFrame();
}

void TestNearGapRequiresLateralRisk() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(10.0);
  auto obstacle = MakeRegressionVehicle(220, 2.5, 0.0, 25.0);
  obstacle.sl_coordinate.SL_l = 8.0;
  obstacle.y = 8.0;
  obstacle.region = {};
  obstacle.collision_info = {};
  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&task, &frame, 3), "far lateral near gap execute");
  ExpectTrue(!AlarmActive(frame),
             "near longitudinal gap alone cannot trigger front risk");
}

void TestZeroTtcUsesImminentThreshold() {
  for (double gap : {0.01, -0.01}) {
    FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
    Frame frame = MakeFrame(10.0);
    AddProcessed(&frame, MakeRegressionVehicle(230, gap, 0.0, 0.0));
    ExpectTrue(RunTimes(&task, &frame, 3), "front overlap execute");
    const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(
        evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
        "zero TTC meets the IMMINENT TTC threshold even with negative gap");
  }
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(10.0);
  AddProcessed(&frame, MakeRegressionVehicle(231, 0.4, 10.0, 0.0));
  ExpectTrue(RunTimes(&task, &frame, 3), "buffer-only contact execute");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(
      evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
      "buffered collision also uses the IMMINENT TTC threshold");
}

template <typename ConfigT>
void CheckImminentForwardLevelPredicates(const ConfigT& config) {
  const auto root = MakeConfig();
  const Frame frame = MakeFrame(10.0);
  auto params = classified_alarm::MakeTtcAndDecelProximityParams(
      config, 3.5, &root.lon_brake.safety_dist_speed_kph,
      &root.lon_brake.safety_dist_m, root.lon_brake.decel_gain);
  classified_alarm::ConfigureForwardGrade(root, &params);
  const auto grade = [&](const WorldModelObstacle& obstacle) {
    return classified_alarm::GradeTtcAndDecelProximity(
        obstacle, frame.ego_model().State(), 6.0, params);
  };
  const double imminent_ttc = config.imminent_ttc_sec;
  for (const auto& test : {
           std::make_pair(imminent_ttc > 1.0 ? imminent_ttc - 1.0 : 0.0,
                          RiskSeverity::IMMINENT),
           std::make_pair(imminent_ttc, RiskSeverity::IMMINENT),
           std::make_pair(imminent_ttc + 0.0001, RiskSeverity::WARNING)}) {
    ExpectTrue(grade(MakeRegressionVehicle(232, 10.0, 10.0, test.first)) ==
                   test.second,
               "imminent-only TTC thresholds");
  }
  for (const auto& test : {
           std::make_pair(1.4999, RiskSeverity::IMMINENT),
           std::make_pair(2.9999, RiskSeverity::IMMINENT),
           std::make_pair(3.0, RiskSeverity::WARNING)}) {
    auto obstacle = MakeRegressionVehicle(232, test.first, 10.0, 25.0);
    obstacle.collision_info = {};
    ExpectTrue(grade(obstacle) == test.second, "imminent-only gap thresholds");
  }
  for (double delta : {-0.0001, 0.0001}) {
    const double threshold = config.hard_brake_decel_mps2;
    auto obstacle = MakeRegressionVehicle(232, 10.0, 10.0, 3.0);
    obstacle.has_acceleration = true;
    // Required decel grows monotonically with lead braking; bisect the lead
    // acceleration that lands just above/below the threshold.
    const auto req_for = [&](double ax) {
      obstacle.ax = ax;
      double value = 0.0;
      classified_alarm::ComputeGradeReqDecel(
          obstacle, frame.ego_model().State(), 6.0, &value,
          params.safety_dist_speed_kph, params.safety_dist_m,
          params.decel_gain, params.response_time_sec);
      return value;
    };
    double low = -7.0;
    double high = -0.3;
    for (int i = 0; i < 60; ++i) {
      const double mid = 0.5 * (low + high);
      (req_for(mid) >= threshold + delta ? low : high) = mid;
    }
    const double req = req_for(low);
    const RiskSeverity expected = req >= config.hard_brake_decel_mps2
                                      ? RiskSeverity::IMMINENT
                                      : RiskSeverity::WARNING;
    ExpectTrue(grade(obstacle) == expected, "imminent-only required-decel");
    obstacle.collision_info = {};
    obstacle.ttc_sec = 25.0;
    ExpectTrue(grade(obstacle) == expected,
               "required-decel independent of collision TTC");
  }
  params.imminent_ttc_sec = -1.0;
  ExpectTrue(grade(MakeRegressionVehicle(232, -0.01, 10.0, 0.0)) ==
                 RiskSeverity::WARNING,
             "body overlap stays WARNING when IMMINENT TTC is disabled");
  params.imminent_ttc_sec = config.imminent_ttc_sec;
  params.imminent_safety_distance_ratio = 1.5;
  auto obstacle = MakeRegressionVehicle(232, 4.0, 10.0, 25.0);
  obstacle.collision_info = {};
  ExpectTrue(grade(obstacle) == RiskSeverity::IMMINENT,
             "changing the gap ratio also changes gap eligibility");
}

void TestForwardLevelsSharePredicates() {
  const auto config = MakeConfig();
  CheckImminentForwardLevelPredicates(
      config.classified_risk.front_vehicle_collision);
  CheckImminentForwardLevelPredicates(
      config.classified_risk.front_vru_collision);
  CheckImminentForwardLevelPredicates(config.platoon_safety);
  CheckImminentForwardLevelPredicates(
      config.classified_risk.wrong_way_vehicle);
}

void TestNonUrgentGapUsesOrdinaryConfirmation() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeRegressionVehicle(233, 1.0, 0.0, 25.0));
  ExpectTrue(RunTimes(&task, &frame, 1), "near-gap first hit execute");
  ExpectTrue(!AlarmActive(frame), "gap-only hit needs ordinary confirmation");
  ExpectTrue(RunTimes(&task, &frame, 2), "near-gap ordinary confirmation execute");
  ExpectTrue(AlarmActive(frame), "gap-only IMMINENT confirms after three hits");
}

void TestVruCollisionBeyondDistanceAndOncomingTtc() {
  auto config = MakeConfig();
  config.classified_risk.front_vru_collision.hard_brake_distance_m = 25.0;
  config.classified_risk.front_vru_collision.consecutive_frames = 2;
  FrontVruCollisionAlarmTask vru_task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeRegressionVehicle(240, 30.0, 0.0, 1.5);
  obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  obstacle.length = 0.5;
  obstacle.width = 0.5;
  obstacle.x = obstacle.sl_coordinate.SL_s = 36.25;
  AddProcessed(&frame, obstacle);
  GuardianOutput output;
  for (int hit = 1; hit <= 2; ++hit) {
    frame.set_sequence_num(hit);
    ExpectTrue(vru_task.Execute(&frame, &output), "far urgent VRU execute");
  }
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VRU);
  ExpectTrue(
      evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
      "25m gate cannot veto evaluated urgent VRU collision");

  for (double ttc : {1.3, 2.0, 2.9}) {
    FrontVehicleCollisionAlarmTask task(MakeInjector(config));
    Frame oncoming_frame = MakeFrame(10.0);
    auto oncoming = MakeRegressionVehicle(241, 38.0, -20.0, ttc);
    oncoming.heading = M_PI;
    // Outside corridor/crossing so the hit would be overlap_coll_ttc only.
    oncoming.region = {};
    AddProcessed(&oncoming_frame, oncoming);
    ExpectTrue(RunTimes(&task, &oncoming_frame, 3),
               "oncoming collision execute");
    const auto* oncoming_evidence =
        FindClassified(oncoming_frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(
        oncoming_evidence == nullptr,
        "oncoming |hd|≥150° overlap_hit deferred to WrongWayVehicleAlarmTask");
  }
}

void TestOncomingMotionRoutesToWarningOnlyWrongWay() {
  auto config = MakeConfig();
  config.classified_risk.wrong_way_vehicle.enabled = true;
  config.classified_risk.wrong_way_vehicle.upgrade_enabled = false;
  config.classified_risk.wrong_way_vehicle.consecutive_frames = 1;
  // Frame 495: body heading is 148.1 degrees while the selected motion
  // direction is 151.8 degrees. Every FCW entry must defer to WrongWay.
  for (int region = 0; region < 4; ++region) {
    auto injector = MakeInjector(config);
    FrontVehicleCollisionAlarmTask front(injector);
    WrongWayVehicleAlarmTask wrong_way(injector);
    Frame frame = MakeFrame(3.286675);
    auto obstacle = MakeVehicle(29483);
    obstacle.x = 28.035913;
    obstacle.y = 8.388025;
    obstacle.heading = -2.585601;
    obstacle.vx = -5.442283;
    obstacle.vy = -2.916987;
    obstacle.vel_x_rel = obstacle.vx - frame.ego_model().state.speed_mps;
    obstacle.length = 12.814059;
    obstacle.width = 2.706225;
    obstacle.sl_coordinate.SL_s = 28.161253;
    obstacle.sl_coordinate.SL_l = 8.158804;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.6, 6.272339);
    if (region == 0) {
      obstacle.region.left_crossing_area = true;
    } else if (region == 1) {
      obstacle.region.front_driving_area = true;
    } else if (region == 3) {
      obstacle.sl_coordinate.SL_s = 7.0;
      obstacle.sl_coordinate.SL_l = 0.0;
    }
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&front, &frame, 3), "oncoming motion FCW execute");
    ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr &&
                   !AlarmActive(frame),
               "oncoming motion cannot bypass WrongWay through another FCW gate");
    GuardianOutput output;
    ExpectTrue(wrong_way.Execute(&frame, &output), "oncoming motion WrongWay execute");
    const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "oncoming motion obeys the disabled WrongWay upgrade switch");
    ExpectTrue(frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
               "oncoming motion still emits WrongWay HMI");
  }
}

void TestStoppedOppositeHeadingVehicleRemainsFrontRisk() {
  auto config = MakeConfig();
  config.classified_risk.wrong_way_vehicle.upgrade_enabled = false;
  FrontVehicleCollisionAlarmTask front(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(29484);
  obstacle.heading = M_PI;
  obstacle.x = obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.region.front_driving_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&front, &frame, 3), "stopped opposite-heading FCW execute");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) != nullptr,
             "a stationary vehicle facing ego still retains front collision risk");
}

void TestRearChoosesWorstCollisionTarget() {
  for (bool reverse : {false, true}) {
    RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
    Frame frame = MakeFrame(5.0);
    frame.mutable_primary_driver_model()->planning.turn_signal = 1;
    auto warning = MakeRegressionVehicle(260, 30.0, 10.0, 3.0);
    warning.region = {};
    warning.region.ego_rear_area = true;
    warning.x = warning.sl_coordinate.SL_s = -10.0;
    warning.y = warning.sl_coordinate.SL_l = 3.0;
    warning.vel_x_rel = 5.0;
    SetBodyCollision(&warning, CollisionContactRegion::REAR_LEFT, 3.0);
    auto critical = warning;
    critical.id = 261;
    critical.collision_info.ttc_sec = 1.0;
    AddProcessed(&frame, reverse ? critical : warning);
    AddProcessed(&frame, reverse ? warning : critical);
    GuardianOutput output;
    for (int n = 0; n < 3; ++n) {
      ExpectTrue(task.Execute(&frame, &output), "rear worst target execute");
    }
    const auto* evidence = FindClassified(frame, RiskType::REAR_FAST_APPROACH);
    const auto* details =
        evidence == nullptr
            ? nullptr
            : std::get_if<ObstacleCollisionDetails>(&evidence->details);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::WARNING &&
                   details != nullptr && details->obstacle_id == 261,
               "rear closest collision wins while remaining WARNING");
  }
}

void FillLShapedPath(Frame* frame) {
  auto* traj = &frame->mutable_ego_model()->ego_predicted_trajectory;
  traj->path_valid = true;
  traj->path_points.clear();
  auto Add = [&](double x, double y, double theta, double s) {
    EgoPredictedPathPoint point;
    point.x = x;
    point.y = y;
    point.theta = theta;
    point.s = s;
    traj->path_points.push_back(point);
  };
  Add(0.0, 0.0, 0.0, 0.0);
  Add(10.0, 0.0, 0.0, 10.0);
  Add(10.0, 20.0, M_PI_2, 30.0);
}

void TestLeadBoundSwitchControlsAllForwardEntries() {
  struct EntryCase {
    const char* name;
    bool corridor;
    bool crossing;
    bool collision;
    bool required_decel;
  };
  const EntryCase entries[] = {
      {"corridor", true, false, true, false},
      {"crossing", false, true, true, false},
      {"front overlap", false, false, true, false},
      {"required deceleration", true, false, false, true},
      {"no risk", true, false, false, false},
  };
  for (const auto type : {WorldModelObstacle::ObstacleType::VEHICLE,
                          WorldModelObstacle::ObstacleType::PEDESTRIAN,
                          WorldModelObstacle::ObstacleType::BICYCLE}) {
    for (const bool clamp_to_lead : {true, false}) {
      for (const bool with_lead : {true, false}) {
        for (const auto& entry : entries) {
          auto config = MakeConfig();
          config.ego_region_map.front_driving_clamp_to_lead = clamp_to_lead;
          config.classified_risk.front_vru_collision.consecutive_frames = 3;
          auto injector = MakeInjector(config);
          FrontVehicleCollisionAlarmTask vehicle_task(injector);
          FrontVruCollisionAlarmTask vru_task(injector);
          // Current lead rear is s=10; at collision TTC=1 it is s=15.
          // Both the target near face (s=20) and collision (s=25) are past it.
          auto frame =
              with_lead ? MakeFrameWithLead(12.0, 4.0, 5.0) : MakeFrame();
          auto obstacle = MakeVehicle(61);
          obstacle.type = type;
          obstacle.x = 20.0;
          obstacle.sl_coordinate.SL_s = 20.0;
          obstacle.region.front_driving_area = entry.corridor;
          obstacle.region.right_crossing_area = entry.crossing;
          obstacle.heading = entry.crossing ? M_PI_2 : 0.0;
          obstacle.vx = entry.required_decel ? 5.0 : 20.0;
          obstacle.vel_x_rel = entry.required_decel ? -15.0 : 0.0;
          if (entry.collision) {
            SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0,
                             25.0);
          }
          AddProcessed(&frame, obstacle);
          const bool is_vehicle =
              type == WorldModelObstacle::ObstacleType::VEHICLE;
          const auto risk_type =
              is_vehicle ? RiskType::FRONT_VEHICLE : RiskType::FRONT_VRU;
          const std::string label = std::string(entry.name) + " type=" +
                                    std::to_string(static_cast<int>(type)) +
                                    " clamp=" + std::to_string(clamp_to_lead) +
                                    " lead=" + std::to_string(with_lead);
          GuardianOutput output;
          for (int hit = 1; hit <= 3; ++hit) {
            frame.set_sequence_num(hit);
            frame.mutable_safety_codriver_model()->risk_ledger.Clear();
            ExpectTrue(is_vehicle ? vehicle_task.Execute(&frame, &output)
                                  : vru_task.Execute(&frame, &output),
                       label + " executes");
            const bool expected = hit == 3 &&
                                  (entry.collision || entry.required_decel) &&
                                  (!clamp_to_lead || !with_lead);
            const bool active =
                is_vehicle ? AlarmActive(frame)
                           : frame.safety_codriver_model()
                                 .alarms.front_vru_collision_warn.active;
            ExpectTrue(active == expected, label + " respects gate and latch");
            ExpectTrue(
                (FindClassified(frame, risk_type) != nullptr) == expected,
                label + " writes only confirmed risk");
          }
        }
      }
    }
  }
}

void TestPastLeadDecelThresholdSelection() {
  auto frame = MakeFrameWithLead(12.0, 4.0);
  auto obstacle = MakeVehicle(63);
  obstacle.front_gap.evaluated = true;
  obstacle.front_gap.valid = true;
  obstacle.front_gap.near_s = 25.0;
  auto config = MakeConfig().ego_region_map;
  config.front_driving_clamp_to_lead = false;
  classified_alarm::TtcAndDecelProximityParams params;
  const auto threshold = [&]() {
    return classified_alarm::WithPastLeadDecelThreshold(
               params, obstacle, frame.ego_model().State(),
               frame.input_snapshot(), {}, config)
        .hard_brake_decel_mps2;
  };
  ExpectTrue(threshold() == 4.0, "evaluated near face beyond lead uses four");
  config.front_driving_past_lead_decel_mps2 = 4.5;
  ExpectTrue(threshold() == 4.5, "configured threshold is used per target");
  params.hard_brake_decel_mps2 = 5.0;
  ExpectTrue(threshold() == 5.0,
             "past-lead threshold cannot lower normal threshold");
  params.hard_brake_decel_mps2 = 3.0;
  obstacle.front_gap.valid = false;
  ExpectTrue(threshold() == 3.0,
             "invalid near face is not proof of past-lead position");
  obstacle.front_gap.valid = true;
  obstacle.front_gap.near_s = 1.0e9;
  ExpectTrue(threshold() == 3.0, "unset near face does not raise threshold");
  obstacle.front_gap.near_s = std::nan("");
  ExpectTrue(threshold() == 3.0,
             "non-finite near face does not raise threshold");
  obstacle.front_gap.near_s = 10.0;
  ExpectTrue(threshold() == 3.0,
             "near face at lead rear keeps normal threshold");
  obstacle.front_gap.near_s = 9.0;
  config.front_driving_lead_bound_margin_m = 2.0;
  ExpectTrue(threshold() == 4.5,
             "comparison honors existing lead bound margin");
  config.front_driving_clamp_to_lead = true;
  ExpectTrue(threshold() == 3.0, "true bypasses past-lead threshold entirely");

  // On an L-shaped path, lead rear path-s is 18, not heading projection x=10.
  // The current near face must be compared in path-s, like the old lead gates.
  InputSnapshot input;
  AddLead(&input, 99990, 10.0, 12.0, 8.0);
  input.lead_vehicles_snapshot.mutable_lead_vehicles(0)
      ->mutable_position()
      ->set_theta(M_PI_2);
  const auto ego_state = frame.ego_model().State();
  frame.Init(1, 1.0, input);
  frame.mutable_ego_model()->has_state = true;
  frame.mutable_ego_model()->state = ego_state;
  FillLShapedPath(&frame);
  config.front_driving_clamp_to_lead = false;
  config.front_driving_lead_bound_margin_m = 0.0;
  const auto path =
      frame.ego_model().PredictedTrajectory().PathPointsAsTrajectory();
  for (const double near_s : {17.0, 19.0}) {
    obstacle.front_gap.near_s = near_s;
    const auto selected = classified_alarm::WithPastLeadDecelThreshold(
        params, obstacle, frame.ego_model().State(), input, path, config);
    ExpectTrue(
        selected.hard_brake_decel_mps2 == (near_s < 18.0 ? 3.0 : 4.5),
        "curved path threshold uses path-s rather than heading projection");
  }
}

void TestPastLeadDecelUpgradePreservesOtherBranches() {
  enum class LeadCase {
    BEFORE,
    AT_NEAR_FACE,
    AFTER,
    MISSING,
    OFF_PATH,
    INVALID
  };
  struct Case {
    const char* name;
    bool clamp;
    LeadCase lead;
    double req_decel;
    double collision_ttc;
    bool inside_ds;
    bool designated_lead;
    bool yaw_only;
    RiskSeverity expected;
  };
  const Case cases[] = {
      {"past lead retains warning", false, LeadCase::BEFORE, 3.5, -1.0, false,
       false, false, RiskSeverity::WARNING},
      {"past lead collision retains warning", false, LeadCase::BEFORE, 3.5, 2.8,
       false, false, false, RiskSeverity::WARNING},
      {"just below four", false, LeadCase::BEFORE, 3.9999, -1.0, false, false,
       false, RiskSeverity::WARNING},
      {"exactly four", false, LeadCase::BEFORE, 4.0, -1.0, false, false, false,
       RiskSeverity::IMMINENT},
      {"above four", false, LeadCase::BEFORE, 4.2, -1.0, false, false, false,
       RiskSeverity::IMMINENT},
      {"TTC independently upgrades below three", false, LeadCase::BEFORE, 2.5,
       2.5, false, false, false, RiskSeverity::IMMINENT},
      {"TTC just above original threshold", false, LeadCase::BEFORE, 2.5,
       2.5001, false, false, false, RiskSeverity::WARNING},
      {"untrusted yaw TTC stays warning", false, LeadCase::BEFORE, 2.5, 2.5,
       false, false, true, RiskSeverity::WARNING},
      {"safety distance independently upgrades", false, LeadCase::BEFORE, 1.0,
       -1.0, true, false, false, RiskSeverity::IMMINENT},
      {"true preserves old decel grading", true, LeadCase::BEFORE, 3.5, 2.8,
       false, false, false, RiskSeverity::IMMINENT},
      {"true preserves old lead gate", true, LeadCase::BEFORE, 3.5, -1.0, false,
       false, false, RiskSeverity::NONE},
      {"target at boundary keeps old threshold", false, LeadCase::AT_NEAR_FACE,
       3.5, -1.0, false, false, false, RiskSeverity::IMMINENT},
      {"target before lead keeps old threshold", false, LeadCase::AFTER, 3.5,
       -1.0, false, false, false, RiskSeverity::IMMINENT},
      {"no lead keeps old threshold", false, LeadCase::MISSING, 3.5, -1.0,
       false, false, false, RiskSeverity::IMMINENT},
      {"off path lead keeps old threshold", false, LeadCase::OFF_PATH, 3.5,
       -1.0, false, false, false, RiskSeverity::IMMINENT},
      {"invalid lead keeps old threshold", false, LeadCase::INVALID, 3.5, -1.0,
       false, false, false, RiskSeverity::IMMINENT},
      {"lead itself keeps old threshold", false, LeadCase::BEFORE, 3.5, -1.0,
       false, true, false, RiskSeverity::IMMINENT},
  };
  for (const auto type : {WorldModelObstacle::ObstacleType::VEHICLE,
                          WorldModelObstacle::ObstacleType::PEDESTRIAN,
                          WorldModelObstacle::ObstacleType::BICYCLE}) {
    for (const auto& test : cases) {
      if (test.designated_lead &&
          type != WorldModelObstacle::ObstacleType::VEHICLE) {
        continue;
      }
      auto config = MakeConfig();
      config.ego_region_map.front_driving_clamp_to_lead = test.clamp;
      // With v_close=10, response=0 and d_s=3, req=50/(gap-3).
      // All targets are beyond the default lead rear s=10.
      config.lon_brake.response_time_sec = 0.0;
      config.lon_brake.safety_dist_m.assign(
          config.lon_brake.safety_dist_speed_kph.size(), 3.0);
      config.risk.imminent_safety_distance_ratio = test.inside_ds ? 100.0 : 1.0;
      config.prediction_obstacle_collision.yaw_rate_upgrade_horizon_sec = 1.0;
      auto& vehicle = config.classified_risk.front_vehicle_collision;
      vehicle.ttc_sec = 3.5;
      vehicle.imminent_ttc_sec = 2.5;
      auto& vru = config.classified_risk.front_vru_collision;
      vru.hard_brake_decel_mps2 = 3.0;
      vru.ttc_sec = 3.5;
      vru.imminent_ttc_sec = 2.5;
      vru.consecutive_frames = 3;
      auto injector = MakeInjector(config);
      FrontVehicleCollisionAlarmTask vehicle_task(injector);
      FrontVruCollisionAlarmTask vru_task(injector);
      auto obstacle = MakeVehicle(62);
      obstacle.type = type;
      obstacle.is_platoon_lead = test.designated_lead;
      // The lead has the existing d_s reduction; compensate only in this
      // fixture.
      const double d_s = test.designated_lead ? 2.5 : 3.0;
      const double near_s = 6.0 + d_s + 50.0 / test.req_decel;
      obstacle.x = near_s;
      obstacle.sl_coordinate.SL_s = near_s;
      obstacle.region.front_driving_area = true;
      obstacle.vx = 10.0;
      obstacle.vel_x_rel = -10.0;
      if (test.collision_ttc >= 0.0) {
        // Keep the collision inside the lead bound to isolate legacy grading
        // when clamp=true. The current target remains beyond the lead.
        SetBodyCollision(&obstacle, CollisionContactRegion::FRONT,
                         test.collision_ttc, 8.0);
        if (test.yaw_only) {
          obstacle.collision_info.yaw_rate_ttc_sec = test.collision_ttc;
        }
      }
      InputSnapshot input;
      if (test.lead != LeadCase::MISSING) {
        double lead_x = 12.0;
        if (test.lead == LeadCase::AT_NEAR_FACE) lead_x = near_s + 2.0;
        if (test.lead == LeadCase::AFTER) lead_x = near_s + 12.0;
        AddLead(&input, 99990, lead_x,
                test.lead == LeadCase::OFF_PATH ? 20.0 : 0.0,
                test.lead == LeadCase::INVALID ? 0.0 : 4.0, 0.0);
      }
      Frame frame;
      frame.Init(1, 1.0, input);
      frame.mutable_ego_model()->has_state = true;
      auto& ego = frame.mutable_ego_model()->state;
      ego.valid = true;
      ego.speed_mps = 20.0;
      ego.loc_x = ego.loc_y = ego.loc_heading = 0.0;
      double actual_req = 0.0;
      ExpectTrue(classified_alarm::ComputeGradeReqDecel(
                     obstacle, ego, 6.0, &actual_req,
                     &config.lon_brake.safety_dist_speed_kph,
                     &config.lon_brake.safety_dist_m, 1.0, 0.0) &&
                     std::abs(actual_req - test.req_decel) < 1.0e-9,
                 std::string(test.name) + " fixture required deceleration");
      AddProcessed(&frame, obstacle);
      const bool is_vehicle = type == WorldModelObstacle::ObstacleType::VEHICLE;
      const auto risk_type =
          is_vehicle ? RiskType::FRONT_VEHICLE : RiskType::FRONT_VRU;
      const std::string label = std::string(test.name) + " type=" +
                                std::to_string(static_cast<int>(type));
      GuardianOutput output;
      for (int hit = 1; hit <= 3; ++hit) {
        frame.set_sequence_num(hit);
        frame.mutable_safety_codriver_model()->risk_ledger.Clear();
        ExpectTrue(is_vehicle ? vehicle_task.Execute(&frame, &output)
                              : vru_task.Execute(&frame, &output),
                   label + " executes");
        const auto* evidence = FindClassified(frame, risk_type);
        if (hit < 3 || test.expected == RiskSeverity::NONE) {
          ExpectTrue(evidence == nullptr,
                     label + " keeps original confirmation/gate");
        } else {
          ExpectTrue(evidence != nullptr && evidence->severity == test.expected,
                     label + " grades after original confirmation");
        }
      }
    }
  }
}

void TestCurvePathLeadGateUsesPathSNotHeading() {
  // L-shaped path: +x then +y. Lead sits on the vertical leg. Collision is
  // before the lead along path_s, but its XY projects past the lead rear on
  // ego heading — the old heading gate would false-reject.
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  InputSnapshot input;
  AddLead(&input, 99990, /*center_x=*/10.0, /*center_y=*/12.0,
          /*length=*/8.0);
  input.lead_vehicles_snapshot.mutable_lead_vehicles(0)
      ->mutable_position()
      ->set_theta(M_PI_2);
  Frame frame;
  frame.Init(1, 1.0, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 20.0;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  FillLShapedPath(&frame);

  auto obstacle = MakeVehicle(60);
  obstacle.region.front_driving_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 14.0);
  obstacle.collision_info.collision_x = 10.0;
  obstacle.collision_info.collision_y = 4.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "curve path-s lead execute");
  ExpectTrue(AlarmActive(frame),
             "path_s before lead entry must fire even if XY past heading rear");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(front_vehicle_collision_alarm_task_unit_test, TestLeadBoundSwitchControlsAllForwardEntries) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLeadBoundSwitchControlsAllForwardEntries();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestPastLeadDecelThresholdSelection) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPastLeadDecelThresholdSelection();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestPastLeadDecelUpgradePreservesOtherBranches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPastLeadDecelUpgradePreservesOtherBranches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestFrame479RequiredDecelWithoutCollision) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrame479RequiredDecelWithoutCollision();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingRequiredDecelWithoutCollision) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingRequiredDecelWithoutCollision();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingRequiredDecelNeedsWarningTtc) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingRequiredDecelNeedsWarningTtc();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingRequiredDecelPredictedLateralOverlap) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingRequiredDecelPredictedLateralOverlap();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestFrame481RequiredDecelWithLead) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrame481RequiredDecelWithLead();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestTwoHitEvidenceActsImmediately) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTwoHitEvidenceActsImmediately();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestForwardLevelsSharePredicates) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestForwardLevelsSharePredicates();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestNonUrgentGapUsesOrdinaryConfirmation) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNonUrgentGapUsesOrdinaryConfirmation();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestEscalationChoosesQualifiedWorstTarget) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEscalationChoosesQualifiedWorstTarget();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestEscalationPerTargetConfirmation) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEscalationPerTargetConfirmation();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestYawRateImminentNeedsTwoConsecutiveFrames) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawRateImminentNeedsTwoConsecutiveFrames();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestConfirmationTimeDiscontinuityAndMissingTarget) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestConfirmationTimeDiscontinuityAndMissingTarget();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestNearGapRequiresLateralRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNearGapRequiresLateralRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestZeroTtcUsesImminentThreshold) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestZeroTtcUsesImminentThreshold();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestVruCollisionBeyondDistanceAndOncomingTtc) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruCollisionBeyondDistanceAndOncomingTtc();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestOncomingMotionRoutesToWarningOnlyWrongWay) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingMotionRoutesToWarningOnlyWrongWay();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestStoppedOppositeHeadingVehicleRemainsFrontRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStoppedOppositeHeadingVehicleRemainsFrontRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestRearChoosesWorstCollisionTarget) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearChoosesWorstCollisionTarget();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestDrivingTtcLatchesAfterThreeFrames) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDrivingTtcLatchesAfterThreeFrames();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestSkipsWhenEgoSpeedNotAboveMin) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSkipsWhenEgoSpeedNotAboveMin();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingSoftTtcDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingSoftTtcDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingCollisionTtcLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingCollisionTtcLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCollisionTtcJustAboveImminentStaysWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCollisionTtcJustAboveImminentStaysWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestTtcAndDecelRaisesImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTtcAndDecelRaisesImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestNonPrimaryDebugObstacleFrontCappedToWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNonPrimaryDebugObstacleFrontCappedToWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestNonPrimaryDebugObstacleKeepsFrontGradeWhenAllowed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNonPrimaryDebugObstacleKeepsFrontGradeWhenAllowed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestOccOnlyFusionFrontCappedToWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccOnlyFusionFrontCappedToWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestOccOnlyFusionKeepsFrontGradeWhenAllowed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccOnlyFusionKeepsFrontGradeWhenAllowed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestHardBrakeNeedsProximityGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHardBrakeNeedsProximityGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestHardBrakeWithDistanceGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHardBrakeWithDistanceGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestHardBrakeNeedsClosing) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHardBrakeNeedsClosing();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingIgnoresHardBrake) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingIgnoresHardBrake();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestNonVehicleIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNonVehicleIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestMissedFrameResetsCount) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMissedFrameResetsCount();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCollisionTtcPreferredOverGapTtc) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCollisionTtcPreferredOverGapTtc();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestFrontCollisionWithoutRegion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontCollisionWithoutRegion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestRearOriginFrontContactDoesNotPullIntoCorridor) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearOriginFrontContactDoesNotPullIntoCorridor();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestSideOriginFrontContactDoesNotPullIntoCorridor) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideOriginFrontContactDoesNotPullIntoCorridor();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingOriginFrontContactWithOverlapTtcFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingOriginFrontContactWithOverlapTtcFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestSideOriginStillFiresWhenAlreadyInCorridor) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideOriginStillFiresWhenAlreadyInCorridor();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestFrontContactStillFiresWhenAlreadyInCorridor) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontContactStillFiresWhenAlreadyInCorridor();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestRearCollisionDoesNotTriggerFront) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearCollisionDoesNotTriggerFront();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestLateralCollisionDoesNotTriggerFront) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLateralCollisionDoesNotTriggerFront();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestLateralCollisionInCrossingAreaStillFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLateralCollisionInCrossingAreaStillFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestParallelHeadingInCrossingAreaDoesNotFire) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestParallelHeadingInCrossingAreaDoesNotFire();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingCollisionPastLeadAtTtcDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingCollisionPastLeadAtTtcDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingCollisionWithinLeadStillFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingCollisionWithinLeadStillFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCorridorCollisionPastLeadDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCorridorCollisionPastLeadDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCorridorCollisionWithinLeadStillFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCorridorCollisionWithinLeadStillFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCorridorGapInsideSafetyDistFiresWithLead) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCorridorGapInsideSafetyDistFiresWithLead();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestAlreadyOverlappingFrontCollision) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAlreadyOverlappingFrontCollision();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestMovingCorridorWithoutCollisionTtcDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMovingCorridorWithoutCollisionTtcDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestStaticCorridorSoftTtcDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStaticCorridorSoftTtcDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestMovingHardBrakeWithoutInterceptDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMovingHardBrakeWithoutInterceptDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCorridorFixedNearGapWithoutOverlapDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCorridorFixedNearGapWithoutOverlapDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCorridorCloseLongitudinalLatchesImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCorridorCloseLongitudinalLatchesImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestFastOpeningGapBetweenMinAndDsDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFastOpeningGapBetweenMinAndDsDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestFastOpeningGapBelowMinStillCorridorDs) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFastOpeningGapBelowMinStillCorridorDs();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestOpeningBelowSpeedThresholdStillUsesDs) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOpeningBelowSpeedThresholdStillUsesDs();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestBumperGapAtSafetyDistDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBumperGapAtSafetyDistDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCrossingGapWithoutCollisionDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingGapWithoutCollisionDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestBumperGapInsideSafetyDistWithoutCorridorDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBumperGapInsideSafetyDistWithoutCorridorDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCurvePathLeadGateUsesPathSNotHeading) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCurvePathLeadGateUsesPathSNotHeading();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestCurrentLateralOverlapUsesCollisionBuffers) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCurrentLateralOverlapUsesCollisionBuffers();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestSideTargetGapAndDecelUpgradeWaitTtc) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideTargetGapAndDecelUpgradeWaitTtc();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vehicle_collision_alarm_task_unit_test, TestYawRateTrajectoryCollisionUpgradesOnlyWithinHorizon) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawRateTrajectoryCollisionUpgradesOnlyWithinHorizon();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

