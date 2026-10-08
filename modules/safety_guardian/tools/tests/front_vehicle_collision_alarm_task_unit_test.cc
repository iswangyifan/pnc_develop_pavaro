/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"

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
  alarm->warning_longitudinal_distance_m = 2.0;
  alarm->hard_brake_decel_mps2 = 3.0;
  alarm->critical_decel_mps2 = 5.0;
  alarm->hard_brake_distance_m = 40.0;
  alarm->consecutive_frames = 3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.ego_geometry.ego_half_width_m = 1.3;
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
                 evidence->severity == RiskSeverity::WARNING,
             "collision ttc=2.5s without required decel stays WARNING");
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
  obstacle.region.left_crossing_area = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 5.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0, 15.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing coll ttc execute");
  ExpectTrue(AlarmActive(frame), "FRONT contact in crossing area should latch");
  const auto* evidence =
      FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "collision ttc=1.0s without required decel stays WARNING");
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
                 evidence->severity == RiskSeverity::CRITICAL &&
                 evidence->suggested_action.lon_not_action ==
                     LonNotAction::NONE &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NONE,
             "ttc below warning and required decel >= 5 grades CRITICAL");
  const auto* collision =
      evidence == nullptr
          ? nullptr
          : std::get_if<ObstacleCollisionDetails>(&evidence->details);
  ExpectTrue(collision != nullptr && collision->d_rss_m > 0.0 &&
                 collision->d_rss_m < 1.0e8,
             "FRONT collision fills finite d_rss_m");
}

void TestNonPrimaryDebugObstacleCapsFrontImminent() {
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
               "is_debug_obstacle 0/2 cannot enter front IMMINENT");
  }
}

void TestOccOnlyFusionCapsFrontImminent() {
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
             "fusion_state==8 cannot enter front IMMINENT even if debug==1");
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
  ExpectTrue(!AlarmActive(frame),
             "static hard brake must not latch without collision TTC or gap");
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
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0);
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
  ExpectTrue(!AlarmActive(frame),
             "FRONT contact without front_driving_area must not enter corridor");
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
  obstacle.region.right_front_cut_in_area = true;
  obstacle.region.front_blind_area = true;
  obstacle.region.front_driving_area = false;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_RIGHT, 2.2, 30.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side-origin FRONT_RIGHT execute");
  ExpectTrue(!AlarmActive(frame),
             "adjacent-lane graze must not enter FCW via future FRONT_* contact");
}

void TestCutInOriginFrontContactRequiresDrivingArea() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(35);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.region.right_front_cut_in_area = true;
  obstacle.region.front_driving_area = false;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_RIGHT, 2.2, 30.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in FRONT_RIGHT execute");
  ExpectTrue(!AlarmActive(frame),
             "FRONT_* contact outside front_driving_area must not enter FCW");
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
  obstacle.ttc_sec = 2.0;
  obstacle.region.left_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing lateral execute");
  ExpectTrue(!AlarmActive(frame),
             "LEFT contact in crossing area must not enter crossing FCW");
}

void TestCrossingCollisionPastLeadAtTtcDoesNotAlarm() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear now at x=2; speed=10, ttc=1 → rear at ttc at x=12.
  // Collision at x=14 is past the TTC rear.
  Frame frame =
      MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0,
                        /*lead_speed_mps=*/10.0);
  auto obstacle = MakeVehicle(40);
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

void TestCorridorGapWithoutInterceptFailsWhenLeadPresent() {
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
  ExpectTrue(!AlarmActive(frame),
             "corridor gap with a lead but no intercept must fail closed");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VEHICLE) == nullptr,
             "corridor gap with a lead but no intercept must not write ledger");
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
  obstacle.vel_x_rel = -18.0;
  obstacle.vx = -13.0;
  obstacle.vy = 2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "moving corridor no coll ttc execute");
  ExpectTrue(!AlarmActive(frame),
             "moving corridor without body-overlap TTC must not alarm");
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

void TestCorridorCloseLongitudinalLatches() {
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
             "corridor bumper gap < 2 m should latch WARNING");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "close longitudinal without collision TTC stays WARNING");
}

void TestCorridorCloseLongitudinalAtThresholdDoesNotLatch() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(51);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 8.0;  // bumper gap 2.0 m == threshold
  obstacle.sl_coordinate.SL_l = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "corridor gap==2 execute");
  ExpectTrue(!AlarmActive(frame),
             "corridor bumper gap == 2 m must not latch");
}

void TestCrossingCloseLongitudinalDoesNotLatch() {
  FrontVehicleCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(52);
  obstacle.region.left_crossing_area = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 7.5;
  obstacle.sl_coordinate.SL_l = 4.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing near execute");
  ExpectTrue(!AlarmActive(frame),
             "crossing must not use corridor close-longitudinal WARNING");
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

int main() {
  deepway::safety_guardian::TestDrivingTtcLatchesAfterThreeFrames();
  deepway::safety_guardian::TestSkipsWhenEgoSpeedNotAboveMin();
  deepway::safety_guardian::TestCrossingSoftTtcDoesNotAlarm();
  deepway::safety_guardian::TestCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm();
  deepway::safety_guardian::TestCrossingCollisionTtcLatches();
  deepway::safety_guardian::TestTtcAndDecelRaisesImminent();
  deepway::safety_guardian::TestNonPrimaryDebugObstacleCapsFrontImminent();
  deepway::safety_guardian::TestOccOnlyFusionCapsFrontImminent();
  deepway::safety_guardian::TestHardBrakeNeedsProximityGate();
  deepway::safety_guardian::TestHardBrakeWithDistanceGate();
  deepway::safety_guardian::TestHardBrakeNeedsClosing();
  deepway::safety_guardian::TestCrossingIgnoresHardBrake();
  deepway::safety_guardian::TestNonVehicleIgnored();
  deepway::safety_guardian::TestMissedFrameResetsCount();
  deepway::safety_guardian::TestCollisionTtcPreferredOverGapTtc();
  deepway::safety_guardian::TestFrontCollisionWithoutRegion();
  deepway::safety_guardian::TestRearOriginFrontContactDoesNotPullIntoCorridor();
  deepway::safety_guardian::TestSideOriginFrontContactDoesNotPullIntoCorridor();
  deepway::safety_guardian::TestCutInOriginFrontContactRequiresDrivingArea();
  deepway::safety_guardian::TestSideOriginStillFiresWhenAlreadyInCorridor();
  deepway::safety_guardian::TestFrontContactStillFiresWhenAlreadyInCorridor();
  deepway::safety_guardian::TestRearCollisionDoesNotTriggerFront();
  deepway::safety_guardian::TestLateralCollisionDoesNotTriggerFront();
  deepway::safety_guardian::TestLateralCollisionInCrossingAreaStillFires();
  deepway::safety_guardian::TestCrossingCollisionPastLeadAtTtcDoesNotAlarm();
  deepway::safety_guardian::TestCrossingCollisionWithinLeadStillFires();
  deepway::safety_guardian::
      TestCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires();
  deepway::safety_guardian::
      TestCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm();
  deepway::safety_guardian::TestCorridorCollisionPastLeadDoesNotAlarm();
  deepway::safety_guardian::TestCorridorCollisionWithinLeadStillFires();
  deepway::safety_guardian::TestCorridorGapWithoutInterceptFailsWhenLeadPresent();
  deepway::safety_guardian::TestAlreadyOverlappingFrontCollision();
  deepway::safety_guardian::TestMovingCorridorWithoutCollisionTtcDoesNotAlarm();
  deepway::safety_guardian::TestStaticCorridorSoftTtcDoesNotLatch();
  deepway::safety_guardian::TestMovingHardBrakeWithoutInterceptDoesNotAlarm();
  deepway::safety_guardian::TestCorridorCloseLongitudinalLatches();
  deepway::safety_guardian::TestCorridorCloseLongitudinalAtThresholdDoesNotLatch();
  deepway::safety_guardian::TestCrossingCloseLongitudinalDoesNotLatch();
  deepway::safety_guardian::TestCurvePathLeadGateUsesPathSNotHeading();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "front vehicle collision alarm tests passed." << std::endl;
  return 0;
}
