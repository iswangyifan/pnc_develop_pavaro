/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/config/safety_guardian_config_loader.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/front_vru_collision_alarm_task.h"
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
  auto* alarm = &config.classified_risk.front_vru_collision;
  alarm->enabled = true;
  alarm->ttc_sec = 4.0;
  alarm->hard_brake_decel_mps2 = 3.0;
  alarm->imminent_ttc_sec = 2.0;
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

WorldModelObstacle MakeVru(uint32_t id,
                           WorldModelObstacle::ObstacleType type) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = type;
  obstacle.heading = 0.0;
  obstacle.ttc_sec = 25.0;
  obstacle.thw_sec = 25.0;
  return obstacle;
}

void AddProcessed(Frame* frame, WorldModelObstacle obstacle) {
  if (obstacle.is_debug_obstacle == 0) {
    obstacle.is_debug_obstacle = 1;
  }
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

void SetBodyCollision(WorldModelObstacle* obstacle,
                      CollisionContactRegion region, double ttc_sec) {
  obstacle->collision_info.evaluated = true;
  obstacle->collision_info.has_collision = true;
  obstacle->collision_info.contact_region = region;
  obstacle->collision_info.ttc_sec = ttc_sec;
  obstacle->collision_info.path_s = 6.0;
  obstacle->collision_info.contact_body = "TRACTOR";
}

bool AlarmActive(const Frame& frame) {
  return frame.safety_codriver_model()
      .alarms.front_vru_collision_warn.active;
}

bool RunTimes(FrontVruCollisionAlarmTask* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
}

void TestPedestrianTtcLatchesAfterThreeFrames() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle =
      MakeVru(21, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 0.4;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 3.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "pedestrian ttc execute 2");
  ExpectTrue(!AlarmActive(frame), "pedestrian ttc should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VRU) == nullptr,
             "pedestrian ttc should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "pedestrian ttc execute 3");
  ExpectTrue(AlarmActive(frame), "pedestrian ttc should latch on frame 3");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VRU) != nullptr,
             "pedestrian ttc should write classified evidence");
}

void TestSkipsWhenEgoSpeedNotAboveMin() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(0.2);
  auto obstacle =
      MakeVru(21, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 0.4;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 3.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "stopped ego execute");
  ExpectTrue(!AlarmActive(frame),
             "ego speed at min_ego_speed_mps should not latch VRU FCW");
}

void TestBicycleCrossingSoftTtcDoesNotAlarm() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(22, WorldModelObstacle::ObstacleType::BICYCLE);
  obstacle.region.right_crossing_area = true;
  obstacle.ttc_sec = 2.0;
  obstacle.sl_coordinate.SL_l = -4.0;
  obstacle.sl_coordinate.SL_l_dot = 0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "bicycle crossing soft without lat");
  ExpectTrue(!AlarmActive(frame),
             "crossing soft TTC without body collision must not alarm");
}

void TestBicycleCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(29, WorldModelObstacle::ObstacleType::BICYCLE);
  obstacle.region.right_crossing_area = true;
  obstacle.ttc_sec = 2.0;
  obstacle.sl_coordinate.SL_l = -3.0;
  obstacle.sl_coordinate.SL_l_dot = 1.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "bicycle crossing soft+lat execute");
  ExpectTrue(!AlarmActive(frame),
             "bicycle crossing soft TTC with lateral arrival must not alarm");
}

void TestBicycleCrossingCollisionTtcLatches() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(28, WorldModelObstacle::ObstacleType::BICYCLE);
  obstacle.region.right_crossing_area = true;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = -5.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "bicycle crossing coll ttc execute");
  ExpectTrue(AlarmActive(frame),
             "FRONT contact in crossing area should latch");
}

void TestLateralCollisionInCrossingAreaStillFires() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(29, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.left_crossing_area = true;
  obstacle.ttc_sec = 25.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing lateral execute");
  ExpectTrue(AlarmActive(frame),
             "LEFT contact in crossing area should enter crossing FCW");
}

void TestVruCrossingCollisionPastLeadAtTtcDoesNotAlarm() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear now at x=2; speed=10, ttc=1 → rear at ttc at x=12.
  Frame frame =
      MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0,
                        /*lead_speed_mps=*/10.0);
  auto obstacle = MakeVru(40, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.right_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0);
  obstacle.collision_info.path_s = 14.0;
  obstacle.collision_info.collision_x = 14.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru crossing past lead ttc execute");
  ExpectTrue(!AlarmActive(frame),
             "VRU crossing collision past lead rear at TTC must not alarm");
}

void TestVruCrossingCollisionWithinLeadStillFires() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear now at x=20. Collision at x=8 is still before the rear.
  Frame frame = MakeFrameWithLead(/*lead_center_x=*/25.0, /*lead_length=*/10.0);
  auto obstacle = MakeVru(41, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.right_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0);
  obstacle.collision_info.path_s = 8.0;
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru crossing within lead execute");
  ExpectTrue(AlarmActive(frame),
             "VRU crossing collision before lead rear should fire");
}

void TestVruCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  // Lead rear now at x=2; speed=10, ttc=1 → rear at ttc at x=12.
  Frame frame =
      MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0,
                        /*lead_speed_mps=*/10.0);
  auto obstacle = MakeVru(45, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.right_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0);
  obstacle.collision_info.path_s = 8.0;
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3),
             "vru crossing before ttc rear execute");
  ExpectTrue(AlarmActive(frame),
             "VRU crossing past current rear but before TTC rear should fire");
}

void TestVruCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrameWithLead(/*lead_center_x=*/7.0, /*lead_length=*/10.0);
  auto obstacle = MakeVru(46, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.right_crossing_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.0);
  obstacle.collision_info.path_s = 8.0;
  obstacle.collision_info.collision_x = 8.0;
  obstacle.collision_info.collision_y = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru crossing no lead speed execute");
  ExpectTrue(
      !AlarmActive(frame),
      "VRU crossing past current rear with no lead speed must not alarm");
}

void TestVehicleIgnored() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 23;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.region.front_driving_area = true;
  obstacle.ttc_sec = 0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vehicle execute");
  ExpectTrue(!AlarmActive(frame), "vehicle should not trigger vru alarm");
}

void TestHardBrakeNeedsProximityGate() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle =
      MakeVru(24, WorldModelObstacle::ObstacleType::BICYCLE);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 4.0;
  obstacle.sl_coordinate.SL_s = 80.0;
  obstacle.vel_x_rel = -30.0;
  obstacle.vx = 5.0;
  obstacle.vy = 0.0;
  obstacle.ax = 0.0;
  obstacle.ay = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "far vru hard brake execute");
  ExpectTrue(!AlarmActive(frame), "far vru hard brake should not alarm");
}

void TestHardBrakeWithDistanceGate() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle =
      MakeVru(25, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 4.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.vel_x_rel = -16.0;
  obstacle.vx = 5.0;
  obstacle.vy = 0.0;
  obstacle.ax = 0.0;
  obstacle.ay = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "near vru hard brake execute");
  ExpectTrue(AlarmActive(frame),
             "required decel must latch without collision TTC or close gap");
}

void TestHardBrakeNeedsClosing() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle =
      MakeVru(30, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 4.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.vel_x_rel = 1.0;
  obstacle.vx = 20.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru no closing execute");
  ExpectTrue(!AlarmActive(frame),
             "vru hard brake without closing should not alarm");
}

void TestVruCollisionTtcPreferredOverGapTtc() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle =
      MakeVru(26, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.ttc_sec = 20.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru collision ttc execute");
  ExpectTrue(AlarmActive(frame), "vru body-overlap ttc should latch");
}

void TestVruFrontCollisionWithoutRegion() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(27, WorldModelObstacle::ObstacleType::BICYCLE);
  obstacle.region.front_blind_area = true;
  obstacle.ttc_sec = 25.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 2.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru front collision execute");
  ExpectTrue(AlarmActive(frame),
             "FRONT overlap TTC should latch without corridor/crossing");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "blind-zone FRONT overlap ttc=2.0s should grade IMMINENT");
}

void TestVruFrontCollisionWithoutRegionTtcAboveGate() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(28, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_blind_area = true;
  obstacle.ttc_sec = 25.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 4.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru overlap ttc above gate execute");
  ExpectTrue(!AlarmActive(frame),
             "FRONT overlap TTC at/above ttc_sec must not latch without region");
}

void TestMovingCorridorWithoutCollisionTtcDoesNotAlarm() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(31, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 2.0;
  obstacle.sl_coordinate.SL_l = 0.8;
  obstacle.sl_coordinate.SL_l_dot = 4.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "moving vru corridor no coll ttc");
  ExpectTrue(!AlarmActive(frame),
             "moving corridor VRU without body-overlap TTC must not alarm");
}

void TestStaticCorridorSoftTtcDoesNotLatch() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(32, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.ttc_sec = 3.5;
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static vru corridor soft ttc");
  ExpectTrue(!AlarmActive(frame),
             "static corridor VRU must not latch on soft TTC without collision");
}

void TestVruBumperGapInsideSafetyDistWithoutCorridorDoesNotLatch() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(5.0);  // 18 kph → d_s = 3.0 m
  auto obstacle = MakeVru(33, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 8.5;  // bumper gap 2.5 m < d_s
  obstacle.sl_coordinate.SL_l = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru no-corridor 2.5m execute");
  ExpectTrue(!AlarmActive(frame),
             "VRU gap < d_s outside corridor must not latch without TTC");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_VRU) == nullptr,
             "VRU no-corridor inside_ds must write no evidence");
}

void TestVruBumperGapInsideSafetyDistInCorridorLatches() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(5.0);  // 18 kph → d_s = 3.0 m
  auto obstacle = MakeVru(34, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 8.5;  // bumper gap 2.5 m < d_s
  obstacle.sl_coordinate.SL_l = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru corridor 2.5m execute");
  ExpectTrue(AlarmActive(frame),
             "VRU gap < d_s in corridor should latch without TTC");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "VRU corridor inside_ds grades IMMINENT");
}

// Frame 517 style: slow ego overtaken by a bicycle now 1.81 m ahead.
struct OpeningCase {
  double ego_speed_mps = 0.73;
  double rel_speed_mps = 5.2;
  double gap_m = 1.81;
  bool accel_valid = true;
  double accel_mps2 = 0.2;
  bool front_collision = false;
};

WorldModelObstacle MakeOpeningVru(const OpeningCase& c) {
  auto obstacle = MakeVru(40, WorldModelObstacle::ObstacleType::BICYCLE);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 6.0 + c.gap_m;
  obstacle.sl_coordinate.SL_l = 0.2;
  obstacle.vx = c.ego_speed_mps + c.rel_speed_mps;
  obstacle.vy = 0.0;
  obstacle.has_acceleration = c.accel_valid;
  obstacle.ax = c.accel_mps2;
  obstacle.ay = 0.0;
  if (c.front_collision) {
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.5);
  }
  return obstacle;
}

SafetyGuardianConfig MakeOpeningConfig(bool enabled) {
  SafetyGuardianConfig config = MakeConfig();
  if (enabled) {
    config.classified_risk.front_vru_collision
        .opening_exempt_min_rel_speed_mps = 4.0;
  }
  return config;
}

RiskSeverity RunOpening(const SafetyGuardianConfig& config,
                        const OpeningCase& c) {
  FrontVruCollisionAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame(c.ego_speed_mps);
  AddProcessed(&frame, MakeOpeningVru(c));
  RunTimes(&task, &frame, 3);
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VRU);
  return evidence == nullptr ? RiskSeverity::NONE : evidence->severity;
}

void TestOpeningVruExemptKeepsWarning() {
  const OpeningCase c;
  ExpectTrue(RunOpening(MakeOpeningConfig(false), c) == RiskSeverity::IMMINENT,
             "opening exemption off keeps the gap IMMINENT");
  ExpectTrue(RunOpening(MakeOpeningConfig(true), c) == RiskSeverity::WARNING,
             "opening VRU beyond the gap threshold stays WARNING");
}

void TestOpeningVruExemptGates() {
  const auto config = MakeOpeningConfig(true);
  OpeningCase near_gap;
  near_gap.gap_m = 1.2;
  ExpectTrue(RunOpening(config, near_gap) == RiskSeverity::IMMINENT,
             "gap below opening_exempt_min_gap_m is not exempt");
  OpeningCase no_accel;
  no_accel.accel_valid = false;
  ExpectTrue(RunOpening(config, no_accel) == RiskSeverity::IMMINENT,
             "invalid target acceleration is not exempt");
  OpeningCase braking;
  braking.accel_mps2 = -2.0;
  ExpectTrue(RunOpening(config, braking) == RiskSeverity::IMMINENT,
             "decelerating target is not exempt");
  OpeningCase fast_ego;
  fast_ego.ego_speed_mps = 25.0 / 3.6;
  fast_ego.gap_m = 2.5;
  ExpectTrue(RunOpening(config, fast_ego) == RiskSeverity::IMMINENT,
             "ego above opening_exempt_max_ego_speed_kph is not exempt");
  OpeningCase slow_open;
  slow_open.rel_speed_mps = 3.5;
  ExpectTrue(RunOpening(config, slow_open) == RiskSeverity::IMMINENT,
             "opening speed below the enter threshold is not exempt");
  OpeningCase collision;
  collision.front_collision = true;
  ExpectTrue(RunOpening(config, collision) == RiskSeverity::IMMINENT,
             "collision TTC upgrade is not exempt");
}

void TestOpeningVruExemptHysteresis() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeOpeningConfig(true)));
  // One fresh frame per execution: the exempt ledger lives in the task, while
  // the IMMINENT double-confirmation counts consecutive task executions, so
  // a step that should read IMMINENT needs its own frames to confirm.
  const auto step = [&task](double rel_speed_mps, int frames) {
    RiskSeverity severity = RiskSeverity::NONE;
    for (int i = 0; i < frames; ++i) {
      OpeningCase c;
      c.rel_speed_mps = rel_speed_mps;
      Frame frame = MakeFrame(c.ego_speed_mps);
      AddProcessed(&frame, MakeOpeningVru(c));
      RunTimes(&task, &frame, 1);
      const auto* evidence = FindClassified(frame, RiskType::FRONT_VRU);
      severity = evidence == nullptr ? RiskSeverity::NONE : evidence->severity;
    }
    return severity;
  };
  ExpectTrue(step(5.2, 3) == RiskSeverity::WARNING, "hysteresis enters exempt");
  ExpectTrue(step(3.5, 1) == RiskSeverity::WARNING,
             "exempt target stays exempt above the exit speed");
  ExpectTrue(step(2.5, 3) == RiskSeverity::IMMINENT,
             "exempt target leaves at the exit speed");
  ExpectTrue(step(3.5, 3) == RiskSeverity::IMMINENT,
             "re-entry needs the enter speed again");
}

void TestOpeningVruExemptTargetStopDistance() {
  // ego 3 m/s, t_resp 0.4, a 3 -> ego stop 2.7 m > gap 2.5 m. The bicycle's
  // own 8 m/s stop distance at 6 m/s^2 makes the gap sufficient.
  OpeningCase c;
  c.ego_speed_mps = 3.0;
  c.rel_speed_mps = 5.0;
  c.gap_m = 2.5;
  auto config = MakeOpeningConfig(true);
  config.lon_brake.response_time_sec = 0.4;
  config.lon_brake.inside_safety_dist_min_decel_mps2 = 3.0;
  ExpectTrue(RunOpening(config, c) == RiskSeverity::WARNING,
             "target stop distance extends the exempt gap");
  config.classified_risk.front_vru_collision
      .opening_exempt_obs_max_decel_mps2 = 0.0;
  ExpectTrue(RunOpening(config, c) == RiskSeverity::IMMINENT,
             "obs_max_decel <= 0 uses the ego stop distance alone");
}

void TestUpgradeDisabledKeepsWarning() {
  auto config = MakeConfig();
  config.classified_risk.front_vru_collision.upgrade_enabled = false;
  config.classified_risk.front_vru_collision.consecutive_frames = 1;
  FrontVruCollisionAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(41, WorldModelObstacle::ObstacleType::BICYCLE);
  obstacle.region.front_blind_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 2.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 1), "upgrade-disabled front vru execute");
  ExpectTrue(AlarmActive(frame), "upgrade-disabled front vru still warns");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VRU);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "upgrade_enabled=false caps collision TTC IMM to WARNING");
}

void TestOpeningExemptConfigLoads() {
  const char* path = "/tmp/front_vru_opening_exempt_config_test.conf";
  {
    std::ofstream stream(path);
    stream << "classified_risk.front_vru_collision."
              "opening_exempt_min_rel_speed_mps = 4.0\n"
           << "classified_risk.front_vru_collision."
              "opening_exempt_exit_rel_speed_mps = 2.5\n"
           << "classified_risk.front_vru_collision."
              "opening_exempt_max_ego_speed_kph = 15.0\n"
           << "classified_risk.front_vru_collision."
              "opening_exempt_max_target_decel_mps2 = 0.5\n"
           << "classified_risk.front_vru_collision."
              "opening_exempt_min_gap_m = 1.5\n"
           << "classified_risk.front_vru_collision."
              "opening_exempt_obs_max_decel_mps2 = 5.0\n";
  }
  SafetyGuardianConfig loaded;
  std::string error;
  const auto& vru = loaded.classified_risk.front_vru_collision;
  ExpectTrue(LoadSafetyGuardianConfig(path, &loaded, &error) &&
                 vru.opening_exempt_min_rel_speed_mps == 4.0 &&
                 vru.opening_exempt_exit_rel_speed_mps == 2.5 &&
                 vru.opening_exempt_max_ego_speed_kph == 15.0 &&
                 vru.opening_exempt_max_target_decel_mps2 == 0.5 &&
                 vru.opening_exempt_min_gap_m == 1.5 &&
                 vru.opening_exempt_obs_max_decel_mps2 == 5.0,
             "opening exempt config loads: " + error);
  const SafetyGuardianConfig defaults;
  ExpectTrue(defaults.classified_risk.front_vru_collision
                     .opening_exempt_min_rel_speed_mps <= 0.0,
             "opening exemption is off by default");
  std::remove(path);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(front_vru_collision_alarm_task_unit_test, TestPedestrianTtcLatchesAfterThreeFrames) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPedestrianTtcLatchesAfterThreeFrames();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestSkipsWhenEgoSpeedNotAboveMin) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSkipsWhenEgoSpeedNotAboveMin();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestBicycleCrossingSoftTtcDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBicycleCrossingSoftTtcDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestBicycleCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBicycleCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestBicycleCrossingCollisionTtcLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBicycleCrossingCollisionTtcLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestLateralCollisionInCrossingAreaStillFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLateralCollisionInCrossingAreaStillFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruCrossingCollisionPastLeadAtTtcDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruCrossingCollisionPastLeadAtTtcDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruCrossingCollisionWithinLeadStillFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruCrossingCollisionWithinLeadStillFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVehicleIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVehicleIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestHardBrakeNeedsProximityGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHardBrakeNeedsProximityGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestHardBrakeWithDistanceGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHardBrakeWithDistanceGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestHardBrakeNeedsClosing) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHardBrakeNeedsClosing();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruCollisionTtcPreferredOverGapTtc) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruCollisionTtcPreferredOverGapTtc();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruFrontCollisionWithoutRegion) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruFrontCollisionWithoutRegion();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruFrontCollisionWithoutRegionTtcAboveGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruFrontCollisionWithoutRegionTtcAboveGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestMovingCorridorWithoutCollisionTtcDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMovingCorridorWithoutCollisionTtcDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestStaticCorridorSoftTtcDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStaticCorridorSoftTtcDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruBumperGapInsideSafetyDistWithoutCorridorDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruBumperGapInsideSafetyDistWithoutCorridorDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestVruBumperGapInsideSafetyDistInCorridorLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruBumperGapInsideSafetyDistInCorridorLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestOpeningVruExemptKeepsWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOpeningVruExemptKeepsWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestOpeningVruExemptGates) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOpeningVruExemptGates();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestOpeningVruExemptHysteresis) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOpeningVruExemptHysteresis();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestOpeningVruExemptTargetStopDistance) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOpeningVruExemptTargetStopDistance();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestUpgradeDisabledKeepsWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestUpgradeDisabledKeepsWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_vru_collision_alarm_task_unit_test, TestOpeningExemptConfigLoads) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOpeningExemptConfigLoads();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

