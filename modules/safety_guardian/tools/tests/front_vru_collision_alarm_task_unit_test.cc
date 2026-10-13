/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/front_vru_collision_alarm_task.h"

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
  alarm->warning_longitudinal_distance_m = 2.0;
  alarm->hard_brake_decel_mps2 = 3.0;
  alarm->critical_decel_mps2 = 4.0;
  alarm->hard_brake_distance_m = 25.0;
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
  ExpectTrue(!AlarmActive(frame),
             "static hard brake must not latch without collision TTC or gap");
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

void TestVruBumperGapInsideSafetyDistWithoutCorridorLatches() {
  FrontVruCollisionAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(5.0);  // 18 kph → d_s = 3.0 m
  auto obstacle = MakeVru(33, WorldModelObstacle::ObstacleType::PEDESTRIAN);
  obstacle.is_static = false;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_s = 8.5;  // bumper gap 2.5 m
  obstacle.sl_coordinate.SL_l = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru no-corridor 2.5m execute");
  ExpectTrue(AlarmActive(frame),
             "VRU 2.5 m bumper gap < d_s should latch without corridor or TTC");
  const auto* evidence = FindClassified(frame, RiskType::FRONT_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "VRU 2.5 m gap inside d_s with large req grades CRITICAL");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestPedestrianTtcLatchesAfterThreeFrames();
  deepway::safety_guardian::TestSkipsWhenEgoSpeedNotAboveMin();
  deepway::safety_guardian::TestBicycleCrossingSoftTtcDoesNotAlarm();
  deepway::safety_guardian::TestBicycleCrossingSoftTtcEvenWithLatArrivalDoesNotAlarm();
  deepway::safety_guardian::TestBicycleCrossingCollisionTtcLatches();
  deepway::safety_guardian::TestLateralCollisionInCrossingAreaStillFires();
  deepway::safety_guardian::TestVruCrossingCollisionPastLeadAtTtcDoesNotAlarm();
  deepway::safety_guardian::TestVruCrossingCollisionWithinLeadStillFires();
  deepway::safety_guardian::
      TestVruCrossingCollisionPastCurrentRearButBeforeTtcRearStillFires();
  deepway::safety_guardian::
      TestVruCrossingCollisionPastCurrentRearNoSpeedDoesNotAlarm();
  deepway::safety_guardian::TestVehicleIgnored();
  deepway::safety_guardian::TestHardBrakeNeedsProximityGate();
  deepway::safety_guardian::TestHardBrakeWithDistanceGate();
  deepway::safety_guardian::TestHardBrakeNeedsClosing();
  deepway::safety_guardian::TestVruCollisionTtcPreferredOverGapTtc();
  deepway::safety_guardian::TestVruFrontCollisionWithoutRegion();
  deepway::safety_guardian::TestVruFrontCollisionWithoutRegionTtcAboveGate();
  deepway::safety_guardian::TestMovingCorridorWithoutCollisionTtcDoesNotAlarm();
  deepway::safety_guardian::TestStaticCorridorSoftTtcDoesNotLatch();
  deepway::safety_guardian::TestVruBumperGapInsideSafetyDistWithoutCorridorLatches();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "front vru collision alarm tests passed." << std::endl;
  return 0;
}
