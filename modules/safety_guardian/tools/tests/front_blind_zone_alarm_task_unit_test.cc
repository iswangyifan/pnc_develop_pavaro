/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/front_blind_zone_alarm_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

namespace {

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
  config.classified_risk.front_blind_zone.enabled = true;
  config.classified_risk.front_blind_zone.consecutive_frames = 3;
  config.classified_risk.front_blind_zone.max_ego_speed_kph = 15.0;
  config.classified_risk.front_blind_zone.suppress_when_front_collision =
      true;
  return config;
}

Frame MakeFrame(double ego_speed_mps = 2.0) {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = ego_speed_mps;
  return frame;
}

WorldModelObstacle MakeObstacle(
    uint32_t id, bool in_blind_zone, uint32_t is_debug_obstacle = 2,
    WorldModelObstacle::ObstacleType type =
        WorldModelObstacle::ObstacleType::PEDESTRIAN) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = type;
  obstacle.is_debug_obstacle = is_debug_obstacle;
  obstacle.region.front_blind_area = in_blind_zone;
  if (type == WorldModelObstacle::ObstacleType::PEDESTRIAN) {
    obstacle.length = 0.6;
    obstacle.width = 0.5;
  } else if (type == WorldModelObstacle::ObstacleType::VEHICLE) {
    obstacle.length = 4.5;
    obstacle.width = 1.8;
  } else {
    obstacle.length = 1.0;
    obstacle.width = 1.0;
  }
  return obstacle;
}

void AddProcessed(Frame* frame, const WorldModelObstacle& obstacle) {
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

void ClearProcessed(Frame* frame) {
  frame->mutable_world_model()->processed_prediction_obstacles.clear();
  frame->mutable_world_model()->has_processed_prediction_obstacles = false;
}

bool AlarmActive(const Frame& frame) {
  return frame.safety_codriver_model()
      .alarms.front_blind_zone_warn.active;
}

bool FrontWarnActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.front_warn.active;
}

bool RunTimes(FrontBlindZoneAlarmTask* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
}

void InjectFrontVruEvidence(Frame* frame, uint32_t obstacle_id) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VRU;
  evidence.severity = RiskSeverity::WARNING;
  evidence.reason = "front_vru_collision";
  ObstacleCollisionDetails details;
  details.obstacle_id = obstacle_id;
  details.target_id = std::to_string(obstacle_id);
  details.direction = RiskDirection::FRONT;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

}  // namespace

void TestLatchesAfterThreeFrames() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(31, true));

  ExpectTrue(RunTimes(&task, &frame, 2), "blind zone execute 2");
  ExpectTrue(!AlarmActive(frame), "blind zone should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_BLIND_ZONE) == nullptr,
             "blind zone should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "blind zone execute 3");
  ExpectTrue(AlarmActive(frame), "blind zone should latch on frame 3");
  ExpectTrue(FrontWarnActive(frame), "blind zone should set front_warn");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_BLIND_ZONE) != nullptr,
             "blind zone should write WARNING ledger evidence");
}

void TestOutsideRegionIgnored() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(32, false));

  ExpectTrue(RunTimes(&task, &frame, 3), "outside region execute");
  ExpectTrue(!AlarmActive(frame), "object outside blind zone should not alarm");
}

void TestIsDebugOneStayingLatchesAfterThreeFrames() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(39, true, /*is_debug_obstacle=*/1));

  ExpectTrue(RunTimes(&task, &frame, 2), "debug=1 stay execute 2");
  ExpectTrue(!AlarmActive(frame), "debug=1 should wait for 3 frames");
  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 stay execute 3");
  ExpectTrue(AlarmActive(frame),
             "debug=1 still in blind should use the 3-frame path");
  ExpectTrue(FrontWarnActive(frame), "debug=1 stay should set front_warn");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_BLIND_ZONE) != nullptr,
             "debug=1 stay should write WARNING ledger evidence");
}

void TestDebug1VanishAlarmsOneFrame() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(40, true, /*is_debug_obstacle=*/1));

  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 present execute");
  ExpectTrue(!AlarmActive(frame), "debug=1 present should not alarm");

  ClearProcessed(&frame);
  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 vanish execute");
  ExpectTrue(AlarmActive(frame), "debug=1 vanish should alarm immediately");
  ExpectTrue(FrontWarnActive(frame), "debug=1 vanish should set front_warn");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_BLIND_ZONE) != nullptr,
             "vanish should write WARNING ledger evidence");

  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 still gone execute");
  ExpectTrue(!AlarmActive(frame),
             "vanish is edge-triggered; hold is the 2s output latch");
}

void TestDebug1MovedOutDoesNotAlarm() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(41, true, /*is_debug_obstacle=*/1));
  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 in blind");

  ClearProcessed(&frame);
  AddProcessed(&frame, MakeObstacle(41, false, /*is_debug_obstacle=*/1));
  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 moved out");
  ExpectTrue(!AlarmActive(frame),
             "id still present outside blind should not vanish-alarm");
}

void TestDebug1VanishSuppressedByFcw() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(42, true, /*is_debug_obstacle=*/1));
  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 present before vanish");

  ClearProcessed(&frame);
  InjectFrontVruEvidence(&frame, 42);
  ExpectTrue(RunTimes(&task, &frame, 1), "debug=1 vanish with FCW");
  ExpectTrue(!AlarmActive(frame), "same-id FCW should suppress vanish HMI");
  ExpectTrue(!FrontWarnActive(frame),
             "same-id FCW should not set front_warn on vanish");
}

void TestMissedFrameResetsCount() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(33, true));

  ExpectTrue(RunTimes(&task, &frame, 2), "pre-drop execute");
  ExpectTrue(!AlarmActive(frame), "pre-drop should not latch");

  ClearProcessed(&frame);
  ExpectTrue(RunTimes(&task, &frame, 1), "drop execute");

  AddProcessed(&frame, MakeObstacle(33, true));
  ExpectTrue(RunTimes(&task, &frame, 2), "post-drop execute");
  ExpectTrue(!AlarmActive(frame), "count should reset after a miss");
}

void TestHighSpeedDisabled() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(25.0);
  AddProcessed(&frame, MakeObstacle(34, true));

  ExpectTrue(RunTimes(&task, &frame, 3), "high speed execute");
  ExpectTrue(!AlarmActive(frame), "high speed should not alarm");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_BLIND_ZONE) == nullptr,
             "high speed should not write ledger");
}

void TestVehicleIgnored() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame,
              MakeObstacle(35, true, 2,
                           WorldModelObstacle::ObstacleType::VEHICLE));

  ExpectTrue(RunTimes(&task, &frame, 3), "vehicle execute");
  ExpectTrue(!AlarmActive(frame),
             "debug=2 vehicle in blind zone should not alarm");
}

void TestUnknownIgnored() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame,
              MakeObstacle(36, true, 2,
                           WorldModelObstacle::ObstacleType::UNKNOWN));

  ExpectTrue(RunTimes(&task, &frame, 3), "unknown execute");
  ExpectTrue(!AlarmActive(frame), "UNKNOWN should not alarm; VRU only");
}

void TestBarrierIgnored() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame,
              MakeObstacle(38, true, 2,
                           WorldModelObstacle::ObstacleType::BARRIER));

  ExpectTrue(RunTimes(&task, &frame, 3), "barrier execute");
  ExpectTrue(!AlarmActive(frame), "BARRIER should not alarm in blind zone");
}

void TestFrontCollisionSuppressesHmi() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(37, true));
  InjectFrontVruEvidence(&frame, 37);

  ExpectTrue(RunTimes(&task, &frame, 3), "suppress execute");
  ExpectTrue(!AlarmActive(frame), "same-target FCW should suppress HMI");
  ExpectTrue(!FrontWarnActive(frame), "same-target FCW should not set front_warn");
  ExpectTrue(FindClassified(frame, RiskType::FRONT_BLIND_ZONE) == nullptr,
             "same-target FCW should not write blind-zone ledger");
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(front_blind_zone_alarm_task_unit_test, TestLatchesAfterThreeFrames) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLatchesAfterThreeFrames();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestOutsideRegionIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOutsideRegionIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestIsDebugOneStayingLatchesAfterThreeFrames) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestIsDebugOneStayingLatchesAfterThreeFrames();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestDebug1VanishAlarmsOneFrame) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDebug1VanishAlarmsOneFrame();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestDebug1MovedOutDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDebug1MovedOutDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestDebug1VanishSuppressedByFcw) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDebug1VanishSuppressedByFcw();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestMissedFrameResetsCount) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMissedFrameResetsCount();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestHighSpeedDisabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighSpeedDisabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestVehicleIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVehicleIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestUnknownIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestUnknownIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestBarrierIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBarrierIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(front_blind_zone_alarm_task_unit_test, TestFrontCollisionSuppressesHmi) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontCollisionSuppressesHmi();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

