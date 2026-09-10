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

const RiskEvidence* FindClassified(const Frame& frame,
                                   RiskHazardClass hazard) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.source == RiskSource::CLASSIFIED &&
        evidence.hazard_class == hazard) {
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
  config.classified_risk.front_blind_zone.allow_unknown = true;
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
    uint32_t id, bool in_blind_zone,
    WorldModelObstacle::ObstacleType type =
        WorldModelObstacle::ObstacleType::PEDESTRIAN) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = type;
  if (type == WorldModelObstacle::ObstacleType::PEDESTRIAN) {
    obstacle.length = 0.6;
    obstacle.width = 0.5;
  } else if (type == WorldModelObstacle::ObstacleType::VEHICLE) {
    obstacle.length = 4.5;
    obstacle.width = 1.8;
  }
  obstacle.region.front_blind_area = in_blind_zone;
  return obstacle;
}

void AddProcessed(Frame* frame, const WorldModelObstacle& obstacle) {
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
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
  evidence.source = RiskSource::CLASSIFIED;
  evidence.hazard_class = RiskHazardClass::FRONT_VRU;
  evidence.target_id = std::to_string(obstacle_id);
  evidence.severity = RiskSeverity::WARNING;
  evidence.direction = RiskDirection::FRONT;
  evidence.reason = "front_vru_collision";
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void TestLatchesAfterThreeFrames() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(31, true));

  ExpectTrue(RunTimes(&task, &frame, 2), "blind zone execute 2");
  ExpectTrue(!AlarmActive(frame), "blind zone should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskHazardClass::FRONT_BLIND_ZONE) == nullptr,
             "blind zone should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "blind zone execute 3");
  ExpectTrue(AlarmActive(frame), "blind zone should latch on frame 3");
  const RiskEvidence* evidence =
      FindClassified(frame, RiskHazardClass::FRONT_BLIND_ZONE);
  ExpectTrue(evidence != nullptr, "blind zone should write classified evidence");
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "blind zone severity should be WARNING only");
  ExpectTrue(evidence != nullptr && evidence->allow_brake,
             "blind zone must not veto brake for other collision evidence");
}

void TestOutsideRegionIgnored() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(32, false));

  ExpectTrue(RunTimes(&task, &frame, 3), "outside region execute");
  ExpectTrue(!AlarmActive(frame), "object outside blind zone should not alarm");
}

void TestMissedFrameResetsCount() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(33, true));

  ExpectTrue(RunTimes(&task, &frame, 2), "pre-drop execute");
  ExpectTrue(!AlarmActive(frame), "pre-drop should not latch");

  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  frame.mutable_world_model()->has_processed_prediction_obstacles = false;
  ExpectTrue(RunTimes(&task, &frame, 1), "drop execute");

  AddProcessed(&frame, MakeObstacle(33, true));
  ExpectTrue(RunTimes(&task, &frame, 2), "post-drop execute");
  ExpectTrue(!AlarmActive(frame), "count should reset after a miss");
}

void TestHighSpeedDisabled() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  // 25 m/s ~= 90 kph > 20 kph gate.
  Frame frame = MakeFrame(25.0);
  AddProcessed(&frame, MakeObstacle(34, true));

  ExpectTrue(RunTimes(&task, &frame, 3), "high speed execute");
  ExpectTrue(!AlarmActive(frame), "high speed should not alarm");
  ExpectTrue(FindClassified(frame, RiskHazardClass::FRONT_BLIND_ZONE) == nullptr,
             "high speed should not write ledger");
}

void TestVehicleIgnored() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame,
               MakeObstacle(35, true, WorldModelObstacle::ObstacleType::VEHICLE));

  ExpectTrue(RunTimes(&task, &frame, 3), "vehicle execute");
  ExpectTrue(!AlarmActive(frame), "vehicle in blind zone should not alarm");
}

void TestUnknownAllowed() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(
      &frame,
      MakeObstacle(36, true, WorldModelObstacle::ObstacleType::UNKNOWN));

  ExpectTrue(RunTimes(&task, &frame, 3), "unknown execute");
  ExpectTrue(AlarmActive(frame), "UNKNOWN should alarm when allow_unknown");
}

void TestFrontCollisionSuppressesHmi() {
  FrontBlindZoneAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(37, true));
  InjectFrontVruEvidence(&frame, 37);

  ExpectTrue(RunTimes(&task, &frame, 3), "suppress execute");
  ExpectTrue(!AlarmActive(frame), "same-target FCW should suppress HMI");
  ExpectTrue(!FrontWarnActive(frame), "same-target FCW should not set front_warn");
  ExpectTrue(FindClassified(frame, RiskHazardClass::FRONT_BLIND_ZONE) == nullptr,
             "same-target FCW should not write blind-zone ledger");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestLatchesAfterThreeFrames();
  deepway::safety_guardian::TestOutsideRegionIgnored();
  deepway::safety_guardian::TestMissedFrameResetsCount();
  deepway::safety_guardian::TestHighSpeedDisabled();
  deepway::safety_guardian::TestVehicleIgnored();
  deepway::safety_guardian::TestUnknownAllowed();
  deepway::safety_guardian::TestFrontCollisionSuppressesHmi();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "front blind zone alarm tests passed." << std::endl;
  return 0;
}
