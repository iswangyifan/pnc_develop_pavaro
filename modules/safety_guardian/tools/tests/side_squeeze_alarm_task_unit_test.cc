/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "tasks/risk/collision/side_squeeze_alarm_task.h"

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
  config.classified_risk.side_squeeze.enabled = true;
  config.classified_risk.side_squeeze.consecutive_frames = 3;
  return config;
}

Frame MakeFrame() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  return frame;
}

WorldModelObstacle MakeObstacle(uint32_t id, bool left_high_risk,
                                bool right_high_risk) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.region.ego_left_high_risk_area = left_high_risk;
  obstacle.region.ego_right_high_risk_area = right_high_risk;
  return obstacle;
}

void AddProcessed(Frame* frame, const WorldModelObstacle& obstacle) {
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

bool AlarmActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.side_squeeze_warn.active;
}

bool RunTimes(SideSqueezeAlarmTask* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
}

void TestLeftHighRiskLatchesAfterThreeFrames() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(41, true, false));

  ExpectTrue(RunTimes(&task, &frame, 2), "left squeeze execute 2");
  ExpectTrue(!AlarmActive(frame), "left squeeze should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskHazardClass::SIDE_SQUEEZE) == nullptr,
             "left squeeze should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "left squeeze execute 3");
  ExpectTrue(AlarmActive(frame), "left squeeze should latch on frame 3");
  const auto* evidence = FindClassified(frame, RiskHazardClass::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr, "left squeeze should write classified evidence");
  ExpectTrue(evidence != nullptr && evidence->forbid_left &&
                 !evidence->forbid_right && evidence->allow_brake &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "left squeeze forbids left escape and keeps brake as fallback");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left squeeze raises left_warn only");
}

void TestRightHighRiskLatches() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(42, false, true));

  ExpectTrue(RunTimes(&task, &frame, 3), "right squeeze execute");
  ExpectTrue(AlarmActive(frame), "right squeeze should latch");
  ExpectTrue(!frame.safety_codriver_model().alarms.left_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active,
             "right squeeze raises right_warn only");
}

void TestWideSideAreaIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 43;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_right_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wide side execute");
  ExpectTrue(!AlarmActive(frame), "wide side area should not squeeze");
}

void TestLeftCollisionWithoutHighRisk() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 44;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "left collision squeeze execute");
  ExpectTrue(AlarmActive(frame), "LEFT body collision should squeeze");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "LEFT body collision raises left_warn only");
}

void TestPedestrianAndBicycleIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto pedestrian = MakeObstacle(46, true, false);
  pedestrian.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  AddProcessed(&frame, pedestrian);
  auto bicycle = MakeObstacle(47, false, false);
  bicycle.type = WorldModelObstacle::ObstacleType::BICYCLE;
  bicycle.collision_info.evaluated = true;
  bicycle.collision_info.has_collision = true;
  bicycle.collision_info.contact_region = CollisionContactRegion::LEFT;
  bicycle.collision_info.ttc_sec = 0.4;
  AddProcessed(&frame, bicycle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru squeeze execute");
  ExpectTrue(!AlarmActive(frame),
             "pedestrian and bicycle should not trigger side squeeze");
}

void TestFrontLeftCollisionIsNotSqueeze() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 45;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  obstacle.collision_info.ttc_sec = 3.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "front-left squeeze execute");
  ExpectTrue(!AlarmActive(frame),
             "FRONT_LEFT is frontal contact, not side squeeze");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestLeftHighRiskLatchesAfterThreeFrames();
  deepway::safety_guardian::TestRightHighRiskLatches();
  deepway::safety_guardian::TestWideSideAreaIgnored();
  deepway::safety_guardian::TestLeftCollisionWithoutHighRisk();
  deepway::safety_guardian::TestPedestrianAndBicycleIgnored();
  deepway::safety_guardian::TestFrontLeftCollisionIsNotSqueeze();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "side squeeze alarm tests passed." << std::endl;
  return 0;
}
