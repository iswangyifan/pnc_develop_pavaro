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
  return frame.safety_codriver_model().alarms.side_squeeze_object_warning.active;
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
  ExpectTrue(RunTimes(&task, &frame, 1), "left squeeze execute 3");
  ExpectTrue(AlarmActive(frame), "left squeeze should latch on frame 3");
  ExpectTrue(frame.safety_codriver_model().alarms.reserved_2.active &&
                 !frame.safety_codriver_model().alarms.reserved_3.active,
             "left squeeze raises reserved_2 only");
}

void TestRightHighRiskLatches() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(42, false, true));

  ExpectTrue(RunTimes(&task, &frame, 3), "right squeeze execute");
  ExpectTrue(AlarmActive(frame), "right squeeze should latch");
  ExpectTrue(!frame.safety_codriver_model().alarms.reserved_2.active &&
                 frame.safety_codriver_model().alarms.reserved_3.active,
             "right squeeze raises reserved_3 only");
}

void TestWideSideAreaIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 43;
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
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "left collision squeeze execute");
  ExpectTrue(AlarmActive(frame), "LEFT body collision should squeeze");
  ExpectTrue(frame.safety_codriver_model().alarms.reserved_2.active &&
                 !frame.safety_codriver_model().alarms.reserved_3.active,
             "LEFT body collision raises reserved_2 only");
}

void TestFrontLeftCollisionIsNotSqueeze() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 45;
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
  deepway::safety_guardian::TestFrontLeftCollisionIsNotSqueeze();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "side squeeze alarm tests passed." << std::endl;
  return 0;
}
