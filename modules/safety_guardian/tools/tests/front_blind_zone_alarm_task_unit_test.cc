/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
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
  return config;
}

Frame MakeFrame() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  return frame;
}

WorldModelObstacle MakeObstacle(uint32_t id, bool in_blind_zone) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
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

bool RunTimes(FrontBlindZoneAlarmTask* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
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
  ExpectTrue(FindClassified(frame, RiskHazardClass::FRONT_BLIND_ZONE) != nullptr,
             "blind zone should write classified evidence");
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

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestLatchesAfterThreeFrames();
  deepway::safety_guardian::TestOutsideRegionIgnored();
  deepway::safety_guardian::TestMissedFrameResetsCount();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "front blind zone alarm tests passed." << std::endl;
  return 0;
}
