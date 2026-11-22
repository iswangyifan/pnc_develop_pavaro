/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/scene/scene_context.h"
#include "tasks/builders/scene/scene_recognition_task.h"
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

void ExpectEqualInt(int actual, int expected, const std::string& message) {
  if (actual != expected) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

std::shared_ptr<DependencyInjector> MakeInjector() {
  SafetyGuardianConfig config;
  config.scene_recognition.enabled = true;
  config.scene_recognition.topic_timeout_sec = 1.0;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

// Helper to build an InputSnapshot with a map_mark message.
InputSnapshot MakeMapInput(double msg_time_sec, double now_sec,
                           uint32_t toll_state, int32_t toll_dist,
                           uint32_t int_state, int32_t int_dist,
                           uint32_t ramp_state, int32_t ramp_dist,
                           uint32_t tunnel_state, int32_t tunnel_dist) {
  InputSnapshot snap;
  snap.map_mark_info.received = true;
  snap.map_mark_info.last_receive_time_sec = msg_time_sec;
  snap.map_mark_snapshot.has_message = true;
  snap.map_mark_snapshot.timestamp_sec = msg_time_sec;
  snap.map_mark_snapshot.toll.has_field = true;
  snap.map_mark_snapshot.toll.warning_state = toll_state;
  snap.map_mark_snapshot.toll.distance = toll_dist;
  snap.map_mark_snapshot.intersection.has_field = true;
  snap.map_mark_snapshot.intersection.warning_state = int_state;
  snap.map_mark_snapshot.intersection.distance = int_dist;
  snap.map_mark_snapshot.ramp.has_field = true;
  snap.map_mark_snapshot.ramp.warning_state = ramp_state;
  snap.map_mark_snapshot.ramp.distance = ramp_dist;
  snap.map_mark_snapshot.tunnel.has_field = true;
  snap.map_mark_snapshot.tunnel.warning_state = tunnel_state;
  snap.map_mark_snapshot.tunnel.distance = tunnel_dist;
  (void)now_sec;
  return snap;
}

SceneContext ExecuteTask(const InputSnapshot& input, double now_sec) {
  Frame frame;
  frame.Init(1, now_sec, input);
  GuardianOutput output;
  SceneRecognitionTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "SceneRecognitionTask should succeed");
  return frame.world_model().scene_context;
}

// Test: individual scene APPROACH/ON/EXIT mapping.
void TestIndividualSceneMapping() {
  const double now = 100.0;
  const double msg_time = 100.0;

  // Toll APPROACH
  {
    auto snap = MakeMapInput(msg_time, now, 1, 50, 0, 0, 0, 0, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectTrue(ctx.valid, "toll APPROACH context should be valid");
    ExpectEqualInt(static_cast<int>(ctx.toll_station.state),
                   static_cast<int>(SceneState::APPROACH),
                   "toll should be APPROACH");
    ExpectTrue(ctx.toll_station.distance_valid,
               "toll distance should be valid");
  }

  // Intersection ON
  {
    auto snap = MakeMapInput(msg_time, now, 0, 0, 2, 0, 0, 0, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectEqualInt(static_cast<int>(ctx.intersection.state),
                   static_cast<int>(SceneState::ON),
                   "intersection should be ON");
  }

  // Ramp EXIT
  {
    auto snap = MakeMapInput(msg_time, now, 0, 0, 0, 0, 3, 20, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectEqualInt(static_cast<int>(ctx.ramp.state),
                   static_cast<int>(SceneState::EXIT),
                   "ramp should be EXIT");
  }

  // Tunnel UNKNOWN (INVALID state)
  {
    auto snap = MakeMapInput(msg_time, now, 0, 0, 0, 0, 0, 0, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectEqualInt(static_cast<int>(ctx.tunnel.state),
                   static_cast<int>(SceneState::UNKNOWN),
                   "tunnel should be UNKNOWN");
    ExpectEqualInt(static_cast<int>(ctx.toll_station.state),
                   static_cast<int>(SceneState::UNKNOWN),
                   "toll should be UNKNOWN when INVALID");
  }
}

// Test: primary scene selection by state priority ON > APPROACH > EXIT.
void TestPrimarySceneByStatePriority() {
  const double now = 100.0;
  const double msg_time = 100.0;

  // Toll ON should beat Intersection APPROACH
  {
    auto snap = MakeMapInput(msg_time, now, 2, 0, 1, 30, 0, 0, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectEqualInt(static_cast<int>(ctx.primary_scene),
                   static_cast<int>(SceneType::TOLL_STATION),
                   "primary should be TOLL_STATION (ON > APPROACH)");
    ExpectEqualInt(static_cast<int>(ctx.primary_state),
                   static_cast<int>(SceneState::ON),
                   "primary state should be ON");
  }

  // Intersection APPROACH should beat Ramp EXIT
  {
    auto snap = MakeMapInput(msg_time, now, 0, 0, 1, 30, 3, 20, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectEqualInt(static_cast<int>(ctx.primary_scene),
                   static_cast<int>(SceneType::INTERSECTION),
                   "primary should be INTERSECTION (APPROACH > EXIT)");
    ExpectEqualInt(static_cast<int>(ctx.primary_state),
                   static_cast<int>(SceneState::APPROACH),
                   "primary state should be APPROACH");
  }

  // All EXIT: nearest valid distance wins
  {
    auto snap = MakeMapInput(msg_time, now, 3, 100, 3, 50, 3, 200, 3, 30);
    auto ctx = ExecuteTask(snap, now);
    ExpectEqualInt(static_cast<int>(ctx.primary_scene),
                   static_cast<int>(SceneType::TUNNEL),
                   "primary should be TUNNEL (nearest in EXIT)");
    ExpectTrue(ctx.primary_distance_valid,
               "primary distance should be valid");
    ExpectTrue(ctx.primary_distance_m == 30.0,
               "primary distance should be 30");
  }

  // Same state, same distance: stable tie-break TOLL > INTERSECTION > RAMP > TUNNEL
  {
    auto snap = MakeMapInput(msg_time, now, 1, 50, 1, 50, 1, 50, 1, 50);
    auto ctx = ExecuteTask(snap, now);
    ExpectEqualInt(static_cast<int>(ctx.primary_scene),
                   static_cast<int>(SceneType::TOLL_STATION),
                   "primary should be TOLL_STATION (tie-break)");
  }
}

// Test: invalid map input (missing, stale, invalid enum, negative distance)
void TestInvalidMapInput() {
  const double now = 100.0;

  // No message received
  {
    InputSnapshot snap;
    snap.map_mark_info.received = false;
    Frame frame;
    frame.Init(1, now, snap);
    GuardianOutput output;
    SceneRecognitionTask task(MakeInjector());
    ExpectTrue(task.Execute(&frame, &output), "task should succeed with no input");
    auto ctx = frame.world_model().scene_context;
    ExpectTrue(!ctx.valid, "context should be invalid with no message");
    ExpectEqualInt(static_cast<int>(ctx.toll_station.state),
                   static_cast<int>(SceneState::UNKNOWN),
                   "toll should be UNKNOWN with no message");
    ExpectEqualInt(static_cast<int>(ctx.primary_state),
                   static_cast<int>(SceneState::UNKNOWN),
                   "primary should be UNKNOWN with no message");
  }

  // Stale message (timeout)
  {
    auto snap = MakeMapInput(90.0, now, 2, 50, 0, 0, 0, 0, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectTrue(!ctx.valid, "context should be invalid when stale");
  }

  // Invalid enum value (>3)
  {
    auto snap = MakeMapInput(now, now, 5, 50, 0, 0, 0, 0, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectTrue(!ctx.valid, "context should be invalid with out-of-range enum");
  }

  // Negative distance
  {
    auto snap = MakeMapInput(now, now, 1, -10, 0, 0, 0, 0, 0, 0);
    auto ctx = ExecuteTask(snap, now);
    ExpectTrue(!ctx.valid,
               "context should be invalid with negative distance");
    ExpectTrue(!ctx.toll_station.distance_valid,
               "toll distance should be invalid when negative");
  }

  // But ContextBuild should not fail (task returns true)
  {
    InputSnapshot snap;
    snap.map_mark_info.received = false;
    Frame frame;
    frame.Init(1, now, snap);
    GuardianOutput output;
    SceneRecognitionTask task(MakeInjector());
    ExpectTrue(task.Execute(&frame, &output),
               "task should succeed even with invalid input");
  }
}

// Test: task disabled leaves invalid context.
void TestDisabledTask() {
  SafetyGuardianConfig config;
  config.scene_recognition.enabled = false;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);

  const double now = 100.0;
  auto snap = MakeMapInput(now, now, 2, 50, 1, 30, 0, 0, 0, 0);
  Frame frame;
  frame.Init(1, now, snap);
  GuardianOutput output;
  SceneRecognitionTask task(injector);
  ExpectTrue(task.Execute(&frame, &output),
             "task should succeed when disabled");
  auto ctx = frame.world_model().scene_context;
  ExpectTrue(!ctx.valid, "context should be invalid when disabled");
  ExpectEqualInt(static_cast<int>(ctx.toll_station.state),
                 static_cast<int>(SceneState::UNKNOWN),
                 "toll should be UNKNOWN when disabled");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(scene_recognition_task_unit_test, TestIndividualSceneMapping) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestIndividualSceneMapping();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(scene_recognition_task_unit_test, TestPrimarySceneByStatePriority) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPrimarySceneByStatePriority();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(scene_recognition_task_unit_test, TestInvalidMapInput) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInvalidMapInput();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(scene_recognition_task_unit_test, TestDisabledTask) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDisabledTask();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

