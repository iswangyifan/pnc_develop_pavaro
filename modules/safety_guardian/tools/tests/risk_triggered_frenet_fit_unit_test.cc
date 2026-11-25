/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/world/risk_triggered_frenet_fit.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"
#include "gtest/gtest.h"

namespace sg = deepway::safety_guardian;
namespace {
int failures = 0;

void Check(bool condition, const char* message) {
  if (!condition) {
    ++failures;
    std::cerr << "[FAILED] " << message << '\n';
  }
}

sg::WorldModelObstacle XyCollision() {
  sg::WorldModelObstacle o;
  o.id = 89087;
  o.tracking_times = 3;
  o.has_measurement_timestamp = true;
  o.measurement_timestamp_sec = 10.0;
  o.collision_prediction_source = "history_xy";
  o.collision_info.evaluated = true;
  o.collision_info.has_collision = true;
  return o;
}

void TestRequestLifecycle() {
  sg::RiskTriggeredFrenetFit requests;
  auto o = XyCollision();
  requests.BeginFrame(1, 10.0, {o}, 0.5);
  requests.Observe(o, 1, 10.0);
  Check(!requests.ShouldForce(o.id, 1, 10.0, 0.5),
        "collision does not change the current sequence's fit");
  requests.BeginFrame(2, 10.125, {o}, 0.5);
  Check(requests.ShouldForce(o.id, 2, 10.125, 0.5),
        "XY collision arms the next sequence");
  Check(!requests.ShouldForce(89161, 2, 10.125, 0.5),
        "requests are isolated by target ID");
  o.collision_prediction_source = "history_frenet";
  requests.Observe(o, 2, 10.125);
  requests.BeginFrame(3, 10.625, {o}, 0.5);
  Check(requests.ShouldForce(o.id, 3, 10.625, 0.5),
        "continuing Frenet collision refreshes the full half-second hold");
  requests.BeginFrame(4, 10.75, {o}, 0.5);
  Check(!requests.ShouldForce(o.id, 4, 10.75, 0.5),
        "request expires after collisions stop");

  for (int reset = 0; reset < 5; ++reset) {
    requests.Reset();
    o = XyCollision();
    requests.BeginFrame(10, 10.0, {o}, 0.5);
    requests.Observe(o, 10, 10.0);
    if (reset == 0) requests.BeginFrame(11, 10.125, {}, 0.5);
    if (reset == 1) {
      o.tracking_times = 1;
      requests.BeginFrame(11, 10.125, {o}, 0.5);
    }
    if (reset == 2) {
      o.measurement_timestamp_sec = 9.0;
      requests.BeginFrame(11, 10.125, {o}, 0.5);
    }
    if (reset == 3) requests.BeginFrame(11, 9.0, {o}, 0.5);
    if (reset == 4) requests.BeginFrame(1, 10.125, {o}, 0.5);
    Check(!requests.ShouldForce(o.id, 12, 10.25, 0.5),
          "absence, track restart, and time/sequence rollback clear requests");
  }
  requests.Reset();
  o = XyCollision();
  o.collision_prediction_source = "kinematic";
  requests.Observe(o, 1, 10.0);
  Check(!requests.ShouldForce(o.id, 2, 10.125, 0.5),
        "native-kinematic collisions do not arm history fitting");
  o.collision_prediction_source = "history_xy";
  o.collision_info.has_collision = false;
  requests.Observe(o, 1, 10.0);
  Check(!requests.ShouldForce(o.id, 2, 10.125, 0.5),
        "collision-free XY targets do not arm history fitting");
}

class Harness {
 public:
  Harness() : injector_(std::make_shared<sg::DependencyInjector>()),
              process_(injector_), collision_(injector_) {
    injector_->internal()->Init();
    config_.prediction_obstacle_collision.obstacle_trajectory_source = "history_fit";
    config_.prediction_obstacle_collision.obstacle_direction_source =
        sg::ObstacleDirectionSource::kFitted;
    config_.prediction_obstacle_processing.drop_radar_only = false;
    injector_->internal()->set_config(config_);
  }

  sg::Frame Process(double age, double speed = 2.0, bool reference = true,
                    bool present = true) {
    const double t = 10.0 + age;
    sg::InputSnapshot input;
    input.reference_line_snapshot.has_message = reference;
    input.reference_line_snapshot.timestamp_sec = t;
    if (reference) {
      sg::LaneLineSnapshot line;
      line.id = "lead";
      line.type = "REFERENCE_LINE_LEAD_VEHICLE";
      for (int x = -100; x <= 200; ++x) {
        sg::LanePointSnapshot p;
        p.x = x;
        line.points.push_back(p);
      }
      input.reference_line_snapshot.lines.push_back(line);
    }
    sg::Frame frame;
    frame.Init(++sequence_, t, input);
    auto* ego = frame.mutable_ego_model();
    ego->has_state = true;
    ego->state.valid = true;
    ego->state.speed_mps = 10.0;
    ego->state.world_x = 10.0 * age;
    auto* world = frame.mutable_world_model();
    world->valid = true;
    world->has_prediction_obstacles = present;
    if (present) {
      sg::WorldModelObstacle o;
      o.id = 89087;
      o.type = sg::WorldModelObstacle::ObstacleType::VEHICLE;
      o.length = 4.0;
      o.width = 2.0;
      o.x = 20.0 + (speed - 10.0) * age;
      o.y = 8.0;
      o.vx = speed;
      o.vy = 0.0;
      o.is_debug_obstacle = 1;
      o.fusion_state = 1;
      o.tracking_times = 3 + static_cast<uint32_t>(std::lround(age / 0.125));
      world->prediction_obstacles.push_back(o);
    }
    sg::GuardianOutput output;
    Check(process_.Execute(&frame, &output), "context processing succeeds");
    return frame;
  }

  void Collide(sg::Frame* frame, bool hit = true) {
    const auto& o = frame->world_model().processed_prediction_obstacles.front();
    auto* ego_path = &frame->mutable_ego_model()->ego_predicted_trajectory;
    ego_path->trajectory_valid = true;
    sg::EgoPredictedTrajectorySample sample;
    sample.relative_time = 1.0;
    sample.x = o.x + o.native_vx;
    sample.y = o.y + (hit ? 0.0 : 100.0);
    sample.tractor_polygon = {{sample.x - 1, sample.y - 1},
                              {sample.x + 1, sample.y - 1},
                              {sample.x + 1, sample.y + 1},
                              {sample.x - 1, sample.y + 1}};
    ego_path->trajectory_samples.push_back(sample);
    sg::GuardianOutput output;
    Check(collision_.Execute(frame, &output), "collision stage succeeds");
    Check(frame->world_model().processed_prediction_obstacles.front()
                  .collision_info.has_collision == hit,
          "collision stage supplies the current-frame collision result");
  }

  sg::Frame Warm(double speed = 2.0) {
    sg::Frame result;
    for (int i = 0; i <= 8; ++i) result = Process(i * 0.125, speed);
    return result;
  }

  void ArmForTest(const sg::Frame& frame) {
    auto target = XyCollision();
    target.tracking_times = 11;
    target.has_measurement_timestamp = false;
    injector_->internal()->risk_triggered_frenet_fit.Observe(
        target, frame.sequence_num(), frame.timestamp_sec());
  }

  void Disable() {
    config_.prediction_obstacle_processing.risk_triggered_frenet_fit_enabled = false;
    injector_->internal()->set_config(config_);
  }

 private:
  std::shared_ptr<sg::DependencyInjector> injector_;
  sg::SafetyGuardianConfig config_;
  sg::PredictionObstacleProcessTask process_;
  sg::PredictionObstacleCollisionTask collision_;
  uint64_t sequence_ = 0;
};

const sg::WorldModelObstacle& Target(const sg::Frame& frame) {
  return frame.world_model().processed_prediction_obstacles.front();
}

void TestCollisionFeedbackPipeline() {
  Harness harness;
  auto frame = harness.Warm();
  Check(Target(frame).collision_prediction_source == "history_xy" &&
            Target(frame).frenet_fit.reason == "outside_roi",
        "ordinary outside-ROI target uses XY fitting");
  harness.Collide(&frame);
  Check(Target(frame).collision_prediction_source == "history_xy",
        "current-frame collision keeps its original prediction");
  auto next = harness.Process(1.125);
  Check(Target(next).frenet_fit.valid && !Target(next).frenet_fit.in_roi &&
            Target(next).frenet_fit.reason == "risk_triggered" &&
            Target(next).collision_prediction_source == "history_frenet",
        "XY collision causes next-frame Frenet fit beyond ordinary ROI");
  harness.Collide(&next);
  for (int i = 10; i <= 14; ++i) {
    auto held = harness.Process(i * 0.125);
    Check(Target(held).collision_prediction_source ==
              (i <= 13 ? "history_frenet" : "history_xy"),
          "Frenet computation holds half a second then returns to normal ROI");
  }

  Harness clear;
  auto no_hit = clear.Warm();
  clear.Collide(&no_hit, false);
  auto not_promoted = clear.Process(1.125);
  Check(Target(not_promoted).collision_prediction_source == "history_xy",
        "collision-free outside-ROI target stays on XY fit");
}

void TestQualityAndResetGatesRemain() {
  for (int mode = 0; mode < 4; ++mode) {
    Harness harness;
    auto frame = harness.Warm(mode == 0 ? 0.5 : 2.0);
    harness.ArmForTest(frame);
    if (mode == 2) harness.Disable();
    if (mode == 3) harness.Process(1.0625, 2.0, true, false);
    auto next = harness.Process(1.125, mode == 0 ? 0.5 : 2.0, mode != 1);
    Check(!Target(next).frenet_fit.valid,
          "risk priority cannot bypass speed, reference, disable or absence gates");
  }
  Harness short_history;
  auto first = short_history.Process(0.0);
  short_history.ArmForTest(first);
  auto second = short_history.Process(0.125);
  Check(!Target(second).frenet_fit.valid &&
            Target(second).collision_prediction_source == "kinematic",
        "promoted target still requires enough historical samples");
}
}  // namespace

static int RunLegacyMain() {
  TestRequestLifecycle();
  TestCollisionFeedbackPipeline();
  TestQualityAndResetGatesRemain();
  if (failures != 0) return 1;
  std::cout << "risk-triggered Frenet fit tests passed\n";
  return 0;
}

TEST(risk_triggered_frenet_fit_unit_test, RunAll) {
  failures = 0;
  EXPECT_EQ(RunLegacyMain(), 0);
}

