/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config_loader.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/planning_path_collision.h"
#include "common/frame/frame.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "tasks/risk/collision/front_vru_collision_alarm_task.h"

namespace deepway {
namespace safety_guardian {
namespace {

int failures = 0;
constexpr uint32_t kTarget = 817568;

void Check(bool ok, const char *message) {
  if (!ok) {
    ++failures;
    std::cerr << "[FAILED] " << message << '\n';
  }
}

Frame MakeFrame(uint64_t sequence, double speed, bool tight_curve,
                double target_y = 0.55, bool stopped_plan = false,
                bool stale_prediction = false, bool include_target = true) {
  const double now = 10.0 + sequence * 0.1;
  InputSnapshot input;
  input.prediction = {true, stale_prediction ? now - 2.0 : now};
  input.planning = {true, now};
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = now;
  std::vector<WorldModelTrajectoryPoint> plan;
  for (int i = 0; i <= 20; ++i) {
    PlanningTrajectoryPointSnapshot p;
    p.relative_time = i * 0.2;
    p.x = stopped_plan ? 0.0 : i * 0.6;
    p.v = stopped_plan ? 0.0 : 3.0;
    p.kappa = tight_curve ? 0.07 : 0.0;
    input.planning_snapshot.trajectory_points.push_back(p);
    WorldModelTrajectoryPoint q;
    q.x = p.x;
    q.s = p.x;
    q.v = p.v;
    q.kappa = p.kappa;
    q.relative_time = p.relative_time;
    plan.push_back(q);
  }
  Frame frame;
  frame.Init(sequence, now, input);
  frame.mutable_input_health()->observation_ready = true;
  auto *ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = speed;
  ego->state.world_heading = 0.0;
  SafetyGuardianConfig config;
  BuildEgoPredictedFromTimedTrajectory(
      *ego, plan, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, &ego->planning_ego_predicted_trajectory);
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = speed;
  motion.acceleration_mps2 = -0.22;
  BuildEgoPredictedTrajectory(
      *ego, plan, motion, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, &ego->ego_predicted_trajectory);
  auto *world = frame.mutable_world_model();
  world->valid = true;
  world->has_processed_prediction_obstacles = true;
  if (include_target) {
    WorldModelObstacle obstacle;
    obstacle.id = kTarget;
    obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
    obstacle.x = 7.526572;
    obstacle.y = target_y;
    obstacle.heading = 1.456391;
    obstacle.length = 0.685368;
    obstacle.width = 0.740628;
    obstacle.is_static = true;
    obstacle.is_debug_obstacle = 1;
    obstacle.fusion_state = 11;
    world->processed_prediction_obstacles.push_back(obstacle);
  }
  return frame;
}

void AddFrontRisk(Frame *frame,
                  RiskSeverity severity = RiskSeverity::CRITICAL) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VRU;
  evidence.severity = severity;
  evidence.reason = "front_vru_collision";
  ObstacleCollisionDetails details;
  details.obstacle_id = kTarget;
  details.target_id = std::to_string(kTarget);
  details.direction = RiskDirection::FRONT;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

struct Runner {
  std::shared_ptr<DependencyInjector> injector =
      std::make_shared<DependencyInjector>();
  TrajectorySearchTask search{injector};
  TrajectoryTrackingTask tracking{injector};
  Runner() {
    injector->internal()->Init();
    injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
    injector->internal()->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
  }
  GuardianOutput Run(Frame *frame, bool released = true) {
    GuardianOutput output;
    Check(search.Execute(frame, &output), "search executes");
    Check(tracking.Execute(frame, &output), "tracking executes");
    if (!released) output.decelerate_isvalid = false;
    RecordForwardBrakeForStopHold(*frame, output, injector->internal().get());
    return output;
  }
  void Arm(bool tight_curve = true, bool released = true) {
    auto frame = MakeFrame(1, 0.8, tight_curve);
    AddFrontRisk(&frame);
    Run(&frame, released);
  }
};

void TestRetainsBrakeAcrossLowSpeedRiskReset() {
  for (bool tight : {false, true}) {
    Runner runner;
    runner.Arm(tight);
    Check(runner.injector->internal()->forward_stop_hold.armed,
          "released front brake arms stop hold");
    FrontVruCollisionAlarmTask alarm(runner.injector);
    uint64_t sequence = 2;
    for (double speed : {0.177, 0.142144, 0.0, 0.07, 0.18, 0.3, 0.0}) {
      auto frame = MakeFrame(sequence++, speed, tight);
      Check(alarm.Execute(&frame, nullptr), "low-speed front risk executes");
      Check(
          frame.safety_codriver_model().risk_ledger.evidences().empty(),
          "reproduce risk disappearance after speed gate/collision clearance");
      const auto output = runner.Run(&frame);
      Check(output.decelerate_isvalid &&
                std::fabs(output.decelerate + 2.0) < 1e-6,
            "low-speed risk disappearance must retain default -2 brake");
      Check(
          output.reason.find("forward stop hold") != std::string::npos,
          "retained action reports stop hold instead of tight-curve admission");
      const auto &evidence =
          frame.safety_codriver_model().risk_ledger.evidences();
      Check(evidence.empty() && !output.controlling_evidence_id.empty(),
            "hold references original brake evidence without mutating risk "
            "ledger");
    }
  }
}

void TestNoHoldWithoutReleasedFrontBrake() {
  Runner unarmed;
  auto frame = MakeFrame(2, 0.14, true);
  AddFrontRisk(&frame, RiskSeverity::WARNING);
  Check(!unarmed.Run(&frame).decelerate_isvalid,
        "ordinary warning must not start a stop hold");
  Runner suppressed;
  suppressed.Arm(true, false);
  Check(!suppressed.injector->internal()->forward_stop_hold.armed,
        "suppressed brake must not arm hold");
  auto next = MakeFrame(2, 0.14, true);
  Check(!suppressed.Run(&next).decelerate_isvalid,
        "no hold from a brake rejected by output guards");
}

void TestReleaseRequiresTargetAndStartupClear() {
  Runner runner;
  runner.Arm();
  auto stopped = MakeFrame(2, 0.0, true, 0.55, true);
  stopped.mutable_world_model()->processed_prediction_obstacles.front().x = 8.4;
  Check(!PlanningPathHasImminentCollision(
            stopped, runner.injector->internal()->config()),
        "stationary plan itself has no predicted overlap");
  Check(runner.Run(&stopped).decelerate_isvalid,
        "stationary plan cannot release while original target remains near "
        "front");

  auto stale = MakeFrame(3, 0.0, true, 4.0, false, true);
  Check(runner.Run(&stale).decelerate_isvalid,
        "stale obstacle input cannot confirm a safe release");
  auto missing_plan = MakeFrame(4, 0.0, true, 4.0);
  missing_plan.mutable_ego_model()->planning_ego_predicted_trajectory = {};
  Check(runner.Run(&missing_plan).decelerate_isvalid,
        "missing planning cannot confirm release");

  auto other_blocked = MakeFrame(5, 0.0, true, 4.0);
  auto other =
      other_blocked.world_model().processed_prediction_obstacles.front();
  other.id = 123;
  other.y = 0.0;
  other_blocked.mutable_world_model()->processed_prediction_obstacles.push_back(
      other);
  Check(runner.Run(&other_blocked).decelerate_isvalid,
        "target moved away but another startup collision retains brake");

  for (uint64_t sequence = 6; sequence <= 8; ++sequence) {
    auto clear = MakeFrame(sequence, 0.0, true, 4.0);
    auto output = runner.Run(&clear);
    Check(output.decelerate_isvalid == (sequence < 8),
          "release only on the third consecutive target/plan clear frame");
  }
  Check(
      runner.injector->internal()->search_fsm_state() == SearchFsmState::IDLE &&
          !runner.injector->internal()->forward_stop_hold.armed,
      "safe release clears stop-hold memory");
}

void TestMissingTargetFreshInputAndReset() {
  Runner runner;
  runner.Arm();
  for (uint64_t sequence = 2; sequence <= 4; ++sequence) {
    auto clear = MakeFrame(sequence, 0.0, true, 0.0, false, false, false);
    Check(runner.Run(&clear).decelerate_isvalid == (sequence < 4),
          "fresh repeated target disappearance and clear plan allow release");
  }
  Runner reset;
  reset.Arm();
  reset.injector->internal()->reset_search_fsm();
  Check(!reset.injector->internal()->forward_stop_hold.armed,
        "reset cannot carry old brake into a new episode");
}

void TestHoldCapabilityAndInterruptedRelease() {
  Runner runner;
  runner.Arm();
  auto overlap = MakeFrame(2, 0.0, true);
  overlap.mutable_world_model()->processed_prediction_obstacles.front().x = 5.8;
  auto *limits = &overlap.mutable_ego_model()->capability_limits;
  limits->valid = true;
  limits->max_brake_deceleration_mps2 = -0.4;
  limits->min_allowed_decelerate_mps2 = -0.4;
  auto output = runner.Run(&overlap);
  Check(output.decelerate_isvalid && std::fabs(output.decelerate + 0.4) < 1e-6,
        "partly overlapping target retains brake within capability cap");

  auto clear_once = MakeFrame(3, 0.0, true, 4.0);
  Check(runner.Run(&clear_once).decelerate_isvalid,
        "one clear frame still holds");
  auto blocked_again = MakeFrame(4, 0.0, true);
  Check(runner.Run(&blocked_again).decelerate_isvalid,
        "target returning resets release confirmation");
  for (uint64_t sequence = 5; sequence <= 7; ++sequence) {
    auto clear = MakeFrame(sequence, 0.0, true, 4.0);
    Check(runner.Run(&clear).decelerate_isvalid == (sequence < 7),
          "interrupted release requires a new three-frame confirmation");
  }

  Runner calibrated;
  auto config = calibrated.injector->internal()->config();
  config.lon_brake.stop_hold_decel_mps2 = 0.6;
  calibrated.injector->internal()->set_config(config);
  calibrated.Arm();
  auto held = MakeFrame(2, 0.0, true);
  output = calibrated.Run(&held);
  Check(output.decelerate_isvalid && std::fabs(output.decelerate + 0.6) < 1e-6,
        "holding calibration below intelligent-brake floor is respected");
}

void TestConfiguration() {
  const std::string path = "/tmp/forward_stop_hold_unit_test.conf";
  for (const auto &text : {"lon_brake.stop_hold_enter_speed_mps = "
                           "0.7\nlon_brake.stop_hold_decel_mps2 = 1.3\n"
                           "lon_brake.stop_hold_release_margin_m = 1.5\n",
                           "lon_brake.stop_hold_decel_mps2 = 0\n",
                           "lon_brake.stop_hold_enter_speed_mps = -1\n",
                           "lon_brake.stop_hold_release_margin_m = -1\n"}) {
    {
      std::ofstream file(path);
      file << text;
    }
    SafetyGuardianConfig config;
    std::string error;
    const bool valid = LoadSafetyGuardianConfig(path, &config, &error);
    if (config.lon_brake.stop_hold_enter_speed_mps == 0.7) {
      Check(valid && config.lon_brake.stop_hold_decel_mps2 == 1.3 &&
                config.lon_brake.stop_hold_release_margin_m == 1.5,
            "stop-hold calibration loads");
    } else {
      Check(!valid && !error.empty(),
            "invalid stop-hold calibration is rejected");
    }
  }
  std::remove(path.c_str());
}

void TestReappearingRiskCannotWeakenStopHold() {
  for (bool tight : {false, true}) {
    Runner runner;
    auto config = runner.injector->internal()->config();
    config.lon_brake.safety_dist_speed_kph = {0.0, 10.0};
    config.lon_brake.safety_dist_m = {3.0, 3.0};
    config.lon_brake.response_time_sec = 0.5;
    runner.injector->internal()->set_config(config);
    runner.Arm(tight);

    // Frame 483: an IMMINENT front VRU reappears at 0.304905 m/s.
    // Its a_req is only about 0.177 m/s^2, so ordinary intelligent braking
    // requests the 1 m/s^2 floor. An already armed stop hold must keep 2.
    auto weak = MakeFrame(2, 0.304905, tight, 1.210673);
    auto &obstacle =
        weak.mutable_world_model()->processed_prediction_obstacles.front();
    obstacle.x = 10.006106;
    obstacle.length = 0.712849;
    obstacle.width = 0.691286;
    obstacle.vx = 0.132996;
    obstacle.vy = 0.006060;
    obstacle.ax = 0.301488;
    obstacle.ay = -0.928447;
    obstacle.has_acceleration = true;
    obstacle.sl_coordinate.SL_s = 9.597947;
    obstacle.sl_coordinate.SL_l = -1.593664;
    AddFrontRisk(&weak, RiskSeverity::IMMINENT);
    auto output = runner.Run(&weak);
    Check(
        output.decelerate_isvalid && std::fabs(output.decelerate + 2.0) < 1e-6,
        "reappearing weak front risk must not reduce stop hold from -2 to -1");
    Check(std::fabs(weak.safety_codriver_model()
                        .action_workspace.selected_trajectory()
                        .deceleration_mps2 -
                    2.0) < 1e-6,
          "selected trajectory and actual stop-hold command stay consistent");
    const auto& response = weak.safety_codriver_model()
                               .action_workspace.selected_trajectory().points;
    Check(!response.empty() &&
              std::fabs(response.front().acceleration + 2.0) < 1e-6,
          "response trajectory must use the same -2 deceleration as the command");

    auto strong = MakeFrame(3, 0.3, tight);
    auto &braking_target =
        strong.mutable_world_model()->processed_prediction_obstacles.front();
    braking_target.has_acceleration = true;
    braking_target.ax = -3.0;
    AddFrontRisk(&strong);
    output = runner.Run(&strong);
    Check(output.decelerate_isvalid && output.decelerate < -3.0,
          "stop hold must preserve stronger imminent braking");

    auto disappeared = MakeFrame(4, 0.14, tight);
    output = runner.Run(&disappeared);
    Check(
        output.decelerate_isvalid && std::fabs(output.decelerate + 2.0) < 1e-6,
        "risk disappearing again returns to -2 stop hold");
  }
}

void TestLongitudinalReleaseMargin() {
  Runner runner;
  auto config = runner.injector->internal()->config();
  config.lon_brake.safety_dist_speed_kph = {0.0, 10.0};
  config.lon_brake.safety_dist_m = {3.0, 3.0};
  runner.injector->internal()->set_config(config);
  runner.Arm();
  auto at_gap = [&](uint64_t sequence, double buffered_gap) {
    auto frame = MakeFrame(sequence, 0.0, true, 0.0, true);
    auto &obstacle =
        frame.mutable_world_model()->processed_prediction_obstacles.front();
    obstacle.heading = 0.0;
    obstacle.length = 0.6;
    obstacle.width = 0.6;
    obstacle.x = config.ego_geometry.ego_front_offset_m + buffered_gap +
                 obstacle.length * 0.5 +
                 PredictionObstacleBufferM(config.prediction_obstacle_collision,
                                           obstacle);
    return frame;
  };
  for (uint64_t sequence = 2; sequence <= 5; ++sequence) {
    auto frame = at_gap(sequence, sequence == 2 ? 3.01 : 3.99);
    Check(runner.Run(&frame).decelerate_isvalid &&
              runner.injector->internal()->planning_clear_exit_count() == 0,
          "3m safety gap plus 1m margin retains brake until target clears 4m");
  }
  auto clear_once = at_gap(6, 4.01);
  Check(runner.Run(&clear_once).decelerate_isvalid,
        "clearing release margin once still retains brake");
  auto returns = at_gap(7, 3.99);
  Check(runner.Run(&returns).decelerate_isvalid &&
            runner.injector->internal()->planning_clear_exit_count() == 0,
        "returning inside release margin resets confirmation");
  for (uint64_t sequence = 8; sequence <= 10; ++sequence) {
    auto clear = at_gap(sequence, 4.01);
    Check(runner.Run(&clear).decelerate_isvalid == (sequence < 10),
          "target beyond 4m with safe plan releases after three clear frames");
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  using namespace deepway::safety_guardian;
  TestRetainsBrakeAcrossLowSpeedRiskReset();
  TestNoHoldWithoutReleasedFrontBrake();
  TestReleaseRequiresTargetAndStartupClear();
  TestMissingTargetFreshInputAndReset();
  TestHoldCapabilityAndInterruptedRelease();
  TestLongitudinalReleaseMargin();
  TestReappearingRiskCannotWeakenStopHold();
  TestConfiguration();
  if (failures == 0) std::cout << "forward stop hold tests passed\n";
  return failures == 0 ? 0 : 1;
}
