/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "tasks/stages/risk_assessment_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

using Type = WorldModelObstacle::ObstacleType;
using SubType = WorldModelObstacle::ObstacleSubType;
int failures = 0;

void Expect(bool condition, const std::string& message) {
  if (!condition) {
    ++failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(bool observer = false,
                                               std::size_t threshold = 2) {
  SafetyGuardianConfig config;
  config.risk.min_obstacle_tracking_times_for_upgrade = threshold;
  config.planning_trajectory_sanity.enabled = false;
  config.planning_monitor.enabled = false;
  config.dynamics_monitor.enabled = false;
  config.prediction_obstacle_collision.collision_enabled = false;
  config.occ_collision.collision_enabled = false;
  config.platoon_safety.enabled = false;
  config.platoon_safety.observer_emergency_confirm_enabled = observer;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

WorldModelObstacle MakeTarget(uint32_t id, Type type, uint32_t tracking_times) {
  WorldModelObstacle target;
  target.id = id;
  target.type = type;
  target.tracking_times = tracking_times;
  target.x = 30.0;
  target.y = -4.0;
  target.is_debug_obstacle = 1;
  target.fusion_state = 1;
  return target;
}

RiskEvidence MakeEvidence(const WorldModelObstacle& target,
                          RiskType type = RiskType::FRONT_VRU,
                          RiskSeverity severity = RiskSeverity::CRITICAL,
                          bool near = false) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = severity;
  if (near) {
    ObstacleNearDetails details;
    details.obstacle_id = target.id;
    details.target_id = std::to_string(target.id);
    details.obstacle_type = static_cast<uint32_t>(target.type);
    details.hit_left = true;
    evidence.details = details;
  } else {
    ObstacleCollisionDetails details;
    details.obstacle_id = target.id;
    details.target_id = std::to_string(target.id);
    details.obstacle_type = static_cast<uint32_t>(target.type);
    details.ttc_sec = 2.3;
    details.req_decel_mps2 = 4.016157;
    evidence.details = details;
  }
  evidence.suggested_action.target_deceleration_mps2 = 4.016157;
  evidence.suggested_action.min_lateral_offset_m = 1.0;
  evidence.suggested_action.lateral_not_action = LateralNotAction::NOT_LEFT;
  evidence.suggested_action.lon_not_action = LonNotAction::NOT_BRAKE;
  return evidence;
}

Frame MakeFrame(double time_sec, const std::vector<WorldModelObstacle>& targets,
                bool emergency_light = false) {
  InputSnapshot input;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_emergency_light_signal(
      emergency_light);
  Frame frame;
  frame.Init(static_cast<uint64_t>(time_sec * 100), time_sec, input);
  frame.mutable_world_model()->prediction_obstacles = targets;
  frame.mutable_world_model()->processed_prediction_obstacles = targets;
  frame.mutable_world_model()->has_processed_prediction_obstacles =
      !targets.empty();
  return frame;
}

void Run(RiskAssessmentTask* task, Frame* frame) {
  GuardianOutput output;
  Expect(task->Execute(frame, &output), "risk assessment executes");
}

void TestTrackingCountThresholds() {
  for (Type type : {Type::VEHICLE, Type::PEDESTRIAN, Type::BICYCLE}) {
    for (uint32_t count : {0U, 1U, 2U, 3U, 100U,
                           std::numeric_limits<uint32_t>::max()}) {
      for (RiskSeverity severity : {RiskSeverity::WARNING,
                                    RiskSeverity::IMMINENT,
                                    RiskSeverity::CRITICAL}) {
        RiskAssessmentTask task(MakeInjector());
        auto target = MakeTarget(95594, type, count);
        Frame frame = MakeFrame(1.0, {target});
        auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
        ledger->AddEvidence(MakeEvidence(target, RiskType::FRONT_VRU, severity));
        Run(&task, &frame);
        const auto& evidence = ledger->evidences().front();
        const bool allowed = count > 2;
        Expect(evidence.severity == (allowed ? severity : RiskSeverity::WARNING),
               "vehicle / VRU severity requires strictly more than two tracks");
        if (!allowed && severity >= RiskSeverity::IMMINENT) {
          Expect(!evidence.suggested_action.target_deceleration_mps2 &&
                     !evidence.suggested_action.min_lateral_offset_m &&
                     evidence.suggested_action.lateral_not_action ==
                         LateralNotAction::NONE &&
                     evidence.suggested_action.lon_not_action ==
                         LonNotAction::NONE,
                 "downgraded evidence has no residual control suggestions");
          const auto* collision =
              std::get_if<ObstacleCollisionDetails>(&evidence.details);
          Expect(collision != nullptr && collision->capped &&
                     collision->cap_reason == "tracking_times",
                 "short track stamps collision capped=tracking_times");
        } else if (allowed || severity < RiskSeverity::IMMINENT) {
          const auto* collision =
              std::get_if<ObstacleCollisionDetails>(&evidence.details);
          Expect(collision != nullptr && !collision->capped,
                 "mature or already-WARNING evidence stays uncapped");
        }
      }
    }
  }
  RiskAssessmentTask task(MakeInjector(false, 4));
  const auto target = MakeTarget(1, Type::VEHICLE, 3);
  Frame frame = MakeFrame(1.0, {target});
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
      MakeEvidence(target));
  Run(&task, &frame);
  Expect(frame.safety_codriver_model().risk_ledger.MaxSeverity() ==
             RiskSeverity::WARNING,
         "configured threshold is used by the risk stage");
}

void TestPerTargetAndNearEvidence() {
  RiskAssessmentTask task(MakeInjector());
  const auto short_track = MakeTarget(95594, Type::PEDESTRIAN, 2);
  auto mature = MakeTarget(123, Type::VEHICLE, 3);
  Frame frame = MakeFrame(1.0, {short_track, mature});
  auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
  ledger->AddEvidence(MakeEvidence(short_track));
  ledger->AddEvidence(MakeEvidence(mature, RiskType::FRONT_VEHICLE));
  ledger->AddEvidence(MakeEvidence(short_track, RiskType::SIDE_VRU,
                                   RiskSeverity::IMMINENT, true));
  Run(&task, &frame);
  Expect(ledger->evidences()[0].severity == RiskSeverity::WARNING &&
             ledger->evidences()[1].severity == RiskSeverity::CRITICAL &&
             ledger->evidences()[2].severity == RiskSeverity::WARNING,
         "short collision / near tracks do not downgrade another mature target");
  const auto* short_collision =
      std::get_if<ObstacleCollisionDetails>(&ledger->evidences()[0].details);
  const auto* mature_collision =
      std::get_if<ObstacleCollisionDetails>(&ledger->evidences()[1].details);
  const auto* short_near =
      std::get_if<ObstacleNearDetails>(&ledger->evidences()[2].details);
  Expect(short_collision != nullptr && short_collision->capped &&
             short_collision->cap_reason == "tracking_times",
         "short collision stamped tracking_times");
  Expect(mature_collision != nullptr && !mature_collision->capped,
         "mature collision uncapped");
  Expect(short_near != nullptr && short_near->capped &&
             short_near->cap_reason == "tracking_times",
         "short near stamped tracking_times");
}

void TestExcludedSourcesAndGeometry() {
  for (int kind = 0; kind < 8; ++kind) {
    auto target = MakeTarget(1, Type::VEHICLE, 0);
    RiskType risk_type = RiskType::FRONT_VEHICLE;
    if (kind == 0) target.type = Type::BARRIER;
    if (kind == 1) target.sub_type = SubType::ST_BARRIER;
    if (kind == 2) target.source = TargetSource::OCC;
    if (kind == 3) risk_type = RiskType::OCC_BODY_COLLISION;
    if (kind == 4) risk_type = RiskType::PLATOON_LEAD_FCW;
    if (kind == 5) target.is_platoon_lead = true;
    if (kind == 6) target.message_source = 1;
    if (kind == 7) target.fusion_state = 8;
    RiskAssessmentTask task(MakeInjector());
    Frame frame = MakeFrame(1.0, {target});
    auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
    ledger->AddEvidence(MakeEvidence(target, risk_type));
    Run(&task, &frame);
    Expect(ledger->evidences().front().severity == RiskSeverity::CRITICAL,
           "OCC, barriers and independent platoon leads retain their severity");
  }
  RiskAssessmentTask task(MakeInjector());
  Frame frame = MakeFrame(1.0, {});
  RiskEvidence road;
  road.type = RiskType::EGO_ROAD_DEPARTURE;
  road.severity = RiskSeverity::IMMINENT;
  road.details = EgoPlanningDetails{};
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(road);
  Run(&task, &frame);
  Expect(frame.safety_codriver_model().risk_ledger.MaxSeverity() ==
             RiskSeverity::IMMINENT,
         "road departure severity is unchanged");
}

void TestRepeatedFramesDoNotIncreaseTrackingCount() {
  RiskAssessmentTask task(MakeInjector());
  const auto target = MakeTarget(96047, Type::VEHICLE, 2);
  for (int i = 0; i < 10; ++i) {
    Frame frame = MakeFrame(1.0 + 0.1 * i, {target});
    auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
    ledger->AddEvidence(MakeEvidence(target, RiskType::FRONT_VEHICLE));
    Run(&task, &frame);
    Expect(ledger->MaxSeverity() == RiskSeverity::WARNING,
           "reprocessing an unchanged upstream count cannot mature a target");
  }
}

void TestObserverCannotBypassTrackingCount() {
  for (uint32_t count : {2U, 3U}) {
    RiskAssessmentTask task(MakeInjector(true));
    const auto target = MakeTarget(95594, Type::PEDESTRIAN, count);
    Frame seed = MakeFrame(1.0, {target});
    seed.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        MakeEvidence(target, RiskType::FRONT_VRU, RiskSeverity::WARNING));
    Run(&task, &seed);
    Frame rising = MakeFrame(1.1, {target}, true);
    Run(&task, &rising);
    const auto& evidence =
        rising.safety_codriver_model().risk_ledger.evidences().front();
    const bool mature = count > 2;
    Expect(evidence.severity == (mature ? RiskSeverity::IMMINENT
                                     : RiskSeverity::WARNING) &&
               evidence.upgraded_by_observer_emergency == mature,
           "observer confirmation respects each target's tracking count");
    Frame missing = MakeFrame(1.2, {}, true);
    Run(&task, &missing);
    Expect(missing.safety_codriver_model().risk_ledger.MaxSeverity() ==
               RiskSeverity::WARNING,
           "held traffic target without a current track cannot upgrade");
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

static int RunLegacyMain() {
  using namespace deepway::safety_guardian;
  TestTrackingCountThresholds();
  TestPerTargetAndNearEvidence();
  TestExcludedSourcesAndGeometry();
  TestRepeatedFramesDoNotIncreaseTrackingCount();
  TestObserverCannotBypassTrackingCount();
  if (failures != 0) return 1;
  std::cout << "obstacle tracking count gate tests passed." << std::endl;
  return 0;
}

TEST(obstacle_tracking_count_gate_unit_test, RunAll) {
  deepway::safety_guardian::failures = 0;
  EXPECT_EQ(RunLegacyMain(), 0);
}

