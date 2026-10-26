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
                                               double threshold = 0.12) {
  SafetyGuardianConfig config;
  config.risk.min_obstacle_tracking_time_for_upgrade_sec = threshold;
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

WorldModelObstacle MakeTarget(uint32_t id, Type type, double track_age) {
  WorldModelObstacle target;
  target.id = id;
  target.type = type;
  target.tracking_time = track_age;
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

void TestThresholdsAndInvalidTrackingTime() {
  for (Type type : {Type::VEHICLE, Type::PEDESTRIAN, Type::BICYCLE}) {
    for (double age : {0.0, 0.036436, 0.12, 0.120001, 2.0, -1.0,
                       std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()}) {
      for (RiskSeverity severity : {RiskSeverity::WARNING,
                                    RiskSeverity::IMMINENT,
                                    RiskSeverity::CRITICAL}) {
        RiskAssessmentTask task(MakeInjector());
        auto target = MakeTarget(95594, type, age);
        Frame frame = MakeFrame(1.0, {target});
        auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
        ledger->AddEvidence(MakeEvidence(target, RiskType::FRONT_VRU, severity));
        Run(&task, &frame);
        const auto& evidence = ledger->evidences().front();
        const bool allowed = std::isfinite(age) && age > 0.12;
        Expect(evidence.severity == (allowed ? severity : RiskSeverity::WARNING),
               "vehicle / VRU severity obeys the strict finite track-age gate");
        if (!allowed && severity >= RiskSeverity::IMMINENT) {
          Expect(!evidence.suggested_action.target_deceleration_mps2 &&
                     !evidence.suggested_action.min_lateral_offset_m &&
                     evidence.suggested_action.lateral_not_action ==
                         LateralNotAction::NONE &&
                     evidence.suggested_action.lon_not_action ==
                         LonNotAction::NONE,
                 "downgraded evidence has no residual control suggestions");
        }
      }
    }
  }
  RiskAssessmentTask task(MakeInjector(false, 0.2));
  const auto target = MakeTarget(1, Type::VEHICLE, 0.15);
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
  const auto short_track = MakeTarget(95594, Type::PEDESTRIAN, 0.036436);
  const auto mature = MakeTarget(123, Type::VEHICLE, 2.0);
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
}

void TestExcludedSourcesAndGeometry() {
  for (int kind = 0; kind < 8; ++kind) {
    auto target = MakeTarget(1, Type::VEHICLE, 0.0);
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

void TestObserverCannotBypassTrackingTime() {
  for (double age : {0.036436, 2.0}) {
    RiskAssessmentTask task(MakeInjector(true));
    const auto target = MakeTarget(95594, Type::PEDESTRIAN, age);
    Frame seed = MakeFrame(1.0, {target});
    seed.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        MakeEvidence(target, RiskType::FRONT_VRU, RiskSeverity::WARNING));
    Run(&task, &seed);
    Frame rising = MakeFrame(1.1, {target}, true);
    Run(&task, &rising);
    const auto& evidence =
        rising.safety_codriver_model().risk_ledger.evidences().front();
    const bool mature = age > 0.12;
    Expect(evidence.severity == (mature ? RiskSeverity::IMMINENT
                                     : RiskSeverity::WARNING) &&
               evidence.upgraded_by_observer_emergency == mature,
           "observer confirmation respects each target's tracking time");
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

int main() {
  using namespace deepway::safety_guardian;
  TestThresholdsAndInvalidTrackingTime();
  TestPerTargetAndNearEvidence();
  TestExcludedSourcesAndGeometry();
  TestObserverCannotBypassTrackingTime();
  if (failures != 0) return 1;
  std::cout << "obstacle tracking time gate tests passed." << std::endl;
  return 0;
}
