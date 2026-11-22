/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <memory>
#include <string>

#include "common/ego/escape_predicted_trajectory.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/risk/rear_collision_gate.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/collision/side_squeeze_alarm_task.h"
#include "tasks/stages/risk_assessment_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int failures = 0;

void Check(bool ok, const char* message) {
  if (!ok) {
    ++failures;
    std::cerr << "[FAILED] " << message << '\n';
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(bool observer = false) {
  SafetyGuardianConfig config;
  config.planning_trajectory_sanity.enabled = false;
  config.planning_monitor.enabled = false;
  config.dynamics_monitor.enabled = false;
  config.prediction_obstacle_collision.collision_enabled = false;
  config.occ_collision.collision_enabled = false;
  config.platoon_safety.enabled = false;
  config.platoon_safety.observer_emergency_confirm_enabled = observer;
  config.classified_risk.side_squeeze.consecutive_frames = 1;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

WorldModelObstacle Target(uint32_t id, CollisionContactRegion region) {
  WorldModelObstacle target;
  target.id = id;
  target.type = WorldModelObstacle::ObstacleType::VEHICLE;
  target.tracking_times = 662;
  target.is_debug_obstacle = 1;
  target.fusion_state = 11;
  target.x = 30.0;
  target.y = 10.0;
  target.length = 4.0;
  target.width = 2.0;
  target.collision_info.evaluated = true;
  target.collision_info.has_collision = true;
  target.collision_info.contact_region = region;
  target.collision_info.ttc_sec = 0.0;
  return target;
}

RiskEvidence Evidence(const WorldModelObstacle& target,
                      RiskSeverity severity = RiskSeverity::CRITICAL,
                      bool near = true) {
  RiskEvidence evidence;
  evidence.type = near ? RiskType::SIDE_SQUEEZE : RiskType::FRONT_VEHICLE;
  evidence.severity = severity;
  evidence.evidence_id = std::to_string(target.id);
  if (near) {
    ObstacleNearDetails details;
    details.obstacle_id = target.id;
    details.target_id = std::to_string(target.id);
    details.hit_left = true;
    evidence.details = details;
  } else {
    ObstacleCollisionDetails details;
    details.obstacle_id = target.id;
    details.target_id = std::to_string(target.id);
    details.ttc_sec = 0.0;
    details.longitudinal_distance_m = 1.0;
    evidence.details = details;
  }
  evidence.suggested_action.target_deceleration_mps2 = 3.0;
  evidence.suggested_action.lateral_not_action = LateralNotAction::NOT_LEFT;
  return evidence;
}

Frame MakeFrame(double time_sec = 1.0, bool emergency = false) {
  InputSnapshot input;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_emergency_light_signal(
      emergency);
  Frame frame;
  frame.Init(static_cast<uint64_t>(time_sec * 100), time_sec, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 0.205078;
  frame.mutable_world_model()->has_processed_prediction_obstacles = true;
  return frame;
}

void AddTarget(Frame* frame, const WorldModelObstacle& target) {
  frame->mutable_world_model()->processed_prediction_obstacles.push_back(target);
  frame->mutable_world_model()->prediction_obstacles.push_back(target);
}

void TestContactRegions() {
  for (auto region : {CollisionContactRegion::REAR,
                      CollisionContactRegion::REAR_LEFT,
                      CollisionContactRegion::REAR_RIGHT,
                      CollisionContactRegion::FRONT,
                      CollisionContactRegion::FRONT_LEFT,
                      CollisionContactRegion::FRONT_RIGHT,
                      CollisionContactRegion::LEFT,
                      CollisionContactRegion::RIGHT,
                      CollisionContactRegion::UNKNOWN}) {
    auto target = Target(47432, region);
    const bool rear = region == CollisionContactRegion::REAR ||
                      region == CollisionContactRegion::REAR_LEFT ||
                      region == CollisionContactRegion::REAR_RIGHT;
    Check(rear_collision::IsRearCollision(target) == rear,
          "IsRearCollision matches REAR/REAR_LEFT/REAR_RIGHT only");
    Check(classified_alarm::IsLeftSideContact(region) ==
              (region == CollisionContactRegion::LEFT ||
               region == CollisionContactRegion::FRONT_LEFT),
          "left side contact is L/FL only");
    Check(classified_alarm::IsRightSideContact(region) ==
              (region == CollisionContactRegion::RIGHT ||
               region == CollisionContactRegion::FRONT_RIGHT),
          "right side contact is R/FR only");
    target.collision_info.has_collision = false;
    Check(!rear_collision::IsRearCollision(target),
          "stale contact without collision is not a rear collision");
  }
}

// Former Risk-stage rear gate (IMM→WARNING, clear action) is removed.
// Severity and suggested_action are kept; Action still filters rear contacts.
void TestRiskAssessmentKeepsRearSeverity() {
  for (auto region : {CollisionContactRegion::REAR,
                      CollisionContactRegion::REAR_LEFT,
                      CollisionContactRegion::REAR_RIGHT}) {
    for (bool near : {false, true}) {
      auto injector = MakeInjector(false);
      RiskAssessmentTask task(injector);
      const auto rear = Target(47432, region);
      const auto front = Target(123, CollisionContactRegion::FRONT);
      GuardianOutput output;
      auto frame = MakeFrame();
      AddTarget(&frame, rear);
      AddTarget(&frame, front);
      auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
      ledger->AddEvidence(Evidence(rear, RiskSeverity::CRITICAL, near));
      ledger->AddEvidence(Evidence(front, RiskSeverity::CRITICAL, false));
      Check(task.Execute(&frame, &output), "risk stage executes");
      const auto& evidence = ledger->evidences().front();
      Check(evidence.severity == RiskSeverity::CRITICAL &&
                evidence.suggested_action.target_deceleration_mps2 &&
                evidence.suggested_action.lateral_not_action ==
                    LateralNotAction::NOT_LEFT,
            "Risk no longer demotes rear-contact evidence or clears action");
      Check(ledger->evidences()[1].severity == RiskSeverity::CRITICAL,
            "independent front collision keeps its severity");
    }
  }
}

void TestCurrentContactLookup() {
  WorldModel world;
  auto rear = Target(47432, CollisionContactRegion::REAR_LEFT);
  const auto evidence = Evidence(rear);
  world.prediction_obstacles.push_back(rear);
  Check(rear_collision::IsRearCollisionEvidence(world, evidence),
        "raw current target is used when no processed target is available");
  rear.collision_info.has_collision = false;
  world.processed_prediction_obstacles.push_back(rear);
  Check(!rear_collision::IsRearCollisionEvidence(world, evidence),
        "processed no-collision result overrides the raw rear contact");
  world.processed_prediction_obstacles.front().collision_info.has_collision = true;
  world.processed_prediction_obstacles.front().collision_info.contact_region =
      CollisionContactRegion::FRONT_LEFT;
  Check(!rear_collision::IsRearCollisionEvidence(world, evidence),
        "a new front contact is not blocked by an older rear contact");
  world.processed_prediction_obstacles.clear();
  world.prediction_obstacles.clear();
  Check(!rear_collision::IsRearCollisionEvidence(world, evidence),
        "missing contact is not inferred from a historical risk direction");

  WorldModelOccPolygon occ;
  occ.has_occ_source_index = true;
  occ.occ_source_index = 7;
  occ.collision_info = Target(1, CollisionContactRegion::REAR_RIGHT).collision_info;
  world.processed_occ_polygons.push_back(occ);
  auto occ_evidence = evidence;
  occ_evidence.type = RiskType::OCC_BODY_COLLISION;
  ObstacleCollisionDetails details;
  details.target_id = "occ_polygon:7";
  occ_evidence.details = details;
  Check(rear_collision::IsRearCollisionEvidence(world, occ_evidence),
        "OCC rear contact resolves by source index instead of prediction ID");
}

void TestFrame323AndCandidateSelection() {
  auto injector = MakeInjector();
  auto rear = Target(47432, CollisionContactRegion::REAR_LEFT);
  rear.x = -3.520811;
  rear.y = 2.619556;
  rear.heading = 0.168994;
  rear.length = 10.145;
  rear.width = 2.739497;
  rear.vx = 0.846035;
  rear.vy = 0.176417;
  rear.sl_coordinate.SL_s = -3.529431;
  rear.sl_coordinate.SL_l = 2.619627;
  rear.region.ego_left_area = true;
  rear.region.ego_left_high_risk_area = true;
  rear.region.ego_rear_area = true;
  auto frame = MakeFrame();
  AddTarget(&frame, rear);
  SideSqueezeAlarmTask task(injector);
  GuardianOutput output;
  Check(task.Execute(&frame, &output), "frame 323 squeeze executes");
  const auto& ledger = frame.safety_codriver_model().risk_ledger;
  Check(!ledger.evidences().empty() &&
            ledger.MaxSeverity() == RiskSeverity::WARNING &&
            frame.safety_codriver_model().alarms.side_squeeze_warn.active,
        "frame 323 rear-left squeeze preserves warning without upgrading");
  TrajectorySearchTask search(injector);
  TrajectoryTrackingTask tracking(injector);
  Check(search.Execute(&frame, &output) && tracking.Execute(&frame, &output) &&
            !output.decelerate_isvalid && !output.emergency_brake_required,
        "frame 323 empty lateral space cannot cause rear-contact braking");

  auto other = rear;
  other.id = 123;
  other.collision_info.contact_region = CollisionContactRegion::LEFT;
  AddTarget(&frame, other);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  task.Reset();
  Check(task.Execute(&frame, &output), "mixed squeeze candidates execute");
  const auto* highest = ledger.HighestSeverityEvidence();
  Check(highest != nullptr && highest->severity == RiskSeverity::CRITICAL &&
            EvidenceTargetId(*highest) == "123",
        "rear candidate cannot hide another actionable side collision");
}

void TestActiveBrakeAndStopHold() {
  for (auto region : {CollisionContactRegion::REAR,
                      CollisionContactRegion::REAR_LEFT,
                      CollisionContactRegion::REAR_RIGHT}) {
    for (int hold_kind = 0; hold_kind < 4; ++hold_kind) {
      auto injector = MakeInjector();
      auto* internal = injector->internal().get();
      internal->set_search_fsm_state(SearchFsmState::ACTIVE);
      internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
      const auto rear = Target(47432, region);
      auto frame = MakeFrame();
      AddTarget(&frame, rear);
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
          Evidence(rear, RiskSeverity::WARNING));
      if (hold_kind == 1 || hold_kind == 2) {
        internal->forward_stop_hold.armed = true;
        internal->forward_stop_hold.holding = hold_kind == 2;
        internal->forward_stop_hold.evidence = Evidence(
            rear, RiskSeverity::CRITICAL, false);
      }
      if (hold_kind == 3) {
        SelectedTrajectory previous;
        previous.valid = true;
        previous.type = ResponseTrajectoryType::LATERAL_RIGHT;
        previous.direction = -1;
        previous.deceleration_mps2 = 3.0;
        previous.points.resize(2);
        previous.points.back().x = 5.0;
        CaptureFollowedEscapePath(internal, frame, previous);
        Check(internal->followed_escape_path().valid,
              "retained escape fixture is active");
      }
      TrajectorySearchTask search(injector);
      TrajectoryTrackingTask tracking(injector);
      GuardianOutput output;
      Check(search.Execute(&frame, &output) && tracking.Execute(&frame, &output),
            "active rear-only response executes");
      Check(!output.decelerate_isvalid && !output.emergency_brake_required &&
                !internal->forward_stop_hold.armed &&
                !internal->followed_escape_path().valid,
            "rear-only warning releases retained braking and path fallback");
    }
  }
}

void TestFrontBrakeSurvivesRearWarning() {
  auto evaluate = [](bool include_rear) {
    auto injector = MakeInjector();
    injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
    auto frame = MakeFrame();
    auto front = Target(123, CollisionContactRegion::FRONT);
    front.x = 8.0;
    front.y = 0.0;
    front.sl_coordinate.valid = true;
    front.sl_coordinate.SL_s = 8.0;
    front.sl_coordinate.SL_s_dot = 0.0;
    AddTarget(&frame, front);
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        Evidence(front, RiskSeverity::CRITICAL, false));
    if (include_rear) {
      const auto rear = Target(47432, CollisionContactRegion::REAR_LEFT);
      AddTarget(&frame, rear);
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
          Evidence(rear, RiskSeverity::WARNING));
    }
    TrajectorySearchTask search(injector);
    GuardianOutput output;
    Check(search.Execute(&frame, &output), "front brake selection executes");
    return frame.safety_codriver_model().action_workspace.selected_trajectory();
  };
  const auto front = evaluate(false);
  const auto mixed = evaluate(true);
  Check(front.valid && front.deceleration_mps2 > 0.0 && mixed.valid &&
            mixed.deceleration_mps2 == front.deceleration_mps2 &&
            mixed.target_id == "123",
        "rear warning does not suppress or strengthen independent front braking");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

using namespace deepway::safety_guardian;

TEST(rear_collision_gate_unit_test, TestContactRegions) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestContactRegions();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(rear_collision_gate_unit_test, TestRiskAssessmentKeepsRearSeverity) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestRiskAssessmentKeepsRearSeverity();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(rear_collision_gate_unit_test, TestCurrentContactLookup) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestCurrentContactLookup();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(rear_collision_gate_unit_test, TestFrame323AndCandidateSelection) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestFrame323AndCandidateSelection();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(rear_collision_gate_unit_test, TestActiveBrakeAndStopHold) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestActiveBrakeAndStopHold();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

TEST(rear_collision_gate_unit_test, TestFrontBrakeSurvivesRearWarning) {
  deepway::safety_guardian::failures = 0;
  deepway::safety_guardian::TestFrontBrakeSurvivesRearWarning();
  EXPECT_EQ(deepway::safety_guardian::failures, 0) << "legacy assertion failure";
}

