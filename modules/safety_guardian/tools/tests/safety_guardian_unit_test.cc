/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "common/interface/ros/conversion.h"
#include "common/config/safety_guardian_config.h"
#include "common/config/safety_guardian_config_loader.h"
#include "common/debug/debug_frame_builder.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/ego/trailer_signal_resolver.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/geometry/trailer_kinematics.h"
#include "common/guardian/guardian_output.h"
#include "common/input/input_snapshot.h"
#include "common/permission/control_permission.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/debug/collision_event_debug.h"
#include "common/debug/collision_event_track_hold.h"
#include "interface/pavaro/conversion.h"
#include "safety_guardian.h"
#include "tasks/builders/ego_capability_limits_task.h"
#include "tasks/builders/ego_safety_envelope_task.h"
#include "tasks/builders/primary_driver_model_task.h"
#include "tasks/builders/processing/occ_process_task.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "tasks/builders/world_model_task.h"
#include "tasks/risk/collision/collision_risk_task.h"
#include "tasks/risk/collision/occ_collision_task.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"
#include "tasks/risk/planning/planning_risk_task.h"
#include "tasks/risk/platoon/platoon_safety_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

int g_failures = 0;

void ExpectTrue(bool condition, const std::string &message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectNear(double actual, double expected, double tolerance,
                const std::string &message) {
  if (std::fabs(actual - expected) > tolerance) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

bool SameRiskEvidence(const RiskEvidence &lhs, const RiskEvidence &rhs) {
  return lhs.evidence_id == rhs.evidence_id &&
         lhs.evidence_key == rhs.evidence_key && lhs.type == rhs.type &&
         lhs.severity == rhs.severity &&
         EvidenceTargetId(lhs) == EvidenceTargetId(rhs) &&
         EvidenceTtcSec(lhs) == EvidenceTtcSec(rhs) &&
         lhs.suggested_action.lateral_not_action ==
             rhs.suggested_action.lateral_not_action &&
         lhs.suggested_action.lon_not_action ==
             rhs.suggested_action.lon_not_action &&
         lhs.reason == rhs.reason &&
         lhs.upgraded_by_observer_emergency ==
             rhs.upgraded_by_observer_emergency;
}

void ExpectNoOccCollisionLedger(const Frame &frame,
                                const std::string &message) {
  for (const auto &evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    ExpectTrue(evidence.type != RiskType::OCC_BODY_COLLISION, message);
    ExpectTrue(evidence.reason != "occ_collision", message);
    ExpectTrue(evidence.reason != "occ_body_collision", message);
  }
}

bool IsForwardContactRegionName(const std::string &region) {
  return region == "FRONT" || region == "FRONT_LEFT" ||
         region == "FRONT_RIGHT";
}

void ExpectWarningEventsAndEmptyLedger(const Frame &frame,
                                       const std::string &message) {
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             message + " should not write ledger");
  for (const auto &event : frame.collision_event_debug().events) {
    ExpectTrue(event.severity == RiskSeverity::WARNING,
               message + " event stays WARNING");
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(
    const SafetyGuardianConfig &config = SafetyGuardianConfig{}) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

void SyncEgoPredictedTrajectoryFromPrimary(
    Frame *frame, const SafetyGuardianConfig &config = SafetyGuardianConfig{}) {
  if (frame == nullptr) {
    return;
  }
  const auto &primary = frame->primary_driver_model();
  auto *ego = frame->mutable_ego_model();
  std::vector<WorldModelTrajectoryPoint> path = primary.Planning().trajectory;
  if (path.empty()) {
    ego->ego_predicted_trajectory.Clear();
    return;
  }
  bool has_path_segment = false;
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y) >
        geom::kEpsilon) {
      has_path_segment = true;
      break;
    }
  }
  if (!has_path_segment) {
    auto end = path.front();
    end.x += 100.0 * std::cos(end.theta);
    end.y += 100.0 * std::sin(end.theta);
    end.s += 100.0;
    path.emplace_back(end);
  }
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = ego->SpeedMpsOr(
      std::max(0.0, primary.Planning().trajectory.empty()
                        ? 5.0
                        : primary.Planning().trajectory.front().v));
  BuildEgoPredictedTrajectory(
      *ego, path, motion, config.ego_predicted_trajectory,
      config.ego_geometry, config.ego_geometry.trailer,
      &ego->ego_predicted_trajectory);
  ego->planning_ego_predicted_trajectory = ego->ego_predicted_trajectory;
}

void SetPrimaryPlanningTrajectory(Frame *frame,
                                  const WorldModelTrajectoryPoint &point) {
  if (frame == nullptr) {
    return;
  }
  auto *primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.trajectory.clear();
  primary->planning.trajectory.emplace_back(point);
  SyncEgoPredictedTrajectoryFromPrimary(frame);
}

void SetPrimaryPlanningTrajectory(
    Frame *frame, const std::vector<WorldModelTrajectoryPoint> &points) {
  if (frame == nullptr) {
    return;
  }
  auto *primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = !points.empty();
  primary->planning.valid = !points.empty();
  primary->planning.trajectory = points;
  SyncEgoPredictedTrajectoryFromPrimary(frame);
}

void SetEgoChassis(Frame *frame, double speed_mps,
                   bool trailer_jointed = false) {
  if (frame == nullptr) {
    return;
  }
  auto *ego = frame->mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = speed_mps;
  ego->chassis.trailer_jointed = trailer_jointed;
}

void SetEgoStateSpeed(Frame *frame, double speed_mps) {
  if (frame == nullptr) {
    return;
  }
  auto *ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = speed_mps;
}

void ProcessObstacleInputs(Frame *frame, const SafetyGuardianConfig &config) {
  SafetyGuardianConfig process_config = config;
  // Collision tests construct obstacles without fusion_state; keep them.
  process_config.prediction_obstacle_processing.drop_radar_only = false;
  GuardianOutput ignored_output;
  PredictionObstacleProcessTask prediction_task(MakeInjector(process_config));
  OccProcessTask occ_task(MakeInjector(process_config));
  prediction_task.Execute(frame, &ignored_output);
  occ_task.Execute(frame, &ignored_output);
  if (frame == nullptr) {
    return;
  }
  auto *world_model = frame->mutable_world_model();
  for (auto &processed : world_model->processed_prediction_obstacles) {
    for (const auto &raw : world_model->prediction_obstacles) {
      if (raw.id != processed.id) {
        continue;
      }
      processed.vx = raw.vx;
      processed.vy = raw.vy;
      processed.ax = raw.ax;
      processed.ay = raw.ay;
      processed.has_acceleration = raw.has_acceleration;
      processed.is_static = raw.is_static;
      break;
    }
  }
}

void TestInputConversionsPreserveGuardianFields() {
  auto planning_msg = std::make_shared<planning_msgs::msg::Planning>();
  planning_msg->mutable_common_header()->set_timestamp_sec(12.5);
  planning_msg->mutable_localize_state()->set_x(100.0);
  planning_msg->mutable_localize_state()->set_y(200.0);
  planning_msg->mutable_localize_state()->set_theta(0.3);
  planning_msg->set_collision_risk(true);
  planning_msg->set_target_speed(13.0);
  auto* planning_point = planning_msg->add_trajectory_point();
  planning_point->mutable_path_point()->set_x(1.0);
  planning_point->mutable_path_point()->set_y(2.0);
  planning_point->set_relative_time(0.3);
  PlanningSnapshot planning;
  PlanningConversion(planning_msg, &planning);
  ExpectTrue(planning.has_message && planning.collision_risk,
             "planning conversion should preserve collision_risk");
  ExpectNear(planning.timestamp_sec, 12.5, 1.0e-9,
             "planning conversion timestamp");
  ExpectNear(planning.source_pose.x(), 100.0, 1.0e-9,
             "planning conversion preserves the actual geometry origin");
  ExpectNear(planning.source_pose.theta(), 0.3, 1.0e-9,
             "planning conversion preserves the source heading");
  ExpectNear(planning.target_speed_mps, 13.0, 1.0e-9,
             "planning conversion target speed");
  ExpectTrue(planning.trajectory_points.size() == 1U,
             "planning conversion trajectory points");

  auto control_msg = std::make_shared<control_msgs::msg::Control>();
  control_msg->mutable_common_header()->set_timestamp_sec(12.6);
  control_msg->set_decelerate(-2.0);
  control_msg->set_decelerate_isvalid(true);
  control_msg->mutable_debug()->mutable_mpc_debug()->set_mpc_l_error(0.15);
  ControlSnapshot control;
  ControlConversion(control_msg, &control);
  ExpectTrue(control.has_message && control.decelerate_isvalid,
             "control conversion validity");
  ExpectNear(control.decelerate, -2.0, 1.0e-9,
             "control conversion decelerate");
  ExpectTrue(control.has_mpc_lateral_error,
             "mpc_debug mpc_l_error should set has_mpc_lateral_error");
  ExpectNear(control.mpc_lateral_error_m, 0.15, 1.0e-9,
             "control conversion MPC lateral error");

  auto control_sl_msg = std::make_shared<control_msgs::msg::Control>();
  control_sl_msg->mutable_common_header()->set_timestamp_sec(12.61);
  control_sl_msg->mutable_debug()->mutable_mpc_debug()->set_mpc_l_error(0.01);
  control_sl_msg->mutable_debug()->mutable_mpc_sl_debug()->set_mpc_l_error(
      0.35);
  ControlSnapshot control_sl;
  ControlConversion(control_sl_msg, &control_sl);
  ExpectTrue(control_sl.has_mpc_lateral_error,
             "mpc_sl_debug mpc_l_error should set has_mpc_lateral_error");
  ExpectNear(control_sl.mpc_lateral_error_m, 0.35, 1.0e-9,
             "control conversion should prefer mpc_sl_debug lateral error");

  auto reference_lines_msg =
      std::make_shared<planning_msgs::msg::ReferenceLines>();
  reference_lines_msg->mutable_common_header()->set_timestamp_sec(12.7);
  auto* reference_line = reference_lines_msg->add_reference_lines();
  reference_line->set_id(9);
  reference_line->add_reference_points()->set_x(0.0);
  reference_line->mutable_reference_points(0)->set_y(1.0);
  reference_line->add_reference_points()->set_x(2.0);
  reference_line->mutable_reference_points(1)->set_y(3.0);
  LaneSnapshot reference_lines;
  ReferenceLinesConversion(reference_lines_msg, &reference_lines);
  ExpectTrue(reference_lines.has_message && reference_lines.lines.size() == 1U,
             "reference line conversion should preserve point line");
  if (!reference_lines.lines.empty()) {
    ExpectTrue(reference_lines.lines.front().id == "reference_line_9",
               "reference line conversion id");
    ExpectTrue(reference_lines.lines.front().points.size() == 2U,
               "reference line conversion point count");
  }

  auto occ_msg = std::make_shared<perception_em_msgs::msg::OccObstacles>();
  auto* occ_obstacle = occ_msg->add_occ_obstacles();
  occ_obstacle->set_tracking_time(4.2);
  occ_obstacle->add_occ_points()->set_x(1.0);
  pnc::EmOccObstacles occ_obstacles;
  pnc::EmOccObstaclesConversion(occ_msg, &occ_obstacles);
  ExpectTrue(occ_obstacles.occ_obstacles_size() == 1,
             "OCC conversion obstacle count");
  if (occ_obstacles.occ_obstacles_size() == 1) {
    ExpectNear(occ_obstacles.occ_obstacles(0).tracking_time(), 4.2, 1.0e-9,
               "OCC conversion tracking_time");
  }

  auto chassis_msg = std::make_shared<chassis_msgs::msg::ChassisInfo>();
  chassis_msg->set_direction(2);
  chassis_msg->set_front_left_valid(true);
  chassis_msg->set_front_left_speed(31.0);
  pnc::VehicleSpeedInfo vehicle_speed;
  pnc::WheelSpeedInfo wheel_speed;
  pnc::VehicleSpeedInfoConversion(chassis_msg, &vehicle_speed);
  pnc::WheelSpeedInfoConversion(chassis_msg, &wheel_speed);
  ExpectTrue(vehicle_speed.direction() == 2,
             "chassis conversion direction");
  ExpectTrue(wheel_speed.front_left_valid(),
             "chassis conversion wheel speed validity");
  ExpectNear(wheel_speed.front_left_speed(), 31.0, 1.0e-9,
             "chassis conversion wheel speed");

  auto lead_msg =
      std::make_shared<perception_em_msgs::msg::PredictionLeadVehicles>();
  auto* lead = lead_msg->add_prediction_lead_vehicle();
  lead->set_id(7);
  auto* candidate =
      lead->mutable_prediction_obstacle()->add_prediction_trajectory();
  candidate->set_probability(0.8);
  candidate->set_maneuver_type(3);
  auto* lead_point = candidate->add_trajectory();
  lead_point->mutable_path_point()->set_x(5.0);
  lead_point->set_relative_time(0.5);
  pnc::LeadVehicles lead_vehicles;
  pnc::LeadVehiclesConversion(lead_msg, &lead_vehicles);
  ExpectTrue(lead_vehicles.lead_vehicles_size() == 1,
             "lead vehicle conversion count");
  if (lead_vehicles.lead_vehicles_size() == 1) {
    const auto& converted_lead = lead_vehicles.lead_vehicles(0);
    ExpectTrue(converted_lead.prediction_trajectory_size() == 1,
               "lead conversion flattened trajectory");
  }
}

void TestControlPermissionStateMachineTransitions() {
  ControlPermissionStateMachine state_machine;
  state_machine.Init(ControlPermissionLevel::LONGITUDINAL_LATERAL, 1.0);
  ControlPermissionDecision decision;

  state_machine.Update(10.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  ExpectTrue(decision.effective_level == ControlPermissionLevel::ALERT_ONLY,
             "authority should start alert-only");
  state_machine.Update(11.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  ExpectTrue(
      decision.effective_level == ControlPermissionLevel::LONGITUDINAL_BRAKE,
      "authority should recover one level at a time");
  state_machine.Update(12.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  ExpectTrue(
      decision.effective_level == ControlPermissionLevel::LONGITUDINAL_BRAKE,
      "lateral recovery should start a new stable interval");
  state_machine.Update(13.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  ExpectTrue(
      decision.effective_level == ControlPermissionLevel::LONGITUDINAL_LATERAL,
      "authority should reach lateral after a second stable interval");
  ExpectTrue(
      decision.released_level == ControlPermissionLevel::LONGITUDINAL_LATERAL,
      "released authority should reach the effective lateral level");

  state_machine.Update(13.1, ControlPermissionLevel::LONGITUDINAL_BRAKE,
                       &decision);
  ExpectTrue(
      decision.effective_level == ControlPermissionLevel::LONGITUDINAL_BRAKE,
      "lateral fault should immediately degrade to longitudinal");
  state_machine.Update(13.2, ControlPermissionLevel::ALERT_ONLY, &decision);
  ExpectTrue(decision.effective_level == ControlPermissionLevel::ALERT_ONLY,
             "longitudinal fault should immediately degrade to alert-only");

  state_machine.Update(1.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  ExpectTrue(decision.effective_level == ControlPermissionLevel::ALERT_ONLY &&
                 decision.transition_reason == "simulation_time_reset",
             "time rollback should reset authority state");
}

void TestGeometryPolygonOverlap() {
  const geom::Polygon2D ego = geom::BuildOrientedBox({0.0, 0.0}, 0.0, 2.0, 1.0);
  const geom::Polygon2D overlap =
      geom::BuildOrientedBox({1.0, 0.0}, 0.0, 2.0, 1.0);
  const geom::Polygon2D separated =
      geom::BuildOrientedBox({5.0, 0.0}, 0.0, 1.0, 1.0);

  ExpectNear(geom::DistancePolygonToPolygon(ego, overlap), 0.0, 1.0e-9,
             "overlapped polygons should have zero distance");
  ExpectNear(geom::DistancePolygonToPolygon(ego, separated), 2.0, 1.0e-9,
             "separated boxes should report edge distance");
}

void TestCollisionQueryRefinesFirstFrontContact() {
  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  WorldModelTrajectoryPoint end = start;
  end.x = 10.0;
  end.s = 10.0;
  end.relative_time = 1.0;

  CollisionQueryObject object;
  object.id = "front";
  object.polygon = geom::BuildOrientedBox({6.5, 0.0}, 0.0, 0.5, 0.5);

  CollisionQueryVehicleShape body;
  body.label = "body";
  body.ego_front_offset_m = 2.0;
  body.ego_rear_offset_m = 1.0;
  body.ego_half_width_m = 1.0;

  const auto result =
      QueryPathCollision(std::vector<WorldModelTrajectoryPoint>{start, end},
                         std::vector<CollisionQueryObject>{object},
                         std::vector<CollisionQueryVehicleShape>{body},
                         CollisionQueryPathOptions{});
  const auto *shape = result.FindShape("body");
  ExpectTrue(shape != nullptr && shape->has_overlap,
             "front contact query should overlap");
  if (shape != nullptr) {
    const auto &contact = shape->closest.contact_detail;
    ExpectTrue(contact.valid, "front contact should be refined");
    ExpectNear(contact.time_sec, 0.4, 1.0e-5, "front contact first time");
    ExpectNear(contact.path_s, 4.0, 1.0e-4, "front contact first path s");
    ExpectNear(contact.point.x, 6.0, 1.0e-4, "front contact world x");
    ExpectTrue(contact.region == CollisionContactRegion::FRONT,
               "front contact region");
  }

  CollisionQueryPathOptions time_capped;
  time_capped.max_consider_time_sec = 0.2;
  const auto capped = QueryPathCollision(
      std::vector<WorldModelTrajectoryPoint>{start, end},
      std::vector<CollisionQueryObject>{object},
      std::vector<CollisionQueryVehicleShape>{body}, time_capped);
  const auto *capped_shape = capped.FindShape("body");
  ExpectTrue(capped_shape == nullptr || !capped_shape->has_overlap,
             "contact after the time window must not count as overlap");
}

void TestCollisionQueryStartTimeClipsWithoutRebasing() {
  WorldModelTrajectoryPoint start;
  start.x = start.s = 2.0;
  start.relative_time = 0.2;
  start.theta = 0.0;
  WorldModelTrajectoryPoint end = start;
  end.x = end.s = 18.0;
  end.relative_time = 1.8;
  CollisionQueryVehicleShape body;
  body.label = "body";
  body.ego_front_offset_m = 0.1;
  body.ego_rear_offset_m = 0.1;
  body.ego_half_width_m = 0.1;
  CollisionQueryObject object;
  object.id = "early";
  object.polygon = geom::BuildOrientedBox({5.0, 0.0}, 0.0, 0.1, 0.1);
  CollisionQueryPathOptions options;
  const auto ordinary = QueryPathCollision({start, end}, {object}, {body}, options);
  ExpectTrue(ordinary.FindShape("body")->has_overlap,
             "default query still detects the early contact");
  options.min_consider_time_sec = 1.0;
  const auto delayed = QueryPathCollision({start, end}, {object}, {body}, options);
  ExpectTrue(!delayed.FindShape("body")->has_overlap,
             "query start excludes contact entirely before 1 s");

  object.polygon = geom::BuildOrientedBox({10.0, 0.0}, 0.0, 0.1, 0.1);
  const auto boundary = QueryPathCollision({start, end}, {object}, {body}, options);
  ExpectTrue(boundary.FindShape("body")->has_overlap && !boundary.pairs.empty(),
             "interpolated query start retains contact at 1 s");
  if (!boundary.pairs.empty()) {
    ExpectNear(boundary.pairs.front().time_begin, 1.0, 1e-9,
               "segment starts at the requested original time");
    ExpectNear(boundary.pairs.front().ego_begin.x, 10.0, 1e-9,
               "query start interpolates the ego position");
  }

  WorldModelObstacle::PredictionTrajectory prediction;
  for (int i = 0; i <= 2; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i;
    point.x = 10.0 * i;
    point.theta = 0.0;
    prediction.points.push_back(point);
  }
  object.selected_trajectory = &prediction;
  object.prediction_half_length_m = 0.1;
  object.prediction_half_width_m = 0.1;
  WorldModelTrajectoryPoint at_one = start;
  at_one.x = at_one.s = 10.0;
  at_one.relative_time = 1.0;
  const auto moving = QueryPathCollision({at_one}, {object}, {body}, options);
  ExpectTrue(moving.FindShape("body")->has_overlap,
             "selected prediction is sampled at original 1 s, not rebased 0 s");
  const auto before = QueryPathCollision({start}, {object}, {body}, options);
  ExpectTrue(!before.FindShape("body")->has_overlap,
             "single point before query start is excluded");

  options.max_consider_time_sec = 0.5;
  const auto empty = QueryPathCollision({start, end}, {object}, {body}, options);
  ExpectTrue(!empty.evaluated,
             "query with end before start has no checked segment");
}

void TestCollisionQueryClassifiesLeftContact() {
  WorldModelTrajectoryPoint point;
  point.x = 0.0;
  point.y = 0.0;
  point.theta = 0.0;
  point.s = 0.0;
  point.relative_time = 0.0;

  CollisionQueryObject object;
  object.id = "left";
  object.polygon = geom::BuildOrientedBox({0.0, 1.5}, 0.0, 0.5, 0.5);

  CollisionQueryVehicleShape body;
  body.label = "body";
  body.ego_front_offset_m = 2.0;
  body.ego_rear_offset_m = 1.0;
  body.ego_half_width_m = 1.0;

  const auto result =
      QueryPathCollision(std::vector<WorldModelTrajectoryPoint>{point},
                         std::vector<CollisionQueryObject>{object},
                         std::vector<CollisionQueryVehicleShape>{body},
                         CollisionQueryPathOptions{});
  const auto *shape = result.FindShape("body");
  ExpectTrue(shape != nullptr && shape->has_overlap,
             "left contact query should overlap");
  if (shape != nullptr) {
    const auto &contact = shape->closest.contact_detail;
    ExpectTrue(contact.valid, "left contact should be described");
    ExpectNear(contact.time_sec, 0.0, 1.0e-9, "left contact time");
    ExpectNear(contact.point.y, 1.0, 1.0e-9, "left contact world y");
    ExpectTrue(contact.region == CollisionContactRegion::LEFT,
               "left contact region");
  }
}

void TestCollisionQueryClassifiesFrontLeftBySharedEdges() {
  CollisionQueryVehicleShape body;
  body.label = "body";
  body.ego_front_offset_m = 6.521;
  body.ego_rear_offset_m = 1.454;
  body.ego_half_width_m = 1.275;

  const geom::Point2D ego_ref{5.874, 0.006};
  const double heading = 0.002;
  const auto ego_polygon = geom::BuildVehicleBoxFromReference(
      ego_ref, heading, body.ego_front_offset_m, body.ego_rear_offset_m,
      body.ego_half_width_m);
  const geom::Polygon2D object = {
      {10.918, 0.85}, {18.918, 0.85}, {18.918, 3.35}, {10.918, 3.35}};

  ExpectTrue(geom::DistancePolygonToPolygon(ego_polygon, object) <=
                 geom::kEpsilon,
             "front-left fixtures should overlap");
  const auto contact = DescribeCollisionContact(
      ego_polygon, object, ego_ref, heading, body, 0.8, 5.874);
  ExpectTrue(contact.valid, "front-left contact should be valid");
  ExpectTrue(contact.region == CollisionContactRegion::FRONT_LEFT,
             "front+left shared edges should classify FRONT_LEFT");

  WorldModelTrajectoryPoint point;
  point.x = 0.0;
  point.y = 0.0;
  point.theta = 0.0;
  point.s = 0.0;
  point.relative_time = 0.0;
  CollisionQueryObject query_object;
  query_object.id = "front_left";
  query_object.polygon = geom::BuildOrientedBox({2.5, 1.5}, 0.0, 1.0, 0.75);
  CollisionQueryVehicleShape query_body;
  query_body.label = "body";
  query_body.ego_front_offset_m = 2.0;
  query_body.ego_rear_offset_m = 1.0;
  query_body.ego_half_width_m = 1.0;
  const auto result = QueryPathCollision(
      std::vector<WorldModelTrajectoryPoint>{point},
      std::vector<CollisionQueryObject>{query_object},
      std::vector<CollisionQueryVehicleShape>{query_body},
      CollisionQueryPathOptions{});
  const auto *shape = result.FindShape("body");
  ExpectTrue(shape != nullptr && shape->has_overlap,
             "front-left query should overlap");
  if (shape != nullptr) {
    ExpectTrue(shape->closest.contact_detail.region ==
                   CollisionContactRegion::FRONT_LEFT,
               "front-left query contact region");
  }
}

void TestCollisionQueryClassifiesFrontThenLeftAsFront() {
  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  WorldModelTrajectoryPoint end = start;
  end.x = 4.0;
  end.s = 4.0;
  end.relative_time = 1.0;

  // Front bumper reaches the obstacle first. The later overlapping pose also
  // touches the left face, but contact_region is the first-entry face.
  CollisionQueryObject object;
  object.id = "front_then_left";
  object.polygon = {{5.5, 0.5}, {7.0, 0.5}, {7.0, 2.0}, {5.5, 2.0}};

  CollisionQueryVehicleShape body;
  body.label = "body";
  body.ego_front_offset_m = 2.0;
  body.ego_rear_offset_m = 1.0;
  body.ego_half_width_m = 1.0;

  const auto result =
      QueryPathCollision(std::vector<WorldModelTrajectoryPoint>{start, end},
                         std::vector<CollisionQueryObject>{object},
                         std::vector<CollisionQueryVehicleShape>{body},
                         CollisionQueryPathOptions{});
  const auto* shape = result.FindShape("body");
  ExpectTrue(shape != nullptr && shape->has_overlap,
             "front-then-left query should overlap");
  if (shape == nullptr) {
    return;
  }

  const auto& contact = shape->closest.contact_detail;
  ExpectTrue(contact.valid, "front-then-left contact should be valid");
  ExpectTrue(contact.region == CollisionContactRegion::FRONT,
             "first-entry face should be FRONT");
  ExpectNear(contact.time_sec, 0.875, 5.0e-2, "front contact time");
  ExpectNear(contact.path_s, 3.5, 5.0e-2, "front contact path s");
  ExpectNear(contact.point.x, 5.5, 5.0e-2, "front contact world x");
  ExpectNear(contact.point.y, 0.75, 5.0e-2,
             "front contact should use the front-face segment midpoint");
}

void TestCollisionQueryStartOverlapKeepsCurrentRegion() {
  WorldModelTrajectoryPoint start;
  start.x = 4.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  WorldModelTrajectoryPoint end = start;
  end.x = 6.0;
  end.s = 2.0;
  end.relative_time = 0.5;

  CollisionQueryObject object;
  object.id = "already_overlapping";
  object.polygon = {{5.5, 0.5}, {7.0, 0.5}, {7.0, 2.0}, {5.5, 2.0}};

  CollisionQueryVehicleShape body;
  body.label = "body";
  body.ego_front_offset_m = 2.0;
  body.ego_rear_offset_m = 1.0;
  body.ego_half_width_m = 1.0;

  const auto result =
      QueryPathCollision(std::vector<WorldModelTrajectoryPoint>{start, end},
                         std::vector<CollisionQueryObject>{object},
                         std::vector<CollisionQueryVehicleShape>{body},
                         CollisionQueryPathOptions{});
  const auto *shape = result.FindShape("body");
  ExpectTrue(shape != nullptr && shape->has_overlap,
             "already-overlapping start should still report overlap");
  if (shape == nullptr) {
    return;
  }
  ExpectTrue(shape->closest.contact_detail.region ==
                 CollisionContactRegion::FRONT_LEFT,
             "no clear pose keeps the current-overlap region");
}

void TestRefineContactRegionSideOvershootIsFront() {
  CollisionQueryVehicleShape shape;
  shape.ego_front_offset_m = 2.0;
  shape.ego_rear_offset_m = 1.0;
  shape.ego_half_width_m = 1.0;

  CollisionContactDetail clear;
  clear.valid = true;
  clear.ego_reference = {0.0, 0.0};
  clear.ego_heading = 0.0;
  clear.time_sec = 0.0;
  clear.path_s = 0.0;
  const geom::Polygon2D clear_polygon = {
      {3.0, 2.0}, {4.0, 2.0}, {4.0, 3.0}, {3.0, 3.0}};

  CollisionContactDetail hit;
  hit.valid = true;
  hit.ego_reference = {0.0, 0.0};
  hit.ego_heading = 0.0;
  hit.time_sec = 1.0;
  hit.path_s = 0.0;
  hit.region = CollisionContactRegion::FRONT_LEFT;
  const geom::Polygon2D hit_polygon = {
      {1.5, 0.5}, {2.5, 0.5}, {2.5, 1.5}, {1.5, 1.5}};

  CollisionContactDetail annotated;
  ExpectTrue(RefineContactRegion(clear, hit, clear_polygon, hit_polygon, shape,
                                 &annotated),
             "clear-to-hit bracket should classify contact_region");
  ExpectTrue(annotated.region == CollisionContactRegion::FRONT,
             "side contact whose last-clear projection is ahead of the side "
             "is FRONT");
  ExpectNear(annotated.point.x, 2.0, 2.0e-2, "front contact world x");
}

void TestDiagonalContactRetainsFrontCorner() {
  // Frame 570: a diagonal vehicle first overlaps both the tractor front and
  // left face at 1.15s. Its long edge extends far behind that actual contact.
  // Mirror the fixture to also cover the front-right corner.
  for (const double side : {1.0, -1.0}) {
    EgoGeometryConfig geometry;
    geometry.ego_front_offset_m = 6.521;
    geometry.ego_rear_offset_m = 1.454;
    geometry.ego_half_width_m = 1.275;
    geometry.collision_buffer_m = 0.2;
    const auto shape = MakeCollisionTractorShape(geometry, "body");

    EgoPredictedTrajectory ego;
    ego.trajectory_valid = true;
    EgoPredictedTrajectorySample clear;
    clear.relative_time = 1.0;
    clear.path_s = 5.894632;
    clear.x = 5.894516;
    clear.y = side * -0.036879;
    clear.theta = side * -0.005804;
    EgoPredictedTrajectorySample hit = clear;
    hit.relative_time = 1.2;
    hit.path_s = 7.073558;
    hit.x = 7.073423;
    hit.y = side * -0.043566;
    hit.theta = side * -0.005411;
    for (auto sample : {clear, hit}) {
      sample.tractor_polygon = geom::BuildVehicleBoxFromReference(
          {sample.x, sample.y}, sample.theta, shape.ego_front_offset_m,
          shape.ego_rear_offset_m, shape.ego_half_width_m);
      ego.trajectory_samples.push_back(sample);
    }

    WorldModelObstacle obstacle;
    obstacle.id = 4732;
    obstacle.length = 6.813969;
    obstacle.width = 2.572496;
    obstacle.collision_prediction_cached = true;
    WorldModelObstacle::PredictionTrajectory trajectory;
    trajectory.probability = 1.0;
    WorldModelObstacle::TrajectoryPoint start;
    start.relative_time = 1.0;
    start.x = 15.072801;
    start.y = side * 1.603537;
    start.theta = side * -1.008945;
    WorldModelObstacle::TrajectoryPoint end = start;
    end.relative_time = 1.2;
    end.x = 15.528323;
    end.y = side * 0.936949;
    end.theta = side * -1.008938;
    trajectory.points = {start, end};
    obstacle.collision_prediction_trajectories = {trajectory};
    PredictionObstacleCollisionConfig config;
    config.obstacle_buffer_m = 0.2;
    const auto result = EvaluatePredictionObstacleFutureCollision(
        obstacle, ego, geometry, config, TrailerCollisionConfig{}, false,
        nullptr);
    ExpectTrue(result.valid && result.body_clearance_m <= geom::kEpsilon,
               "diagonal front contact should overlap");
    const auto& contact = result.contact_detail;
    ExpectTrue(contact.region == (side > 0.0
                                     ? CollisionContactRegion::FRONT_LEFT
                                     : CollisionContactRegion::FRONT_RIGHT),
               "diagonal edge must retain the front-corner contact");
    ExpectTrue((contact.overlap_face_mask & kEgoOverlapFaceFront) != 0,
               "front face must be present in the contact mask");
  }
}

void TestCollisionQueryLeftSideEntryIsLeft() {
  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  WorldModelTrajectoryPoint end = start;
  end.y = 0.6;
  end.s = 0.6;
  end.relative_time = 0.6;

  CollisionQueryObject object;
  object.id = "left_side";
  object.polygon = {{-0.4, 1.15}, {0.4, 1.15}, {0.4, 2.0}, {-0.4, 2.0}};

  CollisionQueryVehicleShape body;
  body.label = "body";
  body.ego_front_offset_m = 2.0;
  body.ego_rear_offset_m = 1.0;
  body.ego_half_width_m = 1.0;

  const auto result =
      QueryPathCollision(std::vector<WorldModelTrajectoryPoint>{start, end},
                         std::vector<CollisionQueryObject>{object},
                         std::vector<CollisionQueryVehicleShape>{body},
                         CollisionQueryPathOptions{});
  const auto* shape = result.FindShape("body");
  ExpectTrue(shape != nullptr && shape->has_overlap,
             "left-side query should overlap");
  if (shape == nullptr) {
    return;
  }
  const auto& contact = shape->closest.contact_detail;
  ExpectTrue(contact.region == CollisionContactRegion::LEFT,
             "obstacle already alongside at last clear should be LEFT");
}

void TestCollisionQueryBuildsArticulatedTrailerTrajectory() {
  WorldModelTrajectoryPoint tractor;
  tractor.x = 0.0;
  tractor.y = 0.0;
  tractor.theta = 0.0;
  tractor.theta_sub = 0.5 * std::acos(-1.0);
  tractor.theta_sub_valid = true;
  tractor.s = 3.0;
  tractor.relative_time = 0.7;

  CollisionQueryTrailerGeometry geometry;
  geometry.enabled = true;
  geometry.tractor_rear_axle_to_hitch_m = 0.3;
  geometry.hitch_to_trailer_axle_m = 4.65;
  geometry.trailer_front_offset_m = 5.5;
  geometry.trailer_rear_offset_m = 2.0;
  geometry.trailer_half_width_m = 1.275;

  const auto trailer = BuildTrailerCollisionTrajectory(
      std::vector<WorldModelTrajectoryPoint>{tractor}, geometry);
  ExpectTrue(trailer.size() == 1U,
             "articulated trailer trajectory should be built");
  if (trailer.size() == 1U) {
    ExpectNear(trailer.front().x, -0.3, 1.0e-9,
               "trailer axle x from hitch geometry");
    ExpectNear(trailer.front().y, -4.65, 1.0e-9,
               "trailer axle y from hitch geometry");
    ExpectNear(trailer.front().theta, 0.5 * std::acos(-1.0), 1.0e-9,
               "trailer heading should use theta_sub");
    ExpectTrue(trailer.front().articulation_angle_valid,
               "trailer articulation angle should be valid");
    ExpectNear(trailer.front().articulation_angle_rad, -0.5 * std::acos(-1.0),
               1.0e-9, "trailer articulation angle");
    ExpectNear(trailer.front().s, 3.0, 1.0e-9,
               "trailer trajectory should preserve tractor path s");
    ExpectNear(trailer.front().relative_time, 0.7, 1.0e-9,
               "trailer trajectory should preserve collision time");
  }
}

void TestDefaultTractorGeometryAcrossRiskAndDebug() {
  SafetyGuardianConfig config;
  const auto& geom = config.ego_geometry;

  ExpectNear(geom.ego_front_offset_m, 6.521, 1.0e-9,
             "default tractor front offset");
  ExpectNear(geom.ego_rear_offset_m, 1.454, 1.0e-9,
             "default tractor rear offset");
  ExpectNear(geom.ego_half_width_m, 1.30, 1.0e-9,
             "default tractor half width");
  ExpectTrue(!config.occ_collision.collision_enabled,
             "OCC risk collision disabled by default until conf");
  ExpectTrue(!config.lateral_escape.planning_path_occ_enabled,
             "C2 OCC scan disabled by default until conf");
  ExpectTrue(!config.lateral_escape.current_escape_occ_enabled,
             "C5 OCC scan disabled by default until conf");
  ExpectTrue(!config.lateral_escape.search_candidate_occ_enabled,
             "SEARCH candidate OCC disabled by default until conf");
  ExpectTrue(!config.free_space.occ_enabled,
             "FreeSpace OCC occupancy disabled by default until conf");
  ExpectTrue(config.prediction_obstacle_collision.collision_enabled,
             "prediction obstacle collision enabled by default");
  ExpectNear(config.prediction_obstacle_collision.warning_ttc_sec, 3.0, 1.0e-9,
             "default collision warning TTC");
  ExpectNear(config.prediction_obstacle_collision.future_trajectory_horizon_sec, 5.0, 1.0e-9,
             "default collision trajectory horizon");
  ExpectTrue(config.prediction_obstacle_collision.use_kinematic_trajectory,
             "prediction kinematic trajectory enabled by default");
  ExpectTrue(config.prediction_obstacle_collision.obstacle_direction_source ==
                 ObstacleDirectionSource::kKalman,
             "prediction obstacle velocity source defaults to kalman");
  ExpectNear(config.occ_collision.warning_ttc_sec, 3.0, 1.0e-9,
             "default OCC warning TTC");
  ExpectNear(config.occ_collision.future_trajectory_horizon_sec, 5.0, 1.0e-9,
             "default OCC trajectory horizon");
  ExpectNear(config.occ_collision.min_ego_speed_mps, 0.2, 1.0e-9,
             "default OCC alarm min ego speed");
  ExpectTrue(config.occ_collision.consecutive_frames == 2,
             "default OCC alarm consecutive frames");

  InputSnapshot debug_input;
  debug_input.trailer_detection.received = true;
  debug_input.trailer_detection.last_receive_time_sec = 10.0;
  debug_input.trailer_detection_snapshot.mutable_header()->set_timestamp_sec(
      10.0);
  debug_input.trailer_detection_snapshot.set_valid(true);
  debug_input.trailer_detection_snapshot.set_theta(0.0);
  Frame debug_source;
  debug_source.Init(1, 10.0, debug_input);
  auto *ego_model = debug_source.mutable_ego_model();
  ego_model->has_state = true;
  ego_model->state.valid = true;
  ego_model->has_chassis = true;
  ego_model->chassis.valid = true;
  ego_model->chassis.trailer_jointed = true;
  ego_model->has_trailer_articulation = true;
  ego_model->trailer_articulation_rad = 0.0;
  ego_model->has_trailer_heading = true;
  ego_model->trailer_heading = 0.0;
  ego_model->trailer_present_source = "hmi";
  GuardianOutput debug_output;
  const auto debug_frame =
      BuildSafetyGuardianDebugFrame(1, debug_source, config, debug_output);
  ExpectTrue(debug_frame.ego.polygon.size() == 4U,
             "debug tractor polygon should have four corners");
  if (debug_frame.ego.polygon.size() == 4U) {
    ExpectNear(debug_frame.ego.polygon[0].x, 6.521, 1.0e-9,
               "debug tractor front x");
    ExpectNear(debug_frame.ego.polygon[0].y, 1.30, 1.0e-9,
               "debug tractor left y");
    ExpectNear(debug_frame.ego.polygon[1].x, 6.521, 1.0e-9,
               "debug tractor front-right x");
    ExpectNear(debug_frame.ego.polygon[1].y, -1.30, 1.0e-9,
               "debug tractor right y");
    ExpectNear(debug_frame.ego.polygon[2].x, -1.454, 1.0e-9,
               "debug tractor rear x");
    ExpectNear(debug_frame.ego.polygon[3].x, -1.454, 1.0e-9,
               "debug tractor rear-left x");
  }
  ExpectTrue(debug_frame.ego.hitch_point_valid,
             "debug ego hitch point should be valid");
  ExpectTrue(debug_frame.ego.trailer_valid &&
                 debug_frame.ego.trailer_polygon.size() == 4U,
             "debug ego trailer polygon should have four corners");
  ExpectNear(debug_frame.ego.hitch_point.x, -0.3, 1.0e-9, "debug ego hitch x");
  ExpectNear(debug_frame.ego.hitch_point.y, 0.0, 1.0e-9, "debug ego hitch y");
  if (debug_frame.ego.trailer_polygon.size() == 4U) {
    ExpectNear(debug_frame.ego.trailer_polygon[0].x, 0.55, 1.0e-9,
               "debug ego trailer front x");
    ExpectNear(debug_frame.ego.trailer_polygon[0].y, 1.3, 1.0e-9,
               "debug ego trailer left y");
    ExpectNear(debug_frame.ego.trailer_polygon[2].x, -12.37, 1.0e-9,
               "debug ego trailer rear x");
  }
  const std::string debug_json = DebugFrameToJson(debug_frame);
  ExpectTrue(debug_json.find("\"trailer_valid\":true") != std::string::npos &&
                 debug_json.find("\"trailer_polygon\":[") != std::string::npos,
             "debug JSONL should serialize ego trailer geometry");

  const auto expect_occ_contact = [&config](double x, double y,
                                            const std::string &expected_region,
                                            const std::string &case_name) {
    Frame frame;
    frame.Init(1, 20.0, InputSnapshot{});
    auto *world_model = frame.mutable_world_model();
    world_model->valid = true;
    frame.mutable_primary_driver_model()->has_planning_behavior = true;
    frame.mutable_primary_driver_model()->planning.valid = true;
    world_model->has_occ_polygons = true;

    WorldModelTrajectoryPoint point;
    point.x = 0.0;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = 0.0;
    point.relative_time = 0.0;
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
    SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

    const auto obstacle =
        geom::BuildOrientedBox(geom::Point2D{x, y}, 0.0, 0.10, 0.10);
    WorldModelOccPolygon polygon;
    for (const auto &vertex : obstacle) {
      polygon.points.push_back(WorldModelOccPoint{vertex.x, vertex.y});
    }
    world_model->occ_polygons.emplace_back(std::move(polygon));

    ProcessObstacleInputs(&frame, config);
    GuardianOutput output;
    OccCollisionTask task(MakeInjector(config));
    ExpectTrue(task.Execute(&frame, &output), case_name + " OCC Execute");
    ExpectNoOccCollisionLedger(
        frame, case_name + " OCC IMMINENT/CRITICAL must not enter ledger");
    ExpectTrue(!frame.collision_event_debug().events.empty(),
               case_name + " should create collision event");
    if (!frame.collision_event_debug().events.empty()) {
      const auto &event = frame.collision_event_debug().events.front();
      ExpectTrue(event.contact_body == "TRACTOR", case_name + " contact body");
      ExpectTrue(event.contact_region == expected_region,
                 case_name + " contact region");
    }
  };

  expect_occ_contact(6.55, 0.0, "FRONT", "default tractor front edge");
  expect_occ_contact(-1.48, 0.0, "REAR", "default tractor rear edge");
  expect_occ_contact(0.0, 1.33, "LEFT", "default tractor left edge");
}

void TestEgoCapabilityLimitsTask() {
  SafetyGuardianConfig config;
  config.ego_capability_limits.max_brake_deceleration_mps2 = -5.0;
  config.ego_capability_limits.brake_reaction_time_sec = 0.3;
  config.ego_capability_limits.minimum_stop_distance_m = 1.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  frame.mutable_world_model()->valid = true;
  SetEgoChassis(&frame, 10.0);

  GuardianOutput output;
  EgoCapabilityLimitsTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "EgoCapabilityLimitsTask Execute");

  const auto &envelope = frame.ego_model().capability_limits;
  ExpectTrue(envelope.valid, "safety envelope should be valid");
  ExpectNear(envelope.speed_mps, 10.0, 1.0e-9, "safety envelope speed");
  ExpectNear(envelope.hard_stop_distance_m, 14.0, 1.0e-9, "hard stop distance");
  ExpectNear(envelope.max_brake_deceleration_mps2, -5.0, 1.0e-9,
             "signed max brake decelerate");
  ExpectNear(envelope.min_allowed_decelerate_mps2, -5.0, 1.0e-9,
             "minimum allowed decelerate");
  const auto &ego_model = frame.ego_model();
  ExpectTrue(ego_model.has_capability_limits,
             "ego model should expose capability limits");
  ExpectNear(ego_model.capability_limits.hard_stop_distance_m, 14.0, 1.0e-9,
             "ego model hard stop distance");
}

void TestPrimaryDriverModelTaskRecordsMainFunctionBehavior() {
  SafetyGuardianConfig config;

  InputSnapshot input;
  input.planning.received = true;
  input.planning.last_receive_time_sec = 10.0;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;
  input.planning_snapshot.trajectory_type = 2;
  input.planning_snapshot.scenario_type = 3;
  input.planning_snapshot.stage_type = 4;
  input.planning_snapshot.ipts_function_mode = 5;
  input.planning_snapshot.lane_id = 11;
  input.planning_snapshot.target_lane_id = 12;
  input.planning_snapshot.target_speed_mps = 13.0;
  input.planning_snapshot.is_replan = true;
  input.planning_snapshot.replan_reason = "unit test";
  input.planning_snapshot.follow_vehicle_id = "lead_42";
  input.planning_snapshot.time_headway_sec = 1.2;
  input.planning_snapshot.front_bumper_distance_m = 20.0;
  input.planning_snapshot.distance_to_leader_m = 23.0;
  input.planning_snapshot.find_valid_leading_vehicle = true;
  input.planning_snapshot.is_in_same_lane = true;
  PlanningTrajectoryPointSnapshot point;
  point.x = 0.0;
  point.y = 0.5;
  point.theta = 0.0;
  point.s = 0.0;
  point.relative_time = 0.1;
  input.planning_snapshot.trajectory_points.emplace_back(point);
  auto path_end = point;
  path_end.x = 20.0;
  path_end.s = 20.0;
  path_end.relative_time = 1.0;
  input.planning_snapshot.trajectory_points.emplace_back(path_end);

  input.localization.received = true;
  input.localization.last_receive_time_sec = 10.0;
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  input.localization_snapshot.mutable_linear_velocity()->set_x(5.0);

  input.control.received = true;
  input.control.last_receive_time_sec = 10.0;
  input.control_snapshot.has_message = true;
  input.control_snapshot.timestamp_sec = 10.0;
  input.control_snapshot.decelerate = -1.5;
  input.control_snapshot.decelerate_isvalid = true;
  input.control_snapshot.steering = 8.0;
  input.control_snapshot.steering_isvalid = true;
  input.control_snapshot.speed_mps = 12.0;
  input.control_snapshot.emergency_brake = false;
  input.control_snapshot.mpc_lateral_error_m = 0.2;
  input.control_snapshot.has_mpc_lateral_error = true;

  input.lead_vehicles.received = true;
  input.lead_vehicles.last_receive_time_sec = 10.0;
  input.lead_vehicles_snapshot.add_lead_vehicles()->set_id(42);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  auto injector = MakeInjector(config);
  WorldModelTask world_model_task(injector);
  PrimaryDriverModelTask primary_driver_task(injector);
  ExpectTrue(world_model_task.Execute(&frame, &output),
             "WorldModelTask for primary driver Execute");
  ExpectTrue(primary_driver_task.Execute(&frame, &output),
             "PrimaryDriverModelTask Execute");

  const auto &primary_driver = frame.primary_driver_model();
  ExpectTrue(primary_driver.HasPlanningBehavior(),
             "primary driver should record planning behavior");
  ExpectTrue(primary_driver.planning_input_received,
             "primary driver should record planning input received state");
  ExpectNear(primary_driver.planning_last_receive_time_sec, 10.0, 1.0e-9,
             "primary driver planning last receive time");
  ExpectTrue(primary_driver.HasControlBehavior(),
             "primary driver should record control behavior");
  ExpectTrue(primary_driver.HasPlatoonBehavior(),
             "primary driver should record platoon behavior");
  ExpectNear(primary_driver.Planning().target_speed_mps, 13.0, 1.0e-9,
             "primary planning target speed");
  ExpectTrue(primary_driver.Planning().trajectory.size() == 2,
             "primary planning trajectory should be copied");
  ExpectNear(primary_driver.Control().decelerate, -1.5, 1.0e-9,
             "primary control decelerate");
  ExpectNear(primary_driver.Control().mpc_lateral_error_m, 0.2, 1.0e-9,
             "primary control lateral error");
  ExpectTrue(primary_driver.Platoon().lead_vehicle_count == 1,
             "primary platoon should record lead vehicle count");
  ExpectNear(primary_driver.Platoon().time_headway_sec, 1.2, 1.0e-9,
             "primary platoon time headway");
  ExpectTrue(primary_driver.HasTrackingError(),
             "primary should self-compute planning tracking error");
  // Vehicle-frame planning at (0, 0.5), ego at origin → lateral = -0.5.
  ExpectNear(primary_driver.tracking_lateral_error_m, -0.5, 1.0e-9,
             "self-computed lateral tracking error");
  ExpectNear(primary_driver.tracking_heading_error_rad, 0.0, 1.0e-9,
             "self-computed heading tracking error");
  ExpectTrue(primary_driver.HasControlAdjustedPlanningTrajectory(),
             "primary should build control-adjusted planning trajectory");
  ExpectTrue(primary_driver.control_adjusted_planning_trajectory.size() == 2,
             "control-adjusted trajectory size");
  // Lateral -0.5 along +y normal shifts y from 0.5 to 0 (onto ego).
  ExpectNear(primary_driver.control_adjusted_planning_trajectory.front().x, 0.0,
             1.0e-9, "control-adjusted x");
  ExpectNear(primary_driver.control_adjusted_planning_trajectory.front().y, 0.0,
             1.0e-9, "control-adjusted y from self-computed lateral error");
  ExpectTrue(frame.ego_model().HasPathGeometry(),
             "ego predicted trajectory should contain planning path geometry");
  ExpectTrue(frame.ego_model().HasTimeTrajectory(),
             "fresh localization should produce time trajectory");
  if (frame.ego_model().HasPathGeometry()) {
    const auto &projected =
        frame.ego_model().PredictedTrajectory().path_points.front();
    ExpectNear(projected.x, 0.0, 1.0e-9,
               "t=0 path point should be the orthogonal projection");
    ExpectNear(projected.y, 0.0, 1.0e-9,
               "prediction path should apply tracking-error normal offset");
    ExpectNear(projected.s, 0.0, 1.0e-9,
               "projected path s should be rebased to zero");
  }
}

void FillStraightPlanningTrajectory(InputSnapshot* input, double lateral_y) {
  input->planning.received = true;
  input->planning.last_receive_time_sec = 10.0;
  input->planning_snapshot.has_message = true;
  input->planning_snapshot.timestamp_sec = 10.0;
  input->planning_snapshot.trajectory_points.clear();
  for (int i = 0; i < 6; ++i) {
    PlanningTrajectoryPointSnapshot point;
    point.x = static_cast<double>(i) * 5.0;
    point.y = lateral_y;
    point.theta = 0.0;
    point.kappa = 0.0;
    point.s = point.x;
    point.v = 10.0;
    point.a = 0.0;
    point.relative_time = static_cast<double>(i) * 0.1;
    input->planning_snapshot.trajectory_points.emplace_back(point);
  }
}

void TestPlanningRiskTaskUsesPrimaryDriverModel() {
  SafetyGuardianConfig config;
  config.planning_trajectory_sanity.min_trajectory_point_count = 2;
  // Skip enter grace so B evaluates on the first HNP_CONTROL frame.
  config.planning_trajectory_sanity.input_hnp_control_grace_sec = 0.0;

  InputSnapshot input;
  FillStraightPlanningTrajectory(&input, 0.0);
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 10.0;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);
  // Non-monotonic relative_time → B geometry channel.
  input.planning_snapshot.trajectory_points[1].relative_time = -0.05;

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  auto injector = MakeInjector(config);
  PrimaryDriverModelTask primary_driver_task(injector);
  PlanningRiskTask planning_risk_task(injector);

  ExpectTrue(primary_driver_task.Execute(&frame, &output),
             "PrimaryDriverModelTask for planning sanity Execute");
  ExpectTrue(planning_risk_task.Execute(&frame, &output),
             "PlanningRiskTask Execute");

  const auto& summary =
      frame.primary_driver_model().planning.trajectory_summary;
  ExpectTrue(summary.checked, "planning trajectory summary should be checked");
  ExpectTrue(!summary.valid, "planning trajectory summary should be invalid");
  ExpectTrue(frame.safety_codriver_model().alarms.trajectory_sanity_warn.active,
             "geometry failure should light trajectory_sanity_warn");
  ExpectTrue(frame.trajectory_sanity_debug().geometry.time_not_monotonic,
             "geometry debug should mark time_not_monotonic");
  ExpectTrue(frame.trajectory_sanity_debug().geometry.channel.triggered,
             "geometry channel should trigger");

  bool found = false;
  for (const auto& issue : frame.primary_driver_model().issues) {
    if (issue.code == "PLANNING_TRAJECTORY_TIME_NOT_MONOTONIC") {
      found = true;
      break;
    }
  }
  ExpectTrue(found, "planning trajectory time monotonicity issue");
}

void TestTrajectorySanityInputSkipsOutsideHnpControl() {
  SafetyGuardianConfig config;
  config.planning_trajectory_sanity.input_missing_consecutive_frames = 1;
  config.planning_trajectory_sanity.input_hnp_control_grace_sec = 0.0;

  InputSnapshot input;
  // No planning → would fail A if evaluated.
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 10.0;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(2);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  auto injector = MakeInjector(config);
  PlanningRiskTask task(injector);
  ExpectTrue(task.Execute(&frame, &output), "sanity outside HNP Execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.trajectory_sanity_warn.active,
             "A must not light outside HNP_CONTROL");
  ExpectTrue(!frame.trajectory_sanity_debug().input.channel.evaluated,
             "A should not evaluate outside HNP_CONTROL");
  ExpectTrue(frame.trajectory_sanity_debug().input.channel.info ==
                 "skip_non_hnp_control",
             "A should skip outside HNP_CONTROL");
  ExpectTrue(!frame.trajectory_sanity_debug().geometry.channel.evaluated,
             "B should not evaluate outside HNP_CONTROL");
  ExpectTrue(frame.trajectory_sanity_debug().geometry.channel.info ==
                 "skip_non_hnp_control",
             "B should skip outside HNP_CONTROL");

  // Bad geometry still must not light B outside HNP_CONTROL.
  FillStraightPlanningTrajectory(&input, 0.0);
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 10.0;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(1);
  input.planning_snapshot.trajectory_points.clear();
  Frame geom_frame;
  geom_frame.Init(2, 10.0, input);
  GuardianOutput geom_output;
  PrimaryDriverModelTask primary_driver_task(injector);
  ExpectTrue(primary_driver_task.Execute(&geom_frame, &geom_output),
             "PrimaryDriverModelTask outside HNP for empty geometry");
  ExpectTrue(task.Execute(&geom_frame, &geom_output),
             "sanity empty geometry outside HNP Execute");
  ExpectTrue(
      !geom_frame.safety_codriver_model().alarms.trajectory_sanity_warn.active,
      "B must not light outside HNP_CONTROL");
  ExpectTrue(!geom_frame.trajectory_sanity_debug().geometry.channel.evaluated,
             "B stays unevaluated for empty trajectory outside HNP_CONTROL");
  ExpectTrue(!geom_frame.trajectory_sanity_debug().geometry.channel.triggered,
             "B must not trigger outside HNP_CONTROL");
}

void TestTrajectorySanityInputConsecutiveFramesAndGrace() {
  SafetyGuardianConfig config;
  config.planning_trajectory_sanity.input_missing_consecutive_frames = 2;
  config.planning_trajectory_sanity.input_hnp_control_grace_sec = 3.0;

  InputSnapshot input;
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 1.0;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);

  auto injector = MakeInjector(config);
  PlanningRiskTask task(injector);
  GuardianOutput output;

  Frame grace;
  grace.Init(1, 1.0, input);
  ExpectTrue(task.Execute(&grace, &output), "grace frame Execute");
  ExpectTrue(!grace.safety_codriver_model().alarms.trajectory_sanity_warn.active,
             "A silent during HNP grace");
  ExpectTrue(grace.trajectory_sanity_debug().input.grace_active,
             "grace_active during first 3s");
  ExpectTrue(!grace.trajectory_sanity_debug().geometry.channel.evaluated,
             "B also silent during HNP grace");
  ExpectTrue(grace.trajectory_sanity_debug().geometry.channel.info ==
                 "skip_hnp_control_grace",
             "B skip_hnp_control_grace during enter grace");

  Frame wait;
  wait.Init(2, 5.0, input);
  ExpectTrue(task.Execute(&wait, &output), "miss streak 1 Execute");
  ExpectTrue(!wait.safety_codriver_model().alarms.trajectory_sanity_warn.active,
             "A needs consecutive frames");
  ExpectTrue(wait.trajectory_sanity_debug().input.miss_streak == 1,
             "miss_streak should be 1");

  Frame fire;
  fire.Init(3, 5.1, input);
  ExpectTrue(task.Execute(&fire, &output), "miss streak 2 Execute");
  ExpectTrue(fire.safety_codriver_model().alarms.trajectory_sanity_warn.active,
             "A lights after consecutive misses");
  ExpectTrue(fire.trajectory_sanity_debug().input.channel.triggered,
             "input channel triggered");
}

void TestTrajectorySanityLeadFollowInconsistencyAndSuppress() {
  SafetyGuardianConfig config;
  config.planning_trajectory_sanity.lead_follow_consecutive_frames = 2;
  config.planning_trajectory_sanity.lead_follow_max_lateral_offset_m = 1.0;
  config.planning_trajectory_sanity.lead_follow_sample_s_min_m = 0.0;
  config.planning_trajectory_sanity.lead_follow_sample_s_max_m = 40.0;

  InputSnapshot input;
  FillStraightPlanningTrajectory(&input, 2.5);  // > 1.0 m lateral
  input.planning_snapshot.ipts_function_mode = 2;
  input.planning_snapshot.follow_vehicle_id = "42";
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 10.0;
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);

  auto injector = MakeInjector(config);
  PrimaryDriverModelTask primary_task(injector);
  PlanningRiskTask risk_task(injector);
  GuardianOutput output;

  auto run = [&](uint64_t seq, double t, Frame* frame) {
    frame->Init(seq, t, input);
    ExpectTrue(primary_task.Execute(frame, &output), "primary for D");
    auto* world = frame->mutable_world_model();
    world->has_lead_reference_line = true;
    world->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
    world->lead_reference_line.points.clear();
    for (int i = 0; i < 10; ++i) {
      world->lead_reference_line.points.push_back(
          WorldModelLanePoint{static_cast<double>(i) * 5.0, 0.0});
    }
    ExpectTrue(risk_task.Execute(frame, &output), "risk for D");
  };

  Frame f0;
  run(1, 10.0, &f0);
  ExpectTrue(!f0.safety_codriver_model().alarms.trajectory_sanity_warn.active,
             "D waits for consecutive frames");
  ExpectTrue(f0.trajectory_sanity_debug().lead_follow.streak == 1,
             "D streak 1");

  Frame f1;
  run(2, 10.1, &f1);
  ExpectTrue(f1.safety_codriver_model().alarms.trajectory_sanity_warn.active,
             "D lights after consecutive offset");
  ExpectTrue(f1.trajectory_sanity_debug().lead_follow.channel.triggered,
             "lead_follow channel triggered");

  // Safety steering suppress clears D.
  injector->internal()->safety_steering_suppress_until_sec = 20.0;
  Frame f2;
  run(3, 10.2, &f2);
  ExpectTrue(
      !f2.trajectory_sanity_debug().lead_follow.channel.triggered,
      "D suppressed by HardSteeringSuppressed");
  ExpectTrue(f2.trajectory_sanity_debug().lead_follow.suppress_safety_steering,
             "suppress_safety_steering flag");
  ExpectTrue(f2.trajectory_sanity_debug().lead_follow.streak == 0,
             "D streak cleared on suppress");

  // Deviation-side cue suppress + post-release hold (~2s, config default).
  injector->internal()->safety_steering_suppress_until_sec = -1.0;

  input.planning_snapshot.turn_signal = 1;  // LEFT → suppress_deviation_side
  Frame f3;
  run(4, 11.0, &f3);
  ExpectTrue(f3.trajectory_sanity_debug().lead_follow.suppress_deviation_side,
             "D suppressed while turn_signal on");
  ExpectTrue(
      f3.trajectory_sanity_debug().lead_follow.channel.info ==
          "suppress_deviation_side",
      "raw deviation cue info");
  ExpectTrue(f3.trajectory_sanity_debug().lead_follow.streak == 0,
             "D streak cleared on deviation suppress");

  input.planning_snapshot.turn_signal = 0;  // release cue
  Frame f4;
  run(5, 11.1, &f4);
  ExpectTrue(f4.trajectory_sanity_debug().lead_follow.suppress_deviation_side,
             "D still suppressed in post-release hold");
  ExpectTrue(
      f4.trajectory_sanity_debug().lead_follow.channel.info ==
          "suppress_deviation_side_hold",
      "hold info after cue release");
  ExpectTrue(!f4.trajectory_sanity_debug().lead_follow.channel.triggered,
             "D not triggered during hold");

  Frame f5;
  run(6, 12.9, &f5);
  ExpectTrue(
      f5.trajectory_sanity_debug().lead_follow.channel.info ==
          "suppress_deviation_side_hold",
      "hold still active just before expiry");

  // Hold armed at t=11.0 → until=13.0; at t=13.0 hold ends.
  Frame f6;
  run(7, 13.0, &f6);
  ExpectTrue(!f6.trajectory_sanity_debug().lead_follow.suppress_deviation_side,
             "hold expired at until boundary");
  ExpectTrue(f6.trajectory_sanity_debug().lead_follow.streak == 1,
             "D streak restarts after hold");

  Frame f7;
  run(8, 13.1, &f7);
  ExpectTrue(f7.trajectory_sanity_debug().lead_follow.channel.triggered,
             "D retriggers after hold + consecutive frames");
}

void TestEgoPredictedTrajectoryAppliesPathTrackingOffset() {
  SafetyGuardianConfig config;
  InputSnapshot input;
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 10.0;
  input.chassis_snapshot.mutable_vehicle_speed_info()->set_isvalid(true);
  input.chassis_snapshot.mutable_vehicle_body_info()->set_is_trailer_jointed(
      true);
  // HNP_CONTROL so ego_predicted uses laterally-shifted planning path.
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);
  input.trailer_detection.received = true;
  input.trailer_detection.last_receive_time_sec = 10.0;
  input.trailer_detection_snapshot.set_valid(true);
  input.trailer_detection_snapshot.set_theta(0.35);
  input.planning.received = true;
  input.planning.last_receive_time_sec = 10.0;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;

  const double raw_path_heading = 0.1;
  const double tangent_x = std::cos(raw_path_heading);
  const double tangent_y = std::sin(raw_path_heading);
  const double normal_x = -tangent_y;
  const double normal_y = tangent_x;
  PlanningTrajectoryPointSnapshot start;
  start.x = 2.0 * tangent_x + normal_x;
  start.y = 2.0 * tangent_y + normal_y;
  start.theta = raw_path_heading;
  start.kappa = 0.0;
  start.s = 0.0;
  start.v = -1000.0;
  start.a = 1000.0;
  // NaN relative_time: path geometry / tracking only; no timed control-adjusted.
  start.relative_time = std::numeric_limits<double>::quiet_NaN();
  input.planning_snapshot.trajectory_points.emplace_back(start);
  auto end = start;
  end.x = 10.0 * tangent_x + normal_x;
  end.y = 10.0 * tangent_y + normal_y;
  end.s = 8.0;
  end.v = 1000.0;
  end.a = -1000.0;
  end.relative_time = std::numeric_limits<double>::quiet_NaN();
  input.planning_snapshot.trajectory_points.emplace_back(end);

  input.localization.received = true;
  input.localization.last_receive_time_sec = 10.0;
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  input.localization_snapshot.mutable_linear_velocity()->set_x(4.0);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  auto injector = MakeInjector(config);
  WorldModelTask world_model_task(injector);
  PrimaryDriverModelTask primary_driver_task(injector);
  ExpectTrue(world_model_task.Execute(&frame, &output),
             "WorldModelTask for path tracking offset Execute");
  ExpectTrue(primary_driver_task.Execute(&frame, &output),
             "PrimaryDriverModelTask for path tracking offset Execute");

  const auto &primary_driver = frame.primary_driver_model();
  ExpectTrue(primary_driver.HasTrackingError(),
             "tracking error should be computed from planning.trajectory_point");
  ExpectNear(primary_driver.tracking_lateral_error_m, -1.0, 1.0e-9,
             "path tracking lateral error");
  ExpectNear(primary_driver.tracking_heading_error_rad, -raw_path_heading,
             1.0e-9, "path tracking heading error");
  ExpectTrue(!primary_driver.HasControlAdjustedPlanningTrajectory(),
             "untimed trajectory_point should only disable control-adjusted");

  const auto &predicted = frame.ego_model().PredictedTrajectory();
  ExpectTrue(predicted.HasPathGeometry(),
             "adjusted planning path should create prediction geometry");
  ExpectTrue(predicted.HasTimeTrajectory(),
             "localization motion should create time samples");
  if (predicted.HasPathGeometry()) {
    ExpectNear(predicted.path_points.front().x, 0.0, 1.0e-9,
               "t=0 should project onto adjusted planning path");
    ExpectNear(predicted.path_points.front().y, 0.0, 1.0e-9,
               "planning path should be shifted along its normal");
    ExpectNear(predicted.path_points.front().s, 0.0, 1.0e-9,
               "adjusted projected path should restart at s zero");
    // Lateral-only offset keeps planning path theta (no heading-error bake-in).
    ExpectNear(predicted.path_points.front().theta, raw_path_heading, 1.0e-9,
               "t=0 path heading should keep planning theta");
    if (predicted.path_points.size() >= 2U) {
      const auto &a = predicted.path_points[0];
      const auto &b = predicted.path_points[1];
      const double geom_heading = std::atan2(b.y - a.y, b.x - a.x);
      ExpectNear(geom::NormalizeAngle(a.theta - geom_heading), 0.0, 1.0e-6,
                 "adjusted path theta should match path tangent");
    }
  }
  if (predicted.HasTimeTrajectory()) {
    const auto &first_sample = predicted.trajectory_samples.front();
    ExpectNear(first_sample.x, 0.0, 1.0e-9,
               "t=0 sample x should align with the current tractor");
    ExpectNear(first_sample.y, 0.0, 1.0e-9,
               "t=0 sample y should align with the current tractor");
    ExpectNear(first_sample.theta, raw_path_heading, 1.0e-9,
               "t=0 sample heading should keep planning theta");
    ExpectNear(first_sample.v, 4.0, 1.0e-9,
               "sample speed should come from localization");

    const auto expected_tractor = geom::BuildVehicleBoxFromReference(
        {0.0, 0.0}, raw_path_heading,
        config.ego_geometry.ego_front_offset_m +
            config.ego_geometry.collision_buffer_m,
        config.ego_geometry.ego_rear_offset_m +
            config.ego_geometry.collision_buffer_m,
        config.ego_geometry.ego_half_width_m +
            config.ego_geometry.collision_buffer_m);
    ExpectTrue(first_sample.tractor_polygon.size() == expected_tractor.size(),
               "t=0 tractor polygon should match the current tractor");
    if (first_sample.tractor_polygon.size() == expected_tractor.size()) {
      for (std::size_t i = 0; i < expected_tractor.size(); ++i) {
        ExpectNear(first_sample.tractor_polygon[i].x, expected_tractor[i].x,
                   1.0e-9, "t=0 tractor polygon x");
        ExpectNear(first_sample.tractor_polygon[i].y, expected_tractor[i].y,
                   1.0e-9, "t=0 tractor polygon y");
      }
    }

    // TrailerDetection.theta is articulation vs tractor; world trailer heading
    // follows the (laterally shifted) planning tractor theta.
    const double articulation_rad = 0.35;
    const double trailer_heading =
        geom::NormalizeAngle(raw_path_heading + articulation_rad);
    const double hitch_x =
        -config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m *
        std::cos(raw_path_heading);
    const double hitch_y =
        -config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m *
        std::sin(raw_path_heading);
    const geom::Point2D hitch{hitch_x, hitch_y};
    const geom::Point2D trailer_axle{
        hitch.x - config.ego_geometry.trailer.hitch_to_trailer_axle_m *
                      std::cos(trailer_heading),
        hitch.y - config.ego_geometry.trailer.hitch_to_trailer_axle_m *
                      std::sin(trailer_heading)};
    const auto expected_trailer = geom::BuildVehicleBoxFromReference(
        trailer_axle, trailer_heading,
        config.ego_geometry.trailer.trailer_front_offset_m +
            config.ego_geometry.collision_buffer_m,
        config.ego_geometry.trailer.trailer_rear_offset_m +
            config.ego_geometry.collision_buffer_m,
        config.ego_geometry.trailer.trailer_half_width_m +
            config.ego_geometry.collision_buffer_m);
    ExpectTrue(first_sample.trailer_valid,
               "t=0 sample should contain the current trailer");
    ExpectNear(first_sample.trailer_heading, trailer_heading, 1.0e-9,
               "t=0 trailer heading should follow planning tractor + articulation");
    ExpectTrue(first_sample.trailer_polygon.size() == expected_trailer.size(),
               "t=0 trailer polygon should match the current trailer");
    if (first_sample.trailer_polygon.size() == expected_trailer.size()) {
      for (std::size_t i = 0; i < expected_trailer.size(); ++i) {
        ExpectNear(first_sample.trailer_polygon[i].x, expected_trailer[i].x,
                   1.0e-9, "t=0 trailer polygon x");
        ExpectNear(first_sample.trailer_polygon[i].y, expected_trailer[i].y,
                   1.0e-9, "t=0 trailer polygon y");
      }
    }
  }
}

void TestEgoPredictedTrajectoryUsesFollowedEscapePath() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.5;
  config.ego_predicted_trajectory.max_horizon_sec = 2.0;

  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  ego->state.world_x = 0.0;
  ego->state.world_y = 0.0;
  ego->state.world_heading = 0.0;
  ego->state.speed_mps = 5.0;

  SelectedTrajectory selected;
  selected.valid = true;
  selected.type = ResponseTrajectoryType::LATERAL_LEFT;
  for (int i = 0; i <= 10; ++i) {
    ResponseTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 1.0;
    point.theta = 0.0;
    point.s = static_cast<double>(i);
    point.curvature = 0.0;
    selected.points.emplace_back(point);
  }

  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = 5.0;
  motion.acceleration_mps2 = 0.0;
  ExpectTrue(BuildEgoPredictedFromTrackedEscapePath(
                 *ego, EscapePointsToPath(selected.points), motion, config,
                 &ego->ego_predicted_trajectory),
             "escape path plus tracking offset should build prediction");
  const auto& predicted = ego->PredictedTrajectory();
  ExpectTrue(predicted.source == EgoPredictedTrajectorySource::SAFETY_GUARDIAN,
             "followed escape should mark SAFETY_GUARDIAN as the source");
  ExpectTrue(predicted.HasPathGeometry() && predicted.HasTimeTrajectory(),
             "followed escape should produce path and time samples");
  ExpectNear(predicted.path_points.front().x, 0.0, 1.0e-6,
             "t=0 should stay on the current tractor after lateral offset");
  ExpectNear(predicted.path_points.front().y, 0.0, 1.0e-6,
             "lateral tracking offset should shift the escape path onto ego");
  ExpectNear(predicted.path_points.front().theta, 0.0, 1.0e-6,
             "heading tracking offset should align t=0 with ego heading");
  bool found_ahead = false;
  for (const auto& point : predicted.path_points) {
    if (point.s > 2.0) {
      ExpectNear(point.y, 0.0, 1.0e-6,
                 "offset escape path should remain on the shifted corridor");
      found_ahead = true;
      break;
    }
  }
  ExpectTrue(found_ahead, "shifted escape path should keep forward samples");

  selected.deceleration_mps2 = 4.0;
  auto injector = MakeInjector(config);
  CaptureFollowedEscapePath(injector->internal().get(), frame, selected);
  ExpectTrue(injector->internal()->followed_escape_path().valid,
             "tracking a lateral escape should persist the path");
  ExpectNear(injector->internal()->followed_escape_path().deceleration_mps2, 4.0,
             1.0e-9, "followed escape should keep the coupled lon brake");

  ego->state.world_x = 2.0;
  std::vector<WorldModelTrajectoryPoint> transformed;
  ExpectTrue(LoadFollowedEscapePathInCurrentFrame(*injector->internal(), frame,
                                                  &transformed),
             "next frame should reload the followed escape path");
  ExpectTrue(transformed.size() >= 2U, "transformed escape path needs geometry");
  ExpectNear(transformed.front().x, -2.0, 1.0e-6,
             "stored escape path should move with the new ego origin");
  ExpectNear(transformed.front().y, 1.0, 1.0e-6,
             "world-frame transform should keep the raw escape lateral offset");

  EgoPredictedTrajectory next_predicted;
  ExpectTrue(BuildEgoPredictedFromTrackedEscapePath(
                 *ego, transformed, motion, config, &next_predicted,
                 injector->internal()->followed_escape_path().deceleration_mps2),
             "next-frame collision prediction should use the followed escape");
  ExpectTrue(next_predicted.source ==
                 EgoPredictedTrajectorySource::SAFETY_GUARDIAN,
             "next-frame source should remain SAFETY_GUARDIAN");
  ExpectNear(next_predicted.path_points.front().y, 0.0, 1.0e-6,
             "next frame should again apply the current lateral tracking offset");
  ExpectTrue(next_predicted.HasTimeTrajectory(),
             "braked escape prediction should keep time samples");
  if (next_predicted.HasTimeTrajectory()) {
    ExpectNear(next_predicted.trajectory_samples.front().v, 5.0, 1.0e-6,
               "t=0 speed should stay at the current ego speed");
    ExpectNear(next_predicted.trajectory_samples.back().a, 0.0, 1.0e-6,
               "stopped sample should hold zero acceleration");
    ExpectNear(next_predicted.trajectory_samples.back().v, 0.0, 1.0e-6,
               "RSS brake along the escape path should stop inside the horizon");
  }
}

void FillPlanningPredictedStraight(Frame* frame, double speed_mps,
                                   double ego_collision_buffer_m = 0.0) {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  // Match primary_driver_model_task: planning clear bakes planning ego buffer.
  config.ego_geometry.collision_buffer_m = ego_collision_buffer_m;
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = speed_mps;
  const double speed = std::max(speed_mps, geom::kEpsilon);
  std::vector<WorldModelTrajectoryPoint> trajectory;
  for (int i = 0; i <= 40; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.kappa = 0.0;
    point.s = static_cast<double>(i);
    point.v = speed_mps;
    point.a = 0.0;
    point.relative_time = static_cast<double>(i) / speed;
    trajectory.emplace_back(point);
  }
  BuildEgoPredictedFromTimedTrajectory(
      *ego, trajectory, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, &ego->planning_ego_predicted_trajectory);
}

void AddProcessedOnPathBox(Frame* frame, double x, double y) {
  WorldModelObstacle obstacle;
  obstacle.id = 7;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.is_static = true;
  auto* world_model = frame->mutable_world_model();
  world_model->valid = true;
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.push_back(obstacle);
}

void AddProcessedOnPathVru(Frame* frame, double x, double y,
                           WorldModelObstacle::ObstacleType type) {
  WorldModelObstacle obstacle;
  obstacle.id = 17;
  obstacle.type = type;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = 0.8;
  obstacle.width = 0.8;
  obstacle.is_static = true;
  auto* world_model = frame->mutable_world_model();
  world_model->valid = true;
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.push_back(obstacle);
}

void AddProcessedOnPathOccBox(Frame* frame, double x, double y) {
  WorldModelOccPolygon polygon;
  const double half_length = 2.0;
  const double half_width = 1.0;
  polygon.points.push_back(
      WorldModelOccPoint{x - half_length, y - half_width});
  polygon.points.push_back(
      WorldModelOccPoint{x + half_length, y - half_width});
  polygon.points.push_back(
      WorldModelOccPoint{x + half_length, y + half_width});
  polygon.points.push_back(
      WorldModelOccPoint{x - half_length, y + half_width});
  auto* world_model = frame->mutable_world_model();
  world_model->valid = true;
  world_model->has_processed_occ_polygons = true;
  world_model->processed_occ_polygons.push_back(polygon);
}

void TestPlanningPathHasImminentCollisionAlongUnadjustedPath() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillPlanningPredictedStraight(&frame, 10.0);
  AddProcessedOnPathBox(&frame, 8.0, 0.0);
  ExpectTrue(PlanningPathHasImminentCollision(frame, SafetyGuardianConfig{}),
             "body overlap on the planning path within planning TTC is imminent");

  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedOnPathBox(&frame, 8.0, 20.0);
  ExpectTrue(!PlanningPathHasImminentCollision(frame, SafetyGuardianConfig{}),
             "far lateral obstacle on the planning path is not imminent");
}

void TestPlanningPathSkipsOccWhenCollisionDisabled() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillPlanningPredictedStraight(&frame, 10.0);
  AddProcessedOnPathOccBox(&frame, 8.0, 0.0);

  SafetyGuardianConfig enabled;
  enabled.lateral_escape.planning_path_occ_enabled = true;
  enabled.occ_collision.collision_enabled = false;
  ExpectTrue(PlanningPathHasImminentCollision(frame, enabled),
             "OCC on the planning path is imminent when C2 OCC scan is on");

  SafetyGuardianConfig disabled;
  disabled.lateral_escape.planning_path_occ_enabled = false;
  disabled.occ_collision.collision_enabled = true;
  ExpectTrue(!PlanningPathHasImminentCollision(frame, disabled),
             "C2 OCC scan off must not make planning path imminent");
}

void AddProcessedDynamicCrossingBox(Frame* frame, double x, double y,
                                    double vy) {
  WorldModelObstacle obstacle;
  obstacle.id = 8;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.vx = 0.0;
  obstacle.vy = vy;
  obstacle.is_static = false;
  auto* world_model = frame->mutable_world_model();
  world_model->valid = true;
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.push_back(obstacle);
}

void TestPlanningPathHasImminentCollisionDetectsDynamicObstacle() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillPlanningPredictedStraight(&frame, 10.0);
  // Current pose is far lateral (static path query would miss); kinematic
  // motion crosses the planning path within planning TTC.
  AddProcessedDynamicCrossingBox(&frame, 15.0, 5.0, -5.0);
  ExpectTrue(PlanningPathHasImminentCollision(frame, SafetyGuardianConfig{}),
             "dynamic obstacle that reaches the path within planning TTC is imminent");

  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedDynamicCrossingBox(&frame, 15.0, 5.0, 0.0);
  ExpectTrue(!PlanningPathHasImminentCollision(frame, SafetyGuardianConfig{}),
             "dynamic obstacle that stays far lateral is not imminent");
}

void TestPlanningPathClearUsesConfigurableTtcAndBuffers() {
  SafetyGuardianConfig config;
  ExpectNear(config.lateral_escape.planning_collision_ttc_sec, 4.0, 1.0e-9,
             "default planning clear TTC");
  ExpectNear(config.lateral_escape.candidate_collision_horizon_sec, 2.0, 1.0e-9,
             "default candidate collision horizon");
  ExpectNear(PlanningEgoCollisionBufferM(config, 0.0), 0.4, 1.0e-9,
             "default planning clear ego buffer");
  ExpectNear(MakePlanningClearCollisionConfig(config, 0.0)
                 .prediction_obstacle_collision.obstacle_buffer_m,
             0.4, 1.0e-9, "default planning clear obstacle buffer");
  ExpectNear(config.lateral_escape.lateral_domain_m, 12.0, 1.0e-9,
             "default free-l lateral domain");
  ExpectNear(config.ego_geometry.collision_buffer_m, 0.2, 1.0e-9,
             "risk ego buffer stays independent of planning clear");
  ExpectNear(config.prediction_obstacle_collision.obstacle_buffer_m, 0.2, 1.0e-9,
             "risk obstacle buffer stays independent of planning clear");
  ExpectNear(config.prediction_obstacle_collision.vru_obstacle_buffer_m, 0.3,
             1.0e-9, "risk VRU buffer defaults to 0.3 (enabled)");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillPlanningPredictedStraight(&frame, 10.0);
  // On-path box at x=30 → relative_time=3.0s with v=10.
  AddProcessedOnPathBox(&frame, 30.0, 0.0);
  ExpectTrue(PlanningPathHasImminentCollision(frame, config),
             "default planning TTC=4s should see collision at t=3s");

  config.lateral_escape.planning_collision_ttc_sec = 2.0;
  ExpectTrue(!PlanningPathHasImminentCollision(frame, config),
             "planning TTC=2s should miss collision at t=3s");

  // Near-miss laterally: gap ~0.55m between body edges with zero buffers
  // (ego half_width default + obs half_width=1.0). Planning adds 0.4/0.4 on
  // zero risk buffers close the gap; EscapePath path is unaffected.
  // Rebuild occupancy so the planning ego buffer is baked into boxes.
  const auto set_planning_adds = [&config](double ego_add, double obs_add,
                                           double vru_add) {
    config.lateral_escape.planning_buffer_add_speed_kph = {0.0};
    config.lateral_escape.planning_ego_buffer_add_m = {ego_add};
    config.lateral_escape.planning_obstacle_buffer_add_m = {obs_add};
    config.lateral_escape.planning_vru_obstacle_buffer_add_m = {vru_add};
  };
  config.lateral_escape.planning_collision_ttc_sec = 4.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.0;
  config.prediction_obstacle_collision.vru_obstacle_buffer_m = -1.0;
  set_planning_adds(0.4, 0.4, 0.4);
  FillPlanningPredictedStraight(&frame, 10.0, /*ego_collision_buffer_m=*/0.4);
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  const double ego_hw = config.ego_geometry.ego_half_width_m;
  AddProcessedOnPathBox(&frame, 8.0, ego_hw + 1.0 + 0.55);
  ExpectTrue(PlanningPathHasImminentCollision(frame, config),
             "planning 0.4/0.4 buffers should treat near-miss as collision");

  FillPlanningPredictedStraight(&frame, 10.0, /*ego_collision_buffer_m=*/0.0);
  set_planning_adds(0.0, 0.0, 0.0);
  ExpectTrue(!PlanningPathHasImminentCollision(frame, config),
             "zero planning buffers should keep the near-miss clear");

  // VRU near-miss: gap 0.55m with ego buffer 0 / general buffer 0.4 stays clear;
  // VRU add 0.8 (disabled risk VRU buffer falls back to the zero generic base)
  // closes it. Vehicle at same pose stays clear.
  set_planning_adds(0.0, 0.4, 0.8);
  const double vru_half = 0.4;
  const double vru_gap = 0.55;
  const double vru_y = ego_hw + vru_half + vru_gap;
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedOnPathVru(&frame, 8.0, vru_y,
                        WorldModelObstacle::ObstacleType::PEDESTRIAN);
  ExpectTrue(PlanningPathHasImminentCollision(frame, config),
             "planning VRU buffer 0.8 should hit pedestrian near-miss");
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedOnPathVru(&frame, 8.0, vru_y,
                        WorldModelObstacle::ObstacleType::BICYCLE);
  ExpectTrue(PlanningPathHasImminentCollision(frame, config),
             "planning VRU buffer 0.8 should hit bicycle near-miss");
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedOnPathBox(&frame, 8.0, ego_hw + 1.0 + vru_gap);
  ExpectTrue(!PlanningPathHasImminentCollision(frame, config),
             "vehicle near-miss should still use planning_obstacle_buffer 0.4");
}

void TestRiskCollisionBufferBySpeed() {
  SafetyGuardianConfig config;
  ExpectNear(RiskEgoCollisionBufferM(config, 0.0), 0.2, 1.0e-9,
             "empty risk LUT falls back to ego scalar");
  ExpectNear(RiskTruckObstacleCollisionBufferM(config, 0.0), 0.3, 1.0e-9,
             "empty risk LUT falls back to truck scalar");

  auto& risk = config.prediction_obstacle_collision;
  // Match shipped conf crawl / mid / high breakpoints.
  risk.buffer_speed_kph = {0.0, 5.0, 15.0, 30.0};
  risk.ego_buffer_m_by_speed = {0.10, 0.10, 0.10, 0.20};
  risk.obstacle_buffer_m_by_speed = {0.15, 0.15, 0.15, 0.20};
  risk.truck_obstacle_buffer_m_by_speed = {0.15, 0.15, 0.20, 0.30};
  risk.vru_obstacle_buffer_m_by_speed = {0.20, 0.20, 0.25, 0.30};

  ExpectNear(RiskEgoCollisionBufferM(config, 0.0) +
                 RiskTruckObstacleCollisionBufferM(config, 0.0),
             0.25, 1.0e-9, "crawl ego+truck effective sum < 0.41");
  ExpectNear(RiskEgoCollisionBufferM(config, 30.0 / 3.6), 0.20, 1.0e-9,
             ">=30 kph ego buffer returns to scalar 0.20");
  ExpectNear(RiskTruckObstacleCollisionBufferM(config, 30.0 / 3.6), 0.30,
             1.0e-9, ">=30 kph truck buffer returns to scalar 0.30");

  const auto scaled = MakeSpeedScaledCollisionConfig(config, 0.0);
  ExpectNear(scaled.ego_geometry.collision_buffer_m, 0.10, 1.0e-9,
             "speed-scaled config writes effective ego buffer");
  ExpectNear(scaled.prediction_obstacle_collision.truck_obstacle_buffer_m, 0.15,
             1.0e-9, "speed-scaled config writes effective truck buffer");
  ExpectNear(config.ego_geometry.collision_buffer_m, 0.2, 1.0e-9,
             "MakeSpeedScaledCollisionConfig leaves source ego scalar");

  // Planning clear stacks add on the speed-scaled risk value.
  config.lateral_escape.planning_buffer_add_speed_kph = {0.0};
  config.lateral_escape.planning_ego_buffer_add_m = {0.1};
  config.lateral_escape.planning_truck_obstacle_buffer_add_m = {0.05};
  const auto planning = MakePlanningClearCollisionConfig(config, 0.0);
  ExpectNear(planning.ego_geometry.collision_buffer_m, 0.20, 1.0e-9,
             "planning clear = risk-effective ego + add");
  ExpectNear(planning.prediction_obstacle_collision.truck_obstacle_buffer_m,
             0.20, 1.0e-9, "planning clear truck >= risk-effective truck");
  ExpectTrue(planning.ego_geometry.collision_buffer_m >=
                 RiskEgoCollisionBufferM(config, 0.0) - 1.0e-12,
             "planning clear ego is never looser than risk");
}

void TestPlanningClearBufferAddLookup() {
  SafetyGuardianConfig config;
  // Defaults reproduce the former fixed planning-clear buffers at any speed.
  for (double speed : {0.0, 3.0, 20.0}) {
    const auto planning = MakePlanningClearCollisionConfig(config, speed);
    ExpectNear(planning.ego_geometry.collision_buffer_m, 0.4, 1.0e-9,
               "default planning ego buffer = 0.2 + 0.2");
    ExpectNear(planning.prediction_obstacle_collision.obstacle_buffer_m, 0.4,
               1.0e-9, "default planning vehicle buffer = 0.2 + 0.2");
    ExpectNear(planning.prediction_obstacle_collision.truck_obstacle_buffer_m,
               0.4, 1.0e-9, "default planning truck buffer = 0.3 + 0.1");
    ExpectNear(planning.prediction_obstacle_collision.vru_obstacle_buffer_m,
               0.8, 1.0e-9, "default planning VRU buffer = 0.3 + 0.5");
  }
  ExpectNear(config.ego_geometry.collision_buffer_m, 0.2, 1.0e-9,
             "planning-clear config leaves the risk ego buffer unchanged");

  auto& escape = config.lateral_escape;
  escape.planning_buffer_add_speed_kph = {3.6, 18.0};
  escape.planning_ego_buffer_add_m = {0.05, 0.2};
  ExpectNear(PlanningEgoCollisionBufferM(config, 0.0), 0.25, 1.0e-9,
             "below the speed axis clamps to the first add");
  ExpectNear(PlanningEgoCollisionBufferM(config, 3.0), 0.325, 1.0e-9,
             "between breakpoints interpolates linearly");
  ExpectNear(PlanningEgoCollisionBufferM(config, -3.0), 0.325, 1.0e-9,
             "lookup uses |ego speed|");
  ExpectNear(PlanningEgoCollisionBufferM(config, 10.0), 0.4, 1.0e-9,
             "above the speed axis clamps to the last add");
  ExpectNear(PlanningBufferAddM(config, {-0.1, -0.1}, 3.0), 0.0, 1.0e-9,
             "negative adds never loosen below the risk buffer");
  ExpectNear(PlanningBufferAddM(config, {0.3}, 3.0), 0.0, 1.0e-9,
             "size-mismatched add table adds nothing");

  escape.planning_truck_obstacle_buffer_add_m = {0.1, 0.3};
  config.prediction_obstacle_collision.truck_obstacle_buffer_m = -1.0;
  ExpectNear(MakePlanningClearCollisionConfig(config, 10.0)
                 .prediction_obstacle_collision.truck_obstacle_buffer_m,
             0.5, 1.0e-9,
             "disabled risk truck buffer uses the generic base plus truck add");

  // Obstacle add follows ego speed end to end: vehicle near-miss 0.55m is
  // clear when stopped and blocks at speed.
  config = SafetyGuardianConfig{};
  config.ego_geometry.collision_buffer_m = 0.0;
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.0;
  config.lateral_escape.planning_buffer_add_speed_kph = {3.6, 18.0};
  config.lateral_escape.planning_ego_buffer_add_m = {0.0, 0.0};
  config.lateral_escape.planning_obstacle_buffer_add_m = {0.0, 0.8};
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillPlanningPredictedStraight(&frame, 10.0, /*ego_collision_buffer_m=*/0.0);
  AddProcessedOnPathBox(&frame, 8.0,
                        config.ego_geometry.ego_half_width_m + 1.0 + 0.55);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 0.0;
  ExpectTrue(!PlanningPathHasImminentCollision(frame, config),
             "low-speed planning add keeps a 0.55m side gap clear");
  ego->state.speed_mps = 10.0;
  ExpectTrue(PlanningPathHasImminentCollision(frame, config),
             "high-speed planning add treats the same gap as collision");

  const std::string path = "/tmp/planning_clear_buffer_add_unit_test.conf";
  for (const auto& text :
       {"lateral_escape.planning_buffer_add_speed_kph = [0.0, 3.6, 18.0]\n"
        "lateral_escape.planning_ego_buffer_add_m = [0.05, 0.05, 0.2]\n"
        "lateral_escape.planning_obstacle_buffer_add_m = [0.0, 0.0, 0.2]\n"
        "lateral_escape.planning_truck_obstacle_buffer_add_m = [0.0, 0.0, 0.1]\n"
        "lateral_escape.planning_vru_obstacle_buffer_add_m = [0.1, 0.1, 0.5]\n",
        "lateral_escape.planning_buffer_add_speed_kph = [0.0, 3.6]\n",
        "lateral_escape.planning_buffer_add_speed_kph = [3.6, 0.0]\n"
        "lateral_escape.planning_ego_buffer_add_m = [0.2, 0.2]\n"
        "lateral_escape.planning_obstacle_buffer_add_m = [0.2, 0.2]\n"
        "lateral_escape.planning_truck_obstacle_buffer_add_m = [0.1, 0.1]\n"
        "lateral_escape.planning_vru_obstacle_buffer_add_m = [0.5, 0.5]\n",
        "lateral_escape.planning_ego_buffer_add_m = [-0.1]\n"}) {
    {
      std::ofstream file(path);
      file << text;
    }
    SafetyGuardianConfig loaded;
    std::string error;
    const bool valid = LoadSafetyGuardianConfig(path, &loaded, &error);
    if (loaded.lateral_escape.planning_buffer_add_speed_kph.size() == 3U) {
      ExpectTrue(valid && std::fabs(PlanningEgoCollisionBufferM(loaded, 0.5) -
                                    0.25) < 1.0e-9,
                 "planning-clear add tables load");
    } else {
      ExpectTrue(!valid && !error.empty(),
                 "mismatched, unsorted or negative add tables are rejected");
    }
  }
  std::remove(path.c_str());
}

void TestPlanningOccupancyUsesTimedTrajectoryNotEgoSpeed() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 1.0;

  std::vector<WorldModelTrajectoryPoint> trajectory(2);
  trajectory[0].x = 0.0;
  trajectory[0].y = 0.0;
  trajectory[0].theta = 0.0;
  trajectory[0].s = 0.0;
  trajectory[0].v = 20.0;
  trajectory[0].relative_time = 0.0;
  trajectory[1].x = 20.0;
  trajectory[1].y = 0.0;
  trajectory[1].theta = 0.0;
  trajectory[1].s = 20.0;
  trajectory[1].v = 20.0;
  trajectory[1].relative_time = 1.0;
  BuildEgoPredictedFromTimedTrajectory(
      *ego, trajectory, config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, &ego->planning_ego_predicted_trajectory);

  ExpectTrue(ego->planning_ego_predicted_trajectory.HasTimeTrajectory(),
             "timed planning trajectory should produce occupancy samples");
  ExpectTrue(ego->planning_ego_predicted_trajectory.trajectory_samples.size() ==
                 2U,
             "occupancy should keep planning timestamps, not ego-speed resample");
  if (ego->planning_ego_predicted_trajectory.HasTimeTrajectory()) {
    ExpectNear(ego->planning_ego_predicted_trajectory.trajectory_samples.back().x,
               20.0, 1.0e-6,
               "t=1 occupancy pose should be planning x=20, not ego-speed x=1");
    ExpectNear(
        ego->planning_ego_predicted_trajectory.trajectory_samples.back()
            .relative_time,
        1.0, 1.0e-6, "occupancy time should be planning relative_time");
  }

  AddProcessedOnPathBox(&frame, 20.0, 0.0);
  ExpectTrue(PlanningPathHasImminentCollision(frame, config),
             "obstacle on the timed planning pose at t=1s is imminent");
}

void TestPrimaryDriverModelTaskBuildsPlanningOccupancyFromTimedTrajectory() {
  SafetyGuardianConfig config;
  InputSnapshot input;
  input.planning.received = true;
  input.planning.last_receive_time_sec = 10.0;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;
  PlanningTrajectoryPointSnapshot start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.v = 20.0;
  start.relative_time = 0.0;
  input.planning_snapshot.trajectory_points.emplace_back(start);
  auto end = start;
  end.x = 20.0;
  end.s = 20.0;
  end.relative_time = 1.0;
  input.planning_snapshot.trajectory_points.emplace_back(end);

  input.localization.received = true;
  input.localization.last_receive_time_sec = 10.0;
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  input.localization_snapshot.mutable_linear_velocity()->set_x(1.0);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  auto injector = MakeInjector(config);
  WorldModelTask world_model_task(injector);
  PrimaryDriverModelTask primary_driver_task(injector);
  ExpectTrue(world_model_task.Execute(&frame, &output),
             "WorldModelTask for timed planning occupancy");
  ExpectTrue(primary_driver_task.Execute(&frame, &output),
             "PrimaryDriverModelTask for timed planning occupancy");

  const auto& planning_occ =
      frame.ego_model().planning_ego_predicted_trajectory;
  ExpectTrue(planning_occ.source == EgoPredictedTrajectorySource::PLANNING,
             "planning occupancy source should be PLANNING");
  ExpectTrue(planning_occ.HasTimeTrajectory(),
             "planning occupancy should build from trajectory_point");
  if (planning_occ.HasTimeTrajectory()) {
    ExpectNear(planning_occ.trajectory_samples.back().x, 20.0, 1.0e-6,
               "planning occupancy should follow trajectory_point, not ego speed");
    ExpectNear(planning_occ.trajectory_samples.back().relative_time, 1.0, 1.0e-6,
               "planning occupancy should keep trajectory relative_time");
  }
}

void AddImminentFrontEvidence(Frame* frame) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = RiskSeverity::IMMINENT;
  ObstacleCollisionDetails details;
  details.direction = RiskDirection::FRONT;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void TestIsSearchFsmActiveUsesPlanningPathWhileFollowing() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  FillPlanningPredictedStraight(&frame, 10.0);
  AddProcessedOnPathBox(&frame, 8.0, 0.0);

  SelectedTrajectory escape;
  escape.valid = true;
  escape.type = ResponseTrajectoryType::LATERAL_LEFT;
  escape.direction = 1;
  for (int i = 0; i <= 4; ++i) {
    ResponseTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 1.5;
    point.theta = 0.0;
    point.s = static_cast<double>(i);
    escape.points.emplace_back(point);
  }

  auto injector = MakeInjector();
  AddImminentFrontEvidence(&frame);
  frame.set_sequence_num(0);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "confirmed imminent evidence activates in the same frame");
  frame.set_sequence_num(1);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "IDLE + evidence>=IMMINENT should enter ACTIVE");
  ExpectTrue(injector->internal()->search_fsm_state() ==
                 SearchFsmState::ACTIVE,
             "enter should latch ACTIVE even before a followed path exists");

  CaptureFollowedEscapePath(injector->internal().get(), frame, escape);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  frame.set_sequence_num(2);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "ACTIVE should stay while planning still collides even if ledger is empty");

  auto idle = MakeInjector();
  ExpectTrue(!IsSearchFsmActive(frame, idle->internal().get()),
             "IDLE without evidence must not enter from planning collision alone");

  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedOnPathBox(&frame, 8.0, 20.0);
  frame.set_sequence_num(3);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "first clear frame should not cancel (default 3-frame confirm)");
  frame.set_sequence_num(4);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "second clear frame should not cancel");
  frame.set_sequence_num(5);
  ExpectTrue(!IsSearchFsmActive(frame, injector->internal().get()),
             "third consecutive clear frame should cancel avoidance");
  ExpectTrue(injector->internal()->search_fsm_state() ==
                 SearchFsmState::IDLE,
             "confirmed planning-clear should return the FSM to IDLE");
  ExpectTrue(!injector->internal()->followed_escape_path().valid,
             "exit should drop the followed escape path");

  AddProcessedOnPathBox(&frame, 8.0, 0.0);
  frame.set_sequence_num(6);
  ExpectTrue(!IsSearchFsmActive(frame, injector->internal().get()),
             "after exit, planning collision alone must not re-enter");
  AddImminentFrontEvidence(&frame);
  frame.set_sequence_num(7);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "confirmed imminent re-enters in the same frame");
  frame.set_sequence_num(8);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "after exit, evidence>=IMMINENT should re-enter ACTIVE");

  CaptureFollowedEscapePath(injector->internal().get(), frame, escape);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedOnPathBox(&frame, 8.0, 20.0);
  frame.set_sequence_num(9);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "first clear frame after re-enter should still hold");
  AddProcessedOnPathBox(&frame, 8.0, 0.0);
  frame.set_sequence_num(10);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "a new planning collision should reset the clear-frame count");
  frame.mutable_world_model()->processed_prediction_obstacles.clear();
  AddProcessedOnPathBox(&frame, 8.0, 20.0);
  frame.set_sequence_num(11);
  ExpectTrue(IsSearchFsmActive(frame, injector->internal().get()),
             "clear count should restart after a collision interrupt");

  SafetyGuardianConfig one_frame;
  one_frame.lateral_escape.planning_clear_confirm_frames = 1;
  auto one_frame_injector = MakeInjector(one_frame);
  one_frame_injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  CaptureFollowedEscapePath(one_frame_injector->internal().get(), frame,
                            escape);
  frame.set_sequence_num(12);
  ExpectTrue(
      !IsSearchFsmActive(frame, one_frame_injector->internal().get()),
      "planning_clear_confirm_frames=1 should cancel on the first clear frame");
}

void TestPredictionObstacleProcessTaskClassifiesObstacles() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_processing.static_speed_threshold_mps = 0.2;
  config.prediction_obstacle_processing
      .static_prediction_displacement_threshold_m = 0.5;

  InputSnapshot input;
  input.prediction.received = true;
  input.prediction.last_receive_time_sec = 10.0;
  input.prediction_snapshot.mutable_header()->set_timestamp_sec(10.0);
  const auto add_obstacle = [&input](uint32_t id, double vx) {
    auto* prediction = input.prediction_snapshot.add_prediction_obstacle();
    auto* obstacle = prediction->mutable_perception_obstacle();
    obstacle->set_id(id);
    obstacle->set_length(4.0);
    obstacle->set_width(2.0);
    obstacle->mutable_velocity()->set_x(vx);
    obstacle->set_fusion_state(32);
    return prediction;
  };

  auto* explicit_static = add_obstacle(1, 3.0);
  explicit_static->set_is_static(true);

  auto* dynamic_with_trajectory = add_obstacle(2, 0.0);
  auto* trajectory = dynamic_with_trajectory->add_prediction_trajectory();
  trajectory->mutable_trajectory()
      ->add_trajectory_point()->mutable_path_point()->set_x(5.0);

  add_obstacle(3, 0.1);
  add_obstacle(4, 0.5);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  WorldModelTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "WorldModelTask prediction classification Execute");
  PredictionObstacleProcessTask process_task(MakeInjector(config));
  ExpectTrue(process_task.Execute(&frame, &output),
             "PredictionObstacleProcessTask classification Execute");

  const auto &world_model = frame.world_model();
  ExpectTrue(world_model.HasPredictionObstacles(),
             "prediction obstacles should be loaded");
  ExpectTrue(world_model.HasProcessedPredictionObstacles(),
             "processed prediction obstacles should be classified");
  ExpectTrue(world_model.QueryProcessedPredictionObstacles().size() == 4,
             "four processed prediction obstacles expected");
  {
    bool id1_static = false;
    bool id2_dynamic = false;
    bool id3_static = false;
    bool id4_dynamic = false;
    for (const auto& obstacle :
         world_model.QueryProcessedPredictionObstacles()) {
      if (obstacle.id == 1) {
        id1_static = obstacle.is_static;
      } else if (obstacle.id == 2) {
        id2_dynamic = !obstacle.is_static;
      } else if (obstacle.id == 3) {
        id3_static = obstacle.is_static;
      } else if (obstacle.id == 4) {
        id4_dynamic = !obstacle.is_static;
      }
    }
    ExpectTrue(id1_static, "explicit static prediction id is_static");
    ExpectTrue(id2_dynamic, "trajectory prediction id is_static false");
    ExpectTrue(id3_static, "slow prediction id is_static");
    ExpectTrue(id4_dynamic, "fast prediction id is_static false");
  }
}

void TestWorldModelAndPrimaryDriverCarryTrailerStateAndAngle() {
  InputSnapshot input;
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 10.0;
  input.chassis_snapshot.mutable_vehicle_speed_info()->set_isvalid(true);
  input.chassis_snapshot.mutable_vehicle_body_info()->set_is_trailer_jointed(
      true);
  input.chassis_snapshot.mutable_steer_info()->set_steer_angle_isvalid(true);
  input.chassis_snapshot.mutable_steer_info()->set_steer_angle_actual(0.2);
  input.trailer_detection.received = true;
  input.trailer_detection.last_receive_time_sec = 10.0;
  input.trailer_detection_snapshot.set_valid(true);
  // Same absolute heading source as planning TruckStateProvider.
  input.trailer_detection_snapshot.set_theta(0.3);
  input.planning.received = true;
  input.planning.last_receive_time_sec = 10.0;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;

  PlanningTrajectoryPointSnapshot point;
  point.x = 1.0;
  point.y = 2.0;
  point.theta = 0.1;
  // Deliberately different from TrailerDetection to prove SG does not use
  // planning theta_sub for predicted-path trailer heading.
  point.theta_sub = 0.9;
  point.theta_sub_valid = true;
  point.s = 4.0;
  point.relative_time = 0.5;
  input.planning_snapshot.trajectory_points.emplace_back(point);
  auto path_end = point;
  path_end.x += 20.0 * std::cos(point.theta);
  path_end.y += 20.0 * std::sin(point.theta);
  path_end.s += 20.0;
  path_end.relative_time = 1.0;
  input.planning_snapshot.trajectory_points.emplace_back(path_end);
    input.localization.received = true;
  input.localization.last_receive_time_sec = 10.0;
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  input.localization_snapshot.mutable_linear_velocity()->set_x(5.0);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  WorldModelTask world_task(MakeInjector());
  ExpectTrue(world_task.Execute(&frame, &output),
             "WorldModelTask trailer state Execute");
  PrimaryDriverModelTask primary_task(MakeInjector());
  ExpectTrue(primary_task.Execute(&frame, &output),
             "PrimaryDriverModelTask trailer trajectory Execute");

  const auto &ego_model = frame.ego_model();
  ExpectTrue(ego_model.HasChassis(), "trailer chassis state should be valid");
  ExpectTrue(ego_model.Chassis().trailer_jointed,
             "trailer jointed flag should reach ego model");
  ExpectTrue(ego_model.HasTrailerHeading(),
             "trailer heading should come from TrailerDetection");
  ExpectTrue(ego_model.HasTrailerArticulation(),
             "trailer articulation should come from TrailerDetection.angle");
  ExpectNear(ego_model.TrailerArticulationRad(), 0.3, 1.0e-9,
             "articulation should match TrailerDetection.angle");
  ExpectNear(ego_model.TrailerHeading(), 0.3, 1.0e-9,
             "without localization, world heading equals articulation");
  const auto &primary_driver = frame.primary_driver_model();
  ExpectTrue(primary_driver.HasPlanningBehavior(),
             "trailer planning behavior should be available");
  ExpectTrue(!primary_driver.Planning().trajectory.empty(),
             "trailer planning trajectory should be copied");
  if (!primary_driver.Planning().trajectory.empty()) {
    const auto &traj_point = primary_driver.Planning().trajectory.front();
    ExpectTrue(traj_point.theta_sub_valid,
               "raw planning theta_sub should still be stored on primary");
    ExpectNear(traj_point.theta_sub, 0.9, 1.0e-9,
               "primary planning keeps planning theta_sub for debug only");
  }
  ExpectTrue(ego_model.HasTimeTrajectory(),
             "ego predicted trajectory should be filled");
  if (ego_model.HasTimeTrajectory()) {
    const auto &pred = ego_model.PredictedTrajectory().path_points.front();
    if (pred.theta_sub_valid) {
      ExpectNear(pred.theta_sub, 0.3, 1.0e-9,
                 "predicted path trailer heading uses ego articulation");
    }
    ExpectTrue(ego_model.HasTimeTrajectory(),
               "time samples should be built from primary path");
    const auto &occ = ego_model.PredictedTrajectory().trajectory_samples.front();
    ExpectTrue(occ.trailer_valid, "jointed trailer trajectory sample");
    ExpectNear(occ.theta, 0.0, 1.0e-9,
               "t=0 tractor heading should match current ego heading");
    ExpectNear(occ.trailer_heading, 0.3, 1.0e-9,
               "occupancy uses body-frame articulation on path theta");
    ExpectNear(geom::NormalizeAngle(occ.theta - occ.trailer_heading), -0.3,
               1.0e-9,
               "occupancy articulation from detection, not planning theta_sub");
  }
  ExpectTrue(ego_model.HasYawRatePredictedTrajectory(),
             "yaw-rate trajectory should be built");
  if (ego_model.HasYawRatePredictedTrajectory() &&
      !ego_model.YawRatePredictedTrajectory().trajectory_samples.empty()) {
    const auto& yaw =
        ego_model.YawRatePredictedTrajectory().trajectory_samples.front();
    ExpectTrue(yaw.trailer_valid, "yaw-rate trailer sample");
    ExpectNear(yaw.theta, 0.0, 1.0e-9, "yaw-rate t=0 tractor heading");
    ExpectNear(yaw.trailer_heading, 0.3, 1.0e-6,
               "yaw-rate trailer starts from the same articulation");
  }
}

void TestEgoPredictedTrajectorySampling() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 8.0;
  config.ego_geometry.trailer.enabled = true;

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  SetEgoChassis(&frame, 5.0, true);
  auto *ego = frame.mutable_ego_model();
  ego->has_trailer_articulation = true;
  ego->trailer_articulation_rad = 0.15;
  ego->has_trailer_heading = true;
  ego->trailer_heading = 0.15;

  std::vector<WorldModelTrajectoryPoint> points;
  for (int i = 0; i <= 80; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i) * 0.5;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = static_cast<double>(i) * 0.5;
    point.relative_time = static_cast<double>(i) * 0.1;
    points.emplace_back(point);
  }
  SetPrimaryPlanningTrajectory(&frame, points);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  const auto &path = frame.ego_model().PredictedTrajectory();
  ExpectTrue(path.HasTimeTrajectory(), "occupancy should be valid");
  ExpectNear(path.sample_dt_sec, 0.2, 1.0e-9, "sample dt");
  ExpectNear(path.horizon_sec, 8.0, 1.0e-9, "horizon");
  const std::size_t expected_samples = static_cast<std::size_t>(8.0 / 0.2) + 1U;
  ExpectTrue(path.trajectory_samples.size() == expected_samples,
             "0.2s samples over 8s horizon");
  ExpectTrue(path.trajectory_samples.front().tractor_polygon.size() == 4U,
             "tractor polygon has four corners");
  ExpectTrue(path.trajectory_samples.front().trailer_valid,
             "trailer occupancy when jointed");
  ExpectTrue(path.trajectory_samples.front().trailer_polygon.size() == 4U,
             "trailer polygon has four corners");
  ExpectNear(path.coarse_window_sec, 1.0, 1.0e-9, "default coarse window");
  ExpectTrue(path.trajectory_samples.front().coarse_envelope_valid,
             "coarse envelope filled");
  ExpectNear(path.trajectory_samples.front().coarse_window_t_begin, 0.0, 1.0e-9,
             "first window begin");
  ExpectNear(path.trajectory_samples.front().coarse_window_t_end, 1.0, 1.0e-9,
             "first window end");
  ExpectTrue(path.trajectory_samples.front().tractor_coarse_envelope.size() >= 3U,
             "tractor coarse envelope polygon");
  ExpectTrue(path.trajectory_samples.front().trailer_coarse_envelope.size() >= 3U,
             "trailer coarse envelope polygon");
  // Samples in the same 1s window share the same coarse envelope.
  ExpectTrue(!path.trajectory_samples.empty() &&
                 path.trajectory_samples.size() > 1U &&
                 path.trajectory_samples[1].coarse_window_t_begin ==
                     path.trajectory_samples.front().coarse_window_t_begin &&
                 path.trajectory_samples[1].tractor_coarse_envelope.size() ==
                     path.trajectory_samples.front().tractor_coarse_envelope.size(),
             "same-window samples share coarse envelope");

  Frame detached_frame;
  detached_frame.Init(2, 1.0, InputSnapshot{});
  SetEgoChassis(&detached_frame, 5.0, false);
  SetPrimaryPlanningTrajectory(&detached_frame, points);
  SyncEgoPredictedTrajectoryFromPrimary(&detached_frame, config);
  const auto &detached_path = detached_frame.ego_model().PredictedTrajectory();
  ExpectTrue(detached_path.HasTimeTrajectory(),
             "tractor occupancy without trailer");
  ExpectTrue(!detached_path.trajectory_samples.front().trailer_valid,
             "no trailer occupancy when detached");
  ExpectTrue(path.horizon_tractor_bounds.valid,
             "horizon tractor bounds should be filled");
  ExpectTrue(path.horizon_tractor_bounds.min_x <= 0.0,
             "horizon bounds should include tractor rear extent");
  ExpectTrue(path.horizon_trailer_bounds.valid,
             "horizon trailer bounds should be filled when jointed");
  ExpectTrue(!detached_path.horizon_trailer_bounds.valid,
             "horizon trailer bounds empty without trailer");
}

void TestStaticRearObstacleEvaluatedWithoutTrailer() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 5.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 5.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  SetEgoChassis(&frame, 0.0, false);
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;

  for (int i = 0; i <= 10; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.relative_time = static_cast<double>(i) * 0.2;
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
  }
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelObstacle obstacle;
  obstacle.id = 99;
  obstacle.x = -0.8;
  obstacle.y = 0.0;
  obstacle.heading = 0.0;
  obstacle.length = 1.5;
  obstacle.width = 1.0;
  obstacle.is_static = true;
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  ExpectTrue(world_model->HasProcessedPredictionObstacles() &&
                 world_model->QueryProcessedPredictionObstacles().size() == 1U &&
                 world_model->QueryProcessedPredictionObstacles().front().is_static,
             "rear static obstacle should be classified static");

  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "static rear overlap Execute without trailer");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "rear contact must not write forward ledger");
  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "overlapping rear static obstacle should emit collision event");
}

void TestPredictionCollisionMergesEarlierYawRateTrajectory() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 5.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 5.0;
  config.prediction_obstacle_collision.yaw_rate_collision_horizon_sec = 2.0;
  config.prediction_obstacle_collision.warning_ttc_sec = 3.5;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  SetEgoChassis(&frame, 5.0, false);
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;

  for (int i = 0; i <= 25; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.v = 5.0;
    point.relative_time = static_cast<double>(i) * 0.2;
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
  }
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);
  auto* ego = frame.mutable_ego_model();
  ego->yaw_rate_predicted_trajectory = ego->ego_predicted_trajectory;

  WorldModelObstacle obstacle;
  obstacle.id = 701;
  obstacle.x = -0.8;
  obstacle.y = 0.0;
  obstacle.heading = 0.0;
  obstacle.length = 1.5;
  obstacle.width = 1.0;
  obstacle.is_static = true;
  world_model->prediction_obstacles.emplace_back(obstacle);
  ProcessObstacleInputs(&frame, config);

  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "dual-traj prediction collision Execute");
  const auto& processed = world_model->QueryProcessedPredictionObstacles();
  ExpectTrue(!processed.empty(), "dual-traj processed obstacle");
  ExpectTrue(processed.front().collision_info.has_collision,
             "dual-traj should report body collision");
  ExpectTrue(processed.front().collision_info.trajectory_source ==
                 EgoCollisionTrajectorySource::PREDICTED,
             "equal/earlier predicted pass should win on first fill");

  // Only YawRate remains valid: source must flip to YAW_RATE.
  ego->ego_predicted_trajectory.Clear();
  ExpectTrue(task.Execute(&frame, &output),
             "yaw-only prediction collision Execute");
  ExpectTrue(processed.front().collision_info.has_collision,
             "yaw-only pass should still collide");
  ExpectTrue(processed.front().collision_info.trajectory_source ==
                 EgoCollisionTrajectorySource::YAW_RATE,
             "yaw-only pass tags YAW_RATE");

  // YawRate horizon gate: disable yaw pass → no collision without Predicted.
  config.prediction_obstacle_collision.yaw_rate_collision_horizon_sec = 0.0;
  PredictionObstacleCollisionTask gated(MakeInjector(config));
  ExpectTrue(gated.Execute(&frame, &output),
             "yaw-disabled prediction collision Execute");
  ExpectTrue(!processed.front().collision_info.has_collision,
             "yaw-rate horizon<=0 with empty Predicted must not collide");
}

void TestPredictionObstacleCollisionDisabledDoesNotEmit() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.collision_enabled = false;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 5.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 5.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  SetEgoChassis(&frame, 0.0, false);
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;

  for (int i = 0; i <= 10; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.relative_time = static_cast<double>(i) * 0.2;
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
  }
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelObstacle obstacle;
  obstacle.id = 99;
  obstacle.x = -0.8;
  obstacle.y = 0.0;
  obstacle.heading = 0.0;
  obstacle.length = 1.5;
  obstacle.width = 1.0;
  obstacle.is_static = true;
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "disabled prediction collision Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.HighestSeverityEvidence() ==
                 nullptr,
             "disabled prediction collision should not emit risk");
  ExpectTrue(!frame.prediction_obstacle_collision_debug().evaluated,
             "disabled prediction collision should skip evaluation");
}

void TestStaticFarLateralObstacleRejectedByHorizonBounds() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.enabled = true;
  config.ego_predicted_trajectory.sample_dt_sec = 0.2;
  config.ego_predicted_trajectory.max_horizon_sec = 5.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 5.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  SetEgoChassis(&frame, 5.0, false);
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;

  for (int i = 0; i <= 25; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i) * 0.5;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.relative_time = static_cast<double>(i) * 0.2;
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
  }
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelObstacle obstacle;
  obstacle.id = 100;
  obstacle.x = 5.0;
  obstacle.y = 50.0;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.is_static = true;
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "far lateral static Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "far lateral static should be rejected by horizon bounds");
}

void TestEgoPredictedTrajectoryUsesPathGeometryAndEgoMotion() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.sample_dt_sec = 1.0;
  config.ego_predicted_trajectory.max_horizon_sec = 2.0;

  EgoModel ego;
  std::vector<WorldModelTrajectoryPoint> path(2);
  path[0].x = -5.0;
  path[0].y = 2.0;
  path[0].theta = 0.0;
  path[0].kappa = 0.0;
  path[0].v = -100.0;
  path[0].a = 999.0;
  path[0].relative_time = 50.0;
  path[1] = path[0];
  path[1].x = 5.0;
  path[1].v = 1000.0;
  path[1].a = -999.0;
  path[1].relative_time = -50.0;

  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = 4.0;
  EgoPredictedTrajectory predicted;
  BuildEgoPredictedTrajectory(ego, path, motion,
                              config.ego_predicted_trajectory,
                              config.ego_geometry,
                              config.ego_geometry.trailer, &predicted);

  ExpectTrue(predicted.HasPathGeometry(),
             "planning trajectory geometry should create projected path");
  ExpectTrue(predicted.HasTimeTrajectory(),
             "valid ego motion should create time samples");
  ExpectTrue(predicted.path_points.size() == 2U,
             "path before ego projection should be discarded");
  if (predicted.path_points.size() == 2U) {
    ExpectNear(predicted.path_points.front().x, 0.0, 1.0e-9,
               "projection x on closest path segment");
    ExpectNear(predicted.path_points.front().y, 2.0, 1.0e-9,
               "projection y on closest path segment");
    ExpectNear(predicted.path_points.front().s, 0.0, 1.0e-9,
               "projected path starts at s zero");
    ExpectNear(predicted.path_points.back().s, 5.0, 1.0e-9,
               "remaining path s is geometric arc length");
  }
  ExpectTrue(predicted.trajectory_samples.size() == 3U,
             "time sampling should include both horizon endpoints");
  if (predicted.trajectory_samples.size() == 3U) {
    ExpectNear(predicted.trajectory_samples[1].path_s, 4.0, 1.0e-9,
               "sample distance should come from ego speed");
    ExpectNear(predicted.trajectory_samples[1].v, 4.0, 1.0e-9,
               "sample speed should ignore planning trajectory speed");
    ExpectNear(predicted.trajectory_samples[2].theta, 0.0, 1.0e-9,
               "path-end extension should hold the last heading");
    ExpectNear(predicted.trajectory_samples[2].x, 8.0, 1.0e-9,
               "heading-hold extension x");
    ExpectNear(predicted.trajectory_samples[2].y, 2.0, 1.0e-9,
               "heading-hold extension y");
    ExpectNear(predicted.trajectory_samples[2].kappa, 0.0, 1.0e-9,
               "straight path-end extension should keep zero curvature");
  }

  auto changed_dynamics_path = path;
  changed_dynamics_path[0].v = 1.0e9;
  changed_dynamics_path[0].a = -1.0e9;
  changed_dynamics_path[0].relative_time = -1.0e9;
  changed_dynamics_path[1].v = -1.0e9;
  changed_dynamics_path[1].a = 1.0e9;
  changed_dynamics_path[1].relative_time = 1.0e9;
  EgoPredictedTrajectory changed;
  BuildEgoPredictedTrajectory(
      ego, changed_dynamics_path, motion, config.ego_predicted_trajectory,
      config.ego_geometry, config.ego_geometry.trailer, &changed);
  ExpectTrue(changed.trajectory_samples.size() == predicted.trajectory_samples.size(),
             "planning dynamics should not affect sample count");
  if (changed.trajectory_samples.size() == predicted.trajectory_samples.size()) {
    for (std::size_t i = 0; i < changed.trajectory_samples.size(); ++i) {
      ExpectNear(changed.trajectory_samples[i].x, predicted.trajectory_samples[i].x, 1.0e-9,
                 "planning v/a/time must not affect predicted x");
      ExpectNear(changed.trajectory_samples[i].v, predicted.trajectory_samples[i].v, 1.0e-9,
                 "planning v/a/time must not affect predicted speed");
    }
  }

  EgoPredictedTrajectory missing_path;
  BuildEgoPredictedTrajectory(ego, {}, motion, config.ego_predicted_trajectory,
                              config.ego_geometry,
                              config.ego_geometry.trailer, &missing_path);
  ExpectTrue(
      !missing_path.HasPathGeometry() && !missing_path.HasTimeTrajectory(),
      "missing planning trajectory geometry should invalidate prediction");
}

void TestEgoPredictedTrajectoryExtendsPlanningCurvature() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.sample_dt_sec = 1.0;
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = 5.0;

  for (double kappa : {-0.05, 0.05, 1.0e-12}) {
    std::vector<WorldModelTrajectoryPoint> path;
    for (int i = 0; i <= 5; ++i) {
      WorldModelTrajectoryPoint point;
      const double turn = kappa * i;
      point.x = std::sin(turn) / kappa;
      point.y = 2.0 * std::pow(std::sin(0.5 * turn), 2) / kappa;
      point.theta = turn;
      point.kappa = kappa;
      // A stopped planning trajectory must not stop ego-motion prediction.
      point.v = 0.0;
      path.emplace_back(point);
    }
    EgoPredictedTrajectory predicted;
    BuildEgoPredictedTrajectory(
        EgoModel{}, path, motion, config.ego_predicted_trajectory,
        config.ego_geometry, config.ego_geometry.trailer, &predicted);
    ExpectTrue(predicted.HasTimeTrajectory(),
               "short curved planning path should produce time samples");
    if (!predicted.HasTimeTrajectory()) {
      continue;
    }
    const auto& tail = predicted.path_points.back();
    for (const auto& sample : predicted.trajectory_samples) {
      if (sample.path_s <= tail.s) {
        continue;
      }
      const double theta = tail.theta + kappa * (sample.path_s - tail.s);
      ExpectNear(sample.theta, geom::NormalizeAngle(theta), 1.0e-9,
                 "extension heading should continue planning curvature");
      ExpectNear(sample.kappa, kappa, 1.0e-12,
                 "extension must retain terminal planning curvature");
      // Every continued sample remains on the original analytic circle.
      ExpectNear(sample.x, std::sin(theta) / kappa, 1.0e-8,
                 "continued planning circle x");
      ExpectNear(sample.y,
                 2.0 * std::pow(std::sin(0.5 * theta), 2) / kappa,
                 1.0e-8, "continued planning circle y");
      ExpectNear(sample.v, motion.speed_mps, 1.0e-9,
                 "extension must still use measured ego speed");
    }
  }
}

void TestEgoLongitudinalMotionEstimatorFilteringAndReset() {
  EgoPredictedTrajectoryConfig config;
  config.speed_filter_time_constant_sec = 0.3;
  config.acceleration_filter_time_constant_sec = 0.5;
  config.max_filter_gap_sec = 1.0;
  EgoLongitudinalMotionEstimator estimator;

  const auto first = estimator.Update(10.0, 10.0, config);
  ExpectTrue(first.valid, "first localization speed should initialize filter");
  ExpectNear(first.speed_mps, 10.0, 1.0e-9, "first filtered speed");
  ExpectNear(first.acceleration_mps2, 0.0, 1.0e-9,
             "first filtered acceleration");

  const double speed_alpha = 1.0 - std::exp(-0.1 / 0.3);
  const double acceleration_alpha = 1.0 - std::exp(-0.1 / 0.5);
  const double expected_speed = 10.0 + speed_alpha * 10.0;
  const double expected_acceleration =
      acceleration_alpha * ((expected_speed - 10.0) / 0.1);
  const auto second = estimator.Update(10.1, 20.0, config);
  ExpectNear(second.speed_mps, expected_speed, 1.0e-9,
             "speed EMA should use configured time constant");
  ExpectNear(second.acceleration_mps2, expected_acceleration, 1.0e-9,
             "acceleration EMA should filter speed difference");

  const auto duplicate = estimator.Update(10.1, 1.0, config);
  ExpectNear(duplicate.speed_mps, second.speed_mps, 1.0e-9,
             "duplicate timestamp should retain filtered speed");
  ExpectNear(duplicate.acceleration_mps2, second.acceleration_mps2, 1.0e-9,
             "duplicate timestamp should retain filtered acceleration");

  const auto rollback = estimator.Update(9.0, 3.0, config);
  ExpectNear(rollback.speed_mps, 3.0, 1.0e-9,
             "backward timestamp should reset speed filter");
  ExpectNear(rollback.acceleration_mps2, 0.0, 1.0e-9,
             "backward timestamp should reset acceleration filter");
  const auto gap = estimator.Update(10.5, 7.0, config);
  ExpectNear(gap.speed_mps, 7.0, 1.0e-9,
             "timestamp gap over one second should reset filter");
  ExpectNear(gap.acceleration_mps2, 0.0, 1.0e-9,
             "timestamp gap should reset acceleration");

  estimator.Reset();
  const auto reset = estimator.Update(20.0, 4.0, config);
  ExpectNear(reset.speed_mps, 4.0, 1.0e-9, "explicit Reset speed");
  ExpectNear(reset.acceleration_mps2, 0.0, 1.0e-9,
             "explicit Reset acceleration");
  ExpectTrue(!estimator.Update(0.0, 4.0, config).valid,
             "invalid localization timestamp should not produce an estimate");
}

void TestEgoPredictedTrajectoryAccelerationAndStopHold() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.sample_dt_sec = 1.0;
  config.ego_predicted_trajectory.max_horizon_sec = 4.0;
  std::vector<WorldModelTrajectoryPoint> path(2);
  path[0].x = 0.0;
  path[1].x = 100.0;

  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = 4.0;
  motion.acceleration_mps2 = -2.0;
  EgoPredictedTrajectory predicted;
  BuildEgoPredictedTrajectory(EgoModel{}, path, motion,
                              config.ego_predicted_trajectory,
                              config.ego_geometry,
                              config.ego_geometry.trailer, &predicted);
  ExpectTrue(predicted.trajectory_samples.size() == 5U,
             "deceleration trajectory sample count");
  if (predicted.trajectory_samples.size() == 5U) {
    ExpectNear(predicted.trajectory_samples[1].path_s, 3.0, 1.0e-9,
               "deceleration distance before stop");
    ExpectNear(predicted.trajectory_samples[1].v, 2.0, 1.0e-9,
               "deceleration speed before stop");
    for (std::size_t i = 2; i < predicted.trajectory_samples.size(); ++i) {
      ExpectNear(predicted.trajectory_samples[i].path_s, 4.0, 1.0e-9,
                 "trajectory should hold position after stopping");
      ExpectNear(predicted.trajectory_samples[i].v, 0.0, 1.0e-9,
                 "trajectory should hold zero speed after stopping");
      ExpectNear(predicted.trajectory_samples[i].a, 0.0, 1.0e-9,
                 "trajectory should clear acceleration after stopping");
    }
  }
}

void TestEgoPredictedTrajectoryAccelerationDeadband() {
  SafetyGuardianConfig config;
  config.ego_predicted_trajectory.sample_dt_sec = 1.0;
  config.ego_predicted_trajectory.max_horizon_sec = 8.0;
  config.ego_predicted_trajectory.acceleration_deadband_mps2 = 0.12;
  std::vector<WorldModelTrajectoryPoint> path(2);
  path[0].x = 0.0;
  path[1].x = 200.0;

  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = 1.43;
  motion.acceleration_mps2 = -0.08;
  EgoPredictedTrajectory predicted;
  BuildEgoPredictedTrajectory(EgoModel{}, path, motion,
                              config.ego_predicted_trajectory,
                              config.ego_geometry,
                              config.ego_geometry.trailer, &predicted);
  ExpectTrue(predicted.HasTimeTrajectory(), "deadbanded trajectory valid");
  ExpectNear(predicted.trajectory_samples.back().path_s, 1.43 * 8.0, 1.0e-6,
             "small negative accel inside deadband uses constant speed");

  motion.acceleration_mps2 = -0.25;
  BuildEgoPredictedTrajectory(EgoModel{}, path, motion,
                              config.ego_predicted_trajectory,
                              config.ego_geometry,
                              config.ego_geometry.trailer, &predicted);
  ExpectTrue(predicted.trajectory_samples.back().path_s < 6.0,
             "stronger deceleration still shortens prediction");
}

void TestWorldModelTaskRecordsEgoAndLeadHistoryPaths() {
  SafetyGuardianConfig config;
  config.world_model.history_retain_length_m = 50.0;

  auto injector = MakeInjector(config);
  WorldModelTask task(injector);
  GuardianOutput output;

  for (int i = 0; i < 5; ++i) {
    InputSnapshot input;
    const double t = 10.0 + i * 0.1;
    const double ego_x = 1000.0 + i * 2.0;
    const double ego_y = 2000.0;
    const double ego_theta = 0.0;

    input.localization.received = true;
    input.localization.last_receive_time_sec = t;
    input.localization_snapshot.mutable_header()->set_timestamp_sec(t);
    input.localization_snapshot.mutable_position()->set_x(ego_x);
    input.localization_snapshot.mutable_position()->set_y(ego_y);
    input.localization_snapshot.mutable_position()->set_z(0.0);
    input.localization_snapshot.mutable_eular_angles()->set_x(ego_theta);
    input.localization_snapshot.mutable_linear_velocity()->set_x(10.0);
    input.localization_snapshot.mutable_linear_acceleration()->set_x(0.0);

    input.lead_vehicles.received = true;
    input.lead_vehicles.last_receive_time_sec = t;
    input.lead_vehicles_snapshot.mutable_header()->set_timestamp_sec(t);
    input.lead_vehicles_snapshot.mutable_localization_pose()->set_x(ego_x);
    input.lead_vehicles_snapshot.mutable_localization_pose()->set_y(ego_y);
    input.lead_vehicles_snapshot.mutable_localization_pose()->set_theta(
        ego_theta);
    auto* lead = input.lead_vehicles_snapshot.add_lead_vehicles();
    lead->set_id(42);
    // Vehicle-frame lead pose ~30 m ahead; transforms to local with ego pose.
    lead->mutable_position()->set_x(30.0);
    lead->mutable_position()->set_y(0.0);
    lead->mutable_position()->set_theta(0.0);
    lead->set_speed(10.0);
    lead->set_accelerate(0.0);

    input.planning.received = true;
    input.planning.last_receive_time_sec = t;
    input.planning_snapshot.follow_vehicle_id = "42";

    Frame frame;
    frame.Init(static_cast<uint64_t>(i + 1), t, input);
    ExpectTrue(task.Execute(&frame, &output),
               "WorldModelTask history Execute");
    ExpectTrue(frame.world_model().HasEgoHistoryPath(),
               "ego history should be recorded");
    ExpectTrue(frame.world_model().HasLeadHistoryPath(),
               "lead history should be recorded");
    ExpectTrue(frame.world_model().QueryLeadHistoryPath().id == 42,
               "lead history should keep lead id");
    ExpectTrue(
        frame.world_model().QueryEgoHistoryPath().points.size() ==
            static_cast<std::size_t>(i + 1),
        "ego history should grow across frames");
    ExpectTrue(
        frame.world_model().QueryLeadHistoryPath().points.size() ==
            static_cast<std::size_t>(i + 1),
        "lead history should grow across frames");
  }
}

void TestWorldModelTaskMergesOccObstacleVelocity() {
  InputSnapshot input;
  input.occ_obstacles.received = true;
  input.occ_obstacles.last_receive_time_sec = 10.0;
  input.occ_obstacle_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* occ_polygon = input.occ_obstacle_snapshot.add_occ_obstacles();
  occ_polygon->set_id(42);
  occ_polygon->mutable_velocity()->set_x(3.2);
  occ_polygon->mutable_velocity()->set_y(-0.4);
  occ_polygon->set_type(pnc::PerceptionObstacle::VEHICLE);
  occ_polygon->set_sub_type(pnc::PerceptionObstacle::ST_UNKNOWN);
  occ_polygon->set_tracking_time(1.5);
  const auto add_occ_point = [occ_polygon](double x, double y) {
    auto* point = occ_polygon->add_points();
    point->set_x(x);
    point->set_y(y);
  };
  add_occ_point(1.0, -1.0);
  add_occ_point(2.0, -1.0);
  add_occ_point(2.0, 1.0);
  add_occ_point(1.0, 1.0);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  WorldModelTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "WorldModelTask OCC obstacle velocity Execute");
  ExpectTrue(frame.world_model().has_occ_polygons,
             "world model should contain OCC obstacle polygons");
  ExpectTrue(frame.world_model().occ_polygons.size() == 1,
             "world model should contain one OCC obstacle polygon");
  if (!frame.world_model().occ_polygons.empty()) {
    const auto &polygon = frame.world_model().occ_polygons.front();
    ExpectTrue(polygon.has_id, "OCC obstacle id should be preserved");
    ExpectTrue(polygon.id == 42, "OCC obstacle id value");
    ExpectTrue(polygon.has_velocity,
               "OCC obstacle velocity should be preserved");
    ExpectNear(polygon.vx, 3.2, 1.0e-9, "OCC obstacle vx");
    ExpectNear(polygon.vy, -0.4, 1.0e-9, "OCC obstacle vy");
    ExpectTrue(polygon.source == "/perception/em/occ_polygons",
               "OCC obstacle source");
  }
}

void TestWorldModelTaskConsumesPredictionOccFusionStates() {
  InputSnapshot input;
  // OCC is normalized into the current ego frame before fusion filtering.
  input.localization = {true, 10.0};
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  // Lead message_source deferral to platoon (skip OCC) only under HNP_CONTROL.
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);
  input.prediction.received = true;
  input.prediction.last_receive_time_sec = 10.0;
  input.prediction_snapshot.mutable_header()->set_timestamp_sec(10.0);

  const auto add_occ_like = [&input](int32_t id, int32_t fusion_state,
                                     double x0, uint32_t message_source = 0) {
    auto* obstacle = input.prediction_snapshot.add_prediction_obstacle()
                         ->mutable_perception_obstacle();
    obstacle->set_id(id);
    obstacle->set_fusion_state(fusion_state);
    obstacle->set_message_source(message_source);
    obstacle->set_length(4.0);
    obstacle->set_width(1.6);
    obstacle->mutable_position()->set_x(x0);
    obstacle->mutable_position()->set_y(2.0);
    const auto add_point = [obstacle](double x, double y) {
      auto* point = obstacle->add_polygon_point();
      point->set_x(x);
      point->set_y(y);
    };
    add_point(x0, 1.5);
    add_point(x0 + 2.0, 1.5);
    add_point(x0 + 2.0, 2.5);
    add_point(x0, 2.5);
  };
  add_occ_like(101, 8, 10.0);           // OCC only
  add_occ_like(102, 8 | 2, 20.0);       // OCC|radar = 10
  add_occ_like(103, 8 | 32, 30.0);      // OCC|camera stays prediction
  add_occ_like(104, 8, 40.0, 1);        // OCC + lead message_source dropped
  add_occ_like(105, 8 | 2, 50.0, 2);    // OCC|radar + lead both dropped

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  WorldModelTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "WorldModelTask prediction OCC fusion Execute");
  ExpectTrue(frame.world_model().occ_polygons.size() == 2,
             "HNP_CONTROL: fusion 8/10 OCC; message_source 1/2 skipped");
  ExpectTrue(frame.world_model().prediction_obstacles.size() == 5,
             "raw prediction keeps all five tracks");
  bool saw_8 = false;
  bool saw_10 = false;
  for (const auto& polygon : frame.world_model().occ_polygons) {
    ExpectTrue(polygon.source == "/perception/em/prediction",
               "prediction-OCC source");
    ExpectTrue(polygon.target_source == TargetSource::OCC,
               "prediction-OCC target_source");
    if (polygon.id == 101) {
      saw_8 = true;
      ExpectTrue(polygon.fusion_state == 8,
                 "OCC-only polygon keeps fusion_state 8");
    }
    if (polygon.id == 102) {
      saw_10 = true;
      ExpectTrue(polygon.fusion_state == 10,
                 "OCC|radar polygon keeps fusion_state 10");
    }
    ExpectTrue(polygon.id != 104 && polygon.id != 105,
               "HNP_CONTROL lead message_source must not enter occ_polygons");
  }
  ExpectTrue(saw_8 && saw_10, "both OCC-consumed fusion states ingested");

  // Outside HNP_CONTROL, lead OCC tracks are not deferred to platoon.
  InputSnapshot reject_input = input;
  reject_input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
      1);  // HNP_REJECT
  Frame reject_frame;
  reject_frame.Init(2, 10.0, reject_input);
  ExpectTrue(task.Execute(&reject_frame, &output),
             "WorldModelTask OCC under HNP_REJECT");
  ExpectTrue(reject_frame.world_model().occ_polygons.size() == 4,
             "HNP!=CONTROL: lead message_source 1/2 also enter OCC");
}

void TestWorldModelTaskHoldsOccGuardrailTwoFrames() {
  WorldModelTask task(MakeInjector());
  GuardianOutput output;
  const auto add_guardrail = [](InputSnapshot* input, double x0, double y) {
    auto* obstacle = input->prediction_snapshot.add_prediction_obstacle()
                         ->mutable_perception_obstacle();
    obstacle->set_id(28);
    obstacle->set_fusion_state(8);
    obstacle->set_type(pnc::PerceptionObstacle::BARRIER);
    obstacle->set_sub_type(pnc::PerceptionObstacle::ST_BARRIER);
    obstacle->set_length(0.0);
    obstacle->set_width(0.0);
    const auto add_point = [obstacle](double x, double y_point) {
      auto* point = obstacle->add_polygon_point();
      point->set_x(x);
      point->set_y(y_point);
    };
    add_point(x0, y);
    add_point(x0 + 4.0, y);
  };
  const auto prime = [](InputSnapshot* input, double time_sec, double world_x) {
    input->localization = {true, time_sec};
    input->localization_snapshot.mutable_header()->set_timestamp_sec(time_sec);
    input->localization_snapshot.mutable_position()->set_x(world_x);
    input->prediction.received = true;
    input->prediction.last_receive_time_sec = time_sec;
    input->prediction_snapshot.mutable_header()->set_timestamp_sec(time_sec);
  };

  InputSnapshot first;
  prime(&first, 10.0, 0.0);
  add_guardrail(&first, 10.0, -3.0);
  Frame frame1;
  frame1.Init(1, 10.0, first);
  ExpectTrue(task.Execute(&frame1, &output), "guardrail frame Execute");
  ExpectTrue(frame1.world_model().occ_polygons.size() == 1,
             "observed guardrail is kept");

  InputSnapshot missing;
  prime(&missing, 10.1, 2.0);
  Frame frame2;
  frame2.Init(2, 10.1, missing);
  ExpectTrue(task.Execute(&frame2, &output), "missing guardrail frame Execute");
  ExpectTrue(frame2.world_model().occ_polygons.size() == 1,
             "one missing frame reuses the previous guardrail");
  if (!frame2.world_model().occ_polygons.empty()) {
    const auto& polygon = frame2.world_model().occ_polygons.front();
    ExpectTrue(polygon.sub_type == 28, "held polygon stays a guardrail");
    ExpectTrue(polygon.points.size() == 2, "held guardrail keeps both points");
    if (polygon.points.size() == 2) {
      ExpectNear(polygon.points[0].x, 8.0, 1.0e-6,
                 "held guardrail shifts with ego motion");
      ExpectNear(polygon.points[0].y, -3.0, 1.0e-6,
                 "held guardrail keeps lateral position");
      ExpectNear(polygon.points[1].x, 12.0, 1.0e-6,
                 "held guardrail far point shifts with ego motion");
    }
  }

  InputSnapshot still_missing;
  prime(&still_missing, 10.2, 4.0);
  Frame frame3;
  frame3.Init(3, 10.2, still_missing);
  ExpectTrue(task.Execute(&frame3, &output), "second missing frame Execute");
  ExpectTrue(frame3.world_model().occ_polygons.size() == 1,
             "a second missing frame still reuses the observed guardrail");
  if (!frame3.world_model().occ_polygons.empty() &&
      frame3.world_model().occ_polygons.front().points.size() == 2) {
    const auto& points = frame3.world_model().occ_polygons.front().points;
    ExpectNear(points[0].x, 6.0, 1.0e-6,
               "second hold transforms from the original observation pose");
    ExpectNear(points[0].y, -3.0, 1.0e-6,
               "second hold keeps lateral position");
    ExpectNear(points[1].x, 10.0, 1.0e-6,
               "second hold far point follows ego motion");
  }

  InputSnapshot third_missing;
  prime(&third_missing, 10.3, 6.0);
  Frame frame4;
  frame4.Init(4, 10.3, third_missing);
  ExpectTrue(task.Execute(&frame4, &output), "third missing frame Execute");
  ExpectTrue(frame4.world_model().occ_polygons.empty(),
             "a third missing frame drops the held guardrail");

  InputSnapshot fresh;
  prime(&fresh, 10.4, 8.0);
  add_guardrail(&fresh, 5.0, -2.5);
  Frame frame5;
  frame5.Init(5, 10.4, fresh);
  ExpectTrue(task.Execute(&frame5, &output), "new guardrail frame Execute");
  ExpectTrue(frame5.world_model().occ_polygons.size() == 1,
             "a new guardrail replaces the hold");
  if (!frame5.world_model().occ_polygons.empty() &&
      frame5.world_model().occ_polygons.front().points.size() == 2) {
    ExpectNear(frame5.world_model().occ_polygons.front().points[0].x, 5.0,
               1.0e-6, "new guardrail is used as published");
    ExpectNear(frame5.world_model().occ_polygons.front().points[0].y, -2.5,
               1.0e-6, "new guardrail lateral position");
  }

  for (int miss = 1; miss <= 2; ++miss) {
    InputSnapshot next_missing;
    const double time_sec = 10.4 + 0.1 * miss;
    prime(&next_missing, time_sec, 8.0 + 2.0 * miss);
    Frame held_frame;
    held_frame.Init(5 + miss, time_sec, next_missing);
    ExpectTrue(task.Execute(&held_frame, &output),
               "missing frame after a new observation Execute");
    ExpectTrue(held_frame.world_model().occ_polygons.size() == 1,
               "a new observation resets the two-frame hold budget");
  }
}

void TestWorldModelTaskPreservesPredictionObstacleTrackingCount() {
  InputSnapshot input;
  input.prediction.received = true;
  input.prediction.last_receive_time_sec = 10.0;
  input.prediction_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* prediction = input.prediction_snapshot.add_prediction_obstacle();
  auto* obstacle = prediction->mutable_perception_obstacle();
  perception_em_msgs::msg::EmObstacle upstream;
  upstream.set_tracking_times(3);
  upstream.set_tracking_time(2.75);
  deepway::pnc::PerceptionObstacleConversion(upstream, obstacle);
  ExpectNear(obstacle->tracking_time(), 2.75, 1.0e-9,
             "adding the tracking count preserves the shared duration conversion");
  obstacle->set_id(17);
  obstacle->set_length(4.0);
  obstacle->set_width(2.0);
  obstacle->mutable_position()->set_x(12.0);
  obstacle->mutable_position()->set_y(-1.5);
  obstacle->set_heading(0.0);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  WorldModelTask task(MakeInjector());
  ExpectTrue(task.Execute(&frame, &output),
             "WorldModelTask prediction tracking count Execute");
  ExpectTrue(frame.world_model().has_prediction_obstacles,
             "world model should contain prediction obstacles");
  ExpectTrue(frame.world_model().prediction_obstacles.size() == 1,
             "world model should contain one prediction obstacle");
  if (!frame.world_model().prediction_obstacles.empty()) {
    const auto& world_obstacle = frame.world_model().prediction_obstacles.front();
    ExpectTrue(world_obstacle.id == 17, "prediction obstacle id value");
    ExpectTrue(world_obstacle.tracking_times == 3,
               "upstream tracking_times reaches the world model");
  }

  const SafetyGuardianDebugFrame debug_frame =
      BuildSafetyGuardianDebugFrame(1, frame, SafetyGuardianConfig{}, output);
  ExpectTrue(debug_frame.prediction_obstacles.size() == 1,
             "debug frame should contain one prediction obstacle");
  if (!debug_frame.prediction_obstacles.empty()) {
    ExpectTrue(debug_frame.prediction_obstacles.front().tracking_times == 3,
               "debug exposes upstream tracking_times");
    ExpectTrue(DebugFrameToJson(debug_frame).find("\"tracking_times\":3") !=
                   std::string::npos,
               "JSONL preserves the tracking count as an integer");
  }
}

void TestWorldModelTaskMixesVirtualIntoProcessTasks() {
  InputSnapshot input;
  input.prediction.received = true;
  input.prediction.last_receive_time_sec = 10.0;
  input.prediction_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* real_obs =
      input.prediction_snapshot.add_prediction_obstacle()
          ->mutable_perception_obstacle();
  real_obs->set_id(17);
  real_obs->set_length(4.0);
  real_obs->set_width(2.0);
  real_obs->mutable_position()->set_x(12.0);
  real_obs->set_fusion_state(32);
  real_obs->set_is_debug_obstacle(1);

  input.has_virtual_prediction = true;
  auto* virtual_obs =
      input.virtual_prediction_snapshot.add_prediction_obstacle()
          ->mutable_perception_obstacle();
  virtual_obs->set_id(900001);
  virtual_obs->set_length(4.5);
  virtual_obs->set_width(1.8);
  virtual_obs->mutable_position()->set_x(40.0);
  virtual_obs->set_fusion_state(32);
  virtual_obs->set_is_debug_obstacle(1);

  input.occ_obstacles.received = true;
  input.occ_obstacles.last_receive_time_sec = 10.0;
  input.occ_obstacle_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* real_occ = input.occ_obstacle_snapshot.add_occ_obstacles();
  real_occ->set_id(42);
  const auto add_real_occ_point = [real_occ](double x, double y) {
    auto* point = real_occ->add_points();
    point->set_x(x);
    point->set_y(y);
  };
  add_real_occ_point(1.0, -1.0);
  add_real_occ_point(2.0, -1.0);
  add_real_occ_point(2.0, 1.0);
  add_real_occ_point(1.0, 1.0);

  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  WorldModelTask world_task(MakeInjector());
  ExpectTrue(world_task.Execute(&frame, &output),
             "WorldModelTask virtual mix Execute");
  ExpectTrue(frame.world_model().prediction_obstacles.size() == 2,
             "real and virtual prediction should mix in world model");
  ExpectTrue(frame.world_model().occ_polygons.size() == 1,
             "only real OCC should enter world model");
  bool saw_virtual_obs = false;
  bool saw_real_obs = false;
  for (const auto& obstacle : frame.world_model().prediction_obstacles) {
    if (obstacle.id == 900001) {
      saw_virtual_obs = obstacle.is_virtual;
    }
    if (obstacle.id == 17) {
      saw_real_obs = !obstacle.is_virtual;
    }
  }
  ExpectTrue(saw_virtual_obs && saw_real_obs,
             "virtual flag should mark only injected prediction");
  ExpectTrue(!frame.world_model().occ_polygons.empty() &&
                 frame.world_model().occ_polygons.front().id == 42 &&
                 !frame.world_model().occ_polygons.front().is_virtual,
             "real OCC should stay unmarked");

  ProcessObstacleInputs(&frame, SafetyGuardianConfig{});
  ExpectTrue(frame.world_model().processed_prediction_obstacles.size() == 2,
             "PredictionObstacleProcessTask should keep mixed obstacles");
  ExpectTrue(frame.world_model().processed_occ_polygons.size() == 1,
             "OccProcessTask should keep real OCC only");
  bool processed_virtual_obs = false;
  for (const auto& obstacle :
       frame.world_model().processed_prediction_obstacles) {
    if (obstacle.id == 900001) {
      processed_virtual_obs = obstacle.is_virtual;
    }
  }
  ExpectTrue(processed_virtual_obs,
             "processed prediction should keep virtual flag");
}

SafetyGuardianConfig MakePredictionFutureFootprintTestConfig() {
  SafetyGuardianConfig config;
  auto *collision = &config.prediction_obstacle_collision;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  collision->obstacle_buffer_m = 0.5;
  collision->warning_ttc_sec = 3.0;
  collision->future_trajectory_horizon_sec = 4.0;
  collision->min_future_trajectory_probability = 0.1;
  return config;
}

void BuildPredictionFutureFootprintFrame(double obstacle_future_x,
                                         double obstacle_future_y,
                                         const SafetyGuardianConfig &config,
                                         Frame *frame) {
  if (frame == nullptr) {
    return;
  }
  frame->Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame->mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(frame, 0.0);
  world_model->has_prediction_obstacles = true;
  frame->mutable_primary_driver_model()->has_planning_behavior = true;
  frame->mutable_primary_driver_model()->planning.valid = true;

  WorldModelTrajectoryPoint ego_point;
  ego_point.x = 10.0;
  ego_point.y = 0.0;
  ego_point.theta = 0.0;
  ego_point.s = 10.0;
  ego_point.relative_time = 2.0;
  frame->mutable_primary_driver_model()->planning.trajectory.emplace_back(
      ego_point);
  SyncEgoPredictedTrajectoryFromPrimary(frame, config);

  WorldModelObstacle obstacle;
  obstacle.id = 142;
  obstacle.x = 30.0;
  obstacle.y = 20.0;
  obstacle.heading = 0.0;
  obstacle.length = 0.4;
  obstacle.width = 0.4;
  // Collision uses (vx, vy) CV; match the former prediction endpoint at t=2s.
  constexpr double kFutureTimeSec = 2.0;
  obstacle.vx = (obstacle_future_x - obstacle.x) / kFutureTimeSec;
  obstacle.vy = (obstacle_future_y - obstacle.y) / kFutureTimeSec;
  world_model->prediction_obstacles.emplace_back(obstacle);
}

void TestPredictionFutureBodyOverlapIsImminent() {
  const auto config = MakePredictionFutureFootprintTestConfig();
  Frame frame;
  BuildPredictionFutureFootprintFrame(1.9, 0.0, config, &frame);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "Prediction future body-overlap Execute");

  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "future body overlap should emit collision event");
  if (!frame.collision_event_debug().events.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectTrue(event.trigger_type == "FUTURE_BODY_OVERLAP",
               "future body overlap trigger type");
  }
  ExpectWarningEventsAndEmptyLedger(frame, "future body overlap");
}

void TestPredictionFutureBufferOverlapIsImminent() {
  const auto config = MakePredictionFutureFootprintTestConfig();
  Frame frame;
  // True occupancy half-width is 1.0; 0.4m obstacle at y=1.6 has 0.4m gap.
  // obstacle_buffer_m=0.5 inflates the obstacle into occupancy, which is now
  // the collision box (no separate silent buffer layer). x=0 keeps contact on
  // the side so FRONT_VEHICLE ledger does not fire.
  BuildPredictionFutureFootprintFrame(0.0, 1.6, config, &frame);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "Prediction future obstacle-buffer overlap Execute");

  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "inflated obstacle overlapping occupancy should emit collision");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "side obstacle-buffer overlap should not write front ledger");
}

void TestPredictionFutureFootprintUsesRearOffset() {
  auto config = MakePredictionFutureFootprintTestConfig();
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.0;
  Frame frame;
  BuildPredictionFutureFootprintFrame(-1.5, 0.0, config, &frame);
  auto* obstacle = &frame.mutable_world_model()->prediction_obstacles.front();
  obstacle->x = -1.5;
  obstacle->y = 0.0;
  obstacle->vx = 0.0;
  obstacle->vy = 0.0;
  obstacle->is_static = true;
  obstacle->prediction_trajectories.clear();

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "Prediction future rear-offset Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "obstacle behind rear offset should not trigger collision");
  ExpectTrue(frame.collision_event_debug().events.empty(),
             "obstacle behind rear offset should not emit collision event");
}

void TestPredictionFutureTrajectoryCollisionCritical() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.warning_ttc_sec = 3.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 4.0;
  config.prediction_obstacle_collision.min_future_trajectory_probability = 0.1;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  for (int i = 0; i <= 4; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.relative_time = static_cast<double>(i);
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
    SyncEgoPredictedTrajectoryFromPrimary(&frame, config);
  }

  WorldModelObstacle obstacle;
  obstacle.id = 42;
  obstacle.x = 30.0;
  obstacle.y = 10.0;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  // CV from (30,10) toward former prediction endpoint (10,0) at t=2s.
  obstacle.vx = (10.0 - 30.0) / 2.0;
  obstacle.vy = (0.0 - 10.0) / 2.0;
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleCollisionTask future Execute");

  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "future collision should emit collision event");
  ExpectTrue(!frame.world_model().processed_prediction_obstacles.empty(),
             "future collision should keep the processed obstacle");
  if (!frame.world_model().processed_prediction_obstacles.empty()) {
    const auto &collision = frame.world_model()
                                .processed_prediction_obstacles.front()
                                .collision_info;
    ExpectTrue(collision.has_collision, "future CollisionInfo should be set");
    ExpectTrue(collision.ttc_sec > 1.4,
               "CollisionInfo.ttc_sec after last clear sample");
    ExpectTrue(collision.ttc_sec <= 1.6,
               "CollisionInfo.ttc_sec at or before first hit sample");
    ExpectTrue(collision.ttc_sec < 1.6 - 1.0e-6,
               "CollisionInfo.ttc_sec should be refined off the 0.2s sample");
  }
  if (!frame.collision_event_debug().events.empty() &&
      !frame.world_model().processed_prediction_obstacles.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectTrue(event.target_id == "42", "future collision target id");
    ExpectNear(event.ego_x, 8.0, 1.0e-9, "future collision event ego x");
    ExpectNear(event.obstacle_x, 14.0, 1.0e-9,
               "future collision event obstacle x");
  }
  ExpectWarningEventsAndEmptyLedger(frame, "future trajectory collision");
}

void TestPredictionFutureNearNoOverlapIsNotCritical() {
  SafetyGuardianConfig config;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.5;
  config.prediction_obstacle_collision.warning_ttc_sec = 3.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 4.0;
  config.prediction_obstacle_collision.min_future_trajectory_probability = 0.1;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;

  WorldModelTrajectoryPoint ego_point;
  ego_point.x = 0.0;
  ego_point.y = 0.0;
  ego_point.theta = 0.0;
  ego_point.s = 0.0;
  ego_point.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
      ego_point);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelObstacle obstacle;
  obstacle.id = 29161;
  obstacle.x = 20.0;
  obstacle.y = 5.0;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;

  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.maneuver_type = 0;
  trajectory.probability = 1.0;
  WorldModelObstacle::TrajectoryPoint future_point;
  future_point.x = 0.0;
  future_point.y = 4.6;
  future_point.theta = 0.0;
  future_point.relative_time = 0.0;
  trajectory.points.emplace_back(future_point);
  obstacle.prediction_trajectories.emplace_back(trajectory);
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleCollisionTask future near Execute");

  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "future near no-overlap should not produce evidence");
  ExpectTrue(frame.collision_event_debug().events.empty(),
             "future near no-overlap should not emit collision event");
}

WorldModelObstacle BuildFutureNearObstacle(uint32_t id, double current_y,
                                           double future_y,
                                           double relative_time,
                                           double probability) {
  (void)probability;
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.x = 30.0;
  obstacle.y = current_y;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  // Ego prediction uses 5 m/s localization motion in these selection tests.
  // Collision uses (vx, vy) CV to the former prediction endpoint.
  const double t = std::max(relative_time, 1.0e-3);
  obstacle.vx = (5.0 * relative_time - obstacle.x) / t;
  obstacle.vy = (future_y - current_y) / t;
  return obstacle;
}

void InitSinglePointPredictionFrame(
    Frame *frame, const SafetyGuardianConfig &config,
    const InputSnapshot& input = InputSnapshot{}) {
  frame->Init(1, 0.0, input);
  auto *world_model = frame->mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(frame, 5.0);
  world_model->has_prediction_obstacles = true;
  frame->mutable_primary_driver_model()->has_planning_behavior = true;
  frame->mutable_primary_driver_model()->planning.valid = true;

  WorldModelTrajectoryPoint ego_point;
  ego_point.x = 0.0;
  ego_point.y = 0.0;
  ego_point.theta = 0.0;
  ego_point.s = 0.0;
  ego_point.relative_time = 0.0;
  frame->mutable_primary_driver_model()->planning.trajectory.emplace_back(
      ego_point);
  SyncEgoPredictedTrajectoryFromPrimary(frame, config);
  ego_point.x = 10.0;
  ego_point.y = 0.0;
  ego_point.s = 10.0;
  ego_point.relative_time = 5.0;
  frame->mutable_primary_driver_model()->planning.trajectory.emplace_back(
      ego_point);
  SyncEgoPredictedTrajectoryFromPrimary(frame, config);
}

SafetyGuardianConfig BuildPredictionSelectionConfig() {
  SafetyGuardianConfig config;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.5;
  config.prediction_obstacle_collision.warning_ttc_sec = 3.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 4.0;
  config.prediction_obstacle_collision.min_future_trajectory_probability = 0.1;
  return config;
}

void TestPredictionRecordsAllOverlappingObstacles() {
  SafetyGuardianConfig config = BuildPredictionSelectionConfig();

  Frame frame;
  InitSinglePointPredictionFrame(&frame, config);
  auto *world_model = frame.mutable_world_model();
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(100, 20.0, 0.0, 1.0, 1.0));
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(200, 20.0, 0.0, 3.0, 1.0));

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleCollisionTask multi overlap Execute");

  ExpectTrue(frame.collision_event_debug().events.size() == 2U,
             "each overlap should emit collision event");
  ExpectWarningEventsAndEmptyLedger(frame, "multi overlap");
}

void TestPredictionBodyOverlapSeverityByTtc() {
  SafetyGuardianConfig config = BuildPredictionSelectionConfig();

  Frame frame;
  InitSinglePointPredictionFrame(&frame, config);
  auto *world_model = frame.mutable_world_model();
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(10, 20.0, 0.0, 0.8, 1.0));
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(20, 20.0, 0.0, 1.6, 1.0));
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(30, 20.0, 0.0, 2.8, 1.0));

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleCollisionTask severity-by-ttc Execute");

  ExpectTrue(frame.collision_event_debug().events.size() == 3U,
             "each overlapping obstacle should emit a collision event");
  ExpectWarningEventsAndEmptyLedger(frame, "severity-by-ttc");
}

void TestPredictionBodyOverlapAfterWarningTtcDoesNotWriteLedger() {
  SafetyGuardianConfig config = BuildPredictionSelectionConfig();

  Frame frame;
  InitSinglePointPredictionFrame(&frame, config);
  auto *world_model = frame.mutable_world_model();
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(40, 20.0, 0.0, 3.5, 1.0));

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleCollisionTask post-warning overlap Execute");

  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "body overlap after warning_ttc should not write ledger");
  ExpectTrue(frame.collision_event_debug().events.empty(),
             "body overlap after warning_ttc should not emit collision event");
  ExpectTrue(!world_model->processed_prediction_obstacles.empty(),
             "post-warning overlap obstacle should remain processed");
  if (!world_model->processed_prediction_obstacles.empty()) {
    ExpectTrue(world_model->processed_prediction_obstacles.front()
                   .collision_info.has_collision,
               "search window still records body overlap inside horizon");
  }
}

void TestPredictionSelectionPrefersTargetLeadWhenEquivalent() {
  SafetyGuardianConfig config = BuildPredictionSelectionConfig();
  InputSnapshot input;
  input.planning_snapshot.follow_vehicle_id = "200";

  Frame frame;
  InitSinglePointPredictionFrame(&frame, config, input);
  auto *world_model = frame.mutable_world_model();
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(100, 20.0, 0.0, 1.0, 1.0));
  world_model->prediction_obstacles.emplace_back(
      BuildFutureNearObstacle(200, 20.0, 0.0, 1.0, 1.0));

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "PredictionObstacleCollisionTask target lead selection Execute");

  ExpectTrue(frame.collision_event_debug().events.size() == 2U,
             "both equivalent targets should emit collision events");
  ExpectWarningEventsAndEmptyLedger(frame, "equivalent targets");
}

void TestPredictionForwardCollisionWritesLedgerOnFirstFrame() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.warning_ttc_sec = 3.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 4.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  for (int i = 0; i <= 4; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.relative_time = static_cast<double>(i);
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
    SyncEgoPredictedTrajectoryFromPrimary(&frame, config);
  }

  WorldModelObstacle obstacle;
  obstacle.id = 10;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.x = 8.0;
  obstacle.y = 0.0;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  obstacle.is_static = true;
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "Prediction forward overlap first-frame Execute");
  ExpectTrue(frame.collision_event_debug().events.size() == 1U,
             "front overlap should emit collision event");
  if (!frame.collision_event_debug().events.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectTrue(IsForwardContactRegionName(event.contact_region),
               "first-frame contact should be forward");
  }
  ExpectWarningEventsAndEmptyLedger(frame, "first-frame front vehicle");
}

void TestPredictionForwardVruCollisionWritesFrontVruLedger() {
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.warning_ttc_sec = 3.0;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 4.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  world_model->has_prediction_obstacles = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  for (int i = 0; i <= 4; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.relative_time = static_cast<double>(i);
    frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
    SyncEgoPredictedTrajectoryFromPrimary(&frame, config);
  }

  WorldModelObstacle obstacle;
  obstacle.id = 11;
  obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  obstacle.x = 6.6;
  obstacle.y = 0.0;
  obstacle.heading = 0.0;
  obstacle.length = 1.2;
  obstacle.width = 0.6;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  obstacle.is_static = true;
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "Prediction forward VRU Execute");
  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "front VRU overlap should emit collision event");
  if (!frame.collision_event_debug().events.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectTrue(IsForwardContactRegionName(event.contact_region),
               "front VRU contact should be forward");
  }
  ExpectWarningEventsAndEmptyLedger(frame, "first-frame front VRU");
}

SafetyGuardianConfig MakeOccDistanceThresholdTestConfig() {
  SafetyGuardianConfig config;
  auto *collision = &config.occ_collision;
  collision->max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  collision->collision_buffer_m = 0.0;
  return config;
}

void BuildOccDistanceThresholdFrame(double body_clearance_m, Frame *frame) {
  if (frame == nullptr) {
    return;
  }
  frame->Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame->mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(frame, 5.0);
  frame->mutable_primary_driver_model()->has_planning_behavior = true;
  frame->mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  const SafetyGuardianConfig config = MakeOccDistanceThresholdTestConfig();
  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame->mutable_primary_driver_model()->planning.trajectory.emplace_back(
      start);
  SyncEgoPredictedTrajectoryFromPrimary(frame, config);

  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame->mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(frame, config);

  const double lower_y = 1.05 + body_clearance_m;
  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, lower_y});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, lower_y});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, lower_y + 0.2});
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, lower_y + 0.2});
  world_model->occ_polygons.emplace_back(occ_polygon);
}

void ExpectOccDistanceThresholdSeverity(double body_clearance_m,
                                        RiskSeverity expected_severity,
                                        const std::string &case_name) {
  const auto config = MakeOccDistanceThresholdTestConfig();
  Frame frame;
  BuildOccDistanceThresholdFrame(body_clearance_m, &frame);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), case_name + " Execute");

  const auto *evidence =
      frame.safety_codriver_model().risk_ledger.HighestSeverityEvidence();
  if (expected_severity == RiskSeverity::NONE) {
    ExpectTrue(evidence == nullptr,
               case_name + " proximity must not produce ledger evidence");
  } else {
    ExpectTrue(evidence != nullptr,
               case_name + " proximity should produce ledger evidence");
    if (evidence != nullptr) {
      ExpectTrue(evidence->severity == expected_severity,
                 case_name + " proximity severity");
      ExpectTrue(evidence->type == RiskType::UNKNOWN,
                 case_name + " proximity source");
    }
  }
  ExpectTrue(frame.collision_event_debug().events.empty(),
             case_name + " proximity must not emit body collision event");
}

void TestCollisionEventTrackHoldAccumulatesDurationAndResetsOnMiss() {
  CollisionEventTrackHold hold;
  CollisionEventDebug event;
  event.valid = true;
  event.source = CollisionEventSource::PREDICTION;
  event.target_id = "99991";
  std::vector<CollisionEventDebug> events = {event};

  hold.Update(10.0, &events);
  ExpectNear(events.front().track_duration_sec, 0.0, 1.0e-9,
             "first hit duration is 0");

  events = {event};
  hold.Update(10.2, &events);
  ExpectNear(events.front().track_duration_sec, 0.2, 1.0e-9,
             "second hit duration is 0.2s");

  events = {event};
  hold.Update(10.5, &events);
  ExpectNear(events.front().track_duration_sec, 0.5, 1.0e-9,
             "third hit duration is 0.5s");

  events.clear();
  hold.Update(10.6, &events);
  events = {event};
  hold.Update(10.7, &events);
  ExpectNear(events.front().track_duration_sec, 0.0, 1.0e-9,
             "miss resets duration");
}

void TestCollisionRiskTaskAggregatesOccDetection() {
  const auto config = MakeOccDistanceThresholdTestConfig();
  Frame frame;
  BuildOccDistanceThresholdFrame(0.25, &frame);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  CollisionRiskTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "CollisionRiskTask Init");
  ExpectTrue(task.Execute(&frame, &output), "CollisionRiskTask Execute");

  const auto *evidence =
      frame.safety_codriver_model().risk_ledger.HighestSeverityEvidence();
  // WARNING / NEAR_PATH proximity grading is temporarily disabled.
  ExpectTrue(evidence == nullptr,
             "positive OCC clearance must not produce warning evidence");
}

void TestOccCriticalDistanceThreshold() {
  ExpectOccDistanceThresholdSeverity(
      0.25, RiskSeverity::NONE,
      "OCC positive critical-distance proximity threshold");
}

void TestOccImminentDistanceThreshold() {
  ExpectOccDistanceThresholdSeverity(
      0.60, RiskSeverity::NONE,
      "OCC positive imminent-distance proximity threshold");
}

void TestOccWarningDistanceThreshold() {
  ExpectOccDistanceThresholdSeverity(1.20, RiskSeverity::NONE,
                                     "OCC warning-distance threshold");
}

void TestOccCollisionEmitsCollisionEvent() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon far_occ_polygon;
  far_occ_polygon.points.push_back(WorldModelOccPoint{4.0, 4.0});
  far_occ_polygon.points.push_back(WorldModelOccPoint{6.0, 4.0});
  far_occ_polygon.points.push_back(WorldModelOccPoint{6.0, 5.0});
  far_occ_polygon.points.push_back(WorldModelOccPoint{4.0, 5.0});
  world_model->occ_polygons.emplace_back(far_occ_polygon);

  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, 0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, 0.5});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OccCollisionTask Execute");

  ExpectNoOccCollisionLedger(
      frame, "occ IMMINENT/CRITICAL must not enter ledger");

  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "occ collision should emit collision event");
  if (!frame.collision_event_debug().events.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectTrue(event.source == CollisionEventSource::OCC,
               "occ collision event source");
    ExpectTrue(event.target_id == "occ_polygon:1",
               "occ collision event target polygon index");
    ExpectTrue(event.trigger_type == "BODY_OVERLAP",
               "occ collision event trigger type");
    ExpectTrue(event.overlap, "occ collision event overlap");
    ExpectNear(event.contour_distance_m, 0.0, 1.0e-9,
               "occ collision event contour distance");
    ExpectNear(event.path_s_begin, 2.0, 1.0e-9,
               "occ collision event path s begin");
    ExpectNear(event.path_s_end, 2.0, 1.0e-9,
               "occ collision event path s at first overlap sample");
    ExpectNear(event.obstacle_x, 5.0, 1.0e-9,
               "occ collision event occ center x");
  }
}

void TestOccCollisionDisabledDoesNotEmit() {
  SafetyGuardianConfig config;
  config.occ_collision.collision_enabled = false;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, 0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, 0.5});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "disabled OCC Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.HighestSeverityEvidence() ==
                 nullptr,
             "disabled OCC should not emit risk");
  ExpectTrue(frame.collision_event_debug().events.empty(),
             "disabled OCC should not emit collision event");
  ExpectTrue(!frame.occ_collision_debug().evaluated,
             "disabled OCC should skip evaluation");
}

void TestOccHorizonClipsBeyondTwoPointFiveSeconds() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 40.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;
  config.occ_collision.future_trajectory_horizon_sec = 2.5;
  config.ego_predicted_trajectory.max_horizon_sec = 8.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  WorldModelTrajectoryPoint end;
  end.x = 30.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 30.0;
  end.relative_time = 6.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{16.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{18.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{18.0, 0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{16.0, 0.5});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OCC beyond 2.5s Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.HighestSeverityEvidence() ==
                 nullptr,
             "OCC beyond 2.5s should stay outside horizon");
}

void TestOccBodyOverlapAfterWarningTtcDoesNotEmitEvent() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 40.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;
  config.occ_collision.warning_ttc_sec = 3.0;
  config.occ_collision.future_trajectory_horizon_sec = 5.0;
  config.ego_predicted_trajectory.max_horizon_sec = 8.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  WorldModelTrajectoryPoint end;
  end.x = 30.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 30.0;
  end.relative_time = 6.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  // Front offset 2 m at 5 m/s: contact near t=3.6 s (warning=3, horizon=5).
  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{20.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{22.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{22.0, 0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{20.0, 0.5});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "OCC post-warning overlap Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "OCC body overlap after warning_ttc should not write ledger");
  ExpectTrue(frame.collision_event_debug().events.empty(),
             "OCC body overlap after warning_ttc should not emit event");
  ExpectTrue(!world_model->processed_occ_polygons.empty(),
             "OCC post-warning overlap polygon should remain processed");
  if (!world_model->processed_occ_polygons.empty()) {
    ExpectTrue(world_model->processed_occ_polygons.front()
                   .collision_info.has_collision,
               "OCC search window still records body overlap inside horizon");
  }
}

void TestOccCollisionUsesLeftContactForRiskAndDebug() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 10.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint point;
  point.x = 0.0;
  point.y = 0.0;
  point.theta = 0.0;
  point.s = 0.0;
  point.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(point);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon polygon;
  polygon.points.push_back(WorldModelOccPoint{-0.5, 1.0});
  polygon.points.push_back(WorldModelOccPoint{0.5, 1.0});
  polygon.points.push_back(WorldModelOccPoint{0.5, 2.0});
  polygon.points.push_back(WorldModelOccPoint{-0.5, 2.0});
  world_model->occ_polygons.emplace_back(polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OCC left-contact Execute");
  ExpectNoOccCollisionLedger(
      frame, "OCC IMMINENT/CRITICAL must not enter ledger");
  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "OCC left contact debug event");
  if (!frame.collision_event_debug().events.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectTrue(event.contact_valid, "OCC left debug contact valid");
    ExpectTrue(event.contact_region == "LEFT", "OCC left debug contact region");
    ExpectTrue(event.contact_body == "TRACTOR",
               "OCC contact body should be tractor");
    ExpectNear(event.contact_y, 1.0, 0.2, "OCC left debug contact y");
  }
}

void TestPredictionTrailerSideCollisionUsesBodyAndAngle() {
  SafetyGuardianConfig config;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.prediction_obstacle_collision.obstacle_buffer_m = 0.0;
  config.prediction_obstacle_collision.max_consider_distance_m = 30.0;
  config.ego_geometry.trailer.enabled = true;

  Frame frame;
  frame.Init(1, 50.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  SetEgoChassis(&frame, 5.0, true);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_prediction_obstacles = true;

  const double trailer_heading = 0.2;
  auto *ego = frame.mutable_ego_model();
  ego->has_trailer_articulation = true;
  ego->trailer_articulation_rad = trailer_heading;
  ego->has_trailer_heading = true;
  ego->trailer_heading = trailer_heading;
  WorldModelTrajectoryPoint point;
  point.theta = 0.0;
  point.s = 0.0;
  point.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(point);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  const double trailer_x =
      -config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m -
      config.ego_geometry.trailer.hitch_to_trailer_axle_m *
          std::cos(trailer_heading);
  const double trailer_y = -config.ego_geometry.trailer.hitch_to_trailer_axle_m *
                           std::sin(trailer_heading);
  const double local_x = 2.0;
  const double local_y = config.ego_geometry.trailer.trailer_half_width_m + 0.5;

  WorldModelObstacle obstacle;
  obstacle.id = 9001;
  obstacle.x = trailer_x + local_x * std::cos(trailer_heading) -
               local_y * std::sin(trailer_heading);
  obstacle.y = trailer_y + local_x * std::sin(trailer_heading) +
               local_y * std::cos(trailer_heading);
  obstacle.heading = trailer_heading;
  obstacle.length = 1.0;
  obstacle.width = 1.0;
  world_model->prediction_obstacles.emplace_back(obstacle);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  PredictionObstacleCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "prediction trailer side collision Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "side contact must not write forward ledger");
  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "prediction trailer collision debug event");
  if (!frame.collision_event_debug().events.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectTrue(event.contact_valid,
               "prediction trailer contact should be physical");
    ExpectTrue(event.contact_body == "TRAILER",
               "prediction contact body should be trailer");
    ExpectTrue(event.contact_region == "LEFT",
               "prediction trailer contact region");
    ExpectNear(event.articulation_angle_rad, -trailer_heading, 1.0e-9,
               "prediction trailer contact articulation angle");
  }
}

void TestOccTrailerSideCollisionRequiresJointedTrailer() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 10.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;
  config.ego_geometry.trailer.enabled = true;

  const auto build_frame = [&config](bool trailer_jointed, Frame *frame) {
    frame->Init(1, 75.0, InputSnapshot{});
    auto *world_model = frame->mutable_world_model();
    world_model->valid = true;
    SetEgoChassis(frame, 5.0, trailer_jointed);
    frame->mutable_primary_driver_model()->has_planning_behavior = true;
    frame->mutable_primary_driver_model()->planning.valid = true;
    world_model->has_occ_polygons = true;

    const double trailer_heading = 0.2;
    auto *ego = frame->mutable_ego_model();
    ego->has_trailer_articulation = true;
    ego->trailer_articulation_rad = trailer_heading;
    ego->has_trailer_heading = true;
    ego->trailer_heading = trailer_heading;
    WorldModelTrajectoryPoint point;
    point.theta = 0.0;
    point.s = 0.0;
    point.relative_time = 0.0;
    frame->mutable_primary_driver_model()->planning.trajectory.emplace_back(
        point);
    SyncEgoPredictedTrajectoryFromPrimary(frame, config);

    const double trailer_x =
        -config.ego_geometry.trailer.tractor_rear_axle_to_hitch_m -
        config.ego_geometry.trailer.hitch_to_trailer_axle_m *
            std::cos(trailer_heading);
    const double trailer_y = -config.ego_geometry.trailer.hitch_to_trailer_axle_m *
                             std::sin(trailer_heading);
    const double local_x = 2.0;
    const double local_y = config.ego_geometry.trailer.trailer_half_width_m + 0.5;
    const geom::Point2D center{trailer_x + local_x * std::cos(trailer_heading) -
                                   local_y * std::sin(trailer_heading),
                               trailer_y + local_x * std::sin(trailer_heading) +
                                   local_y * std::cos(trailer_heading)};
    const auto obstacle =
        geom::BuildOrientedBox(center, trailer_heading, 0.5, 0.5);
    WorldModelOccPolygon polygon;
    for (const auto &vertex : obstacle) {
      polygon.points.push_back(WorldModelOccPoint{vertex.x, vertex.y});
    }
    world_model->occ_polygons.emplace_back(std::move(polygon));
  };

  Frame attached_frame;
  build_frame(true, &attached_frame);
  ProcessObstacleInputs(&attached_frame, config);
  GuardianOutput attached_output;
  OccCollisionTask attached_task(MakeInjector(config));
  ExpectTrue(attached_task.Execute(&attached_frame, &attached_output),
             "OCC trailer side collision Execute");
  ExpectNoOccCollisionLedger(
      attached_frame, "OCC IMMINENT/CRITICAL must not enter ledger");
  ExpectTrue(!attached_frame.collision_event_debug().events.empty(),
             "OCC trailer collision debug event");
  if (!attached_frame.collision_event_debug().events.empty()) {
    const auto &event = attached_frame.collision_event_debug().events.front();
    ExpectTrue(event.contact_body == "TRAILER",
               "OCC contact body should be trailer");
    ExpectTrue(event.contact_region == "LEFT", "OCC trailer contact region");
    ExpectNear(event.articulation_angle_rad, -0.2, 1.0e-9,
               "OCC trailer contact articulation angle");
  }

  Frame detached_frame;
  build_frame(false, &detached_frame);
  ProcessObstacleInputs(&detached_frame, config);
  GuardianOutput detached_output;
  OccCollisionTask detached_task(MakeInjector(config));
  ExpectTrue(detached_task.Execute(&detached_frame, &detached_output),
             "OCC detached trailer Execute");
  ExpectTrue(detached_frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "detached trailer geometry must not create risk");
  ExpectTrue(detached_frame.collision_event_debug().events.empty(),
             "detached trailer geometry must not create debug collision");
}

void TestOccBufferOverlapIsImminentNotCritical() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.5;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, 1.2});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, 1.2});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, 1.4});
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, 1.4});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "OccCollisionTask buffer overlap Execute");

  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "inflated OCC overlapping occupancy should emit collision");
  ExpectNoOccCollisionLedger(
      frame, "OCC IMMINENT/CRITICAL must not enter ledger");
}

void TestDynamicOccMovingAwayDoesNotUseStaticFutureOverlap() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon moving_occ;
  moving_occ.has_velocity = true;
  moving_occ.vx = 40.0;
  moving_occ.vy = 0.0;
  moving_occ.source = "/perception/em/occ_polygons";
  moving_occ.points.push_back(WorldModelOccPoint{9.0, -0.5});
  moving_occ.points.push_back(WorldModelOccPoint{11.0, -0.5});
  moving_occ.points.push_back(WorldModelOccPoint{11.0, 0.5});
  moving_occ.points.push_back(WorldModelOccPoint{9.0, 0.5});
  world_model->occ_polygons.emplace_back(moving_occ);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "OccCollisionTask dynamic moving away Execute");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "moving OCC should not be treated as static future overlap");
}

void TestDynamicOccSynchronizedCollision() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 20.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);
  WorldModelTrajectoryPoint end = start;
  end.x = 10.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon moving_occ;
  moving_occ.has_velocity = true;
  moving_occ.vy = -4.0;
  moving_occ.points.push_back(WorldModelOccPoint{5.0, 3.0});
  moving_occ.points.push_back(WorldModelOccPoint{6.0, 3.0});
  moving_occ.points.push_back(WorldModelOccPoint{6.0, 4.0});
  moving_occ.points.push_back(WorldModelOccPoint{5.0, 4.0});
  world_model->occ_polygons.emplace_back(moving_occ);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "OCC synchronized dynamic collision Execute");
  ExpectNoOccCollisionLedger(
      frame, "OCC IMMINENT/CRITICAL must not enter ledger");
  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "synchronized dynamic OCC should emit collision event");
  if (!frame.collision_event_debug().events.empty()) {
    const auto &event = frame.collision_event_debug().events.front();
    ExpectNear(event.ttc_sec, 0.6, 1.0e-9,
               "dynamic OCC collision should use ego trajectory samples");
  }
}

void TestOccCollisionUsesClassifiedOccPolygonsWhenAvailable() {
  SafetyGuardianConfig config;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;
  world_model->has_processed_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon raw_far_occ;
  raw_far_occ.points.push_back(WorldModelOccPoint{4.0, 4.0});
  raw_far_occ.points.push_back(WorldModelOccPoint{6.0, 4.0});
  raw_far_occ.points.push_back(WorldModelOccPoint{6.0, 5.0});
  raw_far_occ.points.push_back(WorldModelOccPoint{4.0, 5.0});
  world_model->occ_polygons.emplace_back(raw_far_occ);

  WorldModelOccPolygon classified_occ;
  classified_occ.has_occ_source_index = true;
  classified_occ.occ_source_index = 4;
  classified_occ.is_static = true;
  classified_occ.points.push_back(WorldModelOccPoint{4.0, -0.5});
  classified_occ.points.push_back(WorldModelOccPoint{6.0, -0.5});
  classified_occ.points.push_back(WorldModelOccPoint{6.0, 0.5});
  classified_occ.points.push_back(WorldModelOccPoint{4.0, 0.5});
  world_model->processed_occ_polygons.emplace_back(classified_occ);

  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "OccCollisionTask classified OCC Execute");

  ExpectNoOccCollisionLedger(
      frame, "OCC IMMINENT/CRITICAL must not enter ledger");
  ExpectTrue(!frame.collision_event_debug().events.empty(),
             "classified occ should emit collision event");
  if (!frame.collision_event_debug().events.empty()) {
    ExpectTrue(frame.collision_event_debug().events.front().target_id ==
                   "occ_polygon:4",
               "classified occ should preserve source polygon index");
  }
  ExpectTrue(frame.occ_collision_debug().valid_occ_polygon_count == 1,
             "classified occ should use one valid polygon");
  ExpectTrue(frame.occ_collision_debug().dynamic_occ_polygon_count == 0,
             "classified static occ should not count as dynamic");
}

void TestOccCollisionSkipsGuardrailPolygons() {
  SafetyGuardianConfig config;
  config.occ_collision.collision_enabled = true;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto *world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;
  world_model->has_processed_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  // Same footprint as the overlapping OCC in TestOccCollisionEmitsCollisionEvent,
  // but tagged as BARRIER / ST_BARRIER (road-boundary guardrail).
  WorldModelOccPolygon guardrail;
  guardrail.type = kOccGuardrailType;
  guardrail.sub_type = kOccGuardrailSubType;
  guardrail.is_static = true;
  guardrail.points.push_back(WorldModelOccPoint{4.0, -0.5});
  guardrail.points.push_back(WorldModelOccPoint{6.0, -0.5});
  guardrail.points.push_back(WorldModelOccPoint{6.0, 0.5});
  guardrail.points.push_back(WorldModelOccPoint{4.0, 0.5});
  world_model->processed_occ_polygons.emplace_back(guardrail);

  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output),
             "OccCollisionTask guardrail skip Execute");
  ExpectTrue(frame.collision_event_debug().events.empty(),
             "guardrail OCC must not emit collision event");
  ExpectTrue(frame.occ_collision_debug().valid_occ_polygon_count == 0,
             "guardrail OCC must not enter collision candidates");
  ExpectNoOccCollisionLedger(frame, "guardrail OCC must not write ledger");
}

const RiskEvidence* FindOccBodyCollision(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type == RiskType::OCC_BODY_COLLISION) {
      return &evidence;
    }
  }
  return nullptr;
}

void ExpectOccWarningLatch(const Frame& frame, bool want_front, bool want_left,
                           bool want_right, const std::string& message) {
  const auto* evidence = FindOccBodyCollision(frame);
  ExpectTrue(evidence != nullptr, message + " should write OCC ledger");
  if (evidence != nullptr) {
    ExpectTrue(evidence->severity == RiskSeverity::WARNING,
               message + " severity is WARNING");
    ExpectTrue(evidence->severity != RiskSeverity::IMMINENT &&
                   evidence->severity != RiskSeverity::CRITICAL,
               message + " must not be IMM/CRIT");
    ExpectTrue(evidence->reason == "occ_body_collision",
               message + " reason");
  }
  const auto& alarms = frame.safety_codriver_model().alarms;
  ExpectTrue(alarms.front_warn.active == want_front,
             message + " front_warn");
  ExpectTrue(alarms.left_warn.active == want_left, message + " left_warn");
  ExpectTrue(alarms.right_warn.active == want_right,
             message + " right_warn");
  ExpectTrue(alarms.reserved_1.active == (want_front || want_left || want_right),
             message + " reserved_1 (OCC function bit)");
}

void TestOccWarningLatchWritesLedgerAndFrontLight() {
  SafetyGuardianConfig config;
  config.occ_collision.collision_enabled = true;
  config.occ_collision.consecutive_frames = 1;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, 0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, 0.5});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OCC front latch Execute");
  ExpectOccWarningLatch(frame, true, false, false, "OCC front latch");
}

void TestOccWarningLatchLightsLeft() {
  SafetyGuardianConfig config;
  config.occ_collision.collision_enabled = true;
  config.occ_collision.consecutive_frames = 1;
  config.occ_collision.max_consider_path_s_m = 10.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint point;
  point.x = 0.0;
  point.y = 0.0;
  point.theta = 0.0;
  point.s = 0.0;
  point.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(point);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon polygon;
  polygon.points.push_back(WorldModelOccPoint{-0.5, 1.0});
  polygon.points.push_back(WorldModelOccPoint{0.5, 1.0});
  polygon.points.push_back(WorldModelOccPoint{0.5, 2.0});
  polygon.points.push_back(WorldModelOccPoint{-0.5, 2.0});
  world_model->occ_polygons.emplace_back(polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OCC left latch Execute");
  ExpectOccWarningLatch(frame, false, true, false, "OCC left latch");
}

void TestOccWarningLatchCornerLightsFrontOnly() {
  SafetyGuardianConfig config;
  config.occ_collision.collision_enabled = true;
  config.occ_collision.consecutive_frames = 1;
  config.occ_collision.max_consider_path_s_m = 10.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint point;
  point.x = 0.0;
  point.y = 0.0;
  point.theta = 0.0;
  point.s = 0.0;
  point.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(point);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon polygon;
  polygon.points.push_back(WorldModelOccPoint{1.7, -1.4});
  polygon.points.push_back(WorldModelOccPoint{2.4, -1.4});
  polygon.points.push_back(WorldModelOccPoint{2.4, -0.7});
  polygon.points.push_back(WorldModelOccPoint{1.7, -0.7});
  world_model->occ_polygons.emplace_back(polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OCC front-right latch Execute");
  if (!world_model->processed_occ_polygons.empty()) {
    ExpectTrue(world_model->processed_occ_polygons.front()
                       .collision_info.contact_region ==
                   CollisionContactRegion::FRONT_RIGHT,
               "OCC corner fixture should be FRONT_RIGHT");
  }
  ExpectOccWarningLatch(frame, true, false, false,
                        "OCC front-right latch lights front only");
}

void TestOccWarningLatchNeedsConsecutiveFrames() {
  SafetyGuardianConfig config;
  config.occ_collision.collision_enabled = true;
  config.occ_collision.consecutive_frames = 3;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 5.0);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, 0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, 0.5});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OCC consecutive frame 1");
  ExpectTrue(FindOccBodyCollision(frame) == nullptr,
             "OCC must not latch before consecutive_frames");
  ExpectTrue(!frame.safety_codriver_model().alarms.front_warn.active,
             "OCC must not light front_warn before latch");
  ExpectTrue(!frame.safety_codriver_model().alarms.reserved_1.active,
             "OCC must not light reserved_1 before latch");
  ExpectTrue(task.Execute(&frame, &output), "OCC consecutive frame 2");
  ExpectTrue(FindOccBodyCollision(frame) == nullptr,
             "OCC must not latch on second frame of 3");
  ExpectTrue(task.Execute(&frame, &output), "OCC consecutive frame 3");
  ExpectOccWarningLatch(frame, true, false, false, "OCC third-frame latch");
}

void TestOccWarningLatchIgnoresLowEgoSpeed() {
  SafetyGuardianConfig config;
  config.occ_collision.collision_enabled = true;
  config.occ_collision.consecutive_frames = 1;
  config.occ_collision.min_ego_speed_mps = 0.2;
  config.occ_collision.max_consider_path_s_m = 30.0;
  config.ego_geometry.ego_half_width_m = 1.0;
  config.ego_geometry.ego_front_offset_m = 2.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.collision_buffer_m = 0.0;
  config.occ_collision.collision_buffer_m = 0.0;

  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  SetEgoStateSpeed(&frame, 0.1);
  frame.mutable_primary_driver_model()->has_planning_behavior = true;
  frame.mutable_primary_driver_model()->planning.valid = true;
  world_model->has_occ_polygons = true;

  WorldModelTrajectoryPoint start;
  start.x = 0.0;
  start.y = 0.0;
  start.theta = 0.0;
  start.s = 0.0;
  start.relative_time = 0.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(start);
  WorldModelTrajectoryPoint end;
  end.x = 10.0;
  end.y = 0.0;
  end.theta = 0.0;
  end.s = 10.0;
  end.relative_time = 1.0;
  frame.mutable_primary_driver_model()->planning.trajectory.emplace_back(end);
  SyncEgoPredictedTrajectoryFromPrimary(&frame, config);

  WorldModelOccPolygon occ_polygon;
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, -0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{6.0, 0.5});
  occ_polygon.points.push_back(WorldModelOccPoint{4.0, 0.5});
  world_model->occ_polygons.emplace_back(occ_polygon);

  ProcessObstacleInputs(&frame, config);
  GuardianOutput output;
  OccCollisionTask task(MakeInjector(config));
  ExpectTrue(task.Execute(&frame, &output), "OCC low-speed Execute");
  ExpectNoOccCollisionLedger(frame, "OCC low ego speed must not latch");
  ExpectTrue(!frame.safety_codriver_model().alarms.front_warn.active,
             "OCC low ego speed must not light front_warn");
  ExpectTrue(!frame.safety_codriver_model().alarms.reserved_1.active,
             "OCC low ego speed must not light reserved_1");
}

void TestLeadVehicleArticulatedDebugGeometry() {
  const auto build_frame = [](double tractor_heading, double articulation_angle,
                              bool trailer_valid, double length = 19.741) {
    InputSnapshot input;
    input.planning_snapshot.has_message = true;
    input.planning_snapshot.follow_vehicle_id = "42";
    input.lead_vehicles.received = true;
    auto* lead = input.lead_vehicles_snapshot.add_lead_vehicles();
    lead->set_id(42);
    lead->mutable_position()->set_x(10.0);
    lead->mutable_position()->set_y(5.0);
    lead->mutable_position()->set_theta(tractor_heading);
    lead->set_length(length);
    lead->set_width(2.55);
    // Align with planning: lead trailer comes from predictionleadervehicle
    // tralier_valid / tralier_angle, not V2V TrailerDetection.
    lead->set_tralier_valid(trailer_valid);
    lead->set_tralier_angle(articulation_angle);

    Frame frame;
    frame.Init(1, 100.0, input);
    return BuildSafetyGuardianDebugFrame(1, frame, SafetyGuardianConfig{},
                                         GuardianOutput{});
  };

  const auto straight = build_frame(0.0, 0.0, true);
  ExpectTrue(straight.platoon_objects.size() == 1U,
             "lead vehicle debug object should exist");
  if (straight.platoon_objects.empty()) {
    return;
  }
  const auto &straight_lead = straight.platoon_objects.front();
  ExpectTrue(straight_lead.polygon.size() == 4U,
             "legacy lead polygon should remain available");
  ExpectTrue(straight_lead.tractor_polygon.size() == 4U,
             "lead tractor polygon should have four corners");
  ExpectTrue(straight_lead.hitch_point_valid,
             "lead hitch point should be valid");
  ExpectTrue(
      straight_lead.trailer_valid && straight_lead.trailer_polygon.size() == 4U,
      "tralier_valid lead trailer should be visible");
  ExpectNear(straight_lead.hitch_point.x, 13.0495, 1.0e-9,
             "straight lead hitch x");
  ExpectNear(straight_lead.hitch_point.y, 5.0, 1.0e-9, "straight lead hitch y");
  if (straight_lead.trailer_polygon.size() == 4U) {
    const double trailer_front_x = (straight_lead.trailer_polygon[0].x +
                                    straight_lead.trailer_polygon[1].x) *
                                   0.5;
    const double trailer_front_y = (straight_lead.trailer_polygon[0].y +
                                    straight_lead.trailer_polygon[1].y) *
                                   0.5;
    ExpectNear(trailer_front_x, straight_lead.hitch_point.x, 1.0e-9,
               "straight trailer front should meet hitch x");
    ExpectNear(trailer_front_y, straight_lead.hitch_point.y, 1.0e-9,
               "straight trailer front should meet hitch y");
  }

  for (const double angle : {-0.2, 0.2}) {
    const auto articulated = build_frame(0.0, angle, true);
    const auto &lead_object = articulated.platoon_objects.front();
    ExpectNear(lead_object.trailer_heading, angle, 1.0e-9,
               "signed articulation should set trailer heading");
    const double trailer_front_x =
        (lead_object.trailer_polygon[0].x + lead_object.trailer_polygon[1].x) *
        0.5;
    const double trailer_front_y =
        (lead_object.trailer_polygon[0].y + lead_object.trailer_polygon[1].y) *
        0.5;
    ExpectNear(trailer_front_x, lead_object.hitch_point.x, 1.0e-9,
               "articulated trailer front should meet hitch x");
    ExpectNear(trailer_front_y, lead_object.hitch_point.y, 1.0e-9,
               "articulated trailer front should meet hitch y");
  }

  const auto rotated = build_frame(M_PI_2, 0.1, true);
  const auto &rotated_lead = rotated.platoon_objects.front();
  ExpectNear(rotated_lead.hitch_point.x, 10.0, 1.0e-9, "rotated lead hitch x");
  ExpectNear(rotated_lead.hitch_point.y, 8.0495, 1.0e-9,
             "rotated lead hitch y");
  ExpectNear(rotated_lead.trailer_heading, M_PI_2 + 0.1, 1.0e-9,
             "rotated lead trailer heading");

  const auto no_trailer = build_frame(0.0, 0.2, false);
  ExpectTrue(!no_trailer.platoon_objects.front().trailer_valid &&
                 no_trailer.platoon_objects.front().trailer_polygon.empty(),
             "tralier_valid=false should hide trailer");
  ExpectTrue(no_trailer.platoon_objects.front().tractor_polygon.empty() &&
                 !no_trailer.platoon_objects.front().hitch_point_valid,
             "tralier_valid=false should keep EM polygon only (no tractor)");

  // Bobtail-like EM length (~7.5m) with tralier_valid still set: residual
  // trailer body is a stub; do not emit articulated boxes.
  const auto short_stub = build_frame(0.0, 0.0, true, 7.5);
  ExpectTrue(short_stub.platoon_objects.front().polygon.size() == 4U,
             "short EM lead should keep legacy polygon");
  ExpectTrue(short_stub.platoon_objects.front().tractor_polygon.empty() &&
                 !short_stub.platoon_objects.front().trailer_valid &&
                 short_stub.platoon_objects.front().trailer_polygon.empty() &&
                 !short_stub.platoon_objects.front().hitch_point_valid,
             "short EM + tralier_valid stub should not draw articulated lead");

  const std::string json = DebugFrameToJson(straight);
  ExpectTrue(json.find("\"polygon\":") != std::string::npos,
             "JSONL should retain legacy platoon polygon");
  ExpectTrue(json.find("\"tractor_polygon\":") != std::string::npos &&
                 json.find("\"hitch_point\":") != std::string::npos &&
                 json.find("\"trailer_valid\":true") != std::string::npos &&
                 json.find("\"trailer_heading\":") != std::string::npos &&
                 json.find("\"trailer_polygon\":") != std::string::npos,
             "JSONL should serialize articulated lead vehicle fields");
}

void TestRequireHnpReadyGateSkipsWhenNotReady() {
  // Temp conf must sit beside stanley_controller_conf.pb.txt.
  const std::string conf_dir =
      "/workspace/modules/configs/safety_guardian";
  const std::string conf_path = conf_dir + "/_tmp_hnp_gate_unit_test.conf";
  {
    std::ofstream conf(conf_path);
    ExpectTrue(static_cast<bool>(conf), "write temp conf");
    conf << "require_hnp_ready_to_run = true\n";
  }

  SafetyGuardianConfig parsed;
  std::string error;
  ExpectTrue(LoadSafetyGuardianConfig(conf_path, &parsed, &error),
             "load require_hnp_ready_to_run conf");
  ExpectTrue(parsed.require_hnp_ready_to_run, "conf enables HNP gate");

  SafetyGuardian gated;
  ExpectTrue(gated.Init(conf_path), "Init with HNP gate enabled");

  InputSnapshot off_input;
  off_input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
      0);  // HNP_OFF
  GuardianOutput off_output;
  ExpectTrue(gated.Process(off_input, &off_output),
             "HNP_OFF Process returns true");
  ExpectTrue(off_output.risk_severity == RiskSeverity::NONE,
             "HNP_OFF keeps NONE risk");
  ExpectTrue(off_output.reason.find("hnp_not_ready") != std::string::npos,
             "HNP_OFF marks output suppressed");
  ExpectTrue(!off_output.emergency_brake_required &&
                 !off_output.emergency_steering_required,
             "HNP_OFF does not release control");
  ExpectTrue(gated.has_last_frame(),
             "HNP_OFF still builds a frame");

  InputSnapshot ready_input;
  ready_input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
      2);  // HNP_READY
  GuardianOutput ready_output;
  ExpectTrue(gated.Process(ready_input, &ready_output),
             "HNP_READY Process returns true");
  ExpectTrue(ready_output.reason.find("hnp_not_ready") != std::string::npos,
             "HNP_READY suppresses output");

  InputSnapshot missing_input;
  GuardianOutput missing_output;
  ExpectTrue(gated.Process(missing_input, &missing_output),
             "missing HNP field Process returns true");
  ExpectTrue(missing_output.reason.find("hnp_not_ready") != std::string::npos,
             "missing HNP field suppresses output when gate enabled");

  InputSnapshot active_input;
  active_input.chassis.received = true;
  active_input.chassis.last_receive_time_sec = 1000.0;
  active_input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
      3);  // HNP_CONTROL
  GuardianOutput active_output;
  ExpectTrue(gated.Process(active_input, &active_output),
             "HNP_CONTROL Process returns true");
  ExpectTrue(active_output.reason.find("hnp_not_ready") == std::string::npos,
             "HNP_CONTROL does not suppress by HNP");
  ExpectTrue(gated.has_last_frame(), "HNP_CONTROL builds a frame");

  // require=false default: alarms and control both allowed (no HNP suppress).
  SafetyGuardian ungated;
  ExpectTrue(ungated.Init(""), "Init with default gate off");
  InputSnapshot ungated_off;
  ungated_off.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
      0);  // HNP_OFF
  GuardianOutput ungated_output;
  ExpectTrue(ungated.Process(ungated_off, &ungated_output),
             "gate off Process returns true");
  ExpectTrue(ungated_output.reason.find("hnp_not_ready") == std::string::npos,
             "gate off does not use hnp_not_ready");
  ExpectTrue(ungated.has_last_frame() &&
                 !ungated.last_frame()
                      .safety_codriver_model()
                      .hnp_output_suppressed,
             "require=false leaves HNP suppress clear");
  std::remove(conf_path.c_str());
}

void TestConversionCopiesPerTaskDirectionBits() {
  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* model = frame.mutable_safety_codriver_model();
  model->alarms.front_veh_collision_warn.active = true;
  model->alarms.left_warn.active = true;
  model->control_permission.released_level =
      ControlPermissionLevel::ALERT_ONLY;
  safety_guardian_msgs::msg::SafetyGuardian msg;
  ExpectTrue(SafetyGuardianConversion(frame, GuardianOutput{}, &msg),
             "conversion succeeds for per-task direction bits");
  ExpectTrue(msg.alarms().front_veh_collision_warn() &&
                 !msg.alarms().front_warn() && msg.alarms().left_warn() &&
                 !msg.alarms().right_warn() && !msg.alarms().rear_warn(),
             "conversion copies direction bits without synthesizing them");
}

void TestConversionMapsDriftingToRolloverWire() {
  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* model = frame.mutable_safety_codriver_model();
  model->alarms.ego_drifting_warn.active = true;
  model->control_permission.released_level =
      ControlPermissionLevel::ALERT_ONLY;
  safety_guardian_msgs::msg::SafetyGuardian msg;
  ExpectTrue(SafetyGuardianConversion(frame, GuardianOutput{}, &msg),
             "conversion succeeds for drifting remap");
  ExpectTrue(msg.alarms().ego_rollover_warn() &&
                 !msg.alarms().has_ego_drifting_warn() &&
                 !msg.alarms().has_road_slippery_warn(),
             "drifting publishes on ego_rollover_warn; drifting wire unset");

  model->alarms.Clear();
  model->alarms.road_slippery_warn.active = true;
  ExpectTrue(SafetyGuardianConversion(frame, GuardianOutput{}, &msg),
             "conversion succeeds for slippery remap");
  ExpectTrue(msg.alarms().ego_rollover_warn() &&
                 !msg.alarms().has_road_slippery_warn() &&
                 !msg.alarms().has_ego_drifting_warn(),
             "slippery publishes on ego_rollover_warn; slippery wire unset");

  model->alarms.Clear();
  model->alarms.ego_rollover_warn.active = true;
  ExpectTrue(SafetyGuardianConversion(frame, GuardianOutput{}, &msg),
             "conversion succeeds for native rollover");
  ExpectTrue(msg.alarms().ego_rollover_warn() &&
                 !msg.alarms().has_ego_drifting_warn() &&
                 !msg.alarms().has_road_slippery_warn(),
             "native rollover still publishes ego_rollover_warn");
}

void TestConversionUsesOuterProcessTimeForTotalLatency() {
  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  TaskTraceDebug stage;
  stage.name = "ContextBuildTask";
  stage.duration_ms = 4.0;
  TaskTraceDebug child;
  child.name = "ContextBuildTask/WorldModelTask";
  child.duration_ms = 3.0;
  frame.mutable_task_trace_debug()->push_back(stage);
  frame.mutable_task_trace_debug()->push_back(child);
  frame.set_process_time_ms(5.5);

  safety_guardian_msgs::msg::SafetyGuardian msg;
  ExpectTrue(SafetyGuardianConversion(frame, GuardianOutput{}, &msg),
             "conversion succeeds for outer process time");
  const auto& latency = msg.debug().latency_stats();
  ExpectTrue(latency.build_context_time_ms() == 4.0,
             "stage duration still maps to build_context_time_ms");
  ExpectTrue(latency.total_time_ms() == 5.5,
             "total_time_ms uses outer RunOnce time, not stage+child sum");
}

void TestConversionPublishesBrakePrefillWithAlarms() {
  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* model = frame.mutable_safety_codriver_model();
  model->alarms.front_veh_collision_warn.active = true;
  model->control_permission.released_level =
      ControlPermissionLevel::ALERT_ONLY;

  GuardianOutput output;
  output.brake_prefill_required = true;
  safety_guardian_msgs::msg::SafetyGuardian msg;
  ExpectTrue(SafetyGuardianConversion(frame, output, &msg),
             "conversion succeeds for brake prefill");
  ExpectTrue(msg.control().brake_prefill_required(),
             "held alarm publishes brake_prefill_required");

  model->control_permission.configured_level =
      ControlPermissionLevel::MONITOR_ONLY;
  model->control_permission.released_level =
      ControlPermissionLevel::MONITOR_ONLY;
  ExpectTrue(SafetyGuardianConversion(frame, output, &msg),
             "MONITOR_ONLY conversion succeeds for brake prefill");
  ExpectTrue(!msg.control().brake_prefill_required(),
             "MONITOR_ONLY suppresses brake_prefill_required with alarms");

  model->control_permission.configured_level =
      ControlPermissionLevel::LONGITUDINAL_BRAKE;
  model->control_permission.released_level =
      ControlPermissionLevel::LONGITUDINAL_BRAKE;
  model->hnp_output_suppressed = true;
  ExpectTrue(SafetyGuardianConversion(frame, output, &msg),
             "HNP suppressed conversion succeeds for brake prefill");
  ExpectTrue(!msg.control().brake_prefill_required(),
             "HNP suppress clears brake_prefill_required with alarms");
}

void TestMonitorOnlySuppressesPublishedAlarmsAndControl() {
  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* model = frame.mutable_safety_codriver_model();
  model->alarms.front_veh_collision_warn.active = true;
  model->alarms.ego_rollover_warn.active = true;
  model->control_permission.configured_level =
      ControlPermissionLevel::MONITOR_ONLY;
  model->control_permission.released_level =
      ControlPermissionLevel::MONITOR_ONLY;

  GuardianOutput output;
  output.emergency_brake_required = true;
  output.decelerate_isvalid = true;
  output.decelerate = -3.0;
  output.risk_severity = RiskSeverity::CRITICAL;

  safety_guardian_msgs::msg::SafetyGuardian msg;
  ExpectTrue(SafetyGuardianConversion(frame, output, &msg),
             "MONITOR_ONLY conversion succeeds");
  ExpectTrue(!msg.alarms().front_veh_collision_warn() &&
                 !msg.alarms().ego_rollover_warn() &&
                 !msg.alarms().front_warn(),
             "MONITOR_ONLY publishes alarms as false");
  ExpectTrue(!msg.control().emergency_brake_required() &&
                 !msg.control().decelerate_isvalid() &&
                 msg.control().decelerate() == 0.0,
             "MONITOR_ONLY publishes control as inactive");
  ExpectTrue(
      model->alarms.front_veh_collision_warn.active &&
          model->alarms.ego_rollover_warn.active,
      "MONITOR_ONLY keeps computed alarms inside the frame for debug");
}

void TestHnpSuppressesPublishedAlarmsAndControl() {
  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* model = frame.mutable_safety_codriver_model();
  model->alarms.front_veh_collision_warn.active = true;
  model->hnp_output_suppressed = true;
  model->control_permission.configured_level =
      ControlPermissionLevel::LONGITUDINAL_LATERAL;
  model->control_permission.released_level =
      ControlPermissionLevel::LONGITUDINAL_LATERAL;

  GuardianOutput output;
  output.emergency_brake_required = true;
  output.decelerate_isvalid = true;
  output.decelerate = -3.0;

  safety_guardian_msgs::msg::SafetyGuardian msg;
  ExpectTrue(SafetyGuardianConversion(frame, output, &msg),
             "HNP suppressed conversion succeeds");
  ExpectTrue(!msg.alarms().front_veh_collision_warn(),
             "HNP gate publishes alarms as false");
  ExpectTrue(!msg.control().emergency_brake_required() &&
                 !msg.control().decelerate_isvalid(),
             "HNP gate publishes control as inactive");
  ExpectTrue(model->alarms.front_veh_collision_warn.active,
             "HNP gate keeps computed alarms inside the frame");
}

void TestDebugFrameSplitsComputedAndPublishedAlarms() {
  Frame frame;
  frame.Init(1, 100.0, InputSnapshot{});
  auto* model = frame.mutable_safety_codriver_model();
  model->alarms.front_veh_collision_warn.active = true;
  model->control_permission.configured_level =
      ControlPermissionLevel::MONITOR_ONLY;
  model->control_permission.released_level =
      ControlPermissionLevel::MONITOR_ONLY;

  const auto debug = BuildSafetyGuardianDebugFrame(
      1, frame, SafetyGuardianConfig{}, GuardianOutput{});
  ExpectTrue(debug.safety_codriver.alarms.front_veh_collision_warn,
             "JSONL alarms keep the computed channel");
  ExpectTrue(!debug.safety_codriver.published_alarms.front_veh_collision_warn,
             "JSONL published_alarms follow MONITOR_ONLY");
}

void TestTrailerPresentLengthAndAngleFromHmiAndDetection() {
  InputSnapshot input;
  input.chassis.received = true;
  input.chassis.last_receive_time_sec = 10.0;
  input.chassis_snapshot.mutable_vehicle_speed_info()->set_isvalid(true);
  input.localization.received = true;
  input.localization.last_receive_time_sec = 10.0;
  input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  input.localization_snapshot.mutable_linear_velocity()->set_x(5.0);
  input.hmi_vehicle_config.received = true;
  input.hmi_vehicle_config.last_receive_time_sec = 10.0;
  input.hmi_vehicle_config_snapshot.has_message = true;
  input.hmi_vehicle_config_snapshot.timestamp_sec = 9.99;
  input.hmi_vehicle_config_snapshot.has_towing = true;
  input.hmi_vehicle_config_snapshot.towing = 1;
  input.hmi_vehicle_config_snapshot.has_vehicle_length = true;
  input.hmi_vehicle_config_snapshot.vehicle_length_m = 16.5;
  input.trailer_detection.received = true;
  input.trailer_detection.last_receive_time_sec = 10.0;
  input.trailer_detection_snapshot.set_valid(true);
  input.trailer_detection_snapshot.set_theta(0.12);
  input.trailer_detection_snapshot.mutable_header()->set_timestamp_sec(9.95);

  SafetyGuardianConfig config;
  config.ego_geometry.trailer.enabled = true;
  auto injector = MakeInjector(config);
  Frame frame;
  frame.Init(1, 10.0, input);
  GuardianOutput output;
  WorldModelTask world_task(injector);
  ExpectTrue(world_task.Execute(&frame, &output),
             "WorldModelTask trailer present/length Execute");
  ExpectTrue(frame.ego_model().Chassis().trailer_jointed,
             "towing=1 sets present");
  ExpectTrue(frame.ego_model().trailer_present_source == "hmi",
             "present_source is hmi");
  ExpectTrue(frame.ego_model().HasTrailerArticulation() &&
                 std::abs(frame.ego_model().TrailerArticulationRad() - 0.12) <
                     1.0e-6,
             "detection angle accepted");
  ExpectTrue(frame.ego_model().trailer_angle_source == "detection",
             "angle_source is detection");
  ExpectTrue(frame.ego_model().has_trailer_geometry &&
                 frame.ego_model().trailer_geometry.trailer_rear_offset_m >
                     0.5,
             "HMI length maps trailer rear");

  const auto debug =
      BuildSafetyGuardianDebugFrame(1, frame, config, output);
  const auto& probe = debug.trailer_probe;
  ExpectTrue(probe.present && probe.present_source == "hmi",
             "probe present from hmi");
  ExpectTrue(probe.has_hmi_towing && probe.hmi_towing == 1U,
             "probe hmi_towing");
  ExpectTrue(probe.has_hmi_vehicle_length &&
                 std::abs(probe.hmi_vehicle_length_m - 16.5) < 1.0e-9,
             "probe hmi length");
  ExpectTrue(probe.angle_source == "detection", "probe angle_source");
  const std::string json = DebugFrameToJson(debug);
  ExpectTrue(json.find("\"present\":true") != std::string::npos &&
                 json.find("\"present_source\":\"hmi\"") != std::string::npos,
             "JSONL present fields");
  ExpectTrue(json.find("\"chassis_trailer_jointed\"") == std::string::npos &&
                 json.find("\"hmi_weight_kg\"") == std::string::npos &&
                 json.find("\"truck_config_total_length_m\"") ==
                     std::string::npos,
             "JSONL omits removed probe fields");

  // towing=2 clears present.
  input.hmi_vehicle_config_snapshot.towing = 2;
  input.hmi_vehicle_config_snapshot.vehicle_length_m = 7.0;
  Frame no_trailer;
  no_trailer.Init(2, 10.1, input);
  ExpectTrue(world_task.Execute(&no_trailer, &output),
             "WorldModelTask towing=2 Execute");
  ExpectTrue(!no_trailer.ego_model().Chassis().trailer_jointed &&
                 no_trailer.ego_model().trailer_present_source == "hmi",
             "towing=2 clears present");
}

void TestTrailerAngleRejectsJumpToZeroWithSticky() {
  SafetyGuardianConfig config;
  config.ego_geometry.trailer.enabled = true;
  auto injector = MakeInjector(config);
  WorldModelTask world_task(injector);
  GuardianOutput output;

  auto make_input = [](double theta, bool valid) {
    InputSnapshot input;
    input.chassis.received = true;
    input.chassis.last_receive_time_sec = 10.0;
    input.chassis_snapshot.mutable_vehicle_speed_info()->set_isvalid(true);
    input.localization.received = true;
    input.localization.last_receive_time_sec = 10.0;
    input.localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
    input.localization_snapshot.mutable_linear_velocity()->set_x(3.0);
    input.hmi_vehicle_config.received = true;
    input.hmi_vehicle_config.last_receive_time_sec = 10.0;
    input.hmi_vehicle_config_snapshot.has_message = true;
    input.hmi_vehicle_config_snapshot.has_towing = true;
    input.hmi_vehicle_config_snapshot.towing = 1;
    input.hmi_vehicle_config_snapshot.has_vehicle_length = true;
    input.hmi_vehicle_config_snapshot.vehicle_length_m = 13.0;
    input.trailer_detection.received = true;
    input.trailer_detection.last_receive_time_sec = 10.0;
    input.trailer_detection_snapshot.set_valid(valid);
    input.trailer_detection_snapshot.set_theta(theta);
    input.trailer_detection_snapshot.mutable_header()->set_timestamp_sec(10.0);
    return input;
  };

  Frame frame0;
  frame0.Init(1, 10.0, make_input(-0.18, true));  // ~-10 deg
  ExpectTrue(world_task.Execute(&frame0, &output), "frame0 Execute");
  ExpectTrue(frame0.ego_model().trailer_angle_source == "detection",
             "frame0 uses detection");
  const double sticky_art = frame0.ego_model().TrailerArticulationRad();

  Frame frame1;
  frame1.Init(2, 10.1, make_input(0.0, true));  // jump to 0
  ExpectTrue(world_task.Execute(&frame1, &output), "frame1 Execute");
  ExpectTrue(frame1.ego_model().trailer_angle_source == "sticky",
             "jump-to-0 uses sticky");
  ExpectNear(frame1.ego_model().TrailerArticulationRad(), sticky_art, 1.0e-3,
             "sticky holds prior articulation");
}

WorldModelHistoryTrajectory MakeLongEgoHistoryForTrailer() {
  WorldModelHistoryTrajectory history;
  history.valid = true;
  history.id = 0;
  // Need path_length >= 2 * hitch_to_trailer_axle (default 9 → 18m).
  const double step = 2.0;
  const int n = 12;
  double x = 0.0;
  for (int i = 0; i < n; ++i) {
    WorldModelHistoryPoint pt;
    // Ends at the resolver's now (10.0) so the history end is fresh.
    pt.timestamp = 10.0 - 0.2 * (n - 1 - i);
    pt.x = x;
    pt.y = 0.0;
    pt.theta = 0.0;
    pt.s = x;
    pt.v = 5.0;
    history.points.push_back(pt);
    x += step;
  }
  return history;
}

void TestTrailerAngleSourceDetectionSkipsHistory() {
  TrailerCollisionConfig trailer;
  trailer.enabled = true;
  trailer.angle_source = TrailerAngleSourceMode::kDetection;

  InputSnapshot input;
  input.trailer_detection.received = true;
  input.trailer_detection.last_receive_time_sec = 10.0;
  input.trailer_detection_snapshot.set_valid(true);
  input.trailer_detection_snapshot.set_theta(0.20);

  EgoModel ego;
  ego.has_state = true;
  ego.state.valid = true;
  ego.state.loc_heading = 0.0;
  ego.state.world_heading = 0.0;

  TrailerAngleStickyState sticky;
  const TrailerAngleResult angle =
      ResolveTrailerAngle(input, ego, trailer, true, 10.0, 1.0, &sticky);
  ExpectTrue(angle.source == "detection",
             "detection mode uses lidar theta");
  ExpectNear(angle.articulation_rad, 0.20, 1.0e-6,
             "detection mode articulation matches theta");
}

void TestTrailerAngleSourceHistoryIgnoresDetection() {
  TrailerCollisionConfig trailer;
  trailer.enabled = true;
  trailer.angle_source = TrailerAngleSourceMode::kHistory;
  trailer.hitch_to_trailer_axle_m = 9.0;
  trailer.tractor_rear_axle_to_hitch_m = 0.3;

  InputSnapshot input;
  input.trailer_detection.received = true;
  input.trailer_detection.last_receive_time_sec = 10.0;
  input.trailer_detection_snapshot.set_valid(true);
  // Distinct from kinematics decay so a wrong mode would stay latched at 0.25.
  input.trailer_detection_snapshot.set_theta(0.25);

  EgoModel ego;
  ego.has_state = true;
  ego.state.valid = true;
  ego.state.loc_heading = 0.0;
  ego.state.world_heading = 0.0;
  ego.state.speed_mps = 5.0;

  TrailerAngleStickyState sticky;
  // Frame 0 initializes from detection (0.25); subsequent straight motion
  // propagates incrementally and ignores the constant 0.25 detection.
  TrailerAngleResult angle;
  for (int i = 0; i < 6; ++i) {
    const double t = 10.0 + 0.2 * i;
    input.trailer_detection.last_receive_time_sec = t;
    ego.state.world_x = 1.0 * i;
    angle = ResolveTrailerAngle(input, ego, trailer, true, t, 1.0, &sticky);
  }
  ExpectTrue(angle.source == "history",
             "history mode keeps incremental kinematics as primary source");
  ExpectTrue(std::abs(angle.articulation_rad - 0.25) > 1.0e-3,
             "history mode must not stay latched to detection theta");
  ExpectTrue(angle.articulation_rad > 0.0 && angle.articulation_rad < 0.25,
             "initial articulation decays along straight forward motion");
  ExpectTrue(angle.detection_valid,
             "detection still recorded for probe when unused");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

static int RunLegacyMain(int argc, char** argv) {
  if (argc > 1 && std::string(argv[1]) == "--trajectory-sanity-d-only") {
    deepway::safety_guardian::
        TestTrajectorySanityLeadFollowInconsistencyAndSuppress();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--occ-guardrail-hold-only") {
    deepway::safety_guardian::TestWorldModelTaskHoldsOccGuardrailTwoFrames();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--collision-query-only") {
    deepway::safety_guardian::TestGeometryPolygonOverlap();
    deepway::safety_guardian::TestCollisionQueryRefinesFirstFrontContact();
    deepway::safety_guardian::TestCollisionQueryStartTimeClipsWithoutRebasing();
    deepway::safety_guardian::TestCollisionQueryClassifiesLeftContact();
    deepway::safety_guardian::TestCollisionQueryClassifiesFrontLeftBySharedEdges();
    deepway::safety_guardian::TestCollisionQueryClassifiesFrontThenLeftAsFront();
    deepway::safety_guardian::TestCollisionQueryStartOverlapKeepsCurrentRegion();
    deepway::safety_guardian::TestRefineContactRegionSideOvershootIsFront();
    deepway::safety_guardian::TestDiagonalContactRetainsFrontCorner();
    deepway::safety_guardian::TestCollisionQueryLeftSideEntryIsLeft();
    deepway::safety_guardian::TestCollisionQueryBuildsArticulatedTrailerTrajectory();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  deepway::safety_guardian::TestInputConversionsPreserveGuardianFields();
  deepway::safety_guardian::TestControlPermissionStateMachineTransitions();
  deepway::safety_guardian::TestGeometryPolygonOverlap();
  deepway::safety_guardian::TestCollisionQueryRefinesFirstFrontContact();
  deepway::safety_guardian::TestCollisionQueryStartTimeClipsWithoutRebasing();
  deepway::safety_guardian::TestCollisionQueryClassifiesLeftContact();
  deepway::safety_guardian::TestCollisionQueryClassifiesFrontLeftBySharedEdges();
  deepway::safety_guardian::TestCollisionQueryClassifiesFrontThenLeftAsFront();
  deepway::safety_guardian::TestCollisionQueryStartOverlapKeepsCurrentRegion();
  deepway::safety_guardian::TestRefineContactRegionSideOvershootIsFront();
  deepway::safety_guardian::TestDiagonalContactRetainsFrontCorner();
  deepway::safety_guardian::TestCollisionQueryLeftSideEntryIsLeft();
  deepway::safety_guardian::TestCollisionQueryBuildsArticulatedTrailerTrajectory();
  deepway::safety_guardian::TestDefaultTractorGeometryAcrossRiskAndDebug();
  deepway::safety_guardian::TestEgoCapabilityLimitsTask();
  deepway::safety_guardian::TestPrimaryDriverModelTaskRecordsMainFunctionBehavior();
  deepway::safety_guardian::TestPlanningRiskTaskUsesPrimaryDriverModel();
  deepway::safety_guardian::TestTrajectorySanityInputSkipsOutsideHnpControl();
  deepway::safety_guardian::TestTrajectorySanityInputConsecutiveFramesAndGrace();
  deepway::safety_guardian::TestTrajectorySanityLeadFollowInconsistencyAndSuppress();
  deepway::safety_guardian::TestEgoPredictedTrajectoryAppliesPathTrackingOffset();
  deepway::safety_guardian::TestEgoPredictedTrajectoryUsesFollowedEscapePath();
  deepway::safety_guardian::
      TestPlanningPathHasImminentCollisionAlongUnadjustedPath();
  deepway::safety_guardian::TestPlanningPathSkipsOccWhenCollisionDisabled();
  deepway::safety_guardian::
      TestPlanningPathHasImminentCollisionDetectsDynamicObstacle();
  deepway::safety_guardian::
      TestPlanningPathClearUsesConfigurableTtcAndBuffers();
  deepway::safety_guardian::TestRiskCollisionBufferBySpeed();
  deepway::safety_guardian::TestPlanningClearBufferAddLookup();
  deepway::safety_guardian::
      TestPlanningOccupancyUsesTimedTrajectoryNotEgoSpeed();
  deepway::safety_guardian::
      TestPrimaryDriverModelTaskBuildsPlanningOccupancyFromTimedTrajectory();
  deepway::safety_guardian::
      TestIsSearchFsmActiveUsesPlanningPathWhileFollowing();
  deepway::safety_guardian::TestPredictionObstacleProcessTaskClassifiesObstacles();
  deepway::safety_guardian::TestWorldModelAndPrimaryDriverCarryTrailerStateAndAngle();
  deepway::safety_guardian::TestEgoPredictedTrajectorySampling();
  deepway::safety_guardian::TestStaticRearObstacleEvaluatedWithoutTrailer();
  deepway::safety_guardian::TestPredictionCollisionMergesEarlierYawRateTrajectory();
  deepway::safety_guardian::TestPredictionObstacleCollisionDisabledDoesNotEmit();
  deepway::safety_guardian::TestStaticFarLateralObstacleRejectedByHorizonBounds();
  deepway::safety_guardian::
      TestEgoPredictedTrajectoryUsesPathGeometryAndEgoMotion();
  deepway::safety_guardian::
      TestEgoPredictedTrajectoryExtendsPlanningCurvature();
  deepway::safety_guardian::
      TestEgoLongitudinalMotionEstimatorFilteringAndReset();
  deepway::safety_guardian::TestEgoPredictedTrajectoryAccelerationAndStopHold();
  deepway::safety_guardian::TestEgoPredictedTrajectoryAccelerationDeadband();
  deepway::safety_guardian::TestWorldModelTaskRecordsEgoAndLeadHistoryPaths();
  deepway::safety_guardian::TestWorldModelTaskMergesOccObstacleVelocity();
  deepway::safety_guardian::TestWorldModelTaskConsumesPredictionOccFusionStates();
  deepway::safety_guardian::TestWorldModelTaskHoldsOccGuardrailTwoFrames();
  deepway::safety_guardian::TestWorldModelTaskPreservesPredictionObstacleTrackingCount();
  deepway::safety_guardian::TestWorldModelTaskMixesVirtualIntoProcessTasks();
  deepway::safety_guardian::TestPredictionFutureBodyOverlapIsImminent();
  deepway::safety_guardian::TestPredictionFutureBufferOverlapIsImminent();
  deepway::safety_guardian::TestPredictionFutureFootprintUsesRearOffset();
  deepway::safety_guardian::TestPredictionFutureTrajectoryCollisionCritical();
  deepway::safety_guardian::TestPredictionFutureNearNoOverlapIsNotCritical();
  deepway::safety_guardian::TestPredictionRecordsAllOverlappingObstacles();
  deepway::safety_guardian::TestPredictionBodyOverlapSeverityByTtc();
  deepway::safety_guardian::
      TestPredictionBodyOverlapAfterWarningTtcDoesNotWriteLedger();
  deepway::safety_guardian::TestPredictionSelectionPrefersTargetLeadWhenEquivalent();
  deepway::safety_guardian::
      TestPredictionForwardCollisionWritesLedgerOnFirstFrame();
  deepway::safety_guardian::
      TestPredictionForwardVruCollisionWritesFrontVruLedger();
  deepway::safety_guardian::TestCollisionEventTrackHoldAccumulatesDurationAndResetsOnMiss();
  deepway::safety_guardian::TestCollisionRiskTaskAggregatesOccDetection();
  deepway::safety_guardian::TestOccCriticalDistanceThreshold();
  deepway::safety_guardian::TestOccImminentDistanceThreshold();
  deepway::safety_guardian::TestOccWarningDistanceThreshold();
  deepway::safety_guardian::TestOccCollisionEmitsCollisionEvent();
  deepway::safety_guardian::TestOccCollisionDisabledDoesNotEmit();
  deepway::safety_guardian::TestOccHorizonClipsBeyondTwoPointFiveSeconds();
  deepway::safety_guardian::
      TestOccBodyOverlapAfterWarningTtcDoesNotEmitEvent();
  deepway::safety_guardian::TestOccCollisionUsesLeftContactForRiskAndDebug();
  deepway::safety_guardian::TestPredictionTrailerSideCollisionUsesBodyAndAngle();
  deepway::safety_guardian::TestOccTrailerSideCollisionRequiresJointedTrailer();
  deepway::safety_guardian::TestOccBufferOverlapIsImminentNotCritical();
  deepway::safety_guardian::TestDynamicOccMovingAwayDoesNotUseStaticFutureOverlap();
  deepway::safety_guardian::TestDynamicOccSynchronizedCollision();
  deepway::safety_guardian::TestOccCollisionUsesClassifiedOccPolygonsWhenAvailable();
  deepway::safety_guardian::TestOccCollisionSkipsGuardrailPolygons();
  deepway::safety_guardian::TestOccWarningLatchWritesLedgerAndFrontLight();
  deepway::safety_guardian::TestOccWarningLatchLightsLeft();
  deepway::safety_guardian::TestOccWarningLatchCornerLightsFrontOnly();
  deepway::safety_guardian::TestOccWarningLatchNeedsConsecutiveFrames();
  deepway::safety_guardian::TestOccWarningLatchIgnoresLowEgoSpeed();
  deepway::safety_guardian::TestLeadVehicleArticulatedDebugGeometry();
  deepway::safety_guardian::TestRequireHnpReadyGateSkipsWhenNotReady();
  deepway::safety_guardian::TestConversionCopiesPerTaskDirectionBits();
  deepway::safety_guardian::TestConversionMapsDriftingToRolloverWire();
  deepway::safety_guardian::TestConversionUsesOuterProcessTimeForTotalLatency();
  deepway::safety_guardian::TestConversionPublishesBrakePrefillWithAlarms();
  deepway::safety_guardian::TestMonitorOnlySuppressesPublishedAlarmsAndControl();
  deepway::safety_guardian::TestHnpSuppressesPublishedAlarmsAndControl();
  deepway::safety_guardian::TestDebugFrameSplitsComputedAndPublishedAlarms();
  deepway::safety_guardian::TestTrailerPresentLengthAndAngleFromHmiAndDetection();
  deepway::safety_guardian::TestTrailerAngleRejectsJumpToZeroWithSticky();
  deepway::safety_guardian::TestTrailerAngleSourceDetectionSkipsHistory();
  deepway::safety_guardian::TestTrailerAngleSourceHistoryIgnoresDetection();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " safety_guardian tests failed." << std::endl;
    return 1;
  }
  std::cout << "safety_guardian tests passed." << std::endl;
  return 0;
}

TEST(safety_guardian_unit_test, Default) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char* args[] = {arg0, nullptr};
  EXPECT_EQ(RunLegacyMain(1, args), 0);
}

TEST(safety_guardian_unit_test, ModeTrajectorySanityDOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--trajectory-sanity-d-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(safety_guardian_unit_test, ModeOccGuardrailHoldOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--occ-guardrail-hold-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(safety_guardian_unit_test, ModeCollisionQueryOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--collision-query-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

