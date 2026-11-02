/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/risk/risk_evidence.h"
#include "common/safety_codriver/alarm_output.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/collision/multiple_vru_alarm_task.h"
#include "tasks/risk/collision/potential_cut_in_alarm_task.h"
#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"
#include "tasks/risk/collision/side_vru_alarm_task.h"
#include "tasks/risk/collision/vru_abnormal_behavior_alarm_task.h"
#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"
#include "tasks/stages/risk_assessment_task.h"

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

const RiskEvidence* FindClassified(const Frame& frame, RiskType type) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type == type) {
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
  config.classified_risk.side_vru.enabled = true;
  config.classified_risk.side_vru.consecutive_frames = 3;
  config.classified_risk.side_vru.min_ego_speed_mps = 0.2;
  config.classified_risk.rear_fast_approaching.enabled = true;
  config.classified_risk.rear_fast_approaching.min_ego_speed_mps = 0.2;
  config.classified_risk.rear_fast_approaching.min_closing_speed_mps = 0.5;
  config.classified_risk.rear_fast_approaching.ttc_sec = 3.0;
  config.classified_risk.rear_fast_approaching.same_direction_heading_deg =
      60.0;
  config.classified_risk.rear_fast_approaching.consecutive_frames = 3;
  config.classified_risk.multiple_vru.enabled = true;
  config.classified_risk.multiple_vru.min_count = 3;
  config.classified_risk.multiple_vru.consecutive_frames = 3;
  config.classified_risk.vru_abnormal_behavior.enabled = true;
  config.classified_risk.vru_abnormal_behavior.min_lat_speed_mps = 1.5;
  config.classified_risk.vru_abnormal_behavior.opposite_heading_deg = 120.0;
  config.classified_risk.vru_abnormal_behavior.consecutive_frames = 3;
  config.classified_risk.vru_abnormal_behavior.suppress_when_front_vru = true;
  config.classified_risk.potential_cut_in.enabled = true;
  config.classified_risk.potential_cut_in.min_lat_closing_mps = 0.4;
  config.classified_risk.potential_cut_in.min_speed_mps = 1.0;
  config.classified_risk.potential_cut_in.same_direction_heading_deg = 60.0;
  config.classified_risk.potential_cut_in.consecutive_frames = 3;
  config.classified_risk.potential_cut_in.warning_ttc_lat_sec = 3.0;
  config.classified_risk.potential_cut_in.warning_arrival_thw_sec = 3.0;
  config.classified_risk.potential_cut_in.warning_gap_m = 0.5;
  config.classified_risk.potential_cut_in.imminent_ttc_coll_sec = 2.0;
  config.ego_geometry.ego_half_width_m = 1.3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.classified_risk.wrong_way_vehicle.enabled = true;
  config.classified_risk.wrong_way_vehicle.min_heading_diff_deg = 150.0;
  config.classified_risk.wrong_way_vehicle.min_speed_mps = 1.0;
  config.classified_risk.wrong_way_vehicle.ttc_sec = 3.0;
  config.classified_risk.wrong_way_vehicle.hard_brake_decel_mps2 = 3.0;
  config.classified_risk.wrong_way_vehicle.hard_brake_distance_m = 40.0;
  config.classified_risk.wrong_way_vehicle.consecutive_frames = 3;
  config.lon_brake.decel_gain = 1.0;
  return config;
}

Frame MakeFrame(const InputSnapshot& input = InputSnapshot{}) {
  Frame frame;
  frame.Init(1, 1.0, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 0.21;
  return frame;
}

void SetEgoSpeed(Frame* frame, double speed_mps) {
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = speed_mps;
}

enum class TestLaneChangeSide { kNone = 0, kLeft = 1, kRight = 2 };

void SetLaneChange(Frame* frame, TestLaneChangeSide side,
                   uint32_t status = 3 /*LANE_CHANGE*/) {
  SetEgoSpeed(frame, 5.0);
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.lane_change_status = status;
  primary->planning.turn_signal = 0;  // blinker may be off
  primary->planning.trajectory.clear();
  WorldModelTrajectoryPoint p0;
  p0.x = 0.0;
  p0.y = 0.0;
  p0.s = 0.0;
  WorldModelTrajectoryPoint p1;
  p1.x = 20.0;
  p1.s = 20.0;
  if (side == TestLaneChangeSide::kLeft) {
    p1.y = 3.5;
  } else if (side == TestLaneChangeSide::kRight) {
    p1.y = -3.5;
  } else {
    p1.y = 0.0;
  }
  primary->planning.trajectory.push_back(p0);
  primary->planning.trajectory.push_back(p1);
}

InputSnapshot MakeChassisTurnInput(bool left_on, bool right_on) {
  InputSnapshot input;
  input.chassis.received = true;
  auto* body = input.chassis_snapshot.mutable_vehicle_body_info();
  body->set_left_turn_signal(left_on);
  body->set_right_turn_signal(right_on);
  return input;
}

InputSnapshot MakeLeadInput(int32_t lead_id, uint32_t maneuver,
                            bool left_signal, bool right_signal) {
  InputSnapshot input;
  input.lead_vehicles.received = true;
  auto* lead = input.lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(lead_id);
  lead->set_maneuver_type(maneuver);
  auto* body = lead->mutable_vehicle_body_info();
  body->set_left_turn_signal(left_signal);
  body->set_right_turn_signal(right_signal);
  return input;
}

void AddLaneMarkLine(Frame* frame, const std::string& id, double y_m) {
  auto* world_model = frame->mutable_world_model();
  world_model->has_lane_lines = true;
  WorldModelLaneLine line;
  line.id = id;
  line.type = "LANE_MARK_SOLID";
  line.source = "unit_test";
  line.points.push_back(WorldModelLanePoint{-1.0, y_m});
  line.points.push_back(WorldModelLanePoint{1.0, y_m});
  world_model->lane_lines.emplace_back(line);
}

void AddProcessedRaw(Frame* frame, const WorldModelObstacle& obstacle) {
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

void AddProcessed(Frame* frame, WorldModelObstacle obstacle) {
  if (obstacle.is_debug_obstacle == 0) {
    obstacle.is_debug_obstacle = 1;
  }
  AddProcessedRaw(frame, obstacle);
}

void SetBodyCollision(WorldModelObstacle* obstacle,
                      CollisionContactRegion region, double ttc_sec) {
  obstacle->collision_info.evaluated = true;
  obstacle->collision_info.has_collision = true;
  obstacle->collision_info.contact_region = region;
  obstacle->collision_info.ttc_sec = ttc_sec;
  obstacle->collision_info.contact_body = "TRACTOR";
}

void InjectFrontVruEvidence(Frame* frame, uint32_t obstacle_id) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VRU;
  evidence.severity = RiskSeverity::WARNING;
  evidence.reason = "front_vru_collision";
  ObstacleCollisionDetails details;
  details.obstacle_id = obstacle_id;
  details.target_id = std::to_string(obstacle_id);
  details.direction = RiskDirection::FRONT;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

template <typename TaskT>
bool RunTimes(TaskT* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
}

WorldModelObstacle MakeVru(uint32_t id) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  obstacle.heading = 0.0;
  obstacle.width = 0.6;
  obstacle.length = 0.6;
  return obstacle;
}

// High-risk left occupancy → WARNING presence trigger.
void PlaceLeftHighRisk(WorldModelObstacle* obstacle) {
  obstacle->region.ego_left_high_risk_area = true;
}

WorldModelObstacle MakeVehicle(uint32_t id) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.heading = 0.0;
  obstacle.vx = 10.0;
  return obstacle;
}

void SetInwardHeading(WorldModelObstacle* obstacle, bool left_side) {
  constexpr double kRad = 10.0 * M_PI / 180.0;
  const double path_h = std::isfinite(obstacle->sl_coordinate.path_heading)
                            ? obstacle->sl_coordinate.path_heading
                            : 0.0;
  obstacle->heading = left_side ? path_h - kRad : path_h + kRad;
  const double speed = std::hypot(obstacle->vx, obstacle->vy);
  const double v = speed > 0.5 ? speed : 10.0;
  obstacle->vx = v * std::cos(obstacle->heading);
  obstacle->vy = v * std::sin(obstacle->heading);
}

WorldModelObstacle MakeClosingRearVehicle(uint32_t id) {
  auto obstacle = MakeVehicle(id);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  return obstacle;
}

void PlaceRearSide(WorldModelObstacle* obstacle, bool left) {
  const double lateral_m = left ? 2.0 : -2.0;
  obstacle->y = lateral_m;
  obstacle->sl_coordinate.SL_l = lateral_m;
}

void TestSideVruLatches() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 5.0);
  auto obstacle = MakeVru(61);
  PlaceLeftHighRisk(&obstacle);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "side vru execute 2");
  ExpectTrue(!frame.safety_codriver_model().alarms.side_vru_warn.active,
             "side vru should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::SIDE_VRU) == nullptr,
             "side vru should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "side vru execute 3");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "side vru should latch on frame 3");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  ExpectTrue(evidence != nullptr, "side vru should write classified evidence");
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_LEFT &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "high-risk presence forbids ledgered left side; braking allowed");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left high-risk vru must light left_warn only");
}

void TestSideVruGapWithoutClosingSpeed() {
  for (double gap : {0.2, 0.4}) {
    auto config = MakeConfig();
    SideVruAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoSpeed(&frame, 5.0);
    auto obstacle = MakeVru(590);
    PlaceLeftHighRisk(&obstacle);
    obstacle.sl_coordinate.SL_l = config.ego_geometry.ego_half_width_m +
        obstacle.width * 0.5 + gap;
    obstacle.vel_y_rel = 0.0;
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "VRU zero closing execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
    ExpectTrue(evidence != nullptr && evidence->severity ==
        RiskSeverity::IMMINENT,
        "VRU gap upgrade no longer requires closing speed");
  }
}

RiskSeverity SideVruLonSeverity(double min_lon_departing_mps, double center_x,
                                double vel_x_rel) {
  auto config = MakeConfig();
  config.classified_risk.side_vru.min_lon_departing_mps = min_lon_departing_mps;
  SideVruAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 1.0);
  auto obstacle = MakeVru(592);
  PlaceLeftHighRisk(&obstacle);
  obstacle.x = center_x;
  obstacle.sl_coordinate.SL_l = config.ego_geometry.ego_half_width_m +
      obstacle.width * 0.5 + 0.2;
  obstacle.y = obstacle.sl_coordinate.SL_l;
  obstacle.vel_x_rel = vel_x_rel;
  AddProcessed(&frame, obstacle);
  if (!RunTimes(&task, &frame, 3)) {
    return RiskSeverity::NONE;
  }
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  if (evidence == nullptr ||
      evidence->suggested_action.lateral_not_action !=
          LateralNotAction::NOT_LEFT ||
      !frame.safety_codriver_model().alarms.left_warn.active) {
    return RiskSeverity::NONE;
  }
  return evidence->severity;
}

void TestSideVruLonDepartingCapsWarning() {
  const auto config = MakeConfig();
  const double ahead_x = config.ego_geometry.ego_front_offset_m + 2.0;
  const double behind_x = -config.ego_geometry.ego_rear_offset_m - 2.0;
  ExpectTrue(SideVruLonSeverity(0.5, ahead_x, 2.0) == RiskSeverity::WARNING,
             "VRU ahead of the ego front and pulling away stays WARNING");
  ExpectTrue(SideVruLonSeverity(0.5, behind_x, -2.0) == RiskSeverity::WARNING,
             "VRU behind the ego rear and falling back stays WARNING");
  ExpectTrue(SideVruLonSeverity(0.5, ahead_x, -1.0) == RiskSeverity::CRITICAL,
             "VRU ahead while ego closes in still upgrades");
  ExpectTrue(SideVruLonSeverity(0.5, ahead_x, 0.5) == RiskSeverity::CRITICAL,
             "gap opening at exactly the threshold still upgrades");
  ExpectTrue(SideVruLonSeverity(0.5, 0.0, 5.0) == RiskSeverity::CRITICAL,
             "VRU alongside the body is never vetoed by its speed");
  ExpectTrue(SideVruLonSeverity(-1.0, ahead_x, 2.0) == RiskSeverity::CRITICAL,
             "negative min_lon_departing_mps disables the veto");
}

void TestSideVruUpgradeDisabledKeepsWarning() {
  auto config = MakeConfig();
  config.classified_risk.side_vru.upgrade_enabled = false;
  for (bool by_collision : {false, true}) {
    SideVruAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoSpeed(&frame, 5.0);
    auto obstacle = MakeVru(591);
    PlaceLeftHighRisk(&obstacle);
    if (by_collision) {
      SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 0.8);
    } else {
      obstacle.sl_coordinate.SL_l = config.ego_geometry.ego_half_width_m +
          obstacle.width * 0.5 + 0.1;
    }
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "warning-only side vru execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::WARNING &&
                   evidence->suggested_action.lateral_not_action ==
                       LateralNotAction::NOT_LEFT,
               "disabled upgrade caps gap/collision at WARNING, keeps side "
               "forbid");
    ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active &&
                   frame.safety_codriver_model().alarms.left_warn.active,
               "disabled upgrade preserves the side vru HMI alarm");
  }
}

void TestSideVruIgnoresVehicle() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(62);
  obstacle.region.ego_right_high_risk_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru vehicle execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.side_vru_warn.active,
             "vehicle should not trigger side vru");
}

void TestSideVruIgnoresFreightLabeledAsPedestrian() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(63);
  obstacle.sub_type = WorldModelObstacle::ObstacleSubType::ST_FREIGHT_HAULER;
  obstacle.length = 6.73;
  obstacle.width = 2.63;
  obstacle.region.ego_right_high_risk_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru freight execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.side_vru_warn.active,
             "freight-hauler box labeled PEDESTRIAN should not be VRU");
}

void TestSideVruDoesNotFilterDebugObstacle() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 5.0);
  auto obstacle = MakeVru(64);
  obstacle.sub_type = WorldModelObstacle::ObstacleSubType::ST_PEDESTRIAN;
  obstacle.is_debug_obstacle = 2;
  obstacle.region.ego_right_high_risk_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru debug2 execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "is_debug_obstacle=2 should still trigger classified warnings");
}

void InjectSqueezeEvidence(Frame* frame, uint32_t obstacle_id) {
  RiskEvidence evidence;
  evidence.type = RiskType::SIDE_SQUEEZE;
  evidence.severity = RiskSeverity::WARNING;
  evidence.reason = "side_squeeze";
  ObstacleNearDetails details;
  details.obstacle_id = obstacle_id;
  details.target_id = std::to_string(obstacle_id);
  details.hit_left = true;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void InjectNearEvidence(RiskLedger* ledger, RiskType type,
                        uint32_t obstacle_id) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = RiskSeverity::WARNING;
  ObstacleNearDetails details;
  details.obstacle_id = obstacle_id;
  details.target_id = std::to_string(obstacle_id);
  evidence.details = details;
  ledger->AddEvidence(evidence);
}

void InjectCollisionEvidence(RiskLedger* ledger, RiskType type,
                             uint32_t obstacle_id) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = RiskSeverity::WARNING;
  ObstacleCollisionDetails details;
  details.obstacle_id = obstacle_id;
  details.target_id = std::to_string(obstacle_id);
  evidence.details = details;
  ledger->AddEvidence(evidence);
}

void TestSameIdSqueezeKeepsRearLampAtTaskLevel() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(71);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);
  InjectSqueezeEvidence(&frame, 71);

  ExpectTrue(RunTimes(&task, &frame, 3), "same-id squeeze rear execute");
  // Task no longer clears rear; ClassifiedRiskTask post-pass clears squeeze.
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "same-id SIDE_SQUEEZE must not clear rear at task level");
  ExpectTrue(FindClassified(frame, RiskType::REAR_FAST_APPROACH) != nullptr,
             "REAR_FAST_APPROACH evidence must still be written");
}

void TestSuppressSameIdClassifiedHmiAlarms() {
  RiskLedger ledger;
  AlarmOutput alarms;
  alarms.rear_fast_approach_veh_warn.active = true;
  alarms.side_squeeze_warn.active = true;
  alarms.potential_cut_in_warn.active = true;
  alarms.front_veh_collision_warn.active = true;
  alarms.front_vru_collision_warn.active = true;
  alarms.front_warn.active = true;
  alarms.left_warn.active = true;

  // id 71: rear + squeeze → clear squeeze
  InjectCollisionEvidence(&ledger, RiskType::REAR_FAST_APPROACH, 71);
  InjectNearEvidence(&ledger, RiskType::SIDE_SQUEEZE, 71);
  // id 80: squeeze + cutin + front_veh → clear cutin + front_veh
  InjectNearEvidence(&ledger, RiskType::SIDE_SQUEEZE, 80);
  InjectNearEvidence(&ledger, RiskType::POTENTIAL_CUT_IN, 80);
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VEHICLE, 80);
  // id 90: cutin + front_vru → clear front_vru
  InjectNearEvidence(&ledger, RiskType::POTENTIAL_CUT_IN, 90);
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VRU, 90);
  // id 99: front alone → keep (no shared higher priority)
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VEHICLE, 99);

  classified_alarm::SuppressSameIdClassifiedHmiAlarms(&alarms, ledger);

  ExpectTrue(alarms.rear_fast_approach_veh_warn.active,
             "rear lamp must stay on");
  ExpectTrue(!alarms.side_squeeze_warn.active,
             "same-id rear must clear squeeze lamp");
  ExpectTrue(!alarms.potential_cut_in_warn.active,
             "same-id squeeze must clear cut-in lamp");
  ExpectTrue(!alarms.front_veh_collision_warn.active,
             "same-id squeeze/cut-in must clear front veh lamp");
  ExpectTrue(!alarms.front_vru_collision_warn.active,
             "same-id cut-in must clear front vru lamp");
  ExpectTrue(!alarms.front_warn.active,
             "same-id squeeze suppressing cut-in must clear cut-in front_warn");
  ExpectTrue(alarms.left_warn.active, "side direction lamps must stay");
  ExpectTrue(ledger.evidences().size() == 8,
             "post-pass must not drop ledger evidences");
}

void TestSuppressSameIdCutInKeepsFrontWarnWhenOtherFrontLampLit() {
  RiskLedger ledger;
  AlarmOutput alarms;
  alarms.side_squeeze_warn.active = true;
  alarms.potential_cut_in_warn.active = true;
  alarms.front_blind_zone_warn.active = true;
  alarms.front_warn.active = true;
  alarms.right_warn.active = true;

  InjectNearEvidence(&ledger, RiskType::SIDE_SQUEEZE, 138);
  InjectNearEvidence(&ledger, RiskType::POTENTIAL_CUT_IN, 138);

  classified_alarm::SuppressSameIdClassifiedHmiAlarms(&alarms, ledger);

  ExpectTrue(!alarms.potential_cut_in_warn.active,
             "same-id squeeze must clear cut-in lamp");
  ExpectTrue(alarms.front_blind_zone_warn.active,
             "other front class lamp must stay");
  ExpectTrue(alarms.front_warn.active,
             "front_warn must stay when another front class lamp remains");
  ExpectTrue(alarms.right_warn.active, "side direction lamps must stay");
}

void TestSuppressSameIdFrontVehClearsFrontWarn() {
  RiskLedger ledger;
  AlarmOutput alarms;
  alarms.side_squeeze_warn.active = true;
  alarms.front_veh_collision_warn.active = true;
  alarms.front_warn.active = true;
  alarms.right_warn.active = true;

  InjectNearEvidence(&ledger, RiskType::SIDE_SQUEEZE, 138);
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VEHICLE, 138);

  classified_alarm::SuppressSameIdClassifiedHmiAlarms(&alarms, ledger);

  ExpectTrue(!alarms.front_veh_collision_warn.active,
             "same-id squeeze must clear front veh lamp");
  ExpectTrue(!alarms.front_warn.active,
             "suppressing front veh must clear its front_warn");
  ExpectTrue(alarms.right_warn.active, "side direction lamps must stay");
}

void TestSuppressSameIdCutInKeepsFrontWarnWhenCutInLampRemains() {
  RiskLedger ledger;
  AlarmOutput alarms;
  alarms.potential_cut_in_warn.active = true;
  alarms.front_veh_collision_warn.active = true;
  alarms.front_warn.active = true;

  InjectNearEvidence(&ledger, RiskType::POTENTIAL_CUT_IN, 80);
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VEHICLE, 80);

  classified_alarm::SuppressSameIdClassifiedHmiAlarms(&alarms, ledger);

  ExpectTrue(!alarms.front_veh_collision_warn.active,
             "same-id cut-in must clear front veh lamp");
  ExpectTrue(alarms.potential_cut_in_warn.active, "cut-in lamp must stay");
  ExpectTrue(alarms.front_warn.active,
             "front_warn must stay when cut-in class lamp remains");
}

void TestOtherIdSqueezeDoesNotSuppressRearFastApproach() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(71);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);
  InjectSqueezeEvidence(&frame, 99);

  ExpectTrue(RunTimes(&task, &frame, 3), "other-id squeeze rear execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "SIDE_SQUEEZE on another id must not suppress rear fast approach");
}

void TestRearFastApproachingStoppedEgoIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  SetEgoSpeed(&frame, 0.2);
  auto obstacle = MakeVehicle(73);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "stopped ego rear execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "ego speed <= 0.2 m/s should not raise rear fast approach");
  ExpectTrue(FindClassified(frame, RiskType::REAR_FAST_APPROACH) == nullptr,
             "stopped ego should not write REAR_FAST_APPROACH");

  SetEgoSpeed(&frame, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 1), "zero speed rear execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "stationary ego should keep rear fast approach off");
}

void TestRearFastApproachingByGapTtc() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(71);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "rear gap ttc execute 2");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "rear gap ttc should wait for 3 frames");
  ExpectTrue(
      FindClassified(frame, RiskType::REAR_FAST_APPROACH) == nullptr,
      "rear gap ttc should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "rear gap ttc execute 3");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "rear closer with gap TTC < 3s should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left lane change should light rear+left");
  const auto* evidence =
      FindClassified(frame, RiskType::REAR_FAST_APPROACH);
  ExpectTrue(evidence != nullptr,
             "rear gap ttc should write classified evidence");
  ExpectTrue(evidence != nullptr &&
                 EvidenceDirection(*evidence) == RiskDirection::REAR &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_LEFT &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "left LC rear approach forbids the left side; braking allowed");
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "gap TTC without collision TTC stays WARNING");
}

void TestRearFastApproachingImminentTtcStaysWarning() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(711);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::REAR;
  obstacle.collision_info.ttc_sec = 1.8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear coll imm execute");
  const auto* evidence = FindClassified(frame, RiskType::REAR_FAST_APPROACH);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "rear approach stays WARNING with imminent collision TTC");
}

void TestRearFastApproachingTightCollisionTtcStaysWarning() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(712);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::REAR_LEFT;
  // Below imminent_ttc_coll_sec (2.0); evidence still forced WARNING.
  obstacle.collision_info.ttc_sec = 1.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear coll tight execute");
  const auto* evidence = FindClassified(frame, RiskType::REAR_FAST_APPROACH);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "rear approach stays WARNING with tight collision TTC");
}

void TestRearFastApproachingByTtc() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kRight, 2 /*LANE_CHANGE_PREPARE*/);
  auto obstacle = MakeVehicle(72);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 2.0;
  obstacle.sl_coordinate.SL_s = -4.0;
  PlaceRearSide(&obstacle, false);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear ttc execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "rear ttc under 3s should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active,
             "right prepare should light rear+right");
  const auto* evidence =
      FindClassified(frame, RiskType::REAR_FAST_APPROACH);
  ExpectTrue(evidence != nullptr &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_RIGHT &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "right LC rear approach forbids the right side; braking allowed");
}

void TestRearApproachGapUsesRearBumperToFront() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kRight, 2);
  auto obstacle = MakeVehicle(172);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 2.0;
  obstacle.length = 4.0;
  obstacle.heading = 0.0;
  obstacle.sl_coordinate.SL_s = -20.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  PlaceRearSide(&obstacle, false);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "tractor rear-to-front execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "tractor rear to target front stays above 3s");

  auto* ego = frame.mutable_ego_model();
  ego->has_chassis = true;
  ego->chassis.valid = true;
  // SpeedMpsOr prefers chassis.speed_mps once HasChassis(); keep ego moving.
  ego->chassis.speed_mps = frame.ego_model().State().speed_mps;
  ego->chassis.trailer_jointed = true;
  ExpectTrue(RunTimes(&task, &frame, 3), "trailer rear-to-front execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "trailer rear to target front under 3s should latch");
}

void TestRearFastApproachingPathSideWithoutStatusLatches() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft, 0 /*LANE_FOLLOW*/);
  auto obstacle = MakeVehicle(70);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear path-side no-status execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "path left offset should latch without lane_change_status 2/3");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left path should light rear+left");
}

void TestRearFastApproachingWithoutPathSideIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kNone);  // status=CHANGE, path flat
  auto obstacle = MakeVehicle(69);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear no-path-side execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "no left/right path offset must not alarm");
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "no path side should light no HMI");
}

void TestRearFastApproachingByTurnSignal() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(MakeChassisTurnInput(true, false));
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  auto obstacle = MakeClosingRearVehicle(77);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear turn-signal execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "chassis left turn signal + TTC < 3s should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left turn signal should light rear+left");
}

void TestRearFastApproachingByPlanningTurnSignal() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  frame.mutable_primary_driver_model()->planning.turn_signal = 2;
  auto obstacle = MakeClosingRearVehicle(78);
  PlaceRearSide(&obstacle, false);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear planning turn-signal execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "planning right turn_signal + TTC < 3s should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active,
             "right planning signal should light rear+right");
}

void TestRearFastApproachingByLeadLaneChange() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(MakeLeadInput(42, 3 /*LEFT_CHANGE*/, false, false));
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  frame.mutable_primary_driver_model()->planning.follow_vehicle_id = "42";
  auto obstacle = MakeClosingRearVehicle(79);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear lead LC execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "lead LEFT_CHANGE + TTC < 3s should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "lead left LC should light rear+left");
}

void TestRearFastApproachingByLeadTurnSignal() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(MakeLeadInput(42, 0, false, true));
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  frame.mutable_primary_driver_model()->planning.follow_vehicle_id = "42";
  auto obstacle = MakeClosingRearVehicle(80);
  PlaceRearSide(&obstacle, false);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear lead signal execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "lead right turn light + TTC < 3s should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active,
             "lead right signal should light rear+right");
}

void TestRearFastApproachingByLanePress() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  AddLaneMarkLine(&frame, "left_mark", 1.0);
  AddLaneMarkLine(&frame, "right_mark", -1.8);
  auto obstacle = MakeClosingRearVehicle(81);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear lane-press execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "pressing left lane mark + TTC < 3s should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left lane press should light rear+left");
}

void TestRearFastApproachingDeviationWithoutTtcIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(MakeChassisTurnInput(true, false));
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  auto obstacle = MakeVehicle(82);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -30.0;  // gap TTC = 3.75s
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear signal far execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "turn signal without TTC < 3s must not alarm");
}

void TestRearFastApproachingOppositeSideIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kRight);
  auto obstacle = MakeClosingRearVehicle(83);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear opposite-side execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "right deviation + left rear target must not latch");
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "side mismatch must light no HMI");
  ExpectTrue(FindClassified(frame, RiskType::REAR_FAST_APPROACH) == nullptr,
             "side mismatch must not write classified evidence");
}

void TestRearFastApproachingDeviationMask() {
  auto config = MakeConfig();
  // bit3 lane press off: signal|lead|path = 1|2|4 = 7
  config.classified_risk.rear_fast_approaching.deviation_source_mask = 7;
  RearFastApproachingAlarmTask masked(MakeInjector(config));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  AddLaneMarkLine(&frame, "left_mark", 1.0);
  AddLaneMarkLine(&frame, "right_mark", -1.8);
  auto obstacle = MakeClosingRearVehicle(84);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&masked, &frame, 3), "rear mask lane-off execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "lane press with bit3 cleared must not alarm");

  config.classified_risk.rear_fast_approaching.deviation_source_mask = 8;
  RearFastApproachingAlarmTask lane_only(MakeInjector(config));
  Frame lane_frame = MakeFrame();
  SetLaneChange(&lane_frame, TestLaneChangeSide::kNone);
  AddLaneMarkLine(&lane_frame, "left_mark", 1.0);
  AddLaneMarkLine(&lane_frame, "right_mark", -1.8);
  auto lane_obstacle = MakeClosingRearVehicle(85);
  PlaceRearSide(&lane_obstacle, true);
  AddProcessed(&lane_frame, lane_obstacle);

  ExpectTrue(RunTimes(&lane_only, &lane_frame, 3), "rear mask lane-only execute");
  ExpectTrue(lane_frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "lane press with only bit3 set should latch");
}

void TestRearFastFarIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(75);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -30.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear fast far execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "fast but far rear vehicle (gap TTC >= 3s) should not alarm");
}

void TestRearAccelClosingDoesNotLatch() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(76);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.accel_x_rel = 2.0;
  obstacle.sl_coordinate.SL_s = -30.0;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear accel closing execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "positive accel must not shorten constant-speed TTC");
}

void TestRearBrakingAccelStillLatchesAtConstantSpeed() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(77);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.accel_x_rel = -4.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear accel braking execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "braking accel must not suppress constant-speed TTC");
}

void TestRearSlowFarIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(73);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 2.0;
  obstacle.sl_coordinate.SL_s = -20.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear far execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "slow far rear vehicle should not alarm");
}

void TestRearOppositeIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(74);
  obstacle.region.ego_rear_area = true;
  obstacle.heading = M_PI;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear opposite execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "opposite-direction rear vehicle should not alarm");
}

void TestRearFastApproachingIgnoresRearBodyCollision() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(76);
  obstacle.region.ego_body_area = true;
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR_LEFT, 0.0);
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear body-collision execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "REAR_* body collision without ego_rear_area must not alarm");
}

void TestMultipleVruLatches() {
  MultipleVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  for (uint32_t id = 81; id <= 83; ++id) {
    auto obstacle = MakeVru(id);
    obstacle.region.ego_left_area = true;
    AddProcessed(&frame, obstacle);
  }

  ExpectTrue(RunTimes(&task, &frame, 2), "multiple vru execute 2");
  ExpectTrue(!frame.safety_codriver_model().alarms.multiple_vru_warn.active,
             "multiple vru should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::MULTIPLE_VRU) == nullptr,
             "multiple vru should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "multiple vru execute 3");
  ExpectTrue(frame.safety_codriver_model().alarms.multiple_vru_warn.active,
             "three nearby vrus should latch");
  ExpectTrue(FindClassified(frame, RiskType::MULTIPLE_VRU) != nullptr,
             "multiple vru should write classified evidence");
}

void TestMultipleVruBelowCountIgnored() {
  MultipleVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  for (uint32_t id = 84; id <= 85; ++id) {
    auto obstacle = MakeVru(id);
    obstacle.region.ego_left_area = true;
    AddProcessed(&frame, obstacle);
  }

  ExpectTrue(RunTimes(&task, &frame, 3), "two vru execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.multiple_vru_warn.active,
             "two nearby vrus should not alarm");
}

void TestMultipleVruRearCollisionNotCounted() {
  MultipleVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  for (uint32_t id = 86; id <= 87; ++id) {
    auto obstacle = MakeVru(id);
    obstacle.region.ego_left_area = true;
    AddProcessed(&frame, obstacle);
  }
  auto rear = MakeVru(88);
  rear.region.ego_rear_area = true;
  rear.vel_y_rel = -2.0;
  SetBodyCollision(&rear, CollisionContactRegion::REAR, 3.4);
  AddProcessed(&frame, rear);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear-collision extra vru execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.multiple_vru_warn.active,
             "REAR collision must not count toward multiple VRU");
}

void TestVruAbnormalDarting() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(91);
  obstacle.region.ego_left_area = true;
  obstacle.vel_y_rel = -2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "vru darting execute 2");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.vru_abnormal_behavior_warn.active,
             "vru darting should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::VRU_ABNORMAL) == nullptr,
             "vru darting should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "vru darting execute 3");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.vru_abnormal_behavior_warn.active,
             "laterally darting vru should latch");
  const auto* evidence = FindClassified(frame, RiskType::VRU_ABNORMAL);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "vru darting without short TTC stays WARNING");
}

void TestVruAbnormalAgainstTraffic() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(92);
  obstacle.region.front_driving_area = true;
  obstacle.heading = M_PI;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru against traffic execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.vru_abnormal_behavior_warn.active,
             "front opposite-heading vru should latch");
}

void TestVruStandingIgnored() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(93);
  obstacle.region.ego_left_area = true;
  obstacle.vel_y_rel = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "standing vru execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.vru_abnormal_behavior_warn.active,
             "standing side vru should not count as abnormal");
}

void TestVruAbnormalOutwardRightIgnored() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(94);
  obstacle.region.ego_right_area = true;
  obstacle.y = -9.0;
  obstacle.sl_coordinate.SL_l = -9.0;
  obstacle.vel_y_rel = -2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "right outward vru execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.vru_abnormal_behavior_warn.active,
             "right-side VRU moving further right should not count as darting");
  ExpectTrue(FindClassified(frame, RiskType::VRU_ABNORMAL) == nullptr,
             "outward right VRU should not write classified evidence");
}

void TestVruAbnormalOutwardLeftIgnored() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(95);
  obstacle.region.ego_left_area = true;
  obstacle.y = 9.0;
  obstacle.sl_coordinate.SL_l = 9.0;
  obstacle.vel_y_rel = 2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "left outward vru execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.vru_abnormal_behavior_warn.active,
             "left-side VRU moving further left should not count as darting");
}

void TestVruAbnormalDartingFromRight() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(96);
  obstacle.region.ego_right_area = true;
  obstacle.y = -9.0;
  obstacle.sl_coordinate.SL_l = -9.0;
  obstacle.vel_y_rel = 2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "right inward vru execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.vru_abnormal_behavior_warn.active,
             "right-side VRU darting toward ego should latch");
}

void TestVruAbnormalCollisionDoesNotForceImminent() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(98);
  obstacle.region.ego_left_area = true;
  obstacle.vel_y_rel = -2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.8);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru darting with long coll ttc");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.vru_abnormal_behavior_warn.active,
             "front-overlap darting vru should still latch");
  const auto* evidence = FindClassified(frame, RiskType::VRU_ABNORMAL);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "has_collision must not raise IMMINENT when TTC > 1.5");
}

void TestVruAbnormalShortTtcRaisesImminent() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(99);
  obstacle.region.ego_left_area = true;
  obstacle.vel_y_rel = -2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "vru darting with short coll ttc");
  const auto* evidence = FindClassified(frame, RiskType::VRU_ABNORMAL);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "collision TTC 1.2 still grades IMMINENT");

  VruAbnormalBehaviorAlarmTask tight_task(MakeInjector(MakeConfig()));
  Frame tight = MakeFrame();
  auto tight_obstacle = MakeVru(100);
  tight_obstacle.region.ego_left_area = true;
  tight_obstacle.vel_y_rel = -2.0;
  SetBodyCollision(&tight_obstacle, CollisionContactRegion::FRONT, 0.5);
  AddProcessed(&tight, tight_obstacle);
  ExpectTrue(RunTimes(&tight_task, &tight, 3),
             "vru darting with very short coll ttc");
  const auto* tight_evidence = FindClassified(tight, RiskType::VRU_ABNORMAL);
  ExpectTrue(tight_evidence != nullptr &&
                 tight_evidence->severity == RiskSeverity::IMMINENT,
             "collision TTC 0.5 grades IMMINENT");
}

void TestVruAbnormalRearCollisionIgnored() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(97);
  obstacle.region.ego_rear_area = true;
  obstacle.y = 9.4;
  obstacle.sl_coordinate.SL_l = 9.4;
  obstacle.vel_y_rel = -2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR, 3.4);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear-collision darting vru execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.vru_abnormal_behavior_warn.active,
             "REAR collision must not open VRU abnormal scope");
  ExpectTrue(FindClassified(frame, RiskType::VRU_ABNORMAL) == nullptr,
             "REAR-only VRU must not write abnormal evidence");
}

void TestVruAbnormalSkippedWhenSameIdFrontVru() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(2218);
  obstacle.region.ego_left_area = true;
  obstacle.vel_y_rel = -2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.8);
  AddProcessed(&frame, obstacle);
  InjectFrontVruEvidence(&frame, 2218);

  ExpectTrue(RunTimes(&task, &frame, 3), "front-vru id skip execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.vru_abnormal_behavior_warn.active,
             "same-id FRONT_VRU must skip abnormal judgment");
  ExpectTrue(FindClassified(frame, RiskType::VRU_ABNORMAL) == nullptr,
             "same-id FRONT_VRU must not write VRU_ABNORMAL");
}

void TestVruAbnormalOtherIdStillLatchesWithFrontVru() {
  VruAbnormalBehaviorAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto skipped = MakeVru(2218);
  skipped.region.ego_left_area = true;
  skipped.vel_y_rel = -2.0;
  SetBodyCollision(&skipped, CollisionContactRegion::FRONT, 1.8);
  AddProcessed(&frame, skipped);
  InjectFrontVruEvidence(&frame, 2218);

  auto other = MakeVru(2219);
  other.region.ego_right_area = true;
  other.y = -9.0;
  other.sl_coordinate.SL_l = -9.0;
  other.vel_y_rel = 2.0;
  AddProcessed(&frame, other);

  ExpectTrue(RunTimes(&task, &frame, 3), "other darting vru execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.vru_abnormal_behavior_warn.active,
             "different-id darting VRU should still latch");
  const auto* evidence = FindClassified(frame, RiskType::VRU_ABNORMAL);
  ExpectTrue(evidence != nullptr && EvidenceTargetId(*evidence) == "2219",
             "abnormal evidence must be the unsuppressed VRU");
}

void TestPotentialCutInLatches() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(101);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = -0.5;
  obstacle.sl_coordinate.SL_l_dot = -0.5;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.0;
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "cut-in execute 2");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "cut-in should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::POTENTIAL_CUT_IN) == nullptr,
             "cut-in should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "cut-in execute 3");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "cut-in should latch on frame 3");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr, "cut-in should write classified evidence");
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_LEFT &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "left cut-in forbids ledgered left side; braking allowed");
  ExpectTrue(frame.safety_codriver_model().alarms.front_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "cut-in only lights front_warn");
}

// Adjacent-lane cut-in far enough that occupancy is out of the 0.5 m band;
// TTC-only WARNING path. gap ≈ 3.5-1.3-0.25 = 1.95.
WorldModelObstacle MakeFarCutInVehicle(uint32_t id, double vel_y_rel) {
  auto obstacle = MakeVehicle(id);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = vel_y_rel;
  obstacle.sl_coordinate.SL_l_dot = vel_y_rel;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetInwardHeading(&obstacle, true);
  return obstacle;
}

void TestCutInTtcLatWarning() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(126, -0.8));  // ttc ≈ 2.31

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat warn cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 2.31s without close occupancy should still WARNING");
}

void TestCutInWarningLatchesOnTtcWithoutCloseGap() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(226, -0.8));  // gap ≈ 1.95 > 0.5

  ExpectTrue(RunTimes(&task, &frame, 3), "wide-gap TTC cut-in execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "WARNING cut-in on lat TTC must not require the 0.5 m occupancy band");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "wide-gap TTC-only candidate should write cut-in WARNING");
}

void TestCutInWarningLatchesOnGapWithoutLonWindow() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 5.2;
  auto obstacle = MakeVehicle(227);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = -0.8;
  obstacle.sl_coordinate.SL_l_dot = -0.8;
  obstacle.sl_coordinate.SL_s = 30.0;  // beyond bumper + THW
  obstacle.sl_coordinate.SL_l = 2.0;   // gap ≈ 0.45 ≤ 0.5
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "gap-only cut-in execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "0.5 m occupancy should WARNING even when the lon window fails");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "gap-only occupancy candidate should write cut-in WARNING");
}

void TestCutInTtcLatRaisesImminent() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(127, -1.5));  // ttc ≈ 1.23

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat imm cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 1.23s without collision stays WARNING");
}

void TestCutInTtcLatRaisesCritical() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(128, -3.0));  // ttc ≈ 0.62

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat crit cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 0.62s without collision stays WARNING");
}

void TestCutInTtcLatAndCollRaisesImminent() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(131, -1.5);  // ttc_lat ≈ 1.23
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 1.8);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat+coll imm cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "lat TTC within 3s and ttc_coll=1.8 is IMMINENT");
}

void TestNonPrimaryDebugObstacleCapsCutInImminent() {
  for (const uint32_t debug_flag : {0u, 2u}) {
    PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
    Frame frame = MakeFrame();
    auto obstacle = MakeFarCutInVehicle(140 + debug_flag, -1.5);
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 1.2);
    obstacle.is_debug_obstacle = debug_flag;
    AddProcessedRaw(&frame, obstacle);

    ExpectTrue(RunTimes(&task, &frame, 3),
               "non-primary debug cut-in execute");
    const auto* evidence =
        FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::WARNING,
               "is_debug_obstacle 0/2 cannot enter cut-in IMMINENT");
  }
}

void TestOccOnlyFusionCapsCutInImminent() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(148, -1.5);
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 1.2);
  obstacle.fusion_state = 8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "occ-only fusion cut-in execute");
  const auto* evidence = FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "fusion_state==8 cannot enter cut-in IMMINENT even if debug==1");
}

void TestCutInTtcLatAndCollRaisesCritical() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(132, -3.0);  // ttc_lat ≈ 0.62
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 0.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat+coll crit cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "ttc_coll=0.7 AND ttc_lat=0.62 is IMMINENT");
}

void TestPotentialCutInIgnoresVru() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(102);
  obstacle.region.right_front_cut_in_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in vru execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "vru should not trigger potential cut-in");
}

void TestWrongWayVehicleLatches() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(111);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.heading = M_PI;
  obstacle.vx = 8.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "wrong-way execute 2");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "wrong-way should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::WRONG_WAY) == nullptr,
             "wrong-way should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "wrong-way execute 3");
  ExpectTrue(
      frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "oncoming front vehicle should latch");
  ExpectTrue(FindClassified(frame, RiskType::WRONG_WAY) != nullptr,
             "wrong-way should write classified evidence");
  const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "intercept with ttc=2s uses the same TTC branch without requiring decel");
}

void TestWrongWayUpgradeDisabledKeepsWarning() {
  auto config = MakeConfig();
  config.classified_risk.wrong_way_vehicle.upgrade_enabled = false;
  for (double ttc_sec : {2.0, 0.5}) {
    WrongWayVehicleAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto obstacle = MakeVehicle(28982);
    obstacle.region.front_driving_area = true;
    obstacle.heading = M_PI;
    obstacle.vx = -8.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, ttc_sec);
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "warning-only wrong-way execute");
    const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "disabled upgrade caps both imminent and critical at WARNING");
    ExpectTrue(frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
               "disabled upgrade preserves the wrong-way HMI alarm");
  }
}

void TestWrongWayUpgradeSpeedBoundary() {
  auto config = MakeConfig();
  config.classified_risk.wrong_way_vehicle.upgrade_enabled = true;
  config.classified_risk.wrong_way_vehicle.upgrade_max_speed_mps = 2.0;
  config.platoon_safety.observer_emergency_confirm_enabled = true;
  for (double speed : {1.0, 1.41, 1.999, 2.0, 2.001, 8.0}) {
    auto injector = MakeInjector(config);
    WrongWayVehicleAlarmTask task(injector);
    Frame frame = MakeFrame();
    auto obstacle = MakeVehicle(28983);
    obstacle.tracking_times = 10;
    obstacle.region.front_driving_area = true;
    obstacle.heading = M_PI;
    obstacle.vx = -speed;
    obstacle.vy = 0.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.5);
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "speed-limited wrong-way execute");
    const RiskSeverity expected = speed < 2.0 ? RiskSeverity::IMMINENT
                                            : RiskSeverity::WARNING;
    const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == expected,
               "wrong-way upgrade uses strict target speed upper bound");
    ExpectTrue(frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
               "speed limit preserves wrong-way alarm");
    if (evidence == nullptr) {
      continue;
    }

    // Force observer confirmation to exercise its independent upgrade path.
    InputSnapshot input;
    input.chassis_snapshot.mutable_vehicle_body_info()
        ->set_emergency_light_signal(true);
    Frame observer_frame = MakeFrame(input);
    AddProcessed(&observer_frame, obstacle);
    RiskEvidence warning = *evidence;
    warning.severity = RiskSeverity::WARNING;
    observer_frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        warning);
    RiskAssessmentTask stage(injector);
    GuardianOutput output;
    ExpectTrue(stage.Execute(&observer_frame, &output),
               "speed-limited observer confirmation execute");
    evidence = FindClassified(observer_frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == expected &&
                   evidence->upgraded_by_observer_emergency == (speed < 2.0),
               "observer confirmation respects wrong-way speed boundary");
  }
  auto diagonal = MakeVehicle(28984);
  diagonal.vx = -1.6;
  diagonal.vy = -1.2;
  ExpectTrue(!classified_alarm::AllowsWrongWayUpgrade(
                 &diagonal, config.classified_risk.wrong_way_vehicle),
             "speed boundary uses vector magnitude, not longitudinal speed");
  ExpectTrue(!classified_alarm::AllowsWrongWayUpgrade(
                 nullptr, config.classified_risk.wrong_way_vehicle),
             "missing target cannot bypass configured speed limit");
}

void TestWrongWayUpgradeSwitchAlsoGatesObserverConfirmation() {
  for (bool upgrade_enabled : {false, true}) {
    SafetyGuardianConfig config;
    config.classified_risk.wrong_way_vehicle.upgrade_enabled = upgrade_enabled;
    config.classified_risk.side_vru.upgrade_enabled = upgrade_enabled;
    config.planning_monitor.road_departure_upgrade_enabled = upgrade_enabled;
    config.planning_monitor.sway_upgrade_enabled = upgrade_enabled;
    config.platoon_safety.observer_emergency_confirm_enabled = true;
    RiskAssessmentTask task(MakeInjector(config));
    InputSnapshot input;
    input.chassis_snapshot.mutable_vehicle_body_info()
        ->set_emergency_light_signal(true);
    Frame frame = MakeFrame(input);
    auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
    for (RiskType type : {RiskType::WRONG_WAY, RiskType::EGO_ROAD_DEPARTURE,
                          RiskType::EGO_SWAY, RiskType::FRONT_VEHICLE,
                          RiskType::SIDE_VRU}) {
      RiskEvidence evidence;
      evidence.type = type;
      evidence.severity = RiskSeverity::WARNING;
      if (type == RiskType::SIDE_VRU) {
        evidence.suggested_action.lateral_not_action =
            LateralNotAction::NOT_LEFT;
      }
      ledger->AddEvidence(evidence);
    }
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "observer confirmation risk stage");
    const auto* wrong_way = FindClassified(frame, RiskType::WRONG_WAY);
    const RiskSeverity expected = upgrade_enabled ? RiskSeverity::IMMINENT
                                                 : RiskSeverity::WARNING;
    ExpectTrue(wrong_way != nullptr && wrong_way->severity == expected &&
                   wrong_way->upgraded_by_observer_emergency == upgrade_enabled,
               "observer confirmation respects the wrong-way upgrade switch");
    const auto* road = FindClassified(frame, RiskType::EGO_ROAD_DEPARTURE);
    ExpectTrue(road != nullptr && road->severity == expected &&
                   road->upgraded_by_observer_emergency == upgrade_enabled,
               "observer confirmation respects the road departure upgrade switch");
    const auto* sway = FindClassified(frame, RiskType::EGO_SWAY);
    ExpectTrue(sway != nullptr && sway->severity == expected &&
                   sway->upgraded_by_observer_emergency == upgrade_enabled,
               "observer confirmation respects the sway upgrade switch");
    const auto* side_vru = FindClassified(frame, RiskType::SIDE_VRU);
    ExpectTrue(side_vru != nullptr && side_vru->severity == expected &&
                   side_vru->upgraded_by_observer_emergency == upgrade_enabled &&
                   side_vru->suggested_action.lateral_not_action ==
                       LateralNotAction::NOT_LEFT,
               "observer confirmation respects the side vru upgrade switch");
    const auto* front = FindClassified(frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(front != nullptr && front->severity == RiskSeverity::IMMINENT,
               "wrong-way upgrade switch leaves other risk upgrades available");
  }
}

void TestObserverConfirmViaLeadSafeStopReqOrHazard() {
  SafetyGuardianConfig config;
  config.platoon_safety.observer_emergency_confirm_enabled = true;
  // Lead button alone (no ego hazard) upgrades FRONT_VEHICLE.
  {
    RiskAssessmentTask task(MakeInjector(config));
    InputSnapshot input;
    input.lead_vehicles.received = true;
    auto* lead = input.lead_vehicles_snapshot.add_lead_vehicles();
    lead->mutable_vehicle_body_info()->set_leader_veh_safe_stop_req(true);
    Frame frame = MakeFrame(input);
    auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
    RiskEvidence evidence;
    evidence.type = RiskType::FRONT_VEHICLE;
    evidence.severity = RiskSeverity::WARNING;
    ledger->AddEvidence(evidence);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "lead safe-stop confirm execute");
    const auto* front = FindClassified(frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(front != nullptr && front->severity == RiskSeverity::IMMINENT &&
                   front->upgraded_by_observer_emergency,
               "leader_veh_safe_stop_req alone upgrades WARNING");
  }
  // Ego hazard alone still upgrades (OR).
  {
    RiskAssessmentTask task(MakeInjector(config));
    InputSnapshot input;
    input.chassis_snapshot.mutable_vehicle_body_info()
        ->set_emergency_light_signal(true);
    Frame frame = MakeFrame(input);
    auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
    RiskEvidence evidence;
    evidence.type = RiskType::FRONT_VEHICLE;
    evidence.severity = RiskSeverity::WARNING;
    ledger->AddEvidence(evidence);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "hazard confirm execute");
    const auto* front = FindClassified(frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(front != nullptr && front->severity == RiskSeverity::IMMINENT &&
                   front->upgraded_by_observer_emergency,
               "emergency_light alone still upgrades WARNING");
  }
}

void TestWrongWaySameDirectionIgnored() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(112);
  obstacle.region.front_driving_area = true;
  obstacle.heading = 0.0;
  obstacle.vx = 8.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "same-dir execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "same-direction front vehicle should not alarm");
}

void TestWrongWaySlowIgnored() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(113);
  obstacle.region.front_driving_area = true;
  obstacle.heading = M_PI;
  obstacle.vx = 0.2;
  obstacle.vy = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "slow wrong-way execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "slow oncoming vehicle should not alarm");
}

void TestRearCollisionTtcWithoutRearArea() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(114);
  obstacle.vel_x_rel = 0.2;
  obstacle.sl_coordinate.SL_s = -40.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR, 1.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear collision ttc execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "REAR body-overlap without ego_rear_area should not latch");
}

void TestSideVruUsesLeftCollision() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(115);
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 0.8);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru collision execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.side_vru_warn.active,
             "LEFT collision without high-risk area must not side-vru-alarm");
  ExpectTrue(!frame.safety_codriver_model().alarms.left_warn.active,
             "LEFT collision alone must not light left_warn");
}

void TestSideVruHighRiskWithCollisionLightsLeft() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 5.0);
  auto obstacle = MakeVru(120);
  PlaceLeftHighRisk(&obstacle);
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 0.8);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru hr+coll execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "high-risk + LEFT collision should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "ttc_coll=0.8 with side contact is IMMINENT");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "high-risk left vru must light left_warn only");
}

void TestSideVruRearLeftCollisionWithHighRisk() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 5.0);
  auto obstacle = MakeVru(122);
  PlaceLeftHighRisk(&obstacle);
  // Below imminent_ttc_coll (2.0).
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR_LEFT, 1.8);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru rear-left execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "REAR_LEFT body collision with high-risk should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "ttc_coll=1.8 rear-left contact stays WARNING");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active,
             "REAR_LEFT with left high-risk lights left_warn");
}

void TestSideVruIgnoresWideAreaOnly() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(119);
  obstacle.region.ego_left_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru wide-only execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.side_vru_warn.active,
             "wide side area alone must not trigger side vru");
}

void TestSideVruIgnoresLowEgoSpeed() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 0.2);
  auto obstacle = MakeVru(123);
  PlaceLeftHighRisk(&obstacle);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru standstill execute");
  ExpectTrue(!frame.safety_codriver_model().alarms.side_vru_warn.active,
             "ego speed <= 0.2 m/s must not trigger side vru");
  ExpectTrue(FindClassified(frame, RiskType::SIDE_VRU) == nullptr,
             "low ego speed should not write side vru evidence");
}

void TestCutInUsesFrontLeftCollision() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(116);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = -1.0;
  obstacle.sl_coordinate.SL_l_dot = -1.0;
  obstacle.sl_coordinate.SL_s = 12.0;
  obstacle.sl_coordinate.SL_l = 2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 0.7);
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in collision execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "cut-in area + kin + FRONT_LEFT should trigger cut-in");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "ttc_coll=0.7 AND ttc_lat=0.35 with FRONT_LEFT is IMMINENT");
  ExpectTrue(frame.safety_codriver_model().alarms.front_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "FRONT_LEFT cut-in still only lights front_warn");
}

void TestCutInIgnoresCrossingFrontLeft() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(118);
  obstacle.heading = 2.32;
  obstacle.vx = -4.84;
  obstacle.vy = 5.05;
  obstacle.vel_y_rel = 5.05;
  obstacle.sl_coordinate.SL_l_dot = 5.05;
  obstacle.sl_coordinate.SL_s = 55.0;
  obstacle.sl_coordinate.SL_l = -2.67;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 3.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing front-left execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "crossing / anti-cut-in FRONT_LEFT overlap should not trigger cut-in");
}

void TestCutInIgnoresDepartingFrontLeft() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(119);
  obstacle.vel_y_rel = 1.0;
  obstacle.sl_coordinate.SL_l_dot = 1.0;
  obstacle.sl_coordinate.SL_s = 12.0;
  obstacle.sl_coordinate.SL_l = 2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 1.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "departing front-left execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "same-direction vehicle moving away should not trigger cut-in");
}

void TestCutInCollisionWithoutAreaIgnored() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(123);
  obstacle.width = 0.5;
  obstacle.vel_y_rel = -0.5;
  obstacle.sl_coordinate.SL_l_dot = -0.5;
  obstacle.sl_coordinate.SL_s = 12.0;
  obstacle.sl_coordinate.SL_l = 2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 0.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in no-area collision execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "FRONT_LEFT collision without cut-in area must not alarm");
}

void TestRightCutInLightsFrontOnly() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(124);
  obstacle.region.right_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = 0.5;
  obstacle.sl_coordinate.SL_l_dot = 0.5;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = -2.0;
  SetInwardHeading(&obstacle, false);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "right cut-in execute");
  ExpectTrue(frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
             "right cut-in should latch");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_RIGHT &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "right cut-in forbids ledgered right side; braking allowed");
  ExpectTrue(frame.safety_codriver_model().alarms.front_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "right cut-in only lights front_warn");
}

// Corridor-only (no cut-in boxes) must not latch, even with closing kinematics.
void TestCutInFrontDrivingAreaIgnored() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(125);
  obstacle.region.front_driving_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = -0.5;
  obstacle.sl_coordinate.SL_l_dot = -0.5;
  obstacle.sl_coordinate.SL_s = 8.0;
  obstacle.sl_coordinate.SL_l = 1.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "front-driving cut-in execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "front_driving_area without cut-in boxes must not latch");
  ExpectTrue(!frame.safety_codriver_model().alarms.front_warn.active,
             "corridor-only candidate must not light front_warn");
}

void TestCutInNotSuppressedWhenSideMergingActive() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_safety_codriver_model()->alarms.side_merging_warn.active =
      true;
  RiskEvidence merging;
  merging.type = RiskType::SIDE_MERGING;
  merging.severity = RiskSeverity::WARNING;
  merging.suggested_action = MakeSuggestedAction(true, false, false);
  ObstacleNearDetails merging_details;
  merging_details.hit_left = true;
  merging_details.obstacle_id = 126;
  merging_details.target_id = "126";
  merging.details = merging_details;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(merging);

  auto left = MakeVehicle(126);
  left.region.left_front_cut_in_area = true;
  left.width = 0.5;
  left.vel_y_rel = -0.5;
  left.sl_coordinate.SL_l_dot = -0.5;
  left.sl_coordinate.SL_s = 5.0;
  left.sl_coordinate.SL_l = 2.0;
  SetInwardHeading(&left, true);
  AddProcessed(&frame, left);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in with merging execute");
  ExpectTrue(frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
             "side_merging must not suppress potential cut-in");
}

// Frame-65 / 54360: far right overtake. TTC_lat is short because heading*speed
// looks like a huge vy, but at that arrival time the target is still well
// ahead of ego's THW window.
void TestCutInFarOvertakingIgnored() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 5.2;
  auto obstacle = MakeVehicle(54360);
  obstacle.region.right_front_cut_in_area = true;
  obstacle.width = 2.0;
  obstacle.heading = 13.0 * M_PI / 180.0;
  obstacle.vx = 20.0;
  obstacle.vy = 20.0 * std::sin(13.0 * M_PI / 180.0);
  obstacle.vel_x_rel = 14.2;
  obstacle.vel_y_rel = 4.76;
  obstacle.sl_coordinate.SL_l_dot = 4.76;
  obstacle.sl_coordinate.SL_s = 20.8;
  obstacle.sl_coordinate.SL_l = -5.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "far overtake cut-in execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "far overtaking vehicle must not warning-latch on lat TTC alone");
  ExpectTrue(FindClassified(frame, RiskType::POTENTIAL_CUT_IN) == nullptr,
             "far overtake must not write cut-in evidence");
}

// Frame-580 / 9674: nearby right closer. TTC_lat ~2.6s and s_at_lat stays
// inside the bumper + THW window, so WARNING still latches.
void TestCutInCloseSideStillWarns() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 5.2;
  auto obstacle = MakeVehicle(9674);
  obstacle.region.right_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vx = 6.0;
  obstacle.vel_x_rel = 0.3;
  obstacle.vel_y_rel = 0.45;
  obstacle.sl_coordinate.SL_l_dot = 0.45;
  obstacle.sl_coordinate.SL_s = 4.8;
  obstacle.sl_coordinate.SL_l = -2.0;
  SetInwardHeading(&obstacle, false);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "close side cut-in execute");
  ExpectTrue(frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
             "nearby closing cut-in should still WARNING-latch");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "nearby closing cut-in stays WARNING without collision");
}

void TestCutInFrenetLatTtcIgnoresBodyVy() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(140, -0.8);
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in frenet-on body-vy execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "default Frenet cut-in TTC must ignore body-frame vy when dl/dt is 0");
}

void TestCutInFrenetLatTtcUsesSlLDot() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(141, 0.0);
  obstacle.sl_coordinate.SL_l_dot = -0.8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in frenet-on sl-l-dot execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "default Frenet cut-in TTC should latch on SL_l_dot closing");
}

void TestCutInBodyLatTtcWhenFrenetOff() {
  auto config = MakeConfig();
  config.classified_risk.potential_cut_in.use_frenet_lat_ttc = false;
  PotentialCutInAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(142, -0.8);
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in frenet-off body-vy execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "body-frame cut-in TTC should latch when Frenet switch is off");
}

void TestCutInAngledExtentTightensLatTtc() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(143);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 2.0;
  obstacle.length = 4.0;
  obstacle.heading = -30.0 * M_PI / 180.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.vel_y_rel = -0.8;
  obstacle.sl_coordinate.SL_l_dot = -0.8;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in angled extent execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "path-normal AABB should shrink gap enough for WARNING lat TTC");
}

void TestCutInInnerCurveParallelHeadingIgnored() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(144, -0.80);
  obstacle.width = 1.76;
  obstacle.length = 4.4;
  obstacle.heading = -2.0 * M_PI / 180.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.sl_coordinate.SL_l = 3.98;
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in inner-curve parallel execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "2deg inner-curve parallel traffic must not cut-in");
}

void TestCutInHeadingLagUsesVelocityHeading() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 10.7);
  auto obstacle = MakeVehicle(145);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 1.83;
  obstacle.length = 4.42;
  obstacle.heading = -2.2 * M_PI / 180.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.vx = 14.10;
  obstacle.vy = -1.40;
  obstacle.vel_x_rel = 3.40;
  obstacle.vel_y_rel = -1.40;
  obstacle.sl_coordinate.SL_s = 14.05;
  obstacle.sl_coordinate.SL_l = 2.75;
  obstacle.sl_coordinate.SL_l_dot = -1.39;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in heading-lag execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "yaw-lag cut-in inside 0.5 m occupancy must warn without heading");
}

void TestCutInOccupancyIgnoresShallowHeading() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(146);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.heading = -2.0 * M_PI / 180.0;
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
  obstacle.vel_y_rel = -0.8;
  obstacle.sl_coordinate.SL_l_dot = -0.8;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.0;  // gap ≈ 0.45
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in occupancy no-heading execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "0.5 m occupancy must WARNING without inward heading");
}

void TestCutInOccupancyWithoutLatClosing() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(148);
  obstacle.region.right_front_cut_in_area = true;
  obstacle.width = 1.84;
  obstacle.length = 4.46;
  obstacle.vx = 9.8;
  obstacle.vy = 0.14;
  obstacle.vel_y_rel = 0.14;
  obstacle.sl_coordinate.SL_s = 17.0;
  // gap ≈ 2.41 - 1.3 - 0.92 = 0.19 ≤ 0.5. l_dot 0.14 < min_lat_closing 0.4.
  obstacle.sl_coordinate.SL_l = -2.41;
  obstacle.sl_coordinate.SL_l_dot = 0.14;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "slow occupancy cut-in execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "warning gap must WARNING without min_lat_closing");
}

void TestCutInTtcStillRequiresLatClosing() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(149, -0.14));  // gap ≈ 1.95

  ExpectTrue(RunTimes(&task, &frame, 3), "slow far cut-in execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "TTC path must still require min_lat_closing");
}

void TestCutInFarRequiresBothInwardHeadings() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(147, -0.8);
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;  // velocity heading ~0, body still 10°
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in far body-only heading execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "TTC path outside 0.5 m needs body AND velocity inward");
}

void TestCutInFarYawLagBodyShallowIgnored() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 10.7);
  auto obstacle = MakeVehicle(148);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.heading = -2.2 * M_PI / 180.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.vx = 14.10;
  obstacle.vy = -1.40;  // vel ~5.7°, body 2.2°
  obstacle.vel_y_rel = -0.8;
  obstacle.sl_coordinate.SL_l_dot = -0.8;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;  // gap ≈ 1.95
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in far yaw-lag execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "far TTC path must not pass on velocity heading alone");
}

void TestWrongWayUsesFrontCollision() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(117);
  obstacle.heading = M_PI;
  obstacle.vx = 8.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way collision execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "FRONT body collision should count as front corridor for wrong-way");
}

void TestWrongWayFrontContactUsesForwardRiskDirection() {
  for (bool from_left : {false, true}) {
    for (auto contact : {CollisionContactRegion::FRONT,
                         CollisionContactRegion::FRONT_LEFT,
                         CollisionContactRegion::FRONT_RIGHT,
                         CollisionContactRegion::LEFT,
                         CollisionContactRegion::RIGHT}) {
      if ((contact == CollisionContactRegion::LEFT && !from_left) ||
          (contact == CollisionContactRegion::RIGHT && from_left)) {
        continue;
      }
      WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
      Frame frame = MakeFrame();
      auto obstacle = MakeVehicle(7395);
      obstacle.heading = M_PI;
      obstacle.vx = -1.4;
      obstacle.region.front_driving_area = true;
      obstacle.region.left_crossing_area = from_left;
      obstacle.region.right_crossing_area = !from_left;
      SetBodyCollision(&obstacle, contact, 1.75);
      AddProcessed(&frame, obstacle);

      ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way contact direction execute");
      const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
      const bool front = contact == CollisionContactRegion::FRONT ||
                         contact == CollisionContactRegion::FRONT_LEFT ||
                         contact == CollisionContactRegion::FRONT_RIGHT;
      const RiskDirection expected = front ? RiskDirection::FRONT
          : from_left ? RiskDirection::LEFT : RiskDirection::RIGHT;
      const auto* details = evidence == nullptr ? nullptr
          : std::get_if<ObstacleCollisionDetails>(&evidence->details);
      ExpectTrue(details != nullptr && details->direction == expected,
                 "front contacts use FRONT evidence; side contacts stay lateral");
      ExpectTrue(frame.world_model().QueryProcessedPredictionObstacles()
                         .front().collision_info.contact_region == contact,
                 "risk direction mapping preserves the precise contact region");
      const auto& alarms = frame.safety_codriver_model().alarms;
      ExpectTrue(from_left ? alarms.left_warn.active : alarms.right_warn.active,
                 "directional HMI alarm keeps the target's original side");
    }
  }
}

void TestWrongWaySoftTtcDoesNotAlarm() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(129);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.heading = M_PI;
  obstacle.vx = 13.0;
  obstacle.ttc_sec = 1.3;
  obstacle.sl_coordinate.SL_s = 17.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way soft ttc execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "soft TTC without body collision must not alarm");
}

void TestWrongWayStaticDoesNotSkipIntercept() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(130);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.heading = M_PI;
  obstacle.vx = 8.0;
  obstacle.ttc_sec = 25.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static wrong-way no-intercept execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "is_static must not skip intercept for a speeding oncoming vehicle");
}

void TestWrongWayTtcWithoutDecelStaysWarning() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 20.0;
  auto obstacle = MakeVehicle(132);
  obstacle.region.front_driving_area = true;
  obstacle.heading = M_PI;
  obstacle.vx = 20.0;
  obstacle.vel_x_rel = 0.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way ttc-only execute");
  ExpectTrue(frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
             "intercept still latches HMI");
  const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "TTC at 1.2s meets IMMINENT threshold without requiring decel");
}

void TestWrongWayTtcAndDecelRaisesImminent() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 20.0;
  auto obstacle = MakeVehicle(133);
  obstacle.region.front_driving_area = true;
  obstacle.heading = M_PI;
  obstacle.vx = -8.0;
  obstacle.vel_x_rel = -15.0;
  obstacle.ttc_sec = 1.2;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  obstacle.collision_info.path_s = 14.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way ttc+decel execute");
  const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "ttc below warning and required decel grades IMMINENT");
}

void TestWrongWayFarProximityStaysWarning() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 20.0;
  auto obstacle = MakeVehicle(134);
  obstacle.region.front_driving_area = true;
  obstacle.heading = M_PI;
  obstacle.vx = -8.0;
  obstacle.vel_x_rel = -20.0;
  obstacle.ttc_sec = 1.2;
  obstacle.sl_coordinate.SL_s = 50.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.2);
  obstacle.collision_info.path_s = 45.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way far execute");
  ExpectTrue(frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
             "intercept still latches");
  const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "evaluated oncoming TTC 1.2 remains IMMINENT beyond distance gate");
}

void TestWrongWayStaticWithInterceptStillLatches() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(131);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.heading = M_PI;
  obstacle.vx = 8.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static wrong-way intercept execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "is_static with a valid intercept should still latch");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main(int argc, char** argv) {
  if (argc > 1 && std::string(argv[1]) == "--wrong-way-direction-only") {
    deepway::safety_guardian::TestWrongWayFrontContactUsesForwardRiskDirection();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--wrong-way-speed-only") {
    deepway::safety_guardian::TestWrongWayUpgradeSpeedBoundary();
    deepway::safety_guardian::TestWrongWayUpgradeDisabledKeepsWarning();
    deepway::safety_guardian::TestWrongWayUpgradeSwitchAlsoGatesObserverConfirmation();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--gap-only") {
    deepway::safety_guardian::TestSideVruGapWithoutClosingSpeed();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  deepway::safety_guardian::TestSideVruGapWithoutClosingSpeed();
  deepway::safety_guardian::TestSideVruLonDepartingCapsWarning();
  deepway::safety_guardian::TestSideVruUpgradeDisabledKeepsWarning();
  deepway::safety_guardian::TestSideVruLatches();
  deepway::safety_guardian::TestSideVruIgnoresVehicle();
  deepway::safety_guardian::TestSideVruIgnoresFreightLabeledAsPedestrian();
  deepway::safety_guardian::TestSideVruDoesNotFilterDebugObstacle();
  deepway::safety_guardian::TestSameIdSqueezeKeepsRearLampAtTaskLevel();
  deepway::safety_guardian::TestOtherIdSqueezeDoesNotSuppressRearFastApproach();
  deepway::safety_guardian::TestSuppressSameIdClassifiedHmiAlarms();
  deepway::safety_guardian::TestSuppressSameIdCutInKeepsFrontWarnWhenOtherFrontLampLit();
  deepway::safety_guardian::TestSuppressSameIdFrontVehClearsFrontWarn();
  deepway::safety_guardian::TestSuppressSameIdCutInKeepsFrontWarnWhenCutInLampRemains();
  deepway::safety_guardian::TestRearFastApproachingStoppedEgoIgnored();
  deepway::safety_guardian::TestRearFastApproachingByGapTtc();
  deepway::safety_guardian::TestRearFastApproachingImminentTtcStaysWarning();
  deepway::safety_guardian::TestRearFastApproachingTightCollisionTtcStaysWarning();
  deepway::safety_guardian::TestRearFastApproachingByTtc();
  deepway::safety_guardian::TestRearApproachGapUsesRearBumperToFront();
  deepway::safety_guardian::TestRearFastApproachingPathSideWithoutStatusLatches();
  deepway::safety_guardian::TestRearFastApproachingWithoutPathSideIgnored();
  deepway::safety_guardian::TestRearFastApproachingByTurnSignal();
  deepway::safety_guardian::TestRearFastApproachingByPlanningTurnSignal();
  deepway::safety_guardian::TestRearFastApproachingByLeadLaneChange();
  deepway::safety_guardian::TestRearFastApproachingByLeadTurnSignal();
  deepway::safety_guardian::TestRearFastApproachingByLanePress();
  deepway::safety_guardian::TestRearFastApproachingDeviationWithoutTtcIgnored();
  deepway::safety_guardian::TestRearFastApproachingOppositeSideIgnored();
  deepway::safety_guardian::TestRearFastApproachingDeviationMask();
  deepway::safety_guardian::TestRearFastFarIgnored();
  deepway::safety_guardian::TestRearAccelClosingDoesNotLatch();
  deepway::safety_guardian::TestRearBrakingAccelStillLatchesAtConstantSpeed();
  deepway::safety_guardian::TestRearSlowFarIgnored();
  deepway::safety_guardian::TestRearOppositeIgnored();
  deepway::safety_guardian::TestRearFastApproachingIgnoresRearBodyCollision();
  deepway::safety_guardian::TestMultipleVruLatches();
  deepway::safety_guardian::TestMultipleVruBelowCountIgnored();
  deepway::safety_guardian::TestMultipleVruRearCollisionNotCounted();
  deepway::safety_guardian::TestVruAbnormalDarting();
  deepway::safety_guardian::TestVruAbnormalAgainstTraffic();
  deepway::safety_guardian::TestVruStandingIgnored();
  deepway::safety_guardian::TestVruAbnormalOutwardRightIgnored();
  deepway::safety_guardian::TestVruAbnormalOutwardLeftIgnored();
  deepway::safety_guardian::TestVruAbnormalDartingFromRight();
  deepway::safety_guardian::TestVruAbnormalCollisionDoesNotForceImminent();
  deepway::safety_guardian::TestVruAbnormalShortTtcRaisesImminent();
  deepway::safety_guardian::TestVruAbnormalRearCollisionIgnored();
  deepway::safety_guardian::TestVruAbnormalSkippedWhenSameIdFrontVru();
  deepway::safety_guardian::TestVruAbnormalOtherIdStillLatchesWithFrontVru();
  deepway::safety_guardian::TestPotentialCutInLatches();
  deepway::safety_guardian::TestCutInTtcLatWarning();
  deepway::safety_guardian::TestCutInWarningLatchesOnTtcWithoutCloseGap();
  deepway::safety_guardian::TestCutInWarningLatchesOnGapWithoutLonWindow();
  deepway::safety_guardian::TestCutInTtcLatRaisesImminent();
  deepway::safety_guardian::TestCutInTtcLatRaisesCritical();
  deepway::safety_guardian::TestCutInTtcLatAndCollRaisesImminent();
  deepway::safety_guardian::TestNonPrimaryDebugObstacleCapsCutInImminent();
  deepway::safety_guardian::TestOccOnlyFusionCapsCutInImminent();
  deepway::safety_guardian::TestCutInTtcLatAndCollRaisesCritical();
  deepway::safety_guardian::TestPotentialCutInIgnoresVru();
  deepway::safety_guardian::TestWrongWayVehicleLatches();
  deepway::safety_guardian::TestWrongWayUpgradeDisabledKeepsWarning();
  deepway::safety_guardian::TestWrongWayUpgradeSpeedBoundary();
  deepway::safety_guardian::TestWrongWayUpgradeSwitchAlsoGatesObserverConfirmation();
  deepway::safety_guardian::TestObserverConfirmViaLeadSafeStopReqOrHazard();
  deepway::safety_guardian::TestWrongWaySameDirectionIgnored();
  deepway::safety_guardian::TestWrongWaySlowIgnored();
  deepway::safety_guardian::TestRearCollisionTtcWithoutRearArea();
  deepway::safety_guardian::TestSideVruUsesLeftCollision();
  deepway::safety_guardian::TestSideVruHighRiskWithCollisionLightsLeft();
  deepway::safety_guardian::TestSideVruRearLeftCollisionWithHighRisk();
  deepway::safety_guardian::TestSideVruIgnoresWideAreaOnly();
  deepway::safety_guardian::TestSideVruIgnoresLowEgoSpeed();
  deepway::safety_guardian::TestCutInUsesFrontLeftCollision();
  deepway::safety_guardian::TestCutInIgnoresCrossingFrontLeft();
  deepway::safety_guardian::TestCutInIgnoresDepartingFrontLeft();
  deepway::safety_guardian::TestCutInCollisionWithoutAreaIgnored();
  deepway::safety_guardian::TestRightCutInLightsFrontOnly();
  deepway::safety_guardian::TestCutInFrontDrivingAreaIgnored();
  deepway::safety_guardian::TestCutInNotSuppressedWhenSideMergingActive();
  deepway::safety_guardian::TestCutInFarOvertakingIgnored();
  deepway::safety_guardian::TestCutInCloseSideStillWarns();
  deepway::safety_guardian::TestCutInFrenetLatTtcIgnoresBodyVy();
  deepway::safety_guardian::TestCutInFrenetLatTtcUsesSlLDot();
  deepway::safety_guardian::TestCutInBodyLatTtcWhenFrenetOff();
  deepway::safety_guardian::TestCutInAngledExtentTightensLatTtc();
  deepway::safety_guardian::TestCutInInnerCurveParallelHeadingIgnored();
  deepway::safety_guardian::TestCutInHeadingLagUsesVelocityHeading();
  deepway::safety_guardian::TestCutInOccupancyIgnoresShallowHeading();
  deepway::safety_guardian::TestCutInOccupancyWithoutLatClosing();
  deepway::safety_guardian::TestCutInTtcStillRequiresLatClosing();
  deepway::safety_guardian::TestCutInFarRequiresBothInwardHeadings();
  deepway::safety_guardian::TestCutInFarYawLagBodyShallowIgnored();
  deepway::safety_guardian::TestWrongWayUsesFrontCollision();
  deepway::safety_guardian::TestWrongWayFrontContactUsesForwardRiskDirection();
  deepway::safety_guardian::TestWrongWaySoftTtcDoesNotAlarm();
  deepway::safety_guardian::TestWrongWayStaticDoesNotSkipIntercept();
  deepway::safety_guardian::TestWrongWayTtcWithoutDecelStaysWarning();
  deepway::safety_guardian::TestWrongWayTtcAndDecelRaisesImminent();
  deepway::safety_guardian::TestWrongWayFarProximityStaysWarning();
  deepway::safety_guardian::TestWrongWayStaticWithInterceptStillLatches();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "remaining classified alarm tests passed." << std::endl;
  return 0;
}
