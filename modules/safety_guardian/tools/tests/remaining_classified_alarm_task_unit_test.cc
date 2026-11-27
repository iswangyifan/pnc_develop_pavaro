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
#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"
#include "tasks/risk/collision/side_vru_alarm_task.h"
#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"
#include "tasks/stages/risk_assessment_task.h"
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
  config.ego_geometry.ego_half_width_m = 1.3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.classified_risk.wrong_way_vehicle.enabled = true;
  config.classified_risk.wrong_way_vehicle.min_heading_diff_deg = 150.0;
  config.classified_risk.wrong_way_vehicle.min_speed_mps = 1.0;
  config.classified_risk.wrong_way_vehicle.ttc_sec = 3.0;
  config.classified_risk.wrong_way_vehicle.hard_brake_decel_mps2 = 3.0;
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

// Constant-kappa arc in the path-start frame (+kappa → +y). Optional extra
// lateral ramp (start-frame y) models LC on a curve / silent follow shift.
void FillConstantKappaPath(Frame* frame, double kappa, double s_max_m,
                           double extra_lateral_m = 0.0) {
  SetEgoSpeed(frame, 5.0);
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.lane_change_status = 0;
  primary->planning.turn_signal = 0;
  primary->planning.trajectory.clear();
  constexpr double kStepM = 2.0;
  for (double s = 0.0; s <= s_max_m + 1.0e-6; s += kStepM) {
    WorldModelTrajectoryPoint point;
    point.s = s;
    point.kappa = kappa;
    const double extra =
        (s_max_m > 1.0e-6) ? extra_lateral_m * (s / s_max_m) : 0.0;
    if (std::fabs(kappa) < 1.0e-9) {
      point.x = s;
      point.y = extra;
      point.theta = 0.0;
    } else {
      point.x = std::sin(kappa * s) / kappa;
      point.y = (1.0 - std::cos(kappa * s)) / kappa + extra;
      point.theta = kappa * s;
    }
    primary->planning.trajectory.push_back(point);
  }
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

// Straight ego predicted time trajectory along +x for wrong-way coverage.
void SetEgoPredictedStraight(Frame* frame, double horizon_sec = 3.0,
                             double speed_mps = 10.0) {
  auto* traj = &frame->mutable_ego_model()->ego_predicted_trajectory;
  traj->Clear();
  traj->trajectory_valid = true;
  traj->path_valid = true;
  traj->horizon_sec = horizon_sec;
  traj->sample_dt_sec = 0.5;
  for (double t = 0.0; t <= horizon_sec + 1.0e-6; t += 0.5) {
    EgoPredictedTrajectorySample sample;
    sample.relative_time = t;
    sample.path_s = speed_mps * t;
    sample.x = sample.path_s;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.v = speed_mps;
    traj->trajectory_samples.push_back(sample);
  }
}

// Opposite vehicle current box. With ego heading 0 @ (s,0) and obs heading π,
// half_y = width/2. center_y = y → overlap = intersection with ±ego_half_width.
void PlaceOncomingCurrentBox(WorldModelObstacle* obstacle, double y_m,
                             double width_m = 2.0, double length_m = 5.0,
                             double x_m = 20.0) {
  obstacle->x = x_m;
  obstacle->y = y_m;
  obstacle->width = width_m;
  obstacle->length = length_m;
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
  // Camera bit so rear-fast does not treat the fixture as radar-only/unset.
  obstacle.fusion_state = 32;
  return obstacle;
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

RiskSeverity SideVruGapSeverity(double vel_y_rel, bool left, bool with_collision,
                                 double max_depart_mps, bool is_static) {
  auto config = MakeConfig();
  config.classified_risk.side_vru.consecutive_frames = 1;
  config.classified_risk.side_vru.imminent_gap_max_lat_departing_mps =
      max_depart_mps;
  SideVruAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, 5.0);
  auto obstacle = MakeVru(591);
  if (left) {
    PlaceLeftHighRisk(&obstacle);
  } else {
    obstacle.region.ego_right_high_risk_area = true;
  }
  const double side_sign = left ? 1.0 : -1.0;
  obstacle.sl_coordinate.SL_l = side_sign * (
      config.ego_geometry.ego_half_width_m + obstacle.width * 0.5 + 0.2);
  obstacle.y = obstacle.sl_coordinate.SL_l;
  obstacle.vel_y_rel = vel_y_rel;
  obstacle.is_static = is_static;
  if (with_collision) {
    SetBodyCollision(&obstacle,
                     left ? CollisionContactRegion::LEFT
                          : CollisionContactRegion::RIGHT,
                     0.8);
  }
  AddProcessed(&frame, obstacle);
  if (!RunTimes(&task, &frame, 1)) {
    return RiskSeverity::NONE;
  }
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  if (evidence == nullptr) {
    return RiskSeverity::NONE;
  }
  return evidence->severity;
}

void TestSideVruGapRequiresSlowLateralDepart() {
  ExpectTrue(SideVruGapSeverity(1.0, true, false, 0.5, false) ==
                 RiskSeverity::WARNING,
             "left VRU departing 1.0 m/s must not take imminent_gap");
  ExpectTrue(SideVruGapSeverity(0.5, true, false, 0.5, false) ==
                 RiskSeverity::IMMINENT,
             "left VRU departing exactly 0.5 m/s still takes imminent_gap");
  ExpectTrue(SideVruGapSeverity(-1.0, true, false, 0.5, false) ==
                 RiskSeverity::IMMINENT,
             "left VRU closing still takes imminent_gap");
  ExpectTrue(SideVruGapSeverity(-1.0, false, false, 0.5, false) ==
                 RiskSeverity::WARNING,
             "right VRU departing 1.0 m/s must not take imminent_gap");
  ExpectTrue(SideVruGapSeverity(1.0, true, true, 0.5, false) ==
                 RiskSeverity::IMMINENT,
             "side-collision TTC still upgrades while departing fast");
  ExpectTrue(SideVruGapSeverity(1.0, true, false, 0.5, true) ==
                 RiskSeverity::IMMINENT,
             "static VRU ignores residual vel_y_rel on the gap arm");
  ExpectTrue(SideVruGapSeverity(1.0, true, false, -1.0, false) ==
                 RiskSeverity::IMMINENT,
             "negative departing ceiling disables the gap gate");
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
  ExpectTrue(SideVruLonSeverity(0.5, ahead_x, -1.0) == RiskSeverity::IMMINENT,
             "VRU ahead while ego closes in still upgrades");
  ExpectTrue(SideVruLonSeverity(0.5, ahead_x, 0.5) == RiskSeverity::IMMINENT,
             "gap opening at exactly the threshold still upgrades");
  ExpectTrue(SideVruLonSeverity(0.5, 0.0, 5.0) == RiskSeverity::IMMINENT,
             "VRU alongside the body is never vetoed by its speed");
  ExpectTrue(SideVruLonSeverity(-1.0, ahead_x, 2.0) == RiskSeverity::IMMINENT,
             "negative min_lon_departing_mps disables the veto");
}

// coll_ttc < 0 leaves the body collision unset. Heading 0, so the front edge
// is center_x + length/2. Gap uses 0/5/15/30 kph → 0.30/0.30/0.35/0.50.
RiskSeverity SideVruRearTierSeverity(double center_x, double gap_m,
                                     double length_m, double coll_ttc,
                                     double ego_speed_mps) {
  auto config = MakeConfig();
  config.classified_risk.side_vru.imminent_ttc_coll_sec = 1.0;
  config.classified_risk.side_vru.imminent_gap_m = 0.50;
  config.classified_risk.side_vru.imminent_gap_speed_kph = {0.0, 5.0, 15.0,
                                                           30.0};
  config.classified_risk.side_vru.imminent_gap_m_by_speed = {0.30, 0.30, 0.35,
                                                            0.50};
  config.classified_risk.side_vru.imminent_ttc_coll_before_tractor_rear_sec =
      0.8;
  SideVruAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  SetEgoSpeed(&frame, ego_speed_mps);
  auto obstacle = MakeVru(593);
  PlaceLeftHighRisk(&obstacle);
  obstacle.length = length_m;
  obstacle.x = center_x;
  obstacle.sl_coordinate.SL_l =
      config.ego_geometry.ego_half_width_m + obstacle.width * 0.5 + gap_m;
  obstacle.y = obstacle.sl_coordinate.SL_l;
  obstacle.vel_x_rel = 0.0;
  if (coll_ttc >= 0.0) {
    SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, coll_ttc);
  }
  AddProcessed(&frame, obstacle);
  if (!RunTimes(&task, &frame, 3)) {
    return RiskSeverity::NONE;
  }
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  if (evidence == nullptr) {
    return RiskSeverity::NONE;
  }
  return evidence->severity;
}

void TestSideVruBehindImmRearCapsWarning() {
  const auto config = MakeConfig();
  const double tractor_rear = -config.ego_geometry.ego_rear_offset_m;
  // length 0.6 → front = center + 0.3, still aft of the tractor rear.
  const double behind_x = tractor_rear - 2.0;
  // front = center + 0.3 = tractor_rear + 0.05.
  const double just_past_x = tractor_rear - 0.25;
  // 5 kph is on the 0.30 m knot and above min_ego_speed.
  const double low_speed_mps = 5.0 / 3.6;
  const double speed_30_kph_mps = 30.0 / 3.6;
  ExpectTrue(SideVruRearTierSeverity(behind_x, /*gap_m=*/0.20, /*length_m=*/0.6,
                                     /*coll_ttc=*/-1.0, low_speed_mps) ==
                 RiskSeverity::IMMINENT,
             "VRU behind tractor rear with gap 0.20 at 5 kph is IMM");
  ExpectTrue(
      SideVruRearTierSeverity(just_past_x, /*gap_m=*/0.20, /*length_m=*/0.6,
                              /*coll_ttc=*/-1.0, low_speed_mps) ==
          RiskSeverity::IMMINENT,
      "VRU past tractor rear with gap 0.20 at 5 kph is IMM");
  ExpectTrue(SideVruRearTierSeverity(behind_x, /*gap_m=*/0.40, /*length_m=*/0.6,
                                     /*coll_ttc=*/-1.0, low_speed_mps) ==
                 RiskSeverity::WARNING,
             "VRU behind tractor rear with gap 0.40 at 5 kph stays WARNING");
  ExpectTrue(
      SideVruRearTierSeverity(just_past_x, /*gap_m=*/0.40, /*length_m=*/0.6,
                              /*coll_ttc=*/-1.0, low_speed_mps) ==
          RiskSeverity::WARNING,
      "VRU past tractor rear with gap 0.40 at 5 kph stays WARNING");
  ExpectTrue(SideVruRearTierSeverity(behind_x, /*gap_m=*/0.40, /*length_m=*/0.6,
                                     /*coll_ttc=*/-1.0, speed_30_kph_mps) ==
                 RiskSeverity::IMMINENT,
             "VRU behind tractor rear with gap 0.40 at 30 kph is IMM");
  ExpectTrue(
      SideVruRearTierSeverity(just_past_x, /*gap_m=*/0.40, /*length_m=*/0.6,
                              /*coll_ttc=*/-1.0, speed_30_kph_mps) ==
          RiskSeverity::IMMINENT,
      "VRU past tractor rear with gap 0.40 at 30 kph is IMM");
  // Gap above the table so only the collision TTC can upgrade. 5 m/s is
  // about 18 kph, where the table is between 0.35 and 0.50.
  ExpectTrue(SideVruRearTierSeverity(behind_x, /*gap_m=*/0.60, /*length_m=*/0.6,
                                     /*coll_ttc=*/0.9, /*ego_speed_mps=*/5.0) ==
                 RiskSeverity::WARNING,
             "VRU behind tractor rear with coll TTC 0.9 stays WARNING");
  ExpectTrue(SideVruRearTierSeverity(behind_x, /*gap_m=*/0.60, /*length_m=*/0.6,
                                     /*coll_ttc=*/0.7, /*ego_speed_mps=*/5.0) ==
                 RiskSeverity::IMMINENT,
             "VRU behind tractor rear with coll TTC 0.7 upgrades");
  ExpectTrue(
      SideVruRearTierSeverity(just_past_x, /*gap_m=*/0.60, /*length_m=*/0.6,
                              /*coll_ttc=*/0.9, /*ego_speed_mps=*/5.0) ==
          RiskSeverity::IMMINENT,
      "VRU past tractor rear with coll TTC 0.9 upgrades");
}

// Cut-out (reuse side_squeeze.cutout_*): lon overlap + ego faster + low lat
// → gap-IMM and coll-IMM both need gap ≤ min(imminent_gap, confirm=0.30).
void TestSideVruCutoutTightensGapImminent() {
  auto config = MakeConfig();
  config.classified_risk.side_vru.consecutive_frames = 1;
  config.classified_risk.side_vru.imminent_gap_m = 0.50;
  config.classified_risk.side_vru.imminent_ttc_coll_sec = 2.0;
  config.classified_risk.side_squeeze.cutout_side_coll_confirm_gap_m = 0.30;
  config.classified_risk.side_squeeze.cutout_min_rel_lon_speed_mps = 2.0;
  config.classified_risk.side_squeeze.cutout_max_obs_lat_speed_mps = 0.4;
  const double ego_front = config.ego_geometry.ego_front_offset_m;
  const double obs_l = 3.0;

  auto make_cutout_vru = [&](uint32_t id, double gap) {
    auto obstacle = MakeVru(id);
    PlaceLeftHighRisk(&obstacle);
    obstacle.length = obs_l;
    // rear≈4.5 < ego_front(6), front≈7.5 → lon overlap; rear past tractor.
    obstacle.x = ego_front;
    obstacle.is_static = true;
    obstacle.vx = 0.0;
    obstacle.vy = 0.0;
    obstacle.vel_y_rel = 0.0;
    obstacle.history_speed_mps = 0.0;
    obstacle.sl_coordinate.SL_l = config.ego_geometry.ego_half_width_m +
                                  obstacle.width * 0.5 + gap;
    obstacle.y = obstacle.sl_coordinate.SL_l;
    return obstacle;
  };

  {
    SideVruAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoSpeed(&frame, 5.0);
    AddProcessed(&frame, make_cutout_vru(595, 0.44));
    ExpectTrue(RunTimes(&task, &frame, 1), "VRU cutout gap 0.44 execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "cutout gap 0.44 only WARN (confirm 0.30)");
  }
  {
    SideVruAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoSpeed(&frame, 5.0);
    AddProcessed(&frame, make_cutout_vru(596, 0.25));
    ExpectTrue(RunTimes(&task, &frame, 1), "VRU cutout gap 0.25 execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
    ExpectTrue(
        evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
        "cutout gap<=0.30 still IMM");
  }
  {
    // Side coll + tight TTC, but ContourGap still above confirm → WARN.
    SideVruAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoSpeed(&frame, 5.0);
    auto obstacle = make_cutout_vru(597, 0.44);
    SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 0.5);
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 1), "VRU cutout coll gap 0.44 execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
    ExpectTrue(
        evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
        "cutout coll with gap 0.44 demotes to WARN");
  }
  {
    SideVruAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoSpeed(&frame, 5.0);
    auto obstacle = make_cutout_vru(598, 0.25);
    SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 0.5);
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 1), "VRU cutout coll gap 0.25 execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
    ExpectTrue(
        evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
        "cutout coll with gap<=0.30 still IMM");
  }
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
  alarms.front_veh_collision_warn.active = true;
  alarms.front_vru_collision_warn.active = true;
  alarms.front_warn.active = true;
  alarms.left_warn.active = true;

  // id 71: rear + squeeze → clear squeeze
  InjectCollisionEvidence(&ledger, RiskType::REAR_FAST_APPROACH, 71);
  InjectNearEvidence(&ledger, RiskType::SIDE_SQUEEZE, 71);
  // id 80: squeeze + front_veh → clear front_veh
  InjectNearEvidence(&ledger, RiskType::SIDE_SQUEEZE, 80);
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VEHICLE, 80);
  // id 90: squeeze + front_vru → clear front_vru
  InjectNearEvidence(&ledger, RiskType::SIDE_SQUEEZE, 90);
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VRU, 90);
  // id 99: front alone → keep (no shared higher priority)
  InjectCollisionEvidence(&ledger, RiskType::FRONT_VEHICLE, 99);

  classified_alarm::SuppressSameIdClassifiedHmiAlarms(&alarms, ledger);

  ExpectTrue(alarms.rear_fast_approach_veh_warn.active,
             "rear lamp must stay on");
  ExpectTrue(!alarms.side_squeeze_warn.active,
             "same-id rear must clear squeeze lamp");
  ExpectTrue(!alarms.front_veh_collision_warn.active,
             "same-id squeeze must clear front veh lamp");
  ExpectTrue(!alarms.front_vru_collision_warn.active,
             "same-id squeeze must clear front vru lamp");
  ExpectTrue(!alarms.front_warn.active,
             "front_warn clears when suppressed front lamps clear");
  ExpectTrue(alarms.left_warn.active, "side direction lamps must stay");
  ExpectTrue(ledger.evidences().size() == 7,
             "post-pass must not drop ledger evidences");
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

void TestRearFastApproachingDropsRadarOnlyOrUnsetFusion() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  for (const int32_t fusion_state : {0, 2}) {
    Frame frame = MakeFrame();
    SetLaneChange(&frame, TestLaneChangeSide::kLeft);
    auto obstacle = MakeVehicle(700 + static_cast<uint32_t>(fusion_state));
    obstacle.fusion_state = fusion_state;
    obstacle.is_debug_obstacle = 1;
    obstacle.region.ego_rear_area = true;
    obstacle.vel_x_rel = 8.0;
    obstacle.sl_coordinate.SL_s = -10.0;
    PlaceRearSide(&obstacle, true);
    AddProcessed(&frame, obstacle);

    ExpectTrue(RunTimes(&task, &frame, 3),
               "rear fast radar/unset fusion execute");
    ExpectTrue(!frame.safety_codriver_model()
                    .alarms.rear_fast_approach_veh_warn.active,
               "fusion_state 0/2 must not trigger rear-fast alarm/control");
    ExpectTrue(FindClassified(frame, RiskType::REAR_FAST_APPROACH) == nullptr,
               "fusion_state 0/2 must not write REAR_FAST_APPROACH evidence");
  }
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left lane change should light left only");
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

void TestRearFastApproachingImminentTtcStaysWarningWhenUpgradeOff() {
  auto config = MakeConfig();
  config.classified_risk.rear_fast_approaching.upgrade_enabled = false;
  config.classified_risk.rear_fast_approaching.imminent_ttc_coll_sec = 2.0;
  RearFastApproachingAlarmTask task(MakeInjector(config));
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
             "upgrade off keeps WARNING with imminent collision TTC");
}

void TestRearFastApproachingUpgradeRaisesImminent() {
  auto config = MakeConfig();
  config.classified_risk.rear_fast_approaching.upgrade_enabled = true;
  config.classified_risk.rear_fast_approaching.imminent_ttc_coll_sec = 2.0;
  RearFastApproachingAlarmTask task(MakeInjector(config));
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
  obstacle.collision_info.ttc_sec = 1.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear coll upgrade execute");
  const auto* evidence = FindClassified(frame, RiskType::REAR_FAST_APPROACH);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "upgrade on raises IMMINENT when collision TTC is tight");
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active,
             "right prepare should light right only");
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left path should light left only");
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

void TestRearFastApproachingCurveFollowDoesNotLatch() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  // kappa=0.02 → mean |y| in [5,40] is large, but kappa residual ~0.
  FillConstantKappaPath(&frame, 0.02, 40.0, 0.0);
  auto obstacle = MakeClosingRearVehicle(86);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear curve-follow execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "pure curve follow must not invent a path deviation side");
  ExpectTrue(FindClassified(frame, RiskType::REAR_FAST_APPROACH) == nullptr,
             "curve follow must not write rear-fast evidence");
}

void TestRearFastApproachingCurvePlusLateralLatches() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  FillConstantKappaPath(&frame, 0.02, 40.0, 2.0 /*extra left*/);
  auto obstacle = MakeClosingRearVehicle(87);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear curve+LC execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "curve plus net left shift should latch path side");
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "curve+left residual should light left only");
}

void TestRearFastApproachingSilentFollowShiftLatchesWithoutLeadCue() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  // Straight net left shift, no turn_signal / no lead maneuver: path cue only.
  FillConstantKappaPath(&frame, 0.0, 40.0, 2.5);
  auto obstacle = MakeClosingRearVehicle(88);
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear silent-follow-shift execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "silent follow lateral shift must latch via path residual");
  ExpectTrue(FindClassified(frame, RiskType::REAR_FAST_APPROACH) != nullptr &&
                 FindClassified(frame, RiskType::REAR_FAST_APPROACH)
                         ->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_LEFT,
             "silent left shift forbids left without lead/signal cue");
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left turn signal should light left only");
}

void TestRearFastApproachingCyclistLatches() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(MakeChassisTurnInput(true, false));
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  auto obstacle = MakeClosingRearVehicle(79);
  obstacle.type = WorldModelObstacle::ObstacleType::BICYCLE;
  obstacle.length = 1.8;
  obstacle.width = 0.6;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear cyclist execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "rear bicycle with TTC < 3s should latch");
}

void TestRearFastApproachingMotorcycleLatches() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(MakeChassisTurnInput(true, false));
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  auto obstacle = MakeClosingRearVehicle(80);
  obstacle.sub_type = WorldModelObstacle::ObstacleSubType::ST_MOTORCYCLE;
  obstacle.length = 2.0;
  obstacle.width = 0.8;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear motorcycle execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "rear motorcycle with TTC < 3s should latch");
}

void TestRearFastApproachingIgnoresPedestrian() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame(MakeChassisTurnInput(true, false));
  SetLaneChange(&frame, TestLaneChangeSide::kNone);
  auto obstacle = MakeClosingRearVehicle(81);
  obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  obstacle.sub_type = WorldModelObstacle::ObstacleSubType::ST_PEDESTRIAN;
  obstacle.length = 0.6;
  obstacle.width = 0.6;
  PlaceRearSide(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear pedestrian execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "rear pedestrian should not latch rear fast approach");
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active,
             "right planning signal should light right only");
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "lead left LC should light left only");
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active,
             "lead right signal should light right only");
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
  ExpectTrue(!frame.safety_codriver_model().alarms.rear_warn.active &&
                 frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left lane press should light left only");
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

void TestWrongWayVehicleLatches() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetEgoPredictedStraight(&frame);
  auto obstacle = MakeVehicle(111);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.heading = M_PI;
  obstacle.vx = 8.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 2.0);
  // y=0, width=2 → overlap 2.0 / 2.6 ≈ 77% ≥ 20%.
  PlaceOncomingCurrentBox(&obstacle, 0.0);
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

void TestWrongWayImminentRequiresFrontDrivingAreaAndCoverage() {
  auto config = MakeConfig();
  config.classified_risk.wrong_way_vehicle.upgrade_enabled = true;
  config.classified_risk.wrong_way_vehicle.min_imminent_overlap_ratio = 0.20;
  config.ego_geometry.ego_half_width_m = 1.3;  // width 2.6 → 20% = 0.52 m

  {
    WrongWayVehicleAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoPredictedStraight(&frame);
    auto obstacle = MakeVehicle(28983);
    obstacle.tracking_times = 10;
    obstacle.region.front_driving_area = false;
    obstacle.heading = M_PI;
    obstacle.vx = -8.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.5);
    PlaceOncomingCurrentBox(&obstacle, 0.0);  // high coverage, still WARN
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "front-contact-only wrong-way");
    const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "FRONT/FL/FR without front_driving_area stays WARNING");
    ExpectTrue(frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
               "front-contact-only still latches HMI");
  }
  {
    WrongWayVehicleAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoPredictedStraight(&frame);
    auto obstacle = MakeVehicle(28984);
    obstacle.tracking_times = 10;
    obstacle.region.front_driving_area = true;
    obstacle.heading = M_PI;
    obstacle.vx = -8.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.5);
    // y=2.0, width=2 → overlap 0.3 / 2.6 ≈ 0.115 < 0.20
    PlaceOncomingCurrentBox(&obstacle, 2.0);
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "low-coverage wrong-way");
    const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "overlap below 20% of ego width stays WARNING");
  }
  {
    WrongWayVehicleAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    // No predicted time trajectory → coverage gate fails.
    auto obstacle = MakeVehicle(28985);
    obstacle.tracking_times = 10;
    obstacle.region.front_driving_area = true;
    obstacle.heading = M_PI;
    obstacle.vx = -8.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.5);
    PlaceOncomingCurrentBox(&obstacle, 0.0);
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "missing ego traj wrong-way");
    const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "missing ego predicted traj stays WARNING");
  }
  {
    WrongWayVehicleAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    SetEgoPredictedStraight(&frame);
    auto obstacle = MakeVehicle(28986);
    obstacle.tracking_times = 10;
    obstacle.region.front_driving_area = true;
    obstacle.heading = M_PI;
    obstacle.vx = -8.0;
    SetBodyCollision(&obstacle, CollisionContactRegion::FRONT, 1.5);
    // y=1.78, width=2 → overlap 0.52 / 2.6 = 0.20 exactly
    PlaceOncomingCurrentBox(&obstacle, 1.78);
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "coverage-ok wrong-way");
    const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
               "front_driving_area + coverage>=20% + Grade can IMM");
  }
  ExpectTrue(classified_alarm::AllowsWrongWayUpgrade(
                 nullptr, config.classified_risk.wrong_way_vehicle),
             "AllowsWrongWayUpgrade only checks upgrade_enabled");
}

void TestWrongWayUpgradeSwitchAlsoGatesObserverConfirmation() {
  for (bool upgrade_enabled : {false, true}) {
    SafetyGuardianConfig config;
    config.classified_risk.wrong_way_vehicle.upgrade_enabled = upgrade_enabled;
    config.classified_risk.front_vru_collision.upgrade_enabled = upgrade_enabled;
    config.classified_risk.side_vru.upgrade_enabled = upgrade_enabled;
    config.classified_risk.rear_fast_approaching.upgrade_enabled =
        upgrade_enabled;
    config.planning_monitor.road_departure_upgrade_enabled = upgrade_enabled;
    config.planning_monitor.sway_upgrade_enabled = upgrade_enabled;
    config.platoon_safety.observer_emergency_confirm_enabled = true;
    RiskAssessmentTask task(MakeInjector(config));
    InputSnapshot input;
    input.chassis_snapshot.mutable_vehicle_body_info()
        ->set_emergency_light_signal(true);
    Frame frame = MakeFrame(input);
    auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
    for (RiskType type :
         {RiskType::WRONG_WAY, RiskType::EGO_ROAD_DEPARTURE, RiskType::EGO_SWAY,
          RiskType::FRONT_VEHICLE, RiskType::FRONT_VRU, RiskType::SIDE_VRU,
          RiskType::REAR_FAST_APPROACH}) {
      RiskEvidence evidence;
      evidence.type = type;
      evidence.severity = RiskSeverity::WARNING;
      if (type == RiskType::SIDE_VRU || type == RiskType::REAR_FAST_APPROACH) {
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
    const auto* rear_fast = FindClassified(frame, RiskType::REAR_FAST_APPROACH);
    ExpectTrue(rear_fast != nullptr && rear_fast->severity == expected &&
                   rear_fast->upgraded_by_observer_emergency ==
                       upgrade_enabled &&
                   rear_fast->suggested_action.lateral_not_action ==
                       LateralNotAction::NOT_LEFT,
               "observer confirmation respects the rear-fast upgrade switch");
    const auto* front_vru = FindClassified(frame, RiskType::FRONT_VRU);
    ExpectTrue(front_vru != nullptr && front_vru->severity == expected &&
                   front_vru->upgraded_by_observer_emergency == upgrade_enabled,
               "observer confirmation respects the front vru upgrade switch");
    const auto* front = FindClassified(frame, RiskType::FRONT_VEHICLE);
    ExpectTrue(front != nullptr && front->severity == RiskSeverity::IMMINENT,
               "front-vru upgrade switch leaves other risk upgrades available");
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

void TestObserverRearContactBlocksUpgrade() {
  SafetyGuardianConfig config;
  config.platoon_safety.observer_emergency_confirm_enabled = true;
  RiskAssessmentTask task(MakeInjector(config));
  InputSnapshot input;
  input.chassis_snapshot.mutable_vehicle_body_info()
      ->set_emergency_light_signal(true);
  Frame frame = MakeFrame(input);
  WorldModelObstacle obstacle;
  obstacle.id = 1;
  obstacle.x = 5.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR, /*ttc_sec=*/1.0);
  AddProcessedRaw(&frame, obstacle);

  auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = RiskSeverity::WARNING;
  ObstacleCollisionDetails details;
  details.obstacle_id = 1;
  details.target_id = "1";
  details.direction = RiskDirection::FRONT;
  evidence.details = details;
  ledger->AddEvidence(evidence);

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "rear-contact observer execute");
  const auto* front = FindClassified(frame, RiskType::FRONT_VEHICLE);
  ExpectTrue(front != nullptr && front->severity == RiskSeverity::WARNING &&
                 !front->upgraded_by_observer_emergency,
             "rear-contact FRONT WARNING does not upgrade via observer");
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
  // Below imminent_ttc_coll (2.0), but REAR_LEFT is not a side contact.
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR_LEFT, 1.8);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru rear-left execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "high-risk should latch even without side-contact IMM");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "REAR_LEFT is not a side contact; tight TTC must not raise IMM");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active,
             "left high-risk lights left_warn");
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

static int RunLegacyMain(int argc, char** argv) {
  if (argc > 1 && std::string(argv[1]) == "--wrong-way-direction-only") {
    deepway::safety_guardian::TestWrongWayFrontContactUsesForwardRiskDirection();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--wrong-way-speed-only") {
    deepway::safety_guardian::TestWrongWayImminentRequiresFrontDrivingAreaAndCoverage();
    deepway::safety_guardian::TestWrongWayUpgradeDisabledKeepsWarning();
    deepway::safety_guardian::TestWrongWayUpgradeSwitchAlsoGatesObserverConfirmation();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--gap-only") {
    deepway::safety_guardian::TestSideVruGapWithoutClosingSpeed();
    deepway::safety_guardian::TestSideVruGapRequiresSlowLateralDepart();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  if (argc > 1 && std::string(argv[1]) == "--side-vru-imm-rear-only") {
    deepway::safety_guardian::TestSideVruBehindImmRearCapsWarning();
    deepway::safety_guardian::TestSideVruLonDepartingCapsWarning();
    deepway::safety_guardian::TestSideVruGapWithoutClosingSpeed();
    deepway::safety_guardian::TestSideVruCutoutTightensGapImminent();
    return deepway::safety_guardian::g_failures == 0 ? 0 : 1;
  }
  deepway::safety_guardian::TestSideVruGapWithoutClosingSpeed();
  deepway::safety_guardian::TestSideVruGapRequiresSlowLateralDepart();
  deepway::safety_guardian::TestSideVruLonDepartingCapsWarning();
  deepway::safety_guardian::TestSideVruBehindImmRearCapsWarning();
  deepway::safety_guardian::TestSideVruCutoutTightensGapImminent();
  deepway::safety_guardian::TestSideVruUpgradeDisabledKeepsWarning();
  deepway::safety_guardian::TestSideVruLatches();
  deepway::safety_guardian::TestSideVruIgnoresVehicle();
  deepway::safety_guardian::TestSideVruIgnoresFreightLabeledAsPedestrian();
  deepway::safety_guardian::TestSideVruDoesNotFilterDebugObstacle();
  deepway::safety_guardian::TestSameIdSqueezeKeepsRearLampAtTaskLevel();
  deepway::safety_guardian::TestOtherIdSqueezeDoesNotSuppressRearFastApproach();
  deepway::safety_guardian::TestSuppressSameIdClassifiedHmiAlarms();
  deepway::safety_guardian::TestSuppressSameIdFrontVehClearsFrontWarn();
  deepway::safety_guardian::TestRearFastApproachingStoppedEgoIgnored();
  deepway::safety_guardian::TestRearFastApproachingDropsRadarOnlyOrUnsetFusion();
  deepway::safety_guardian::TestRearFastApproachingByGapTtc();
  deepway::safety_guardian::TestRearFastApproachingImminentTtcStaysWarningWhenUpgradeOff();
  deepway::safety_guardian::TestRearFastApproachingUpgradeRaisesImminent();
  deepway::safety_guardian::TestRearFastApproachingByTtc();
  deepway::safety_guardian::TestRearApproachGapUsesRearBumperToFront();
  deepway::safety_guardian::TestRearFastApproachingPathSideWithoutStatusLatches();
  deepway::safety_guardian::TestRearFastApproachingWithoutPathSideIgnored();
  deepway::safety_guardian::TestRearFastApproachingCurveFollowDoesNotLatch();
  deepway::safety_guardian::TestRearFastApproachingCurvePlusLateralLatches();
  deepway::safety_guardian::TestRearFastApproachingSilentFollowShiftLatchesWithoutLeadCue();
  deepway::safety_guardian::TestRearFastApproachingByTurnSignal();
  deepway::safety_guardian::TestRearFastApproachingCyclistLatches();
  deepway::safety_guardian::TestRearFastApproachingMotorcycleLatches();
  deepway::safety_guardian::TestRearFastApproachingIgnoresPedestrian();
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
  deepway::safety_guardian::TestWrongWayVehicleLatches();
  deepway::safety_guardian::TestWrongWayUpgradeDisabledKeepsWarning();
  deepway::safety_guardian::TestWrongWayImminentRequiresFrontDrivingAreaAndCoverage();
  deepway::safety_guardian::TestWrongWayUpgradeSwitchAlsoGatesObserverConfirmation();
  deepway::safety_guardian::TestObserverConfirmViaLeadSafeStopReqOrHazard();
  deepway::safety_guardian::TestObserverRearContactBlocksUpgrade();
  deepway::safety_guardian::TestWrongWaySameDirectionIgnored();
  deepway::safety_guardian::TestWrongWaySlowIgnored();
  deepway::safety_guardian::TestRearCollisionTtcWithoutRearArea();
  deepway::safety_guardian::TestSideVruUsesLeftCollision();
  deepway::safety_guardian::TestSideVruHighRiskWithCollisionLightsLeft();
  deepway::safety_guardian::TestSideVruRearLeftCollisionWithHighRisk();
  deepway::safety_guardian::TestSideVruIgnoresWideAreaOnly();
  deepway::safety_guardian::TestSideVruIgnoresLowEgoSpeed();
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

TEST(remaining_classified_alarm_task_unit_test, Default) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char* args[] = {arg0, nullptr};
  EXPECT_EQ(RunLegacyMain(1, args), 0);
}

TEST(remaining_classified_alarm_task_unit_test, ModeWrongWayDirectionOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--wrong-way-direction-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(remaining_classified_alarm_task_unit_test, ModeWrongWaySpeedOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--wrong-way-speed-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(remaining_classified_alarm_task_unit_test, ModeGapOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--gap-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

TEST(remaining_classified_alarm_task_unit_test, ModeSideVruImmRearOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--side-vru-imm-rear-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

