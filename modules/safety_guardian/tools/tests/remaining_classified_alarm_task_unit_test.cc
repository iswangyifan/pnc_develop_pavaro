/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/multiple_vru_alarm_task.h"
#include "tasks/risk/collision/potential_cut_in_alarm_task.h"
#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"
#include "tasks/risk/collision/side_vru_alarm_task.h"
#include "tasks/risk/collision/vru_abnormal_behavior_alarm_task.h"
#include "tasks/risk/collision/wrong_way_vehicle_alarm_task.h"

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
  config.classified_risk.rear_fast_approaching.enabled = true;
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
  config.classified_risk.potential_cut_in.enabled = true;
  config.classified_risk.potential_cut_in.min_lat_closing_mps = 0.3;
  config.classified_risk.potential_cut_in.min_speed_mps = 1.0;
  config.classified_risk.potential_cut_in.same_direction_heading_deg = 60.0;
  config.classified_risk.potential_cut_in.consecutive_frames = 3;
  config.classified_risk.potential_cut_in.warning_ttc_lat_sec = 3.0;
  config.classified_risk.potential_cut_in.warning_arrival_thw_sec = 3.0;
  config.classified_risk.potential_cut_in.imminent_ttc_lat_sec = 1.5;
  config.classified_risk.potential_cut_in.critical_ttc_lat_sec = 0.8;
  config.classified_risk.potential_cut_in.imminent_ttc_coll_sec = 1.5;
  config.classified_risk.potential_cut_in.critical_ttc_coll_sec = 0.8;
  config.ego_region_map.ego_half_width_m = 1.3;
  config.ego_region_map.ego_front_offset_m = 6.0;
  config.classified_risk.wrong_way_vehicle.enabled = true;
  config.classified_risk.wrong_way_vehicle.min_heading_diff_deg = 150.0;
  config.classified_risk.wrong_way_vehicle.min_speed_mps = 1.0;
  config.classified_risk.wrong_way_vehicle.ttc_sec = 3.0;
  config.classified_risk.wrong_way_vehicle.hard_brake_decel_mps2 = 3.0;
  config.classified_risk.wrong_way_vehicle.critical_decel_mps2 = 5.0;
  config.classified_risk.wrong_way_vehicle.hard_brake_distance_m = 40.0;
  config.classified_risk.wrong_way_vehicle.imminent_ttc_sec = 1.5;
  config.classified_risk.wrong_way_vehicle.critical_ttc_sec = 0.8;
  config.classified_risk.wrong_way_vehicle.consecutive_frames = 3;
  return config;
}

Frame MakeFrame() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  return frame;
}

enum class TestLaneChangeSide { kNone = 0, kLeft = 1, kRight = 2 };

void SetLaneChange(Frame* frame, TestLaneChangeSide side,
                   uint32_t status = 3 /*LANE_CHANGE*/) {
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

void AddProcessed(Frame* frame, const WorldModelObstacle& obstacle) {
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

void SetBodyCollision(WorldModelObstacle* obstacle,
                      CollisionContactRegion region, double ttc_sec) {
  obstacle->collision_info.evaluated = true;
  obstacle->collision_info.has_collision = true;
  obstacle->collision_info.contact_region = region;
  obstacle->collision_info.ttc_sec = ttc_sec;
  obstacle->collision_info.contact_body = "TRACTOR";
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

void TestSideVruLatches() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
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
  ExpectTrue(evidence != nullptr && ForbidsLeft(evidence->suggested_action.lateral_not_action) &&
                 !ForbidsRight(evidence->suggested_action.lateral_not_action) && !ForbidsBrake(evidence->suggested_action.lon_not_action) &&
                 evidence->severity == RiskSeverity::WARNING,
             "high-risk presence is WARNING with left forbid");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left high-risk vru must light left_warn only");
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
  auto obstacle = MakeVru(64);
  obstacle.sub_type = WorldModelObstacle::ObstacleSubType::ST_PEDESTRIAN;
  obstacle.is_debug_obstacle = 2;
  obstacle.region.ego_right_high_risk_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru debug2 execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "is_debug_obstacle=2 should still trigger classified warnings");
}

void TestRearFastApproachingByGapTtc() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kLeft);
  auto obstacle = MakeVehicle(71);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -10.0;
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
  ExpectTrue(evidence != nullptr && ForbidsBrake(evidence->suggested_action.lon_not_action) &&
                 ForbidsLeft(evidence->suggested_action.lateral_not_action) && !ForbidsRight(evidence->suggested_action.lateral_not_action) &&
                 EvidenceDirection(*evidence) == RiskDirection::REAR,
             "left LC rear approach forbids left escape only");
}

void TestRearFastApproachingByTtc() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kRight, 2 /*LANE_CHANGE_PREPARE*/);
  auto obstacle = MakeVehicle(72);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 2.0;
  obstacle.sl_coordinate.SL_s = -4.0;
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
  ExpectTrue(evidence != nullptr && ForbidsBrake(evidence->suggested_action.lon_not_action) &&
                 ForbidsRight(evidence->suggested_action.lateral_not_action) && !ForbidsLeft(evidence->suggested_action.lateral_not_action),
             "right LC rear approach forbids right escape only");
}

void TestRearFastApproachingWithoutLaneChangeIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(70);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -30.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear no-lc execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "rear approach without lane change must not alarm");
}

void TestRearFastApproachingLaneChangeWithoutPathSideIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SetLaneChange(&frame, TestLaneChangeSide::kNone);  // status=CHANGE, path flat
  auto obstacle = MakeVehicle(69);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -30.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear lc no-side execute");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "lane change without lateral path offset must not alarm");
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
  ExpectTrue(FindClassified(frame, RiskType::VRU_ABNORMAL) != nullptr,
             "vru darting should write classified evidence");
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

void TestPotentialCutInLatches() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(101);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = -0.5;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.0;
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
  ExpectTrue(evidence != nullptr && ForbidsLeft(evidence->suggested_action.lateral_not_action) &&
                 !ForbidsRight(evidence->suggested_action.lateral_not_action) && !ForbidsBrake(evidence->suggested_action.lon_not_action) &&
                 evidence->severity == RiskSeverity::WARNING,
             "left cut-in without collision is WARNING and forbids left");
  ExpectTrue(frame.safety_codriver_model().alarms.front_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "cut-in only lights front_warn");
}

// Far cut-in vehicle; TTC_lat only.
WorldModelObstacle MakeFarCutInVehicle(uint32_t id, double vel_y_rel) {
  auto obstacle = MakeVehicle(id);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = vel_y_rel;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  return obstacle;
}

void TestCutInTtcLatWarning() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(126, -0.8));  // ttc ≈ 2.44

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat warn cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 2.44s should be WARNING");
}

void TestCutInTtcLatRaisesImminent() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(127, -1.5));  // ttc ≈ 1.3

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat imm cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 1.3s without collision stays WARNING");
}

void TestCutInTtcLatRaisesCritical() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFarCutInVehicle(128, -3.0));  // ttc ≈ 0.65

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat crit cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 0.65s without collision stays WARNING");
}

void TestCutInTtcLatAndCollRaisesImminent() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(131, -1.5);  // ttc_lat ≈ 1.3
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 1.2);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat+coll imm cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "ttc_coll=1.2 AND ttc_lat=1.3 is IMMINENT");
}

void TestCutInTtcLatAndCollRaisesCritical() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarCutInVehicle(132, -3.0);  // ttc_lat ≈ 0.65
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 0.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat+coll crit cut-in execute");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "ttc_coll=0.7 AND ttc_lat=0.65 is CRITICAL");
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
  obstacle.ttc_sec = 2.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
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
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "intercept with ttc=2s stays WARNING without TTC+decel+proximity");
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
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "REAR body-overlap ttc should latch");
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
  auto obstacle = MakeVru(120);
  PlaceLeftHighRisk(&obstacle);
  SetBodyCollision(&obstacle, CollisionContactRegion::LEFT, 0.8);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru hr+coll execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "high-risk + LEFT collision should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "ttc_coll=0.8 with side contact is CRITICAL");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "high-risk left vru must light left_warn only");
}

void TestSideVruRearLeftCollisionWithHighRisk() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVru(122);
  PlaceLeftHighRisk(&obstacle);
  SetBodyCollision(&obstacle, CollisionContactRegion::REAR_LEFT, 1.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru rear-left execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "REAR_LEFT body collision with high-risk should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_VRU);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "ttc_coll=1.0 side contact is IMMINENT");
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

void TestCutInUsesFrontLeftCollision() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(116);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = -1.0;
  obstacle.sl_coordinate.SL_s = 12.0;
  obstacle.sl_coordinate.SL_l = 2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 0.7);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in collision execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "cut-in area + kin + FRONT_LEFT should trigger cut-in");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "ttc_coll=0.7 AND ttc_lat=0.45 with FRONT_LEFT is CRITICAL");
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
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = -2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "right cut-in execute");
  ExpectTrue(frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
             "right cut-in should latch");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && ForbidsRight(evidence->suggested_action.lateral_not_action) &&
                 !ForbidsLeft(evidence->suggested_action.lateral_not_action),
             "right cut-in forbids right escape");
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

void TestCutInSuppressedWhenSideMergingActive() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_safety_codriver_model()->alarms.side_merging_warn.active =
      true;
  // Left side merging latched: only left cut-in is suppressed.
  RiskEvidence merging;
  merging.type = RiskType::SIDE_MERGING;
  merging.severity = RiskSeverity::WARNING;
  merging.suggested_action = MakeSuggestedAction(true, false, true);
  ObstacleNearDetails merging_details;
  merging_details.hit_left = true;
  merging.details = merging_details;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(merging);

  auto left = MakeVehicle(126);
  left.region.left_front_cut_in_area = true;
  left.width = 0.5;
  left.vel_y_rel = -0.5;
  left.sl_coordinate.SL_s = 5.0;
  left.sl_coordinate.SL_l = 2.0;
  AddProcessed(&frame, left);

  ExpectTrue(RunTimes(&task, &frame, 3), "same-side suppress execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "left side_merging must suppress left potential cut-in");
}

void TestCutInOppositeSideNotSuppressedBySideMerging() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_safety_codriver_model()->alarms.side_merging_warn.active =
      true;
  RiskEvidence merging;
  merging.type = RiskType::SIDE_MERGING;
  merging.severity = RiskSeverity::WARNING;
  merging.suggested_action = MakeSuggestedAction(true, false, true);
  ObstacleNearDetails merging_details;
  merging_details.hit_left = true;
  merging.details = merging_details;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(merging);

  auto right = MakeVehicle(127);
  right.region.right_front_cut_in_area = true;
  right.width = 0.5;
  right.vel_y_rel = 0.5;
  right.sl_coordinate.SL_s = 5.0;
  right.sl_coordinate.SL_l = -2.0;
  AddProcessed(&frame, right);

  ExpectTrue(RunTimes(&task, &frame, 3), "opposite-side cut-in execute");
  ExpectTrue(frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
             "left side_merging must not suppress right potential cut-in");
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
  obstacle.vel_y_rel = 0.35;
  obstacle.sl_coordinate.SL_s = 4.8;
  obstacle.sl_coordinate.SL_l = -2.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "close side cut-in execute");
  ExpectTrue(frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
             "nearby closing cut-in should still WARNING-latch");
  const auto* evidence =
      FindClassified(frame, RiskType::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "nearby closing cut-in stays WARNING without collision");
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

void TestWrongWayMovingLateralMissDoesNotAlarm() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(129);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = false;
  obstacle.heading = M_PI;
  obstacle.vx = 13.0;
  obstacle.ttc_sec = 1.3;
  obstacle.sl_coordinate.SL_s = 17.0;
  obstacle.sl_coordinate.SL_l = 0.9;
  obstacle.sl_coordinate.SL_l_dot = 10.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way lat miss execute");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "moving oncoming that misses laterally must not alarm");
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
  obstacle.vx = -8.0;
  obstacle.vel_x_rel = 0.0;
  obstacle.ttc_sec = 1.2;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wrong-way ttc-only execute");
  ExpectTrue(frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
             "intercept still latches HMI");
  const auto* evidence = FindClassified(frame, RiskType::WRONG_WAY);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "imminent TTC without required decel stays WARNING");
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
             "ttc=1.2 AND high decel AND proximity grades IMMINENT");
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
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "decel outside hard_brake_distance must not raise IMM/CRIT");
}

void TestWrongWayStaticWithInterceptStillLatches() {
  WrongWayVehicleAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(131);
  obstacle.region.front_driving_area = true;
  obstacle.is_static = true;
  obstacle.heading = M_PI;
  obstacle.vx = 8.0;
  obstacle.ttc_sec = 2.0;
  obstacle.sl_coordinate.SL_l = 0.0;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static wrong-way intercept execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "is_static with a valid intercept should still latch");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestSideVruLatches();
  deepway::safety_guardian::TestSideVruIgnoresVehicle();
  deepway::safety_guardian::TestSideVruIgnoresFreightLabeledAsPedestrian();
  deepway::safety_guardian::TestSideVruDoesNotFilterDebugObstacle();
  deepway::safety_guardian::TestRearFastApproachingByGapTtc();
  deepway::safety_guardian::TestRearFastApproachingByTtc();
  deepway::safety_guardian::TestRearFastApproachingWithoutLaneChangeIgnored();
  deepway::safety_guardian::TestRearFastApproachingLaneChangeWithoutPathSideIgnored();
  deepway::safety_guardian::TestRearFastFarIgnored();
  deepway::safety_guardian::TestRearSlowFarIgnored();
  deepway::safety_guardian::TestRearOppositeIgnored();
  deepway::safety_guardian::TestMultipleVruLatches();
  deepway::safety_guardian::TestMultipleVruBelowCountIgnored();
  deepway::safety_guardian::TestMultipleVruRearCollisionNotCounted();
  deepway::safety_guardian::TestVruAbnormalDarting();
  deepway::safety_guardian::TestVruAbnormalAgainstTraffic();
  deepway::safety_guardian::TestVruStandingIgnored();
  deepway::safety_guardian::TestVruAbnormalOutwardRightIgnored();
  deepway::safety_guardian::TestVruAbnormalOutwardLeftIgnored();
  deepway::safety_guardian::TestVruAbnormalDartingFromRight();
  deepway::safety_guardian::TestVruAbnormalRearCollisionIgnored();
  deepway::safety_guardian::TestPotentialCutInLatches();
  deepway::safety_guardian::TestCutInTtcLatWarning();
  deepway::safety_guardian::TestCutInTtcLatRaisesImminent();
  deepway::safety_guardian::TestCutInTtcLatRaisesCritical();
  deepway::safety_guardian::TestCutInTtcLatAndCollRaisesImminent();
  deepway::safety_guardian::TestCutInTtcLatAndCollRaisesCritical();
  deepway::safety_guardian::TestPotentialCutInIgnoresVru();
  deepway::safety_guardian::TestWrongWayVehicleLatches();
  deepway::safety_guardian::TestWrongWaySameDirectionIgnored();
  deepway::safety_guardian::TestWrongWaySlowIgnored();
  deepway::safety_guardian::TestRearCollisionTtcWithoutRearArea();
  deepway::safety_guardian::TestSideVruUsesLeftCollision();
  deepway::safety_guardian::TestSideVruHighRiskWithCollisionLightsLeft();
  deepway::safety_guardian::TestSideVruRearLeftCollisionWithHighRisk();
  deepway::safety_guardian::TestSideVruIgnoresWideAreaOnly();
  deepway::safety_guardian::TestCutInUsesFrontLeftCollision();
  deepway::safety_guardian::TestCutInIgnoresCrossingFrontLeft();
  deepway::safety_guardian::TestCutInIgnoresDepartingFrontLeft();
  deepway::safety_guardian::TestCutInCollisionWithoutAreaIgnored();
  deepway::safety_guardian::TestRightCutInLightsFrontOnly();
  deepway::safety_guardian::TestCutInFrontDrivingAreaIgnored();
  deepway::safety_guardian::TestCutInSuppressedWhenSideMergingActive();
  deepway::safety_guardian::TestCutInOppositeSideNotSuppressedBySideMerging();
  deepway::safety_guardian::TestCutInFarOvertakingIgnored();
  deepway::safety_guardian::TestCutInCloseSideStillWarns();
  deepway::safety_guardian::TestWrongWayUsesFrontCollision();
  deepway::safety_guardian::TestWrongWayMovingLateralMissDoesNotAlarm();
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
