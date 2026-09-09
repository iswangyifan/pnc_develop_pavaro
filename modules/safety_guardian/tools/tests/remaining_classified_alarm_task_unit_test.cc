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

const RiskEvidence* FindClassified(const Frame& frame,
                                   RiskHazardClass hazard) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.source == RiskSource::CLASSIFIED &&
        evidence.hazard_class == hazard) {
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
  config.classified_risk.rear_fast_approaching.min_closing_speed_mps = 5.0;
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
  config.classified_risk.potential_cut_in.same_direction_heading_deg = 60.0;
  config.classified_risk.potential_cut_in.consecutive_frames = 3;
  config.classified_risk.wrong_way_vehicle.enabled = true;
  config.classified_risk.wrong_way_vehicle.min_heading_diff_deg = 150.0;
  config.classified_risk.wrong_way_vehicle.min_speed_mps = 1.0;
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
  return obstacle;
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
  obstacle.region.ego_left_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "side vru execute 2");
  ExpectTrue(!frame.safety_codriver_model().alarms.side_vru_warn.active,
             "side vru should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskHazardClass::SIDE_VRU) == nullptr,
             "side vru should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "side vru execute 3");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "side vru should latch on frame 3");
  const auto* evidence = FindClassified(frame, RiskHazardClass::SIDE_VRU);
  ExpectTrue(evidence != nullptr, "side vru should write classified evidence");
  ExpectTrue(evidence != nullptr && evidence->forbid_left &&
                 !evidence->forbid_right && evidence->allow_brake &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "left side vru forbids left escape and keeps brake as fallback");
}

void TestSideVruIgnoresVehicle() {
  SideVruAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(62);
  obstacle.region.ego_right_area = true;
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
  obstacle.region.ego_right_area = true;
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
  obstacle.length = 0.6;
  obstacle.width = 0.6;
  obstacle.is_debug_obstacle = 2;
  obstacle.region.ego_right_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "side vru debug2 execute");
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "is_debug_obstacle=2 should still trigger classified warnings");
}

void TestRearFastApproachingByClosingSpeed() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(71);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 8.0;
  obstacle.sl_coordinate.SL_s = -30.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "rear closing execute 2");
  ExpectTrue(!frame.safety_codriver_model()
                  .alarms.rear_fast_approach_veh_warn.active,
             "rear closing should wait for 3 frames");
  ExpectTrue(
      FindClassified(frame, RiskHazardClass::REAR_FAST_APPROACH) == nullptr,
      "rear closing should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "rear closing execute 3");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "fast rear closer should latch");
  const auto* evidence =
      FindClassified(frame, RiskHazardClass::REAR_FAST_APPROACH);
  ExpectTrue(evidence != nullptr,
             "rear closing should write classified evidence");
  ExpectTrue(evidence != nullptr && !evidence->allow_brake &&
                 evidence->forbid_left && evidence->forbid_right &&
                 evidence->direction == RiskDirection::REAR,
             "rear approach forbids brake and both lateral escapes");
}

void TestRearFastApproachingByTtc() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(72);
  obstacle.region.ego_rear_area = true;
  obstacle.vel_x_rel = 2.0;
  obstacle.sl_coordinate.SL_s = -4.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear ttc execute");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.rear_fast_approach_veh_warn.active,
             "rear ttc under 3s should latch");
}

void TestRearSlowFarIgnored() {
  RearFastApproachingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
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
  ExpectTrue(FindClassified(frame, RiskHazardClass::MULTIPLE_VRU) == nullptr,
             "multiple vru should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "multiple vru execute 3");
  ExpectTrue(frame.safety_codriver_model().alarms.multiple_vru_warn.active,
             "three nearby vrus should latch");
  ExpectTrue(FindClassified(frame, RiskHazardClass::MULTIPLE_VRU) != nullptr,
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
  ExpectTrue(FindClassified(frame, RiskHazardClass::VRU_ABNORMAL) == nullptr,
             "vru darting should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "vru darting execute 3");
  ExpectTrue(frame.safety_codriver_model()
                 .alarms.vru_abnormal_behavior_warn.active,
             "laterally darting vru should latch");
  ExpectTrue(FindClassified(frame, RiskHazardClass::VRU_ABNORMAL) != nullptr,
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

void TestPotentialCutInLatches() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(101);
  obstacle.region.left_front_cut_in_area = true;
  obstacle.vel_y_rel = -0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "cut-in execute 2");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "cut-in should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskHazardClass::POTENTIAL_CUT_IN) == nullptr,
             "cut-in should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "cut-in execute 3");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "cut-in should latch on frame 3");
  const auto* evidence =
      FindClassified(frame, RiskHazardClass::POTENTIAL_CUT_IN);
  ExpectTrue(evidence != nullptr, "cut-in should write classified evidence");
  ExpectTrue(evidence != nullptr && evidence->forbid_left &&
                 !evidence->forbid_right && evidence->allow_brake,
             "left cut-in forbids left escape");
  ExpectTrue(frame.safety_codriver_model().alarms.front_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "cut-in only lights front_warn");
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
  obstacle.heading = M_PI;
  obstacle.vx = 8.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 2), "wrong-way execute 2");
  ExpectTrue(
      !frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "wrong-way should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskHazardClass::WRONG_WAY) == nullptr,
             "wrong-way should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "wrong-way execute 3");
  ExpectTrue(
      frame.safety_codriver_model().alarms.wrong_way_veh_warn.active,
      "oncoming front vehicle should latch");
  ExpectTrue(FindClassified(frame, RiskHazardClass::WRONG_WAY) != nullptr,
             "wrong-way should write classified evidence");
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
  ExpectTrue(frame.safety_codriver_model().alarms.side_vru_warn.active,
             "LEFT body collision should trigger side vru");
}

void TestCutInUsesFrontLeftCollision() {
  PotentialCutInAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeVehicle(116);
  obstacle.vel_y_rel = -0.5;
  obstacle.sl_coordinate.SL_s = 12.0;
  obstacle.sl_coordinate.SL_l = 2.0;
  SetBodyCollision(&obstacle, CollisionContactRegion::FRONT_LEFT, 1.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-in collision execute");
  ExpectTrue(
      frame.safety_codriver_model().alarms.potential_cut_in_warn.active,
      "nearby same-direction FRONT_LEFT closer should trigger cut-in");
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

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestSideVruLatches();
  deepway::safety_guardian::TestSideVruIgnoresVehicle();
  deepway::safety_guardian::TestSideVruIgnoresFreightLabeledAsPedestrian();
  deepway::safety_guardian::TestSideVruDoesNotFilterDebugObstacle();
  deepway::safety_guardian::TestRearFastApproachingByClosingSpeed();
  deepway::safety_guardian::TestRearFastApproachingByTtc();
  deepway::safety_guardian::TestRearSlowFarIgnored();
  deepway::safety_guardian::TestRearOppositeIgnored();
  deepway::safety_guardian::TestMultipleVruLatches();
  deepway::safety_guardian::TestMultipleVruBelowCountIgnored();
  deepway::safety_guardian::TestVruAbnormalDarting();
  deepway::safety_guardian::TestVruAbnormalAgainstTraffic();
  deepway::safety_guardian::TestVruStandingIgnored();
  deepway::safety_guardian::TestPotentialCutInLatches();
  deepway::safety_guardian::TestPotentialCutInIgnoresVru();
  deepway::safety_guardian::TestWrongWayVehicleLatches();
  deepway::safety_guardian::TestWrongWaySameDirectionIgnored();
  deepway::safety_guardian::TestWrongWaySlowIgnored();
  deepway::safety_guardian::TestRearCollisionTtcWithoutRearArea();
  deepway::safety_guardian::TestSideVruUsesLeftCollision();
  deepway::safety_guardian::TestCutInUsesFrontLeftCollision();
  deepway::safety_guardian::TestCutInIgnoresCrossingFrontLeft();
  deepway::safety_guardian::TestCutInIgnoresDepartingFrontLeft();
  deepway::safety_guardian::TestWrongWayUsesFrontCollision();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "remaining classified alarm tests passed." << std::endl;
  return 0;
}
