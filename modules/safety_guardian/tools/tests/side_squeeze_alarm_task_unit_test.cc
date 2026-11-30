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
#include "common/risk/risk_ordering.h"
#include "tasks/risk/collision/side_squeeze_alarm_task.h"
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
  config.classified_risk.side_squeeze.enabled = true;
  config.classified_risk.side_squeeze.consecutive_frames = 3;
  // Match shipped conf fit-arm l_dot (header default is 0.35).
  config.classified_risk.side_squeeze.fit_closing_min_lat_mps = 0.7;
  config.ego_geometry.ego_half_width_m = 1.3;
  return config;
}

Frame MakeFrame() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 5.0;
  return frame;
}

void SeedFrameAt(Frame* frame, double time_sec,
                 const WorldModelObstacle& obstacle,
                 const InputSnapshot& input = InputSnapshot{});

WorldModelObstacle MakeObstacle(uint32_t id, bool left_high_risk,
                                bool right_high_risk) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_high_risk_area = left_high_risk;
  obstacle.region.ego_right_high_risk_area = right_high_risk;
  // No ego_left/right_area. Default box at origin overlaps the body x-range;
  // contour gap ≈ |3|-1.3-1.0 = 0.7 ≤ warning_gap → high-risk occupancy.
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = left_high_risk ? 3.0 : -3.0;
  obstacle.vel_y_rel = 0.0;
  return obstacle;
}

void SetLatRates(WorldModelObstacle* obstacle, double lat_rate) {
  obstacle->vel_y_rel = lat_rate;
  obstacle->sl_coordinate.SL_l_dot = lat_rate;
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

void SetHeadingDeg360(WorldModelObstacle* obstacle, double deg_360) {
  obstacle->heading = deg_360 * M_PI / 180.0;
  obstacle->sl_coordinate.path_heading = 0.0;
  obstacle->vx = 10.0 * std::cos(obstacle->heading);
  obstacle->vy = 10.0 * std::sin(obstacle->heading);
}

WorldModelObstacle MakeSoftTtcLeftVehicle();
WorldModelObstacle MakeSoftTtcRightVehicle();

void AddProcessedRaw(Frame* frame, const WorldModelObstacle& obstacle) {
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

void AddProcessed(Frame* frame, WorldModelObstacle obstacle) {
  // Legacy gap fixtures supplied SL only; provide matching physical boxes.
  if (obstacle.y == 0.0 && obstacle.sl_coordinate.SL_l != 0.0) {
    obstacle.y = obstacle.sl_coordinate.SL_l;
  }
  if (obstacle.length <= 0.0) obstacle.length = 0.01;
  if (obstacle.is_debug_obstacle == 0) {
    obstacle.is_debug_obstacle = 1;
  }
  AddProcessedRaw(frame, obstacle);
}

bool AlarmActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.side_squeeze_warn.active;
}

bool RunTimes(SideSqueezeAlarmTask* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
}

void TestEgoSpeedAtOrBelowGateDoesNotLatch() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 0.2;
  WorldModelObstacle obstacle;
  obstacle.id = 50;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ego-speed gate execute");
  ExpectTrue(!AlarmActive(frame),
             "ego speed <= 0.2 m/s must not latch squeeze");

  frame.mutable_ego_model()->state.speed_mps = 0.0;
  ExpectTrue(RunTimes(&task, &frame, 3), "ego-stopped squeeze execute");
  ExpectTrue(!AlarmActive(frame), "stopped ego must not latch squeeze");
}

void TestHighRiskOnlyOccupancyLatches() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(41, true, false));

  ExpectTrue(RunTimes(&task, &frame, 3), "high-risk-only occupancy execute");
  ExpectTrue(AlarmActive(frame),
             "high-risk band + gap≤warning without wide side must latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "high-risk-only occupancy is WARNING");
}

void TestRightHighRiskOnlyOccupancyLatches() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeObstacle(42, false, true));

  ExpectTrue(RunTimes(&task, &frame, 3), "right high-risk-only occupancy execute");
  ExpectTrue(AlarmActive(frame),
             "right high-risk + gap≤warning without wide side must latch");
}

void TestHighRiskOnlyLargeGapDoesNotLatch() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 411;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_high_risk_area = true;
  // Default box at origin; contour gap ≈ 4.0-1.3-1.0 = 1.7 > warning_gap(0.90).
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 4.0;
  obstacle.vel_y_rel = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "high-risk large-gap execute");
  ExpectTrue(!AlarmActive(frame),
             "high-risk alone with gap > warning_gap must not latch");
}

void TestSoftTtcWarningRequiresSideArea() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 51;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  // Path C needs wide side band AND high-risk band.
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  // gap ≈ 3.5-1.3-1.0 = 1.2 > warning_gap(0.70); soft TTC only.
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetLatRates(&obstacle, -0.5);  // ttc_lat ≈ (1.2-0.1)/0.5 = 2.2 ≤ 3.0
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "soft-ttc squeeze execute");
  ExpectTrue(AlarmActive(frame), "soft lateral TTC should latch WARNING");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "soft TTC is WARNING");
  ExpectTrue(evidence != nullptr &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_LEFT &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "WARNING squeeze forbids ledgered left side; braking allowed");
}

void TestSoftTtcWithoutSideAreaIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 511;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  // High-risk alone is not enough for soft TTC; wide side area still required.
  // Contour gap ≈ 3.5-1.3-1.0 = 1.2 > warning_gap → occupancy also ineligible.
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetLatRates(&obstacle, -0.5);
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "soft-ttc no-area execute");
  ExpectTrue(!AlarmActive(frame),
             "soft TTC without ego_left/right_area must not latch");
}

void TestSoftTtcWithoutHighRiskIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 512;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  // Wide side alone is not enough for soft TTC; high-risk band also required.
  obstacle.region.ego_left_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetLatRates(&obstacle, -0.5);
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "soft-ttc no-high-risk execute");
  ExpectTrue(!AlarmActive(frame),
             "soft TTC without high-risk band must not latch");
}

void TestWarningGapRequiresHighRisk() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 53;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  // Occupancy no longer needs wide side area; high-risk + gap is enough.
  obstacle.region.ego_left_high_risk_area = true;
  // gap ≈ 2.8-1.3-1.0 = 0.5 ≤ imminent_gap(0.50), but v_close=0 → WARNING.
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;
  obstacle.vel_y_rel = 0.0;
  obstacle.vx = 10.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "warning-gap squeeze execute");
  ExpectTrue(AlarmActive(frame), "warning_gap should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "gap 0.5m upgrades to IMMINENT even without closing");
}

WorldModelObstacle MakeNonPrimarySqueezeImminentObstacle(uint32_t id,
                                                         uint32_t debug_flag) {
  // Same gap geometry as the primary "gap 0.5m → IMMINENT" fixture so Cap is
  // actually exercised (length=4.0 can keep ContourGap above the IMM band).
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.length = 0.01;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;
  obstacle.y = obstacle.sl_coordinate.SL_l;
  obstacle.x = 5.0;
  obstacle.vel_y_rel = 0.0;
  obstacle.vx = 10.0;
  obstacle.is_debug_obstacle = debug_flag;
  return obstacle;
}

void TestNonPrimaryDebugObstacleCappedToWarning() {
  for (const uint32_t debug_flag : {0u, 2u}) {
    SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
    Frame frame = MakeFrame();
    AddProcessedRaw(&frame,
                    MakeNonPrimarySqueezeImminentObstacle(540 + debug_flag,
                                                          debug_flag));

    ExpectTrue(RunTimes(&task, &frame, 3),
               "non-primary debug squeeze execute");
    ExpectTrue(AlarmActive(frame),
               "is_debug_obstacle 0/2 still latches classified warning");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::WARNING,
               "is_debug_obstacle 0/2 capped to WARNING by default");
    const auto* near =
        evidence != nullptr
            ? std::get_if<ObstacleNearDetails>(&evidence->details)
            : nullptr;
    ExpectTrue(near != nullptr && near->capped &&
                   near->cap_reason == "non_primary",
               "is_debug 0/2 stamps near capped=non_primary");
  }
}

void TestNonPrimaryDebugObstacleCanReachImminentWhenAllowed() {
  for (const uint32_t debug_flag : {0u, 2u}) {
    auto config = MakeConfig();
    config.risk.allow_non_primary_imminent_control = true;
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    AddProcessedRaw(&frame,
                    MakeNonPrimarySqueezeImminentObstacle(550 + debug_flag,
                                                          debug_flag));

    ExpectTrue(RunTimes(&task, &frame, 3),
               "non-primary debug squeeze execute with switch");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::IMMINENT,
               "switch allows is_debug 0/2 IMMINENT");
    const auto* near =
        evidence != nullptr
            ? std::get_if<ObstacleNearDetails>(&evidence->details)
            : nullptr;
    ExpectTrue(near != nullptr && !near->capped && near->cap_reason.empty(),
               "allow_non_primary leaves near uncapped");
  }
}

void TestOccOnlyFusionCappedToWarning() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 548;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;
  obstacle.y = obstacle.sl_coordinate.SL_l;
  obstacle.x = 5.0;
  obstacle.vel_y_rel = 0.0;
  obstacle.fusion_state = 8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "occ-only fusion squeeze execute");
  ExpectTrue(AlarmActive(frame),
             "fusion_state==8 still latches classified warning");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "fusion_state==8 capped to WARNING by default");
  const auto* near =
      evidence != nullptr ? std::get_if<ObstacleNearDetails>(&evidence->details)
                          : nullptr;
  ExpectTrue(near != nullptr && near->capped &&
                 near->cap_reason == "non_primary",
             "fusion_state==8 stamps near capped=non_primary");
}

void TestOccOnlyFusionCanReachImminentWhenAllowed() {
  auto config = MakeConfig();
  config.risk.allow_non_primary_imminent_control = true;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 548;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;
  obstacle.y = obstacle.sl_coordinate.SL_l;
  obstacle.x = 5.0;
  obstacle.vel_y_rel = 0.0;
  obstacle.vx = 10.0;
  obstacle.fusion_state = 8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3),
             "occ-only fusion squeeze execute with switch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "switch allows fusion_state==8 IMMINENT");
}

void TestOccPlusCameraFusionCanReachImminent() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 549;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;
  obstacle.vel_y_rel = 0.0;
  obstacle.fusion_state = 8 | 32;
  obstacle.vx = 10.0;
  SetLatRates(&obstacle, -0.05);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "occ+camera fusion squeeze execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "fusion_state 8|32 with debug==1 can still be IMMINENT");
}

void TestWarningGapSlowDepartingStillLatches() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 532;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;
  obstacle.vel_y_rel = 0.5;  // departing, below 1.0 m/s
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "warning-gap slow-depart execute");
  ExpectTrue(AlarmActive(frame),
             "WARNING gap should latch when departing slowly");
}

void TestWarningGapFleeingDoesNotLatch() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 3076;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 1.706;
  obstacle.y = 5.87;
  obstacle.region.ego_left_area = true;
  obstacle.region.front_driving_area = true;
  // gap ≈ 2.772-1.3-0.853 = 0.62 ≤ warning_gap(0.70), but vy away from ego.
  obstacle.sl_coordinate.SL_s = 10.94;
  obstacle.sl_coordinate.SL_l = 2.772;
  obstacle.vel_y_rel = 3.88;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "warning-gap fast-depart execute");
  ExpectTrue(!AlarmActive(frame),
             "WARNING gap must not latch when departing too fast");
}

void TestImminentGapRaisesImminent() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 54;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  // gap ≈ 2.7-1.3-1.0 = 0.4 ∈ (0.30, 0.50]; v_close=0.08 ≥ 0.05.
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.7;
  obstacle.vx = 10.0;
  SetLatRates(&obstacle, -0.08);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "imminent-gap squeeze execute");
  ExpectTrue(AlarmActive(frame), "imminent_gap should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "gap 0.4m with closing ≥0.05 should be IMMINENT");
}

void TestCriticalGapByClosingRaisesCritical() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 550;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  // gap ≈ 2.35-1.3-1.0 = 0.05 ≤ 0.30; v_close=0.3 ≥ 0.1.
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.35;
  obstacle.vx = 10.0;
  SetLatRates(&obstacle, -0.3);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "critical-gap closing execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "gap 0.05m grades IMMINENT");
}

void TestCriticalCollTtcRaisesCritical() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 55;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.0;  // gap 0.7m; collision path only
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  obstacle.vx = 10.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "critical-coll squeeze execute");
  ExpectTrue(AlarmActive(frame), "critical_coll should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "side collision TTC <0.8s should be IMMINENT");
}

void TestWarningGapAboveImminentStaysWarning() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 531;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  // gap ≈ 3.1-1.3-1.0 = 0.8 ∈ (0.70, 0.90]
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.1;
  obstacle.vel_y_rel = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "warning-gap band execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "gap 0.80m without collision should stay WARNING");
}

// gap ≈ 3.5-1.3-1.0 = 1.2 > warning_gap; TTC_lat only.
void TestTtcLatRaisesImminent() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 56;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetLatRates(&obstacle, -1.0);  // ttc_lat ≈ (1.2-0.1)/1.0 = 1.1 ∈ (0.8, 1.5]
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat imm squeeze execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 1.1s without tight gap stays WARNING");
}

void TestTtcLatRaisesCritical() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 57;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetLatRates(&obstacle, -2.0);  // ttc_lat ≈ (1.2-0.1)/2.0 = 0.55 ≤ 0.8
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat crit squeeze execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 0.55s without tight gap stays WARNING");
}

void TestSideCollisionRaisesCritical() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 44;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.sl_coordinate.SL_l = 3.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  obstacle.vx = 10.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "left collision squeeze execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "side collision TTC <0.8s should be IMMINENT");
}

void TestSideCollisionWithoutSideAreaIgnored() {
  auto config = MakeConfig();
  // Isolate Path E: ContourGap≈1.2 above warning_gap; dwell off so A cannot
  // pulse on wide side alone. High-risk band is required for Path E.
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 440;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.x = config.ego_geometry.ego_front_offset_m + 1.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "coll wide-only execute");
  ExpectTrue(!AlarmActive(frame),
             "CollisionInfo with wide side but no high-risk must not latch");
}

void TestSideCollisionFrontBumperGate() {
  for (double limit : {0.1, 0.6, 1.0}) {
    for (bool left : {true, false}) {
      for (double front_delta : {-0.1, 0.0, 0.1}) {
        for (double ttc : {0.09, 0.1, 0.49, 0.5, 0.59, 0.6, 0.61, 0.79, 0.8,
                           1.0, 1.2, 1.5}) {
          auto config = MakeConfig();
          config.classified_risk.side_squeeze.not_past_front_ttc_coll_sec = limit;
          SideSqueezeAlarmTask task(MakeInjector(config));
          Frame frame = MakeFrame();
          WorldModelObstacle obstacle;
          obstacle.id = 580;
          obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
          obstacle.length = 4.0;
          obstacle.width = 2.0;
          obstacle.x = config.ego_geometry.ego_front_offset_m + front_delta - 2.0;
          // Past-front + fast ego over slow target is cut-out: ContourGap must
          // be <= cutout_side_coll_confirm_gap_m (0.3) for side-coll IMMINENT.
          const double abs_l = front_delta > 0.0 ? 2.3 : 3.0;
          obstacle.sl_coordinate.SL_l = left ? abs_l : -abs_l;
          obstacle.y = obstacle.sl_coordinate.SL_l;
          obstacle.region.ego_left_area = left;
          obstacle.region.ego_right_area = !left;
          obstacle.region.ego_left_high_risk_area = left;
          obstacle.region.ego_right_high_risk_area = !left;
          obstacle.collision_info.evaluated = true;
          obstacle.collision_info.has_collision = true;
          obstacle.collision_info.contact_region = left
              ? CollisionContactRegion::LEFT : CollisionContactRegion::RIGHT;
          obstacle.collision_info.ttc_sec = ttc;
          obstacle.vx = 10.0;
          AddProcessed(&frame, obstacle);
          ExpectTrue(RunTimes(&task, &frame, 3), "front bumper gate execute");
          const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
          const bool upgraded = evidence != nullptr &&
              RiskSeverityPriority(evidence->severity) >=
                  RiskSeverityPriority(RiskSeverity::IMMINENT);
          // Parallel body heading (fixture default) engages the weak-heading
          // Path E ceiling (0.5s) when past the front bumper.
          const double expected_limit =
              front_delta > 0.0 ? 0.5 : (limit < 0.8 ? limit : 0.8);
          ExpectTrue(upgraded == (ttc < expected_limit),
                     "side collision TTC limit depends on current front position");
        }
      }
    }
  }
}

void TestHeadingClosingSideCollisionTtcGate() {
  for (bool left : {true, false}) {
    for (double path_heading : {0.0, 0.1}) {
      // Axis-aligned bumper equality is covered by the front-bumper gate test;
      // rotated boxes use separated positions to avoid roundoff at equality.
      for (double front_delta : {-0.1, 0.1}) {
        for (double closing : {-0.3, 0.0, 0.149, 0.15, 0.151}) {
          for (double ttc : {0.59, 0.6, 0.61, 0.7, 0.79, 0.8}) {
            auto config = MakeConfig();
            // Isolate heading TTC from cut-out ContourGap confirm and from the
            // default SideGapM < 1.5 Path E gate (angled boxes sit wider).
            config.classified_risk.side_squeeze.cutout_min_rel_lon_speed_mps =
                100.0;
            config.classified_risk.side_squeeze.fit_closing_max_gap_m = 5.0;
            SideSqueezeAlarmTask task(MakeInjector(config));
            Frame frame = MakeFrame();
            auto obstacle = MakeObstacle(581, left, !left);
            const double side = left ? 1.0 : -1.0;
            // The weak-heading gate judges the lateral projection of the body
            // speed (BaseSideCollisionTtcLimit): tilt the heading just enough
            // that the closing speed is exactly the swept value. closing > 0
            // heads toward the ego, closing < 0 heads away.
            const double speed = 10.0;
            const double tilt =
                -side * std::asin(std::clamp(closing / speed, -1.0, 1.0));
            obstacle.heading = path_heading + tilt;
            obstacle.sl_coordinate.path_heading = path_heading;
            // Keep velocity parallel to the path: only body heading should
            // select the new TTC ceiling, not velocity heading or SL_l_dot.
            obstacle.vx = speed * std::cos(path_heading);
            obstacle.vy = speed * std::sin(path_heading);
            SetLatRates(&obstacle, 0.0);
            obstacle.length = 4.0;
            const double half_x = 2.0 * std::fabs(std::cos(obstacle.heading)) +
                                  std::fabs(std::sin(obstacle.heading));
            const double half_y = 2.0 * std::fabs(std::sin(obstacle.heading)) +
                                  std::fabs(std::cos(obstacle.heading));
            obstacle.x =
                config.ego_geometry.ego_front_offset_m + front_delta - half_x;
            obstacle.y =
                side * (config.ego_geometry.ego_half_width_m + half_y + 0.65);
            const double path_half_y =
                2.0 * std::fabs(std::sin(tilt)) +
                std::fabs(std::cos(tilt));
            obstacle.sl_coordinate.SL_l =
                side *
                (config.ego_geometry.ego_half_width_m + path_half_y + 0.65);
            obstacle.region.ego_left_area = left;
            obstacle.region.ego_right_area = !left;
            obstacle.region.ego_left_high_risk_area = left;
            obstacle.region.ego_right_high_risk_area = !left;
            obstacle.collision_info.has_collision = true;
            obstacle.collision_info.contact_region =
                left ? CollisionContactRegion::LEFT
                     : CollisionContactRegion::RIGHT;
            obstacle.collision_info.ttc_sec = ttc;
            AddProcessed(&frame, obstacle);
            ExpectTrue(RunTimes(&task, &frame, 3), "heading TTC gate execute");
            const auto* evidence =
                FindClassified(frame, RiskType::SIDE_SQUEEZE);
            const bool upgraded = evidence != nullptr &&
                                  evidence->severity >= RiskSeverity::IMMINENT;
            // Past front: the weak-heading ceiling covers every closing speed
            // at or below 0.15 m/s (weak inward or departing); a strong
            // closing above 0.15 keeps the full 0.8s ceiling. Not past front:
            // 0.6s.
            const double limit =
                front_delta > 0.0
                    ? (closing > 0.15 ? 0.8 : 0.5)
                    : 0.6;
            ExpectTrue(upgraded == (ttc < limit),
                       "heading TTC gate: left=" + std::to_string(left) +
                           " path=" + std::to_string(path_heading) +
                           " front_delta=" + std::to_string(front_delta) +
                           " closing=" + std::to_string(closing) +
                           " ttc=" + std::to_string(ttc));
          }
        }
      }
    }
  }
}

void TestFrame563WeakHeadingStaysWarning() {
  auto config = MakeConfig();
  config.ego_geometry.ego_half_width_m = 1.275;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.classified_risk.side_squeeze.warning_gap_m = 0.7;
  config.classified_risk.side_squeeze.fit_closing_min_lat_mps = 0.7;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeObstacle(7544, true, false);
  obstacle.x = 3.962962;
  obstacle.y = 3.372108;
  obstacle.heading = 0.012848;
  obstacle.length = 10.576967;
  obstacle.width = 2.818882;
  obstacle.vx = 5.473111;
  obstacle.vy = -0.165499;
  obstacle.sl_coordinate.SL_l = 3.372147;
  obstacle.sl_coordinate.path_heading = -0.001204;
  SetLatRates(&obstacle, -0.158908);
  obstacle.frenet_fit.valid = true;
  obstacle.frenet_fit.mode = "FRENET";
  obstacle.frenet_fit.l_dot = -0.150502;
  obstacle.region.ego_left_area = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.7;
  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&task, &frame, 3), "frame 563 weak heading execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "frame 563 buffered contact at 0.7s must remain WARNING");
}

void TestIntrudingSideCollisionTtcGate() {
  // {front_driving_area, intruding ceiling, past ego front, expected ceiling}
  struct Case { bool intruding; double ceiling; double front_delta; double expected; };
  // Past-front parallel heading uses weak-heading ceiling 0.5 unless
  // front_driving_area widens via intruding_ttc_coll_sec.
  for (const Case& c : {Case{false, 2.0, 0.1, 0.5}, Case{true, 2.0, 0.1, 2.0},
                        Case{true, 2.0, -0.1, 2.0}, Case{true, -1.0, 0.1, 0.5},
                        Case{true, 0.5, 0.1, 0.5}}) {
    for (double ttc : {0.7, 0.79, 0.8, 1.25, 1.99, 2.0, 2.5}) {
      auto config = MakeConfig();
      config.classified_risk.side_squeeze.intruding_ttc_coll_sec = c.ceiling;
      SideSqueezeAlarmTask task(MakeInjector(config));
      Frame frame = MakeFrame();
      WorldModelObstacle obstacle;
      obstacle.id = 590;
      obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
      obstacle.length = 4.0;
      obstacle.width = 2.0;
      obstacle.x = config.ego_geometry.ego_front_offset_m + c.front_delta - 2.0;
      // Past-front cut-out confirm needs ContourGap <= 0.3.
      obstacle.sl_coordinate.SL_l = c.front_delta > 0.0 ? -2.3 : -3.0;
      obstacle.y = obstacle.sl_coordinate.SL_l;
      obstacle.region.ego_right_area = true;
      obstacle.region.ego_right_high_risk_area = true;
      obstacle.region.front_driving_area = c.intruding;
      obstacle.collision_info.evaluated = true;
      obstacle.collision_info.has_collision = true;
      obstacle.collision_info.contact_region = CollisionContactRegion::RIGHT;
      obstacle.collision_info.ttc_sec = ttc;
      obstacle.vx = 10.0;
      AddProcessed(&frame, obstacle);
      ExpectTrue(RunTimes(&task, &frame, 3), "intruding gate execute");
      const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
      const bool upgraded = evidence != nullptr &&
          RiskSeverityPriority(evidence->severity) >=
              RiskSeverityPriority(RiskSeverity::IMMINENT);
      ExpectTrue(upgraded == (ttc < c.expected),
                 "body inside the front driving area widens the side TTC ceiling");
    }
  }
}

void TestSideCollisionRearBumperGate() {
  // Default body gap is ~0.7 m, above the 0.30 cut-out confirm. Aft of the
  // tractor rear that tighten blocks IMM; past the tractor rear Path E stays.
  // Speed does not change the gate. A trailer polygon must not move the bumper.
  for (bool trailer : {false, true}) {
    for (double vx : {10.0, 0.0}) {
      for (double delta : {-0.1, 0.0, 0.1}) {
        auto config = MakeConfig();
        SideSqueezeAlarmTask task(MakeInjector(config));
        Frame frame = MakeFrame();
        const double tractor_rear_x = -config.ego_geometry.ego_rear_offset_m;
        if (trailer) {
          auto& regions = frame.mutable_world_model()->ego_region_map;
          regions.tractor_polygon = {{-1.0, 1.3}, {6.0, 1.3},
                                     {6.0, -1.3}, {-1.0, -1.3}};
          regions.trailer_polygon = {{-5.0, 1.3}, {0.0, 1.3},
                                     {0.0, -1.3}, {-5.0, -1.3}};
        }
        auto obstacle = MakeObstacle(593, true, false);
        obstacle.region.ego_left_area = true;
        obstacle.length = 4.0;
        // Center so obstacle front = tractor_rear + delta.
        obstacle.x = tractor_rear_x + delta - 2.0;
        obstacle.collision_info.evaluated = true;
        obstacle.collision_info.has_collision = true;
        obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
        obstacle.collision_info.ttc_sec = 0.4;
        obstacle.vx = vx;
        AddProcessed(&frame, obstacle);
        ExpectTrue(RunTimes(&task, &frame, 3), "rear bumper TTC gate execute");
        const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
        const bool upgraded = evidence != nullptr &&
            RiskSeverityPriority(evidence->severity) >=
                RiskSeverityPriority(RiskSeverity::IMMINENT);
        ExpectTrue(upgraded == (delta > 0.0),
                   "aft of tractor rear uses the 0.30 body tighten");
      }
    }
  }
}

// Front still aft of the tractor rear, body gap 0.25 ≤ 0.30, with a side
// collision. A front entirely aft of the tractor rear has no longitudinal
// overlap with the ego body, so the ContourGap is undefined and no
// side-squeeze evidence is produced at all (f0c21056). Past the tractor
// rear keeps the D-IMM / Path E logic.
void TestRearFastAwaySkipsBodyTighten() {
  auto config = MakeConfig();
  config.ego_geometry.ego_half_width_m = 1.3;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.classified_risk.side_squeeze.warning_gap_m = 0.7;
  config.classified_risk.side_squeeze.imminent_gap_m = 0.5;
  config.classified_risk.side_squeeze.imm_min_rel_lon_speed_mps = 1.38;
  const double tractor_rear_x = -config.ego_geometry.ego_rear_offset_m;
  struct Case {
    const char* name;
    double front_delta;
    double vx;
    double vel_y_rel;
    RiskSeverity severity;
  };
  // Ego speed is 5 m/s. vx 8 is faster by 3 m/s; vx 5 is not. The first three
  // fronts sit fully aft of the tractor rear (front_delta -0.1 minus the
  // half length): no body overlap, no evidence (NONE). The past-front case
  // keeps its IMMINENT.
  const Case cases[] = {
      {"fast_away", -0.1, 8.0, 0.4, RiskSeverity::NONE},
      {"fast_parallel", -0.1, 8.0, 0.0, RiskSeverity::NONE},
      {"slow_away", -0.1, 5.0, 0.4, RiskSeverity::NONE},
      {"past_fast_away", 0.1, 8.0, 0.4, RiskSeverity::IMMINENT},
  };
  for (const auto& c : cases) {
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    const double obs_w = 2.0;
    const double obs_l = 4.0;
    const double contour_gap_m = 0.25;
    auto obstacle = MakeObstacle(17790, true, false);
    obstacle.length = obs_l;
    obstacle.width = obs_w;
    obstacle.x = tractor_rear_x + c.front_delta - 0.5 * obs_l;
    obstacle.y = config.ego_geometry.ego_half_width_m + 0.5 * obs_w +
                 contour_gap_m;
    obstacle.sl_coordinate.SL_l = obstacle.y;
    obstacle.vx = c.vx;
    obstacle.vel_y_rel = c.vel_y_rel;
    obstacle.region.ego_left_area = true;
    obstacle.collision_info.evaluated = true;
    obstacle.collision_info.has_collision = true;
    obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
    obstacle.collision_info.ttc_sec = 0.0;
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3),
               std::string(c.name) + " rear fast-away execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    const RiskSeverity actual =
        evidence == nullptr ? RiskSeverity::NONE : evidence->severity;
    ExpectTrue(actual == c.severity,
               std::string(c.name) +
                   " rear fast-away follows speed and lateral depart");
  }
}

// Front past the tractor rear (here also past the ego front) keeps Path E.
void TestSideCollisionPastEgoFrontSkipsBehindImmRear() {
  auto config = MakeConfig();
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  const double tractor_rear_x = -config.ego_geometry.ego_rear_offset_m;
  const double ego_front_x = config.ego_geometry.ego_front_offset_m;
  const double length_m = (ego_front_x - tractor_rear_x) + 1.0;
  auto obstacle = MakeObstacle(594, true, false);
  obstacle.region.ego_left_area = true;
  obstacle.length = length_m;
  // rear = tractor_rear - 0.25, front = rear + length > ego_front.
  obstacle.x = tractor_rear_x - 0.25 + 0.5 * length_m;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  // The cut-out resolver prefers history_speed_mps (default 0.0) over the
  // vx/vy vector: publish the real 10 m/s so "ego faster by 2 m/s" does not
  // misclassify this buffered side contact as a cut-out (which would demand
  // the 0.30 ContourGap confirm, see TestCutoutBufferedColl*).
  obstacle.vx = 10.0;
  obstacle.history_speed_mps = 10.0;
  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&task, &frame, 3),
             "past ego front rear-gate skip execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr &&
                 RiskSeverityPriority(evidence->severity) >=
                     RiskSeverityPriority(RiskSeverity::IMMINENT),
             "front past tractor rear keeps side-coll IMMINENT");

  SideSqueezeAlarmTask slow_task(MakeInjector(config));
  Frame slow_frame = MakeFrame();
  auto slow = obstacle;
  slow.id = 5941;
  // Slower than the ego but within the 2 m/s cut-out trigger, so this still
  // exercises the plain past-front Path E rather than a cut-out demotion.
  slow.vx = 3.5;
  slow.history_speed_mps = 3.5;
  AddProcessed(&slow_frame, slow);
  ExpectTrue(RunTimes(&slow_task, &slow_frame, 3),
             "past ego front slower execute");
  const auto* slow_evidence = FindClassified(slow_frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(slow_evidence != nullptr &&
                 RiskSeverityPriority(slow_evidence->severity) >=
                     RiskSeverityPriority(RiskSeverity::IMMINENT),
             "front past tractor rear keeps side-coll IMMINENT when slower");
}

// Trailer-only flank: front still aft of the tractor rear, so the 0.30 body
// tighten applies. Gap above 0.30 stays WARNING; 0.30 with a body collision
// upgrades.
void TestTrailerFlankContourGapStaysWarning() {
  struct Case {
    const char* name;
    double contour_gap_m;
    bool with_collision;
    RiskSeverity severity;
  };
  for (const Case& c :
       {Case{"556_warn_band", 0.51, false, RiskSeverity::WARNING},
        Case{"540_imm_band", 0.30, true, RiskSeverity::IMMINENT}}) {
    auto config = MakeConfig();
    config.ego_geometry.ego_half_width_m = 1.3;
    config.ego_geometry.ego_rear_offset_m = 1.454;
    config.classified_risk.side_squeeze.warning_gap_m = 0.7;
    config.classified_risk.side_squeeze.imminent_gap_m = 0.5;
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto& regions = frame.mutable_world_model()->ego_region_map;
    regions.tractor_polygon = {{-1.454, 1.3}, {6.5, 1.3},
                               {6.5, -1.3}, {-1.454, -1.3}};
    regions.trailer_polygon = {{-9.5, 1.3}, {0.5, 1.3},
                               {0.5, -1.3}, {-9.5, -1.3}};

    const double obs_w = 2.0;
    const double obs_l = 4.0;
    // Front between trailer rear (~-9.5) and tractor rear (~-1.454).
    const double obstacle_front_x = -8.87;
    auto obstacle = MakeObstacle(17788, true, false);
    obstacle.length = obs_l;
    obstacle.width = obs_w;
    obstacle.x = obstacle_front_x - 0.5 * obs_l;
    obstacle.y = config.ego_geometry.ego_half_width_m + 0.5 * obs_w +
                 c.contour_gap_m;
    obstacle.sl_coordinate.SL_l = obstacle.y;
    obstacle.region.ego_left_area = true;
    obstacle.region.ego_rear_area = true;
    if (c.with_collision) {
      obstacle.collision_info.evaluated = true;
      obstacle.collision_info.has_collision = true;
      obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
      obstacle.collision_info.contact_body = "TRAILER";
      obstacle.collision_info.ttc_sec = 0.0;
    }
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3),
               std::string(c.name) + " trailer flank execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr && evidence->severity == c.severity,
               std::string(c.name) +
                   " trailer flank uses the 0.30 body tighten");
  }
}

// Path lateral shift does not move the rear gate off the tractor rear.
// Front still aft, body gap 0.40 > 0.30, so the tighten keeps WARNING.
void TestTrailerFlankPathLateralShiftDoesNotReopenImminent() {
  auto config = MakeConfig();
  config.ego_geometry.ego_half_width_m = 1.3;
  config.ego_geometry.ego_rear_offset_m = 1.454;
  config.classified_risk.side_squeeze.warning_gap_m = 0.7;
  config.classified_risk.side_squeeze.imminent_gap_m = 0.5;
  config.lane_deviation.path_lateral_eps_m = 0.6;
  config.lane_deviation.path_sample_s_min_m = 5.0;
  config.lane_deviation.path_sample_s_max_m = 40.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto& regions = frame.mutable_world_model()->ego_region_map;
  regions.tractor_polygon = {{-1.454, 1.3}, {6.5, 1.3},
                             {6.5, -1.3}, {-1.454, -1.3}};
  regions.trailer_polygon = {{-9.5, 1.3}, {0.5, 1.3},
                             {0.5, -1.3}, {-9.5, -1.3}};

  // Straight path with left lateral offset > path_lateral_eps in sample window.
  auto* primary = frame.mutable_primary_driver_model();
  primary->has_planning_behavior = true;
  primary->planning.valid = true;
  primary->planning.trajectory.clear();
  for (double s : {0.0, 10.0, 20.0, 30.0}) {
    WorldModelTrajectoryPoint p;
    p.x = s;
    p.y = (s >= 5.0) ? 1.0 : 0.0;
    p.theta = 0.0;
    p.kappa = 0.0;
    p.s = s;
    primary->planning.trajectory.push_back(p);
  }

  const double obs_w = 2.0;
  const double obs_l = 4.0;
  // Front stays aft of the tractor rear (~-1.454) even though it is past
  // the trailer tail. Path shift must not reopen the wider speed-table gap.
  const double obstacle_rear_x = -9.4;
  const double contour_gap_m = 0.40;
  auto obstacle = MakeObstacle(17789, true, false);
  obstacle.length = obs_l;
  obstacle.width = obs_w;
  obstacle.x = obstacle_rear_x + 0.5 * obs_l;
  obstacle.y = config.ego_geometry.ego_half_width_m + 0.5 * obs_w +
               contour_gap_m;
  obstacle.sl_coordinate.SL_l = obstacle.y;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_rear_area = true;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.contact_body = "TRAILER";
  obstacle.collision_info.ttc_sec = 0.0;
  obstacle.vx = 10.0;
  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&task, &frame, 3),
             "path-lat trailer flank execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING,
             "path lateral shift does not reopen IMM aft of the tractor rear");
}

void TestGapUpgradeWithoutClosingSpeed() {
  for (double gap : {0.2, 0.4}) {
    auto config = MakeConfig();
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto obstacle = MakeObstacle(590, true, false);
    obstacle.sl_coordinate.SL_l = config.ego_geometry.ego_half_width_m +
        obstacle.width * 0.5 + gap;
    SetLatRates(&obstacle, 0.0);
    obstacle.vx = 10.0;
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "zero closing gap execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr && evidence->severity ==
        RiskSeverity::IMMINENT,
        "gap upgrade no longer requires closing speed");
  }
}

void TestOccupancyNeedsLongitudinalOverlap() {
  for (bool behind : {true, false}) {
    auto config = MakeConfig();
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto obstacle = MakeObstacle(591, true, false);
    obstacle.length = 4.0;
    // Alongside: front past tractor rear (behind_imm_rear=false). Behind: whole body
    // aft of IMM rear bumper.
    obstacle.x =
        behind ? -config.ego_geometry.ego_rear_offset_m - 3.0 : 2.0;
    obstacle.y = config.ego_geometry.ego_half_width_m + 1.0 + 0.4;
    obstacle.sl_coordinate.SL_l = obstacle.y;
    obstacle.vx = 10.0;
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "overlap occupancy execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    const bool upgraded = evidence != nullptr &&
        RiskSeverityPriority(evidence->severity) >=
            RiskSeverityPriority(RiskSeverity::IMMINENT);
    ExpectTrue(upgraded == !behind, "occupancy upgrade requires body overlap");
  }
  auto config = MakeConfig();
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeObstacle(592, true, false);
  obstacle.x = -3.5;
  obstacle.y = 2.939811;
  obstacle.heading = 0.173746;
  obstacle.length = 4.326798;
  obstacle.width = 1.800894;
  obstacle.sl_coordinate.SL_l = 2.936527;
  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&task, &frame, 3), "partial overlap rotated box execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence == nullptr ||
      RiskSeverityPriority(evidence->severity) <
          RiskSeverityPriority(RiskSeverity::IMMINENT),
      "rear corner outside overlap cannot invent a small side gap");
}

// High-risk forward band unlocks WARNING occupancy when the obstacle is just
// past the bumper (no tractor x-overlap) but within high_risk_front_extend_m.
// IMMINENT occupancy still requires body ContourGap (no forward extend).
void TestHighRiskForwardBandOccupancy() {
  auto config = MakeConfig();
  config.ego_region_map.high_risk_front_extend_m = 8.0;
  const double front = config.ego_geometry.ego_front_offset_m;
  const double half_w = config.ego_geometry.ego_half_width_m;
  const double obs_w = 2.0;
  const double obs_l = 4.0;

  {
    // Corridor ContourGap 0.6 ∈ (imminent_gap, warning_gap] → WARNING.
    const double contour_gap = 0.6;
    const double y = half_w + 0.5 * obs_w + contour_gap;
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto obstacle = MakeObstacle(593, true, false);
    obstacle.length = obs_l;
    obstacle.width = obs_w;
    // Rear just past bumper: no body x-overlap, still inside forward band.
    obstacle.x = front + 0.5 * obs_l + 0.1;
    obstacle.y = y;
    obstacle.sl_coordinate.SL_l = y;
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3),
               "just-past-bumper high-risk occupancy execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::WARNING,
               "forward-band ContourGap only grades WARNING occupancy");
  }

  {
    // Corridor ContourGap 0.21 ≤ imminent_gap, but body gap is inf → still
    // WARNING (not IMMINENT). Mirrors Frame 474-style ahead-only hug.
    const double contour_gap = 0.21;
    const double y = half_w + 0.5 * obs_w + contour_gap;
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto obstacle = MakeObstacle(595, true, false);
    obstacle.length = obs_l;
    obstacle.width = obs_w;
    obstacle.x = front + 0.5 * obs_l + 0.1;
    obstacle.y = y;
    obstacle.sl_coordinate.SL_l = y;
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3),
               "forward-band tight ContourGap execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::WARNING,
               "forward-band ContourGap<=0.5 must not upgrade to IMMINENT");
  }

  {
    const double contour_gap = 0.6;
    const double y = half_w + 0.5 * obs_w + contour_gap;
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    auto obstacle = MakeObstacle(594, true, false);
    obstacle.length = obs_l;
    obstacle.width = obs_w;
    // Entirely beyond bumper + extend → corridor ContourGap stays inf.
    obstacle.x =
        front + config.ego_region_map.high_risk_front_extend_m + 0.5 * obs_l +
        0.5;
    obstacle.y = y;
    obstacle.sl_coordinate.SL_l = y;
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3),
               "beyond forward-band occupancy execute");
    ExpectTrue(!AlarmActive(frame),
               "past high-risk forward extend must not invent occupancy");
  }
}

WorldModelObstacle MakeCutoutSideCollObstacle(uint32_t id, double contour_gap) {
  auto config = MakeConfig();
  const double half_w = config.ego_geometry.ego_half_width_m;
  const double obs_w = 2.0;
  const double obs_l = 10.0;
  const double y = half_w + 0.5 * obs_w + contour_gap;
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.length = obs_l;
  obstacle.width = obs_w;
  // rear≈3.0 < ego_front, front≈13 → lon overlap.
  obstacle.x = 8.0;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.is_static = true;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  obstacle.vel_y_rel = 0.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = y;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.0;
  return obstacle;
}

// Cut-out (lon overlap + ego much faster + low target lat speed): ContourGap
// above confirm band → Path E and Path D IMMINENT demoted to WARNING.
// Includes 0.44 (in (0.3, 0.50], formerly occupancy-only IMMINENT).
void TestCutoutBufferedCollDemotesWithoutActualContourRisk() {
  auto config = MakeConfig();
  const double front = config.ego_geometry.ego_front_offset_m;
  const double obs_l = 10.0;

  for (const double contour_gap : {0.44, 0.55, 0.6}) {
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(5641, contour_gap);
    AddProcessed(&frame, obstacle);

    ExpectTrue(front > (obstacle.x - 0.5 * obs_l) &&
                   (obstacle.x + 0.5 * obs_l) > front,
               "fixture must have lon overlap");
    ExpectTrue(RunTimes(&task, &frame, 3), "cut-out buffered coll demote execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "cut-out ContourGap>0.3 demotes Path E/D to WARNING");
  }
}

// Same cut-out geometry with ContourGap <= 0.3: side-coll may keep IMMINENT.
void TestCutoutBufferedCollKeepsImminentWithActualContourRisk() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(5642, 0.3);
  obstacle.collision_info.ttc_sec = 0.45;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut-out ContourGap<=0.3 execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "cut-out front is past ego front, so slower speed does not suppress");
}

void TestCutoutConfirmStillUsesCutoutGapWithLut() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.imminent_gap_speed_kph = {0.0, 30.0};
  config.classified_risk.side_squeeze.imminent_gap_m_by_speed = {0.50, 0.50};
  config.classified_risk.side_squeeze.cutout_side_coll_confirm_gap_m = 0.30;
  config.classified_risk.side_squeeze.path_e_body_confirm_max_speed_kph = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  // ContourGap 0.44 ∈ (0.30, 0.50]: cut-out confirm stays 0.30 despite LUT 0.50.
  WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(5695, 0.44);
  AddProcessed(&frame, obstacle);
  ExpectTrue(RunTimes(&task, &frame, 3), "cutout confirm with LUT execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "cut-out confirm must stay at 0.30 even when LUT high-speed is 0.50");
}

// Lon overlap but similar speed: not cut-out → side-coll IMMINENT even if
// ContourGap > 0.3.
void TestLonOverlapSameSpeedKeepsSideCollImminent() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  frame.mutable_ego_model()->state.speed_mps = 5.0;
  WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(5643, 0.6);
  obstacle.is_static = false;
  obstacle.history_speed_mps = 6.0;
  obstacle.vx = 6.0;
  obstacle.vy = 0.0;
  obstacle.collision_info.ttc_sec = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "same-speed overlap execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "faster than ego and not cut-out; side-coll stays IMMINENT");
}

// Lon overlap but target laterally fast: not cut-out → side-coll IMMINENT.
void TestLonOverlapHighLatSpeedKeepsSideCollImminent() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(5644, 0.6);
  obstacle.is_static = false;
  obstacle.history_speed_mps = 10.0;
  obstacle.vx = 10.0;
  SetLatRates(&obstacle, -1.0);  // |lat| > cutout_max_obs_lat_speed_mps
  obstacle.collision_info.ttc_sec = 0.2;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "high-lat overlap execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "high target lat speed is not cut-out; side-coll stays IMMINENT");
}

// Path D-IMM only (no CollisionInfo): cut-out tightens 0.50→0.30.
void TestCutoutDimmsOnlyDemotesAndKeeps() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.consecutive_frames = 1;

  {
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(5650, 0.44);
    obstacle.collision_info = WorldModelObstacle::CollisionInfo{};
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 1), "cutout D-IMM demote execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "cutout ContourGap 0.44 demotes D-IMM-only to WARNING");
  }
  {
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(5651, 0.3);
    obstacle.collision_info = WorldModelObstacle::CollisionInfo{};
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 1), "cutout D-IMM keep execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
               "cutout front is past ego front, so slower speed does not suppress D-IMM");
  }
}

// Path E fit arm under cut-out: ContourGap confirm applies (dyn TTC too loose).
void TestCutoutFitArmDemotesAndKeeps() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.consecutive_frames = 1;
  config.classified_risk.side_squeeze.fit_closing_min_lat_mps = 0.7;

  auto make_fit_cutout = [](uint32_t id, double contour_gap) {
    WorldModelObstacle obstacle = MakeCutoutSideCollObstacle(id, contour_gap);
    obstacle.is_static = false;
    obstacle.history_speed_mps = 0.0;
    obstacle.vx = 0.0;
    obstacle.vy = 0.0;
    // Dyn arm fails (TTC above 0.8); fit arm needs FRENET l_dot + TTC < 2.0.
    obstacle.collision_info.ttc_sec = 1.8;
    obstacle.frenet_fit.valid = true;
    obstacle.frenet_fit.mode = "FRENET";
    obstacle.frenet_fit.reason = "ok";
    obstacle.frenet_fit.l_dot = -0.9;  // left side closing
    return obstacle;
  };

  {
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    AddProcessed(&frame, make_fit_cutout(5660, 0.44));
    ExpectTrue(RunTimes(&task, &frame, 1), "cutout E-fit demote execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
               "cutout ContourGap>0.3 demotes E-fit to WARNING");
  }
  {
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    AddProcessed(&frame, make_fit_cutout(5661, 0.3));
    ExpectTrue(RunTimes(&task, &frame, 1), "cutout E-fit keep execute");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
               "cutout front is past ego front, so slower speed does not suppress E-fit");
  }
}

// After cut-out arms, breaking lon-overlap still demotes D-IMM during hold;
// past hold_sec, ContourGap 0.44 may raise D-IMM again.
void TestCutoutExitHoldKeepsTightenThenExpires() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.consecutive_frames = 1;
  config.classified_risk.side_squeeze.cutout_exit_hold_sec = 0.4;

  SideSqueezeAlarmTask task(MakeInjector(config));
  WorldModelObstacle armed = MakeCutoutSideCollObstacle(5670, 0.44);
  armed.collision_info = WorldModelObstacle::CollisionInfo{};

  Frame frame;
  SeedFrameAt(&frame, 1.0, armed);
  ExpectTrue(task.Execute(&frame, nullptr), "cutout hold arm execute");
  const auto* armed_ev = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(armed_ev != nullptr && armed_ev->severity == RiskSeverity::WARNING,
             "armed cutout D-IMM demotes ContourGap 0.44");

  // Break cut-out lon overlap (front just behind ego front) but keep body
  // overlap and behind_imm_rear=false (obstacle front past tractor rear) so ContourGap
  // in (0.3, 0.5] can raise D-IMM after hold expires.
  WorldModelObstacle exited = armed;
  const double ego_front = config.ego_geometry.ego_front_offset_m;
  exited.length = 6.0;
  exited.x = ego_front - 0.01 - 0.5 * exited.length;
  exited.vx = 10.0;
  exited.is_static = false;
  SeedFrameAt(&frame, 1.2, exited);
  ExpectTrue(task.Execute(&frame, nullptr), "cutout hold active execute");
  const auto* held_ev = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(held_ev != nullptr && held_ev->severity == RiskSeverity::WARNING,
             "exit hold keeps cutout tighten; D-IMM stays WARNING");

  SeedFrameAt(&frame, 1.5, exited);  // 1.0+0.4=1.4 expired
  ExpectTrue(task.Execute(&frame, nullptr), "cutout hold expired execute");
  const auto* expired_ev = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(
      expired_ev != nullptr && expired_ev->severity == RiskSeverity::IMMINENT,
      "after hold expires ContourGap 0.44 raises D-IMM");
}

void TestSideCollisionCriticalBandRaisesCritical() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 52;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.sl_coordinate.SL_l = -3.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_right_area = true;
  obstacle.region.ego_right_high_risk_area = true;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::RIGHT;
  obstacle.collision_info.ttc_sec = 0.7;
  SetInwardHeading(&obstacle, false);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "right collision critical execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "RIGHT collision TTC <0.8s should raise IMMINENT");
}

void TestSideCollisionImminentBandRaisesImminent() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 521;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.sl_coordinate.SL_l = 3.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.7;
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "coll imminent-band execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "side collision TTC below 0.8s is IMMINENT");
}

void TestSideCollisionTtcAtImminentLimitDoesNotUpgrade() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 57;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.sl_coordinate.SL_l = 3.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "coll ttc-at-limit execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence == nullptr ||
                 RiskSeverityPriority(evidence->severity) <
                     RiskSeverityPriority(RiskSeverity::IMMINENT),
             "TTC exactly 0.8s cannot upgrade via collision");
}

void TestSideCollisionRequiresGapBelowConfiguredLimit() {
  // Strict `< fit_closing_max_gap_m`. Skip the exact-equality sample: binary
  // SideGapM can land a hair under the limit and still arm Path E.
  for (double limit : {0.75, 1.0, 1.5}) {
    for (double gap : {limit - 0.125, limit + 0.125}) {
      for (bool left : {true, false}) {
        auto config = MakeConfig();
        config.ego_geometry.ego_half_width_m = 1.0;
        // Path E SideGapM gate (not ContourGap / warning_gap_m).
        config.classified_risk.side_squeeze.fit_closing_max_gap_m = limit;
        // Keep occupancy paths from stealing the case via ContourGap rewrite.
        config.classified_risk.side_squeeze.warning_gap_m = -1.0;
        config.classified_risk.side_squeeze.imminent_gap_m = -1.0;
        SideSqueezeAlarmTask task(MakeInjector(config));
        Frame frame = MakeFrame();
        WorldModelObstacle obstacle;
        obstacle.id = 58;
        obstacle.x = config.ego_geometry.ego_front_offset_m + 1.0;
        obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
        // Parallel box: SideGapM = |SL_l| - ego_half - width/2.
        obstacle.width = 0.01;
        obstacle.length = 0.01;
        obstacle.heading = 0.0;
        obstacle.sl_coordinate.path_heading = 0.0;
        const double obs_half = 0.5 * obstacle.width;
        obstacle.sl_coordinate.SL_l =
            (left ? 1.0 : -1.0) * (1.0 + obs_half + gap);
        obstacle.y = obstacle.sl_coordinate.SL_l;
        obstacle.vx = 10.0;
        obstacle.history_speed_mps = 10.0;
        obstacle.region.ego_left_area = left;
        obstacle.region.ego_right_area = !left;
        obstacle.region.ego_left_high_risk_area = left;
        obstacle.region.ego_right_high_risk_area = !left;
        obstacle.collision_info.evaluated = true;
        obstacle.collision_info.has_collision = true;
        obstacle.collision_info.contact_region = left
            ? CollisionContactRegion::LEFT : CollisionContactRegion::RIGHT;
        obstacle.collision_info.ttc_sec = 0.4;
        AddProcessed(&frame, obstacle);
        ExpectTrue(RunTimes(&task, &frame, 3), "collision gap gate executes");
        const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
        const bool upgraded = evidence != nullptr &&
            RiskSeverityPriority(evidence->severity) >=
                RiskSeverityPriority(RiskSeverity::IMMINENT);
        ExpectTrue(upgraded == (gap < limit),
                   "collision upgrades only below configured side gap limit");
      }
    }
  }
}

void TestWideSideAreaIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 43;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_right_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "wide side execute");
  ExpectTrue(!AlarmActive(frame), "wide side area alone should not squeeze");
}

void TestPedestrianAndBicycleIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto pedestrian = MakeObstacle(46, true, false);
  pedestrian.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  pedestrian.region.ego_left_area = true;
  AddProcessed(&frame, pedestrian);
  auto bicycle = MakeObstacle(47, false, true);
  bicycle.type = WorldModelObstacle::ObstacleType::BICYCLE;
  bicycle.region.ego_right_area = true;
  AddProcessed(&frame, bicycle);

  ExpectTrue(RunTimes(&task, &frame, 3), "non-vehicle squeeze execute");
  ExpectTrue(!AlarmActive(frame), "pedestrian/bicycle should not squeeze");
}

void TestFrontLeftCollisionRaisesCritical() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 48;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.sl_coordinate.SL_l = 3.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  obstacle.vx = 10.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "front-left squeeze execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "FRONT_LEFT collision TTC <0.8s should raise IMMINENT");
}

void TestRearLeftCollisionNotPathEImminent() {
  // Isolate Path E: ContourGap≈1.2 above warning_gap; dwell off.
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 56;
  obstacle.x = config.ego_geometry.ego_front_offset_m + 1.0;
  obstacle.y = 3.5;
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::REAR_LEFT;
  obstacle.collision_info.ttc_sec = 0.4;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear-left squeeze execute");
  ExpectTrue(!AlarmActive(frame),
             "REAR_LEFT is not a side contact; Path E must not latch");
}

void TestWarningGapWithoutHighRiskDoesNotLatch() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 2492;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 1.785205;
  obstacle.x = -17.912001;
  obstacle.y = -2.519078;
  obstacle.region.ego_right_area = true;
  // Wide side band can cover parked cars behind a jackknifed trailer; the
  // 2 m high-risk hug band does not. Occupancy must not fire on Frenet l
  // alone (clamped path projection yields |l|≈2.16, fake gap≈0).
  obstacle.sl_coordinate.SL_s = 0.0;
  obstacle.sl_coordinate.SL_l = -2.15518;
  obstacle.vel_y_rel = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "rear parked occupancy execute");
  ExpectTrue(!AlarmActive(frame),
             "stationary car in wide right band but not high-risk must not "
             "occupancy-squeeze");
}

void TestBothSidesSqueezeSetsBothNotAction() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle left;
  left.id = 101;
  left.type = WorldModelObstacle::ObstacleType::VEHICLE;
  left.width = 2.0;
  left.region.ego_left_area = true;
  left.region.ego_left_high_risk_area = true;
  left.sl_coordinate.SL_s = 5.0;
  left.sl_coordinate.SL_l = 3.1;
  left.vel_y_rel = 0.0;
  WorldModelObstacle right;
  right.id = 102;
  right.type = WorldModelObstacle::ObstacleType::VEHICLE;
  right.width = 2.0;
  right.region.ego_right_area = true;
  right.region.ego_right_high_risk_area = true;
  right.sl_coordinate.SL_s = 5.0;
  right.sl_coordinate.SL_l = -3.1;
  right.vel_y_rel = 0.0;
  AddProcessed(&frame, left);
  AddProcessed(&frame, right);

  ExpectTrue(RunTimes(&task, &frame, 3), "dual-side squeeze execute");
  ExpectTrue(AlarmActive(frame), "dual-side warning_gap should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 frame.safety_codriver_model().alarms.right_warn.active,
             "both sides should light left_warn and right_warn");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_BOTH &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "both-side squeeze forbids BOTH; braking allowed");
}

void TestLeftObstaclePositiveVelYDoesNotRaiseRightWarn() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 6358;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 1.69;
  obstacle.y = 2.46;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = -13.0;
  obstacle.sl_coordinate.SL_l = 2.45;
  obstacle.vel_y_rel = 0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "left-only soft side execute");
  ExpectTrue(AlarmActive(frame), "left warning_gap should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active,
             "left obstacle should raise left_warn");
  ExpectTrue(!frame.safety_codriver_model().alarms.right_warn.active,
             "left obstacle must not raise right_warn");
}

// Parallel body drifting inward: heading gates fail, only fitted l_dot shows it.
WorldModelObstacle MakeFitClosingVehicle(bool left, double gap_m,
                                         double l_dot_toward_ego,
                                         double ttc_sec) {
  const double sign = left ? 1.0 : -1.0;
  WorldModelObstacle obstacle;
  obstacle.id = left ? 611 : 612;
  obstacle.x = MakeConfig().ego_geometry.ego_front_offset_m + 1.0;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.heading = 0.0;
  obstacle.vx = 10.0;
  obstacle.vy = -sign * l_dot_toward_ego;
  obstacle.sl_coordinate.SL_l = sign * (2.3 + gap_m);
  obstacle.sl_coordinate.SL_l_dot = -sign * l_dot_toward_ego;
  obstacle.vel_y_rel = -sign * l_dot_toward_ego;
  obstacle.region.ego_left_area = left;
  obstacle.region.ego_right_area = !left;
  obstacle.region.ego_left_high_risk_area = left;
  obstacle.region.ego_right_high_risk_area = !left;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region =
      left ? CollisionContactRegion::LEFT : CollisionContactRegion::RIGHT;
  obstacle.collision_info.ttc_sec = ttc_sec;
  obstacle.frenet_fit.valid = true;
  obstacle.frenet_fit.mode = "FRENET";
  obstacle.frenet_fit.reason = "ok";
  obstacle.frenet_fit.l_dot = -sign * l_dot_toward_ego;
  return obstacle;
}

bool FitClosingImminent(const SafetyGuardianConfig& config,
                        const WorldModelObstacle& obstacle, int runs) {
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  AddProcessed(&frame, obstacle);
  if (!RunTimes(&task, &frame, runs)) {
    return false;
  }
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  return evidence != nullptr &&
         RiskSeverityPriority(evidence->severity) >=
             RiskSeverityPriority(RiskSeverity::IMMINENT);
}

void TestFitClosingRaisesImminent() {
  const auto config = MakeConfig();
  for (bool left : {true, false}) {
    const auto obstacle = MakeFitClosingVehicle(left, 1.2, 0.9, 1.8);
    ExpectTrue(!FitClosingImminent(config, obstacle, 2),
               "fit closing needs three consecutive frames");
    SideSqueezeAlarmTask task(MakeInjector(config));
    Frame frame = MakeFrame();
    AddProcessed(&frame, obstacle);
    ExpectTrue(RunTimes(&task, &frame, 3), "fit closing executes");
    const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
    ExpectTrue(evidence != nullptr &&
                   evidence->severity == RiskSeverity::IMMINENT &&
                   evidence->suggested_action.lateral_not_action ==
                       (left ? LateralNotAction::NOT_LEFT
                             : LateralNotAction::NOT_RIGHT),
               "fit closing raises IMMINENT and forbids that side");
  }
}

void TestFitClosingGates() {
  const auto config = MakeConfig();
  auto no_fit = MakeFitClosingVehicle(true, 1.2, 0.9, 1.8);
  no_fit.frenet_fit.valid = false;
  no_fit.frenet_fit.mode = "XY";
  ExpectTrue(!FitClosingImminent(config, no_fit, 3),
             "fit closing requires a valid Frenet fit");
  ExpectTrue(!FitClosingImminent(config, MakeFitClosingVehicle(true, 1.2, 0.3, 1.8), 3),
             "fit closing requires fitted closing speed");
  ExpectTrue(!FitClosingImminent(config, MakeFitClosingVehicle(true, 1.2, -0.9, 1.8), 3),
             "departing fit cannot raise squeeze");
  ExpectTrue(!FitClosingImminent(config, MakeFitClosingVehicle(true, 1.2, 0.9, 2.0), 3),
             "fit closing TTC limit is strict");
  ExpectTrue(!FitClosingImminent(config, MakeFitClosingVehicle(true, 1.5, 0.9, 1.8), 3),
             "fit closing gap limit is strict");
  auto front_left = MakeFitClosingVehicle(true, 1.2, 0.9, 1.8);
  front_left.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  ExpectTrue(FitClosingImminent(config, front_left, 3),
             "front-left contact is a left side collision");
}

void TestFitClosingResetsOnMiss() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeFitClosingVehicle(true, 1.2, 0.9, 1.8));
  auto& obstacle =
      frame.mutable_world_model()->processed_prediction_obstacles.front();
  ExpectTrue(RunTimes(&task, &frame, 2), "fit closing first hits");
  obstacle.frenet_fit.valid = false;
  ExpectTrue(RunTimes(&task, &frame, 1), "fit closing miss");
  obstacle.frenet_fit.valid = true;
  ExpectTrue(RunTimes(&task, &frame, 2), "fit closing second hits");
  ExpectTrue(FindClassified(frame, RiskType::SIDE_SQUEEZE) == nullptr,
             "a missed frame restarts fit closing confirmation");
  ExpectTrue(RunTimes(&task, &frame, 1), "fit closing third hit");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "three hits after the miss raise IMMINENT");
}

void SeedEgo(Frame* frame) {
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_heading = 0.0;
  ego->state.speed_mps = 5.0;
}

WorldModelObstacle MakeSoftRightCloser(uint32_t id) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 1.825;
  obstacle.x = -6.53;
  obstacle.y = -6.32;
  obstacle.region.ego_right_area = true;
  obstacle.sl_coordinate.SL_s = 0.0;
  obstacle.sl_coordinate.SL_l = -6.13;
  obstacle.vel_y_rel = 1.90;
  return obstacle;
}

WorldModelObstacle MakeSoftLeftCloser(uint32_t id, double x, double vel_x_rel,
                                      double heading) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.length = 4.0;
  obstacle.x = x;
  obstacle.y = 3.5;
  obstacle.heading = heading;
  // Path C: wide side band AND high-risk band.
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.vel_x_rel = vel_x_rel;
  SetLatRates(&obstacle, -0.5);
  if (std::fabs(heading) < 1.0e-3) {
    SetInwardHeading(&obstacle, true);
  }
  return obstacle;
}

void TestCrossingHeadingDoesNotSqueeze() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  auto obstacle = MakeSoftRightCloser(15873);
  obstacle.heading = 0.5 * std::acos(-1.0);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "crossing-heading squeeze execute");
  ExpectTrue(!AlarmActive(frame),
             "crossing-heading vehicle must not side-squeeze");
}

void TestOncomingOverlapStillSqueezes() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  const double heading = 190.0 * M_PI / 180.0;
  auto obstacle = MakeSoftLeftCloser(15880, 2.0, -1.0, heading);
  obstacle.vx = 10.0 * std::cos(heading);
  obstacle.vy = 10.0 * std::sin(heading);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "oncoming overlap squeeze execute");
  ExpectTrue(AlarmActive(frame),
             "oncoming alongside vehicle should still squeeze");
}

void TestOncomingTtcNear180Ignored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  SetHeadingDeg360(&obstacle, 178.0);
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "oncoming 178deg ttc execute");
  ExpectTrue(!AlarmActive(frame),
             "left oncoming TTC near 180 deg must not latch");
}

void TestOncomingTtcLeftBandLatches() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  SetHeadingDeg360(&obstacle, 190.0);
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "oncoming left 190deg ttc execute");
  ExpectTrue(AlarmActive(frame),
             "left oncoming TTC in 184~225 deg should latch");
}

void TestOncomingTtcLeftWrongSideIgnored() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  SetHeadingDeg360(&obstacle, 170.0);
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "oncoming left 170deg ttc execute");
  ExpectTrue(!AlarmActive(frame),
             "left oncoming TTC in the right-side 45~176 band must not latch");
}

void TestOncomingTtcRightBandLatches() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcRightVehicle();
  SetHeadingDeg360(&obstacle, 170.0);
  SetLatRates(&obstacle, 0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "oncoming right 170deg ttc execute");
  ExpectTrue(AlarmActive(frame),
             "right oncoming TTC in 45~176 deg should latch");
}

void TestOncomingTtcNeedsBothHeadings() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  SetHeadingDeg360(&obstacle, 180.0);
  const double vel_h = 190.0 * M_PI / 180.0;
  obstacle.vx = 10.0 * std::cos(vel_h);
  obstacle.vy = 10.0 * std::sin(vel_h);
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "oncoming body-only 180 execute");
  ExpectTrue(!AlarmActive(frame),
             "oncoming TTC needs body AND velocity in the side band");
}

void TestOncomingOccupancyIgnoresHeading() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 262;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.heading = 178.0 * M_PI / 180.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.vx = 10.0 * std::cos(obstacle.heading);
  obstacle.vy = 10.0 * std::sin(obstacle.heading);
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;  // gap ≈ 0.5 ≤ warning_gap
  obstacle.vel_y_rel = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "oncoming occupancy no-heading execute");
  ExpectTrue(AlarmActive(frame),
             "oncoming occupancy must WARNING even near 180 deg");
}

void TestLongitudinalDepartingDoesNotSqueeze() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  auto obstacle = MakeSoftRightCloser(15874);
  obstacle.heading = 0.0;
  obstacle.vel_x_rel = -2.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "lon-depart squeeze execute");
  ExpectTrue(!AlarmActive(frame),
             "rear receding vehicle must not side-squeeze");
}

void TestAheadApproachingStillSqueezes() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  AddProcessed(&frame, MakeSoftLeftCloser(15881, 12.0, -2.0, 0.0));

  ExpectTrue(RunTimes(&task, &frame, 3), "ahead approaching squeeze execute");
  ExpectTrue(AlarmActive(frame),
             "slower/static vehicle ahead should still squeeze");
}

void TestAheadDepartingDoesNotSqueeze() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  AddProcessed(&frame, MakeSoftLeftCloser(15882, 12.0, 0.8, 0.0));

  ExpectTrue(RunTimes(&task, &frame, 3), "ahead departing squeeze execute");
  ExpectTrue(!AlarmActive(frame),
             "vehicle pulling away ahead must not side-squeeze");
}

void TestBehindApproachingStillSqueezes() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  AddProcessed(&frame, MakeSoftLeftCloser(15883, -8.0, 0.8, 0.0));

  ExpectTrue(RunTimes(&task, &frame, 3), "behind approaching squeeze execute");
  ExpectTrue(AlarmActive(frame),
             "vehicle catching up from behind should still squeeze");
}

void TestOverlapNegativeVelXStillSqueezes() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  AddProcessed(&frame, MakeSoftLeftCloser(15884, 2.0, -2.0, 0.0));

  ExpectTrue(RunTimes(&task, &frame, 3), "overlap negative vx squeeze execute");
  ExpectTrue(AlarmActive(frame),
             "alongside slower vehicle must not be treated as departing");
}

void TestSameDirClosingStillSqueezesWithEgo() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  SeedEgo(&frame);
  WorldModelObstacle obstacle;
  obstacle.id = 51;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.heading = 0.0;
  // Path C: wide side band AND high-risk band.
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.vel_x_rel = 0.0;
  SetLatRates(&obstacle, -0.5);
  SetInwardHeading(&obstacle, true);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "same-dir closing squeeze execute");
  ExpectTrue(AlarmActive(frame),
             "same-direction laterally closing vehicle should still squeeze");
}

// Frame 450: static right-side vehicle with leftover +vy used to TTC-warn.
void TestStaticResidualVyDoesNotTtc() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 66534;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.is_static = true;
  obstacle.width = 1.850125;
  obstacle.region.ego_right_area = true;
  obstacle.region.ego_right_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.9;
  // gap ≈ 3.6-1.3-0.925 ≈ 1.38 > warning_gap(0.90); TTC from leftover vy
  // must stay off because is_static zeros the closing rate.
  obstacle.sl_coordinate.SL_l = -3.6;
  obstacle.vel_y_rel = 0.380506;
  obstacle.sl_coordinate.SL_l_dot = 0.380506;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static residual-vy execute");
  ExpectTrue(!AlarmActive(frame),
             "is_static leftover vy must not TTC-squeeze");
}

// Frame 862: static right-front vehicle, SL overlap → negative SideGapM.
void TestStaticNegativeGapDoesNotOccupancy() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 66534;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.is_static = true;
  obstacle.width = 1.99;
  obstacle.region.ego_right_area = true;
  obstacle.region.ego_right_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 3.5;
  obstacle.sl_coordinate.SL_l = -1.500459;
  obstacle.vel_y_rel = -0.306297;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static negative-gap execute");
  ExpectTrue(!AlarmActive(frame),
             "negative occupancy gap must not squeeze");
}

void TestStaticAngledRearOccupancyUsesBodyClearance() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle = MakeObstacle(5908, false, true);
  obstacle.is_static = true;
  obstacle.region.ego_right_area = true;
  obstacle.x = -2.088993;
  obstacle.y = -3.307743;
  obstacle.heading = -0.330517;
  obstacle.length = 4.209579;
  obstacle.width = 1.783083;
  obstacle.sl_coordinate.SL_s = -2.086709;
  obstacle.sl_coordinate.SL_l = -3.314920;
  obstacle.sl_coordinate.path_heading = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static angled rear execute");
  ExpectTrue(!AlarmActive(frame),
             "SL projected width must not warn when body clearance is wide");
}

void TestStaticPositiveWarningGapStillOccupancy() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 88;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.is_static = true;
  obstacle.width = 2.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  // gap ≈ 2.8-1.3-1.0 = 0.5 ∈ [0, 0.70]
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;
  obstacle.vel_y_rel = -0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "static positive-gap execute");
  ExpectTrue(AlarmActive(frame),
             "is_static parked hug in [0, warning_gap] should occupancy");
}

WorldModelObstacle MakeSoftTtcLeftVehicle() {
  WorldModelObstacle obstacle;
  obstacle.id = 260;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  // Path C: wide side band AND high-risk band.
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  // gap ≈ 3.5-1.3-1.0 = 1.2 > warning_gap; TTC only.
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 3.5;
  SetInwardHeading(&obstacle, true);
  return obstacle;
}

WorldModelObstacle MakeSoftTtcRightVehicle() {
  WorldModelObstacle obstacle;
  obstacle.id = 261;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.region.ego_right_area = true;
  obstacle.region.ego_right_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = -3.5;
  SetInwardHeading(&obstacle, false);
  return obstacle;
}

void TestFrenetLatTtcIgnoresBodyVy() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  obstacle.vel_y_rel = -0.8;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "frenet-on body-vy execute");
  ExpectTrue(!AlarmActive(frame),
             "default Frenet TTC must ignore body-frame vy when dl/dt is 0");
}

void TestFrenetLatTtcUsesSlLDot() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  obstacle.vel_y_rel = 0.0;
  obstacle.sl_coordinate.SL_l_dot = -0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "frenet-on sl-l-dot execute");
  ExpectTrue(AlarmActive(frame),
             "default Frenet TTC should latch on SL_l_dot closing");
}

void TestBodyLatTtcWhenFrenetOff() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.use_frenet_lat_ttc = false;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  obstacle.vel_y_rel = -0.5;
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "frenet-off body-vy execute");
  ExpectTrue(AlarmActive(frame),
             "body-frame TTC should latch when Frenet switch is off");
}

void TestHeadingAwareLatGapRaisesCritical() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  obstacle.width = 2.0;
  obstacle.length = 4.0;
  // Center far enough that rotated rear still clears IMM tractor rear.
  obstacle.x = 2.0;
  obstacle.heading = -30.0 * M_PI / 180.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "heading-aware gap execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
             "30deg box projects onto path-normal: gap 0.33m is IMMINENT");
}

void TestParallelLengthStillUsesWidthHalf() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.min_inward_heading_deg = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  obstacle.width = 2.0;
  obstacle.length = 4.0;
  obstacle.heading = 0.0;
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "parallel length gap execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_SQUEEZE);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "parallel box still uses width/2: ttc_lat 2.2s is WARNING");
}

// Frame 2637: inner-curve adjacent overtake. ~2° heading * 22 m/s looks like
// 0.8 m/s closing, but the vehicle is lane-keeping (not yawed into ego).
void TestInnerCurveParallelHeadingDoesNotSqueeze() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  obstacle.width = 1.76;
  obstacle.length = 4.4;
  obstacle.heading = -2.0 * M_PI / 180.0;
  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.sl_coordinate.SL_l = 3.98;
  SetLatRates(&obstacle, -0.80);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "inner-curve parallel execute");
  ExpectTrue(!AlarmActive(frame),
             "2deg inner-curve parallel traffic must not TTC-squeeze");
}

void TestOccupancyIgnoresShallowHeading() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  WorldModelObstacle obstacle;
  obstacle.id = 261;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  obstacle.heading = -2.0 * M_PI / 180.0;
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = 2.8;  // gap ≈ 0.5 ≤ warning_gap
  obstacle.vel_y_rel = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "occupancy no-heading squeeze execute");
  ExpectTrue(AlarmActive(frame),
             "occupancy must WARNING without inward heading");
}

void TestTtcFarRequiresBothInwardHeadings() {
  SideSqueezeAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeSoftTtcLeftVehicle();
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;  // velocity along path, body still 10°
  SetLatRates(&obstacle, -0.5);
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc body-only heading squeeze execute");
  ExpectTrue(!AlarmActive(frame),
             "TTC path outside occupancy needs body AND velocity inward");
}

WorldModelObstacle MakeWideHighRiskObstacle(uint32_t id, bool left_high_risk) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.width = 2.0;
  // A/B require the wide side band (ego_*_area), not only the high-risk band.
  obstacle.region.ego_left_area = left_high_risk;
  obstacle.region.ego_right_area = !left_high_risk;
  obstacle.region.ego_left_high_risk_area = left_high_risk;
  obstacle.region.ego_right_high_risk_area = !left_high_risk;
  // ContourGap ≈ 3.5-1.3-1.0 = 1.2 → within presence_max_gap(1.5), above
  // default warning_gap(0.90) so D occupancy stays off on short frames.
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = left_high_risk ? 3.5 : -3.5;
  obstacle.vel_y_rel = 0.0;
  return obstacle;
}

void SeedFrameAt(Frame* frame, double time_sec, const WorldModelObstacle& obstacle,
                 const InputSnapshot& input) {
  frame->Init(static_cast<uint64_t>(time_sec * 100.0), time_sec, input);
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 5.0;
  AddProcessed(frame, obstacle);
}

InputSnapshot MakeChassisTurnInput(bool left_on, bool right_on) {
  InputSnapshot input;
  input.chassis.received = true;
  auto* body = input.chassis_snapshot.mutable_vehicle_body_info();
  body->set_left_turn_signal(left_on);
  body->set_right_turn_signal(right_on);
  return input;
}

InputSnapshot MakeLeadInput(int32_t lead_id, uint32_t maneuver, bool left_signal,
                            bool right_signal) {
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

void TestHighRiskDwellLatchesAfterFiveSeconds() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 5.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  const auto obstacle = MakeWideHighRiskObstacle(501, true);
  Frame frame;
  GuardianOutput output;

  SeedFrameAt(&frame, 0.0, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell t=0 execute");
  ExpectTrue(!AlarmActive(frame), "dwell must not latch at t=0");

  // consecutive_frames=3: alarm pulses on the third dwell-true frame.
  SeedFrameAt(&frame, 5.01, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell t=5.01 execute");
  SeedFrameAt(&frame, 5.11, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell t=5.11 execute");
  SeedFrameAt(&frame, 5.21, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell t=5.21 execute");
  ExpectTrue(AlarmActive(frame),
             "same-id high-risk dwell >5s must pulse WARNING once");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active,
             "dwell left HR must light left_warn");

  SeedFrameAt(&frame, 5.31, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell t=5.31 after pulse");
  ExpectTrue(!AlarmActive(frame),
             "same-id dwell must stay silent after one confirmed pulse");
}

void TestHighRiskDwellResetsWhenLeavingHighRisk() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 5.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  auto obstacle = MakeWideHighRiskObstacle(502, true);
  Frame frame;
  GuardianOutput output;

  SeedFrameAt(&frame, 0.0, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset seed execute");
  SeedFrameAt(&frame, 3.0, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset mid execute");

  // Dwell accumulates on wide side band (ego_*_area), not only high-risk.
  obstacle.region.ego_left_area = false;
  obstacle.region.ego_left_high_risk_area = false;
  SeedFrameAt(&frame, 3.5, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset leave HR execute");

  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  SeedFrameAt(&frame, 4.0, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset reenter execute");
  SeedFrameAt(&frame, 8.5, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset 4.5s after reenter");
  SeedFrameAt(&frame, 8.6, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset hold1");
  SeedFrameAt(&frame, 8.7, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset hold2");
  ExpectTrue(!AlarmActive(frame),
             "leaving high-risk must reset dwell timer");

  SeedFrameAt(&frame, 9.1, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset past5 execute");
  SeedFrameAt(&frame, 9.2, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset past5 hold1");
  SeedFrameAt(&frame, 9.3, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset past5 hold2");
  ExpectTrue(AlarmActive(frame),
             "dwell must pulse after >5s continuous from reentry");

  SeedFrameAt(&frame, 9.4, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset after pulse");
  ExpectTrue(!AlarmActive(frame),
             "dwell pulse must not re-fire while still in high-risk");

  // Leave and re-enter after the first pulse: same ID must not dwell again.
  obstacle.region.ego_left_area = false;
  obstacle.region.ego_left_high_risk_area = false;
  SeedFrameAt(&frame, 10.0, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset leave after pulse");
  obstacle.region.ego_left_area = true;
  obstacle.region.ego_left_high_risk_area = true;
  SeedFrameAt(&frame, 10.1, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset reenter after pulse");
  SeedFrameAt(&frame, 15.2, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset 5s+ after second enter");
  SeedFrameAt(&frame, 15.3, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset second enter hold1");
  SeedFrameAt(&frame, 15.4, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-reset second enter hold2");
  ExpectTrue(!AlarmActive(frame),
             "same-id dwell must not pulse again after first confirmation");
}

void TestHighRiskDwellPulseDoesNotBlockWarningGap() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 5.0;
  config.classified_risk.side_squeeze.warning_gap_m = 0.7;
  SideSqueezeAlarmTask task(MakeInjector(config));
  auto obstacle = MakeWideHighRiskObstacle(505, true);
  Frame frame;
  GuardianOutput output;

  SeedFrameAt(&frame, 0.0, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap seed");
  SeedFrameAt(&frame, 5.01, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap t=5.01");
  SeedFrameAt(&frame, 5.11, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap t=5.11");
  SeedFrameAt(&frame, 5.21, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap t=5.21");
  ExpectTrue(AlarmActive(frame), "dwell pulse before gap tighten");

  SeedFrameAt(&frame, 5.31, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap after pulse silent");
  ExpectTrue(!AlarmActive(frame),
             "dwell-only path must be silent after pulse");

  // Tighten occupancy into warning_gap (0.7m): gap path must still latch.
  // gap ≈ 2.8-1.3-1.0 = 0.5 ≤ 0.7.
  obstacle.sl_coordinate.SL_l = 2.8;
  SeedFrameAt(&frame, 5.41, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap tighten 1");
  SeedFrameAt(&frame, 5.51, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap tighten 2");
  SeedFrameAt(&frame, 5.61, obstacle);
  ExpectTrue(task.Execute(&frame, &output), "dwell-gap tighten 3");
  ExpectTrue(AlarmActive(frame),
             "0.7m warning_gap must still latch after dwell pulse");
}

void TestHighRiskDwellDoesNotInheritAcrossIds() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 5.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  GuardianOutput output;

  SeedFrameAt(&frame, 0.0, MakeWideHighRiskObstacle(503, true));
  ExpectTrue(task.Execute(&frame, &output), "dwell-id A seed");
  SeedFrameAt(&frame, 4.5, MakeWideHighRiskObstacle(503, true));
  ExpectTrue(task.Execute(&frame, &output), "dwell-id A mid");
  SeedFrameAt(&frame, 5.0, MakeWideHighRiskObstacle(504, true));
  ExpectTrue(task.Execute(&frame, &output), "dwell-id B enter");
  SeedFrameAt(&frame, 5.1, MakeWideHighRiskObstacle(504, true));
  ExpectTrue(task.Execute(&frame, &output), "dwell-id B hold1");
  SeedFrameAt(&frame, 5.2, MakeWideHighRiskObstacle(504, true));
  ExpectTrue(task.Execute(&frame, &output), "dwell-id B hold2");
  ExpectTrue(!AlarmActive(frame),
             "new obstacle id must not inherit prior dwell time");
}

void TestTurnIntentWithSameSideHighRiskLatches() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 0.0;  // disable
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  const auto obstacle = MakeWideHighRiskObstacle(510, true);
  SeedFrameAt(&frame, 1.0, obstacle, MakeChassisTurnInput(true, false));
  ExpectTrue(RunTimes(&task, &frame, 3), "ego left signal + left HR execute");
  ExpectTrue(AlarmActive(frame),
             "ego left turn + left high-risk vehicle must latch");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active,
             "signal_hr left must light left_warn");
}

void TestTurnIntentOppositeSideDoesNotLatch() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  SeedFrameAt(&frame, 1.0, MakeWideHighRiskObstacle(511, true),
              MakeChassisTurnInput(false, true));
  ExpectTrue(RunTimes(&task, &frame, 3), "right signal + left HR execute");
  ExpectTrue(!AlarmActive(frame),
             "opposite-side turn intent must not latch squeeze");
}

void TestLeadTurnSignalWithSameSideHighRiskLatches() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  SeedFrameAt(&frame, 1.0, MakeWideHighRiskObstacle(512, false),
              MakeLeadInput(7, 0, false, true));
  ExpectTrue(RunTimes(&task, &frame, 3), "lead right signal + right HR execute");
  ExpectTrue(AlarmActive(frame),
             "lead right turn + right high-risk vehicle must latch");
}

void TestLeadLaneChangeWithSameSideHighRiskLatches() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  // maneuver 3 = left change
  SeedFrameAt(&frame, 1.0, MakeWideHighRiskObstacle(513, true),
              MakeLeadInput(9, 3, false, false));
  ExpectTrue(RunTimes(&task, &frame, 3), "lead LC left + left HR execute");
  ExpectTrue(AlarmActive(frame),
             "lead left LC maneuver + left high-risk vehicle must latch");
}

// Frame 522 regression: ahead vehicle only marked by forward high-risk extend
// + same-side turn intent must NOT fire signal_hr (not longitudinally
// alongside the ego body).
WorldModelObstacle MakeAheadHighRiskObstacle(uint32_t id, bool left_high_risk) {
  WorldModelObstacle obstacle = MakeWideHighRiskObstacle(id, left_high_risk);
  // Rear bumper ~14m > ego front ~6.5m → fully ahead of tractor body.
  obstacle.x = 20.0;
  obstacle.y = left_high_risk ? 4.0 : -4.0;
  obstacle.length = 12.0;
  obstacle.width = 2.5;
  obstacle.heading = 0.0;
  obstacle.sl_coordinate.SL_s = 20.0;
  obstacle.sl_coordinate.SL_l = left_high_risk ? 0.15 : -0.15;
  return obstacle;
}

void TestAheadHighRiskTurnIntentDoesNotLatch() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  SeedFrameAt(&frame, 1.0, MakeAheadHighRiskObstacle(522, false),
              MakeChassisTurnInput(false, true));
  ExpectTrue(RunTimes(&task, &frame, 3),
             "ahead right HR + right signal execute");
  ExpectTrue(!AlarmActive(frame),
             "ahead vehicle in forward HR tip must not signal_hr latch");
}

void TestAheadHighRiskDwellDoesNotLatch() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 5.0;
  config.classified_risk.side_squeeze.consecutive_frames = 1;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  const auto obstacle = MakeAheadHighRiskObstacle(523, true);
  SeedFrameAt(&frame, 1.0, obstacle);
  ExpectTrue(task.Execute(&frame, nullptr), "ahead dwell t0");
  SeedFrameAt(&frame, 6.5, obstacle);
  ExpectTrue(task.Execute(&frame, nullptr), "ahead dwell past 5s");
  ExpectTrue(!AlarmActive(frame),
             "ahead-only high-risk dwell must not accumulate/latch");
}

// ContourGap ≈ 4.0-1.3-1.0 = 1.7 > presence_max_gap(1.5): A/B must not fire.
void TestPresenceGapAboveMaxBlocksAb() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.high_risk_dwell_sec = 5.0;
  config.classified_risk.side_squeeze.consecutive_frames = 1;
  config.classified_risk.side_squeeze.presence_max_gap_m = 1.5;
  SideSqueezeAlarmTask task(MakeInjector(config));
  Frame frame;
  WorldModelObstacle obstacle = MakeWideHighRiskObstacle(530, true);
  obstacle.sl_coordinate.SL_l = 4.0;

  SeedFrameAt(&frame, 0.0, obstacle, MakeChassisTurnInput(true, false));
  ExpectTrue(task.Execute(&frame, nullptr), "presence-gap signal t0");
  ExpectTrue(!AlarmActive(frame),
             "signal_hr must not latch when ContourGap > presence_max_gap");

  SeedFrameAt(&frame, 5.1, obstacle);
  ExpectTrue(task.Execute(&frame, nullptr), "presence-gap dwell past 5s");
  ExpectTrue(!AlarmActive(frame),
             "dwell must not accumulate when ContourGap > presence_max_gap");
}

void TestLowSpeedImminentGapLutBlocksDImm() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.imminent_gap_speed_kph = {0.0, 5.0, 30.0};
  config.classified_risk.side_squeeze.imminent_gap_m_by_speed = {0.40, 0.40,
                                                                0.50};
  config.classified_risk.side_squeeze.path_e_body_confirm_max_speed_kph = 0.0;
  SideSqueezeAlarmTask task(MakeInjector(config));

  Frame low = MakeFrame();
  low.mutable_ego_model()->state.speed_mps = 0.5;  // 1.8 kph → gap ceil 0.40
  WorldModelObstacle near = MakeObstacle(5691, true, false);
  near.sl_coordinate.SL_l = 2.75;  // ContourGap ≈ 0.45
  near.y = near.sl_coordinate.SL_l;
  AddProcessed(&low, near);
  ExpectTrue(RunTimes(&task, &low, 3), "low-speed gap 0.45 execute");
  const auto* low_ev = FindClassified(low, RiskType::SIDE_SQUEEZE);
  ExpectTrue(low_ev != nullptr && low_ev->severity == RiskSeverity::WARNING,
             "low-speed LUT 0.40 must not D-IMM at ContourGap 0.45");

  SideSqueezeAlarmTask task_close(MakeInjector(config));
  Frame low_close = MakeFrame();
  low_close.mutable_ego_model()->state.speed_mps = 0.5;
  WorldModelObstacle closer = MakeObstacle(5692, true, false);
  closer.sl_coordinate.SL_l = 2.55;  // ContourGap ≈ 0.25
  closer.y = closer.sl_coordinate.SL_l;
  closer.vx = 10.0;
  AddProcessed(&low_close, closer);
  ExpectTrue(RunTimes(&task_close, &low_close, 3), "low-speed gap 0.25 execute");
  const auto* close_ev = FindClassified(low_close, RiskType::SIDE_SQUEEZE);
  ExpectTrue(close_ev != nullptr && close_ev->severity == RiskSeverity::IMMINENT,
             "low-speed ContourGap 0.25 still D-IMM under LUT 0.40");
}

void TestLowSpeedPathERequiresBodyConfirm() {
  auto config = MakeConfig();
  config.classified_risk.side_squeeze.path_e_body_confirm_max_speed_kph = 10.0;
  config.classified_risk.side_squeeze.imminent_gap_speed_kph = {0.0, 30.0};
  config.classified_risk.side_squeeze.imminent_gap_m_by_speed = {0.40, 0.50};
  // Keep D-IMM from stealing the case: ContourGap 0.41 > 0.40.
  SideSqueezeAlarmTask low_task(MakeInjector(config));
  Frame low = MakeFrame();
  low.mutable_ego_model()->state.speed_mps = 0.26;  // ~0.94 kph
  WorldModelObstacle obstacle = MakeObstacle(5693, true, false);
  obstacle.x = config.ego_geometry.ego_front_offset_m + 1.0;
  obstacle.sl_coordinate.SL_l = 2.71;  // ContourGap ≈ 0.41
  obstacle.y = obstacle.sl_coordinate.SL_l;
  obstacle.is_static = true;
  obstacle.vx = 12.0;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::LEFT;
  obstacle.collision_info.ttc_sec = 0.0;
  AddProcessed(&low, obstacle);
  ExpectTrue(RunTimes(&low_task, &low, 3), "low-speed path-E confirm execute");
  const auto* low_ev = FindClassified(low, RiskType::SIDE_SQUEEZE);
  ExpectTrue(
      low_ev == nullptr || low_ev->severity != RiskSeverity::IMMINENT,
      "low-speed Path E must not IMM when ContourGap 0.41 > effective 0.40");

  SideSqueezeAlarmTask high_task(MakeInjector(config));
  Frame high = MakeFrame();
  high.mutable_ego_model()->state.speed_mps = 8.0;  // 28.8 kph > 10
  WorldModelObstacle fast = obstacle;
  fast.id = 5694;
  AddProcessed(&high, fast);
  ExpectTrue(RunTimes(&high_task, &high, 3), "high-speed path-E execute");
  const auto* high_ev = FindClassified(high, RiskType::SIDE_SQUEEZE);
  ExpectTrue(high_ev != nullptr && high_ev->severity == RiskSeverity::IMMINENT,
             "above path_e confirm speed Path E may still IMM on buffered coll");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(side_squeeze_alarm_task_unit_test, TestRearFastAwaySkipsBodyTighten) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearFastAwaySkipsBodyTighten();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionRearBumperGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionRearBumperGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test,
     TestSideCollisionPastEgoFrontSkipsBehindImmRear) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionPastEgoFrontSkipsBehindImmRear();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestTrailerFlankContourGapStaysWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTrailerFlankContourGapStaysWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestTrailerFlankPathLateralShiftDoesNotReopenImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTrailerFlankPathLateralShiftDoesNotReopenImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOccupancyNeedsLongitudinalOverlap) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccupancyNeedsLongitudinalOverlap();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionFrontBumperGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionFrontBumperGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHighRiskForwardBandOccupancy) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskForwardBandOccupancy();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCutoutBufferedCollDemotesWithoutActualContourRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCutoutBufferedCollDemotesWithoutActualContourRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCutoutBufferedCollKeepsImminentWithActualContourRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCutoutBufferedCollKeepsImminentWithActualContourRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLonOverlapSameSpeedKeepsSideCollImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLonOverlapSameSpeedKeepsSideCollImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLonOverlapHighLatSpeedKeepsSideCollImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLonOverlapHighLatSpeedKeepsSideCollImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCutoutDimmsOnlyDemotesAndKeeps) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCutoutDimmsOnlyDemotesAndKeeps();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCutoutFitArmDemotesAndKeeps) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCutoutFitArmDemotesAndKeeps();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCutoutExitHoldKeepsTightenThenExpires) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCutoutExitHoldKeepsTightenThenExpires();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestGapUpgradeWithoutClosingSpeed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestGapUpgradeWithoutClosingSpeed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHeadingClosingSideCollisionTtcGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHeadingClosingSideCollisionTtcGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestFrame563WeakHeadingStaysWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrame563WeakHeadingStaysWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestIntrudingSideCollisionTtcGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestIntrudingSideCollisionTtcGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionRequiresGapBelowConfiguredLimit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionRequiresGapBelowConfiguredLimit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestEgoSpeedAtOrBelowGateDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEgoSpeedAtOrBelowGateDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHighRiskOnlyOccupancyLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskOnlyOccupancyLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestRightHighRiskOnlyOccupancyLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRightHighRiskOnlyOccupancyLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHighRiskOnlyLargeGapDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskOnlyLargeGapDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSoftTtcWarningRequiresSideArea) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSoftTtcWarningRequiresSideArea();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSoftTtcWithoutSideAreaIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSoftTtcWithoutSideAreaIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSoftTtcWithoutHighRiskIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSoftTtcWithoutHighRiskIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestWarningGapRequiresHighRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWarningGapRequiresHighRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestNonPrimaryDebugObstacleCappedToWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNonPrimaryDebugObstacleCappedToWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestNonPrimaryDebugObstacleCanReachImminentWhenAllowed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNonPrimaryDebugObstacleCanReachImminentWhenAllowed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOccOnlyFusionCappedToWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccOnlyFusionCappedToWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOccOnlyFusionCanReachImminentWhenAllowed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccOnlyFusionCanReachImminentWhenAllowed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOccPlusCameraFusionCanReachImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccPlusCameraFusionCanReachImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestWarningGapSlowDepartingStillLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWarningGapSlowDepartingStillLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestWarningGapFleeingDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWarningGapFleeingDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestImminentGapRaisesImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestImminentGapRaisesImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCriticalGapByClosingRaisesCritical) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCriticalGapByClosingRaisesCritical();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCriticalCollTtcRaisesCritical) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCriticalCollTtcRaisesCritical();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestWarningGapAboveImminentStaysWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWarningGapAboveImminentStaysWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestTtcLatRaisesImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTtcLatRaisesImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestTtcLatRaisesCritical) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTtcLatRaisesCritical();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionRaisesCritical) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionRaisesCritical();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionWithoutSideAreaIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionWithoutSideAreaIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionCriticalBandRaisesCritical) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionCriticalBandRaisesCritical();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionImminentBandRaisesImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionImminentBandRaisesImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSideCollisionTtcAtImminentLimitDoesNotUpgrade) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSideCollisionTtcAtImminentLimitDoesNotUpgrade();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestWideSideAreaIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWideSideAreaIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestPedestrianAndBicycleIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPedestrianAndBicycleIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestFrontLeftCollisionRaisesCritical) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontLeftCollisionRaisesCritical();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestRearLeftCollisionNotPathEImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearLeftCollisionNotPathEImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestWarningGapWithoutHighRiskDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWarningGapWithoutHighRiskDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestBothSidesSqueezeSetsBothNotAction) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBothSidesSqueezeSetsBothNotAction();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLeftObstaclePositiveVelYDoesNotRaiseRightWarn) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLeftObstaclePositiveVelYDoesNotRaiseRightWarn();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCrossingHeadingDoesNotSqueeze) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingHeadingDoesNotSqueeze();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOncomingOverlapStillSqueezes) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingOverlapStillSqueezes();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOncomingTtcNear180Ignored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingTtcNear180Ignored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOncomingTtcLeftBandLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingTtcLeftBandLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOncomingTtcLeftWrongSideIgnored) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingTtcLeftWrongSideIgnored();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOncomingTtcRightBandLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingTtcRightBandLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOncomingTtcNeedsBothHeadings) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingTtcNeedsBothHeadings();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOncomingOccupancyIgnoresHeading) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingOccupancyIgnoresHeading();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLongitudinalDepartingDoesNotSqueeze) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLongitudinalDepartingDoesNotSqueeze();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestAheadApproachingStillSqueezes) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAheadApproachingStillSqueezes();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestAheadDepartingDoesNotSqueeze) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAheadDepartingDoesNotSqueeze();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestBehindApproachingStillSqueezes) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBehindApproachingStillSqueezes();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOverlapNegativeVelXStillSqueezes) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOverlapNegativeVelXStillSqueezes();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestSameDirClosingStillSqueezesWithEgo) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSameDirClosingStillSqueezesWithEgo();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestStaticResidualVyDoesNotTtc) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStaticResidualVyDoesNotTtc();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestStaticNegativeGapDoesNotOccupancy) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStaticNegativeGapDoesNotOccupancy();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestStaticAngledRearOccupancyUsesBodyClearance) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStaticAngledRearOccupancyUsesBodyClearance();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestStaticPositiveWarningGapStillOccupancy) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStaticPositiveWarningGapStillOccupancy();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestFrenetLatTtcIgnoresBodyVy) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetLatTtcIgnoresBodyVy();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestFrenetLatTtcUsesSlLDot) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrenetLatTtcUsesSlLDot();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestBodyLatTtcWhenFrenetOff) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBodyLatTtcWhenFrenetOff();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHeadingAwareLatGapRaisesCritical) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHeadingAwareLatGapRaisesCritical();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestParallelLengthStillUsesWidthHalf) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestParallelLengthStillUsesWidthHalf();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestInnerCurveParallelHeadingDoesNotSqueeze) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInnerCurveParallelHeadingDoesNotSqueeze();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestOccupancyIgnoresShallowHeading) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOccupancyIgnoresShallowHeading();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestTtcFarRequiresBothInwardHeadings) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTtcFarRequiresBothInwardHeadings();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestFitClosingRaisesImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFitClosingRaisesImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestFitClosingGates) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFitClosingGates();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestFitClosingResetsOnMiss) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFitClosingResetsOnMiss();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHighRiskDwellLatchesAfterFiveSeconds) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskDwellLatchesAfterFiveSeconds();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHighRiskDwellResetsWhenLeavingHighRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskDwellResetsWhenLeavingHighRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHighRiskDwellPulseDoesNotBlockWarningGap) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskDwellPulseDoesNotBlockWarningGap();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestHighRiskDwellDoesNotInheritAcrossIds) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestHighRiskDwellDoesNotInheritAcrossIds();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestTurnIntentWithSameSideHighRiskLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTurnIntentWithSameSideHighRiskLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestTurnIntentOppositeSideDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTurnIntentOppositeSideDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLeadTurnSignalWithSameSideHighRiskLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLeadTurnSignalWithSameSideHighRiskLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLeadLaneChangeWithSameSideHighRiskLatches) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLeadLaneChangeWithSameSideHighRiskLatches();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestAheadHighRiskTurnIntentDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAheadHighRiskTurnIntentDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestAheadHighRiskDwellDoesNotLatch) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAheadHighRiskDwellDoesNotLatch();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestPresenceGapAboveMaxBlocksAb) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPresenceGapAboveMaxBlocksAb();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLowSpeedImminentGapLutBlocksDImm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLowSpeedImminentGapLutBlocksDImm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestLowSpeedPathERequiresBodyConfirm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLowSpeedPathERequiresBodyConfirm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_squeeze_alarm_task_unit_test, TestCutoutConfirmStillUsesCutoutGapWithLut) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCutoutConfirmStillUsesCutoutGapWithLut();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

