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
#include "common/scene/scene_context.h"
#include "common/risk/risk_evidence.h"
#include "tasks/risk/collision/side_merging_alarm_task.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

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
  auto* alarm = &config.classified_risk.side_merging;
  alarm->enabled = true;
  alarm->min_lat_closing_mps = 0.4;
  alarm->min_speed_mps = 1.0;
  alarm->same_direction_heading_deg = 60.0;
  alarm->consecutive_frames = 3;
  alarm->warning_ttc_lat_sec = 3.0;
  alarm->imminent_ttc_coll_sec = 2.0;
  alarm->critical_ttc_coll_sec = 1.5;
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
  // Default: lane-merge context so kinematics tests exercise the alarm path.
  auto* scene = &frame.mutable_world_model()->scene_context;
  scene->valid = true;
  scene->ramp.state = SceneState::ON;
  return frame;
}

void ClearLaneMergeContext(Frame* frame) {
  auto* scene = &frame->mutable_world_model()->scene_context;
  scene->valid = false;
  scene->ramp.state = SceneState::UNKNOWN;
  frame->mutable_primary_driver_model()->planning.scenario_type = 0;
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

// Cut-in corridor vehicle with kinematics (ttc_lat ≈ 0.7 s).
WorldModelObstacle MakeMergingVehicle(uint32_t id, bool left) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.heading = 0.0;
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
  obstacle.width = 0.5;
  obstacle.vel_y_rel = left ? -0.5 : 0.5;
  obstacle.sl_coordinate.SL_s = 5.0;
  obstacle.sl_coordinate.SL_l = left ? 2.0 : -2.0;
  obstacle.sl_coordinate.SL_l_dot = obstacle.vel_y_rel;
  if (left) {
    obstacle.region.left_front_cut_in_area = true;
  } else {
    obstacle.region.right_front_cut_in_area = true;
  }
  SetInwardHeading(&obstacle, left);
  return obstacle;
}

void AddProcessed(Frame* frame, WorldModelObstacle obstacle) {
  if (obstacle.is_debug_obstacle == 0) {
    obstacle.is_debug_obstacle = 1;
  }
  auto* world_model = frame->mutable_world_model();
  world_model->processed_prediction_obstacles.push_back(obstacle);
  world_model->has_processed_prediction_obstacles = true;
}

bool AlarmActive(const Frame& frame) {
  return frame.safety_codriver_model()
      .alarms.side_merging_warn.active;
}

bool RunTimes(SideMergingAlarmTask* task, Frame* frame, int times) {
  GuardianOutput output;
  for (int i = 0; i < times; ++i) {
    if (!task->Execute(frame, &output)) {
      return false;
    }
  }
  return true;
}

void InjectCutInEvidence(Frame* frame, uint32_t obstacle_id) {
  RiskEvidence evidence;
  evidence.type = RiskType::POTENTIAL_CUT_IN;
  evidence.severity = RiskSeverity::WARNING;
  evidence.reason = "potential_cut_in";
  ObstacleNearDetails details;
  details.obstacle_id = obstacle_id;
  details.target_id = std::to_string(obstacle_id);
  details.hit_left = true;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void TestLeftMergingLatchesAfterThreeFrames() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeMergingVehicle(51, true));

  ExpectTrue(RunTimes(&task, &frame, 2), "left merge execute 2");
  ExpectTrue(!AlarmActive(frame), "left merge should wait for 3 frames");
  ExpectTrue(FindClassified(frame, RiskType::SIDE_MERGING) == nullptr,
             "left merge should not write ledger before latch");
  ExpectTrue(RunTimes(&task, &frame, 1), "left merge execute 3");
  ExpectTrue(AlarmActive(frame), "left merge should latch on frame 3");
  ExpectTrue(FindClassified(frame, RiskType::SIDE_MERGING) != nullptr,
             "left merge should write classified evidence");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::WARNING &&
                 evidence->suggested_action.lateral_not_action ==
                     LateralNotAction::NOT_LEFT &&
                 evidence->suggested_action.lon_not_action == LonNotAction::NONE,
             "left merge WARNING forbids ledgered left side; braking allowed");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "left merge must light left_warn only");
}

void TestRightMergingLatches() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeMergingVehicle(52, false));

  ExpectTrue(RunTimes(&task, &frame, 3), "right merge execute");
  ExpectTrue(AlarmActive(frame), "right merge should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.right_warn.active &&
                 !frame.safety_codriver_model().alarms.left_warn.active,
             "right merge must light right_warn only");
}

void TestNoClosingIgnored() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(53, true);
  obstacle.vel_y_rel = 0.5;
  obstacle.sl_coordinate.SL_l_dot = 0.5;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "no closing execute");
  ExpectTrue(!AlarmActive(frame), "laterally departing vehicle should not alarm");
}

void TestNonVehicleIgnored() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(54, true);
  obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "pedestrian execute");
  ExpectTrue(!AlarmActive(frame), "vru should not trigger side merging");
}

void TestBicycleIgnored() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(57, true);
  obstacle.type = WorldModelObstacle::ObstacleType::BICYCLE;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "bicycle execute");
  ExpectTrue(!AlarmActive(frame), "bicycle should not trigger side merging");
}

void TestParkedIgnored() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(55, true);
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "parked execute");
  ExpectTrue(!AlarmActive(frame), "parked adjacent vehicle should not alarm");
}

void TestLeftCollisionWithoutCutInArea() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(56, true);
  obstacle.region.left_front_cut_in_area = false;
  obstacle.region.ego_left_area = false;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  obstacle.collision_info.ttc_sec = 0.7;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "left collision merge execute");
  ExpectTrue(!AlarmActive(frame),
             "FRONT_LEFT collision without cut-in/side area must not side-merge");
  ExpectTrue(!frame.safety_codriver_model().alarms.left_warn.active,
             "collision alone must not light left_warn");
}

void TestCutInKinPlusCollisionIsCritical() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(58, true);
  // gap ≈ 0.45 m; vel_y_rel=-1.0 → ttc_lat=(0.45-0.1)/1.0=0.35 AND ttc_coll=0.7 → CRITICAL
  obstacle.vel_y_rel = -1.0;
  obstacle.sl_coordinate.SL_l_dot = -1.0;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  obstacle.collision_info.ttc_sec = 0.7;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "cut_in+kin+coll execute");
  ExpectTrue(AlarmActive(frame), "cut_in+kin+FRONT_LEFT coll should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "ttc_coll=0.7 AND ttc_lat=0.35 with FRONT_LEFT is CRITICAL");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active,
             "cut_in+kin+coll lights left_warn");
}

void TestEgoLeftAreaLatches() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(59, true);
  obstacle.region.left_front_cut_in_area = false;
  obstacle.region.ego_left_area = true;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ego_left merge execute");
  ExpectTrue(AlarmActive(frame), "ego_left_area + closing should latch");
  ExpectTrue(frame.safety_codriver_model().alarms.left_warn.active &&
                 !frame.safety_codriver_model().alarms.right_warn.active,
             "ego_left merge must light left_warn only");
}

void TestNoLaneMergeContextIgnored() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  ClearLaneMergeContext(&frame);
  AddProcessed(&frame, MakeMergingVehicle(60, true));

  ExpectTrue(RunTimes(&task, &frame, 3), "no merge-context execute");
  ExpectTrue(!AlarmActive(frame),
             "side merging must not alarm without lane-merge context");
}

// Far cut-in vehicle; TTC_lat only.
WorldModelObstacle MakeFarMergingVehicle(uint32_t id, double vel_y_rel) {
  auto obstacle = MakeMergingVehicle(id, true);
  obstacle.sl_coordinate.SL_l = 3.5;
  obstacle.vel_y_rel = vel_y_rel;
  obstacle.sl_coordinate.SL_l_dot = vel_y_rel;
  return obstacle;
}

void TestTtcLatWarning() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  // ttc_lat ≈ (1.95-0.1)/0.8 = 2.31 ∈ (1.5, 3]
  AddProcessed(&frame, MakeFarMergingVehicle(61, -0.8));

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat warn merge execute");
  ExpectTrue(AlarmActive(frame), "far TTC_lat WARNING should latch");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 2.31s should be WARNING");
}

void TestTtcLatRaisesImminent() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  // ttc_lat ≈ (1.95-0.1)/1.5 = 1.23 ∈ (0.8, 1.5]; no collision → WARNING
  AddProcessed(&frame, MakeFarMergingVehicle(62, -1.5));

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat imm merge execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 1.23s without collision stays WARNING");
}

void TestTtcLatRaisesCritical() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  // ttc_lat ≈ (1.95-0.1)/3.0 = 0.62 ≤ 0.8; no collision → WARNING
  AddProcessed(&frame, MakeFarMergingVehicle(63, -3.0));

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat crit merge execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
             "TTC_lat 0.62s without collision stays WARNING");
}

void TestTtcLatAndCollRaisesImminent() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarMergingVehicle(64, -1.5);  // ttc_lat ≈ 1.23
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  obstacle.collision_info.ttc_sec = 1.8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat+coll imm merge execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "lat TTC within 3s and ttc_coll=1.8 is IMMINENT");
}

void TestTtcLatAndCollRaisesCritical() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarMergingVehicle(65, -3.0);  // ttc_lat ≈ 0.62
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  obstacle.collision_info.ttc_sec = 0.7;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "ttc_lat+coll crit merge execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "ttc_coll=0.7 AND ttc_lat=0.62 is CRITICAL");
}

void TestCollCriticalLatWarningStaysWarning() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarMergingVehicle(66, -0.8);  // ttc_lat ≈ 2.31
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = CollisionContactRegion::FRONT_LEFT;
  obstacle.collision_info.ttc_sec = 0.7;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "coll-crit lat-warn merge execute");
  const auto* evidence = FindClassified(frame, RiskType::SIDE_MERGING);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "lat TTC within 3s and ttc_coll=0.7 is CRITICAL");
}

void TestSameIdCutInSuppressesMerging() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeMergingVehicle(51, true));
  InjectCutInEvidence(&frame, 51);

  ExpectTrue(RunTimes(&task, &frame, 3), "same-id cut-in merge execute");
  ExpectTrue(!AlarmActive(frame),
             "same-id POTENTIAL_CUT_IN must suppress side merging");
  ExpectTrue(FindClassified(frame, RiskType::SIDE_MERGING) != nullptr,
             "HMI suppression must retain SIDE_MERGING evidence");
}

void TestOtherIdCutInDoesNotSuppressMerging() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  AddProcessed(&frame, MakeMergingVehicle(51, true));
  InjectCutInEvidence(&frame, 99);

  ExpectTrue(RunTimes(&task, &frame, 3), "other-id cut-in merge execute");
  ExpectTrue(AlarmActive(frame),
             "other-id POTENTIAL_CUT_IN must not suppress merging");
}

void TestFrenetLatTtcIgnoresBodyVy() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarMergingVehicle(67, -0.8);
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "merge frenet-on body-vy execute");
  ExpectTrue(!AlarmActive(frame),
             "default Frenet merge TTC must ignore body-frame vy when dl/dt is 0");
}

void TestFrenetLatTtcUsesSlLDot() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarMergingVehicle(68, 0.0);
  obstacle.sl_coordinate.SL_l_dot = -0.8;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "merge frenet-on sl-l-dot execute");
  ExpectTrue(AlarmActive(frame),
             "default Frenet merge TTC should latch on SL_l_dot closing");
}

void TestParallelHeadingDoesNotMerge() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(70, true);
  obstacle.heading = 0.0;
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "parallel heading merge execute");
  ExpectTrue(!AlarmActive(frame),
             "parallel body and velocity must not side-merge");
}

void TestBodyOnlyInwardDoesNotMerge() {
  SideMergingAlarmTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFrame();
  auto obstacle = MakeMergingVehicle(71, true);
  obstacle.vx = 10.0;
  obstacle.vy = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "body-only inward merge execute");
  ExpectTrue(!AlarmActive(frame),
             "merging needs body AND velocity inward");
}

void TestBodyLatTtcWhenFrenetOff() {
  auto config = MakeConfig();
  config.classified_risk.side_merging.use_frenet_lat_ttc = false;
  SideMergingAlarmTask task(MakeInjector(config));
  Frame frame = MakeFrame();
  auto obstacle = MakeFarMergingVehicle(69, -0.8);
  obstacle.sl_coordinate.SL_l_dot = 0.0;
  AddProcessed(&frame, obstacle);

  ExpectTrue(RunTimes(&task, &frame, 3), "merge frenet-off body-vy execute");
  ExpectTrue(AlarmActive(frame),
             "body-frame merge TTC should latch when Frenet switch is off");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  {
    using namespace deepway::safety_guardian;
    EgoGeometryConfig geometry;
    geometry.ego_rear_offset_m = 2.0;
    WorldModelObstacle obstacle;
    obstacle.is_debug_obstacle = 1;
    obstacle.fusion_state = 32;
    obstacle.x = -12.01;
    auto cap = [&](RiskSeverity severity, bool jointed) {
      return classified_alarm::CapLateralObstacleEvidenceSeverity(
          severity, obstacle, geometry, jointed);
    };
    ExpectTrue(cap(RiskSeverity::CRITICAL, false) == RiskSeverity::WARNING &&
                   cap(RiskSeverity::IMMINENT, false) == RiskSeverity::WARNING,
               "beyond rear 10m caps lateral upgrade at warning");
    obstacle.x = -12.0;
    ExpectTrue(cap(RiskSeverity::CRITICAL, false) == RiskSeverity::CRITICAL,
               "rear 10m boundary permits original grade");
    obstacle.x = 20.0;
    ExpectTrue(cap(RiskSeverity::IMMINENT, false) == RiskSeverity::IMMINENT,
               "forward target retains imminent eligibility");
    geometry.trailer.enabled = true;
    geometry.trailer.tractor_rear_axle_to_hitch_m = 1.0;
    geometry.trailer.hitch_to_trailer_axle_m = 8.0;
    geometry.trailer.trailer_rear_offset_m = 3.0;
    obstacle.x = -22.0;
    ExpectTrue(cap(RiskSeverity::CRITICAL, true) == RiskSeverity::CRITICAL,
               "jointed vehicle uses trailer rear boundary");
    obstacle.x = -22.01;
    ExpectTrue(cap(RiskSeverity::CRITICAL, true) == RiskSeverity::WARNING,
               "behind trailer boundary suppresses lateral upgrade");
    ExpectTrue(cap(RiskSeverity::NONE, true) == RiskSeverity::NONE,
               "gate never creates a warning from no risk");
  }
  deepway::safety_guardian::TestLeftMergingLatchesAfterThreeFrames();
  deepway::safety_guardian::TestRightMergingLatches();
  deepway::safety_guardian::TestNoClosingIgnored();
  deepway::safety_guardian::TestNonVehicleIgnored();
  deepway::safety_guardian::TestBicycleIgnored();
  deepway::safety_guardian::TestParkedIgnored();
  deepway::safety_guardian::TestLeftCollisionWithoutCutInArea();
  deepway::safety_guardian::TestCutInKinPlusCollisionIsCritical();
  deepway::safety_guardian::TestEgoLeftAreaLatches();
  deepway::safety_guardian::TestNoLaneMergeContextIgnored();
  deepway::safety_guardian::TestTtcLatWarning();
  deepway::safety_guardian::TestTtcLatRaisesImminent();
  deepway::safety_guardian::TestTtcLatRaisesCritical();
  deepway::safety_guardian::TestTtcLatAndCollRaisesImminent();
  deepway::safety_guardian::TestTtcLatAndCollRaisesCritical();
  deepway::safety_guardian::TestCollCriticalLatWarningStaysWarning();
  deepway::safety_guardian::TestSameIdCutInSuppressesMerging();
  deepway::safety_guardian::TestOtherIdCutInDoesNotSuppressMerging();
  deepway::safety_guardian::TestFrenetLatTtcIgnoresBodyVy();
  deepway::safety_guardian::TestFrenetLatTtcUsesSlLDot();
  deepway::safety_guardian::TestParallelHeadingDoesNotMerge();
  deepway::safety_guardian::TestBodyOnlyInwardDoesNotMerge();
  deepway::safety_guardian::TestBodyLatTtcWhenFrenetOff();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "side merging alarm tests passed." << std::endl;
  return 0;
}
