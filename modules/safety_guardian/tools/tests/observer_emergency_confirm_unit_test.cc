/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/risk/observer_emergency_confirm.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_identity.h"
#include "common/risk/risk_ledger.h"
#include "common/world/world_model.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

namespace {

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

const EgoGeometryConfig& DefaultGeometry() {
  static const EgoGeometryConfig kGeometry;
  return kGeometry;
}

const WorldModel& EmptyWorld() {
  static const WorldModel kWorld;
  return kWorld;
}

RiskEvidence MakeWarning(RiskType type, const std::string& target_id = "1") {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = RiskSeverity::WARNING;
  ObstacleCollisionDetails details;
  details.obstacle_id = 1;
  details.target_id = target_id;
  details.direction = RiskDirection::FRONT;
  evidence.details = details;
  evidence.evidence_key = BuildRiskEvidenceKey(evidence);
  evidence.reason = "test";
  return evidence;
}

RiskEvidence MakeNearWarning(RiskType type, const std::string& target_id) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = RiskSeverity::WARNING;
  ObstacleNearDetails details;
  details.obstacle_id = 2;
  details.target_id = target_id;
  details.hit_left = true;
  evidence.details = details;
  evidence.evidence_key = BuildRiskEvidenceKey(evidence);
  evidence.reason = "side";
  return evidence;
}

RiskEvidence MakeSeverity(RiskType type, RiskSeverity severity) {
  RiskEvidence evidence = MakeWarning(type);
  evidence.severity = severity;
  return evidence;
}

RiskEvidence MakeEgoWarning(RiskType type) {
  RiskEvidence evidence;
  evidence.type = type;
  evidence.severity = RiskSeverity::WARNING;
  EgoPlanningDetails details;
  details.metric_name = "test";
  details.metric_value = 1.0;
  evidence.details = details;
  evidence.evidence_key = BuildRiskEvidenceKey(evidence);
  evidence.reason = "ego";
  return evidence;
}

WorldModelObstacle MakeObstacle(uint32_t id, CollisionContactRegion region,
                                double x) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.x = x;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = region;
  obstacle.collision_info.ttc_sec = 1.0;
  return obstacle;
}

const RiskEvidence* FindByType(const RiskLedger& ledger, RiskType type) {
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.type == type) {
      return &evidence;
    }
  }
  return nullptr;
}

void ApplyAt(ObserverEmergencyConfirm* confirm, bool enabled, bool confirm_sig,
             double t, RiskLedger* ledger,
             const WorldModel& world = EmptyWorld(), double hold_sec = 1.5,
             std::size_t upgrade_frames = 3) {
  confirm->Apply(enabled, confirm_sig, false, t, ledger, world,
                 DefaultGeometry(), /*trailer_jointed=*/false, hold_sec,
                 upgrade_frames);
}

ObserverEmergencyConfirm::ApplyResult ApplyAtSignals(
    ObserverEmergencyConfirm* confirm, bool enabled, bool hazard_on,
    bool lead_safe_stop_on, double t, RiskLedger* ledger,
    const WorldModel& world = EmptyWorld(), double hold_sec = 1.5,
    std::size_t upgrade_frames = 3) {
  return confirm->Apply(enabled, hazard_on, lead_safe_stop_on, t, ledger, world,
                        DefaultGeometry(), /*trailer_jointed=*/false, hold_sec,
                        upgrade_frames);
}

void TestEnabledOffNoUpgrade() {
  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  ledger.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));

  ApplyAt(&confirm, /*enabled=*/false, /*confirm=*/true, 1.0, &ledger);

  ExpectTrue(confirm.hold().empty(), "enabled off clears hold");
  ExpectTrue(ledger.evidences().front().severity == RiskSeverity::WARNING,
             "enabled off does not upgrade");
}

void TestWarningHoldWithoutConfirm() {
  ObserverEmergencyConfirm confirm;
  RiskLedger frame1;
  frame1.ResetForFrame(1);
  frame1.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, /*confirm=*/false, 1.0, &frame1);
  ExpectTrue(confirm.hold().size() == 1, "WARNING enters hold without confirm");
  ExpectTrue(frame1.evidences().front().severity == RiskSeverity::WARNING,
             "ledger stays raw without rising edge");

  // WARNING gone; still inside 1.5s → hold kept, ledger raw.
  RiskLedger empty;
  empty.ResetForFrame(2);
  ApplyAt(&confirm, true, false, 1.4, &empty);
  ExpectTrue(confirm.hold().size() == 1, "hold kept within 1.5s");
  ExpectTrue(empty.evidences().empty(), "hold is memory only");

  // Past 1.5s → expired.
  RiskLedger later;
  later.ResetForFrame(3);
  ApplyAt(&confirm, true, false, 2.6, &later);
  ExpectTrue(confirm.hold().empty(), "hold expires after 1.5s");
}

void TestRisingEdgeUpgradesThenClears() {
  ObserverEmergencyConfirm confirm;
  RiskLedger seed;
  seed.ResetForFrame(1);
  seed.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 1.0, &seed);
  ExpectTrue(confirm.hold().size() == 1, "precondition hold");

  RiskLedger rise;
  rise.ResetForFrame(2);
  ApplyAt(&confirm, true, /*confirm=*/true, 1.1, &rise, EmptyWorld(), 1.5,
          /*frames=*/3);
  ExpectTrue(rise.evidences().size() == 1, "rising upgrades hold");
  ExpectTrue(rise.evidences().front().severity == RiskSeverity::IMMINENT,
             "frame1 IMMINENT");
  ExpectTrue(rise.evidences().front().upgraded_by_observer_emergency,
             "upgrade flagged");
  ExpectTrue(confirm.frames_remaining() == 2, "2 frames left");

  RiskLedger f2;
  f2.ResetForFrame(3);
  ApplyAt(&confirm, true, true, 1.2, &f2, EmptyWorld(), 1.5, 3);
  ExpectTrue(f2.evidences().front().severity == RiskSeverity::IMMINENT,
             "frame2 IMMINENT");
  ExpectTrue(confirm.frames_remaining() == 1, "1 frame left");

  RiskLedger f3;
  f3.ResetForFrame(4);
  ApplyAt(&confirm, true, true, 1.3, &f3, EmptyWorld(), 1.5, 3);
  ExpectTrue(f3.evidences().front().severity == RiskSeverity::IMMINENT,
             "frame3 IMMINENT");
  ExpectTrue(confirm.frames_remaining() == 0, "window done");
  ExpectTrue(confirm.hold().empty(), "hold cleared after 3 frames");

  // Confirm still high: no re-upgrade.
  RiskLedger held_high;
  held_high.ResetForFrame(5);
  held_high.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, true, 1.4, &held_high, EmptyWorld(), 1.5, 3);
  ExpectTrue(held_high.evidences().front().severity == RiskSeverity::WARNING,
             "level-high does not upgrade");
}

void TestRisingIgnoredWhenHoldEmpty() {
  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  ledger.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 1.0, &ledger);

  RiskLedger expired;
  expired.ResetForFrame(2);
  ApplyAt(&confirm, true, false, 3.0, &expired);  // no WARNING, past TTL
  ExpectTrue(confirm.hold().empty(), "precondition expired");

  RiskLedger rise;
  rise.ResetForFrame(3);
  rise.AddEvidence(MakeWarning(RiskType::EGO_HARD_STEERING));  // not whitelist
  ApplyAt(&confirm, true, true, 3.1, &rise);
  ExpectTrue(rise.evidences().front().severity == RiskSeverity::WARNING,
             "rising with empty hold ignored");
  ExpectTrue(confirm.frames_remaining() == 0, "no upgrade window");
}

void TestReArmRequiresFallingThenRising() {
  ObserverEmergencyConfirm confirm;
  RiskLedger seed;
  seed.ResetForFrame(1);
  seed.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 1.0, &seed);

  for (int i = 0; i < 3; ++i) {
    RiskLedger up;
    up.ResetForFrame(static_cast<uint64_t>(2 + i));
    ApplyAt(&confirm, true, true, 1.1 + 0.1 * i, &up, EmptyWorld(), 1.5, 3);
  }
  ExpectTrue(confirm.hold().empty(), "window cleared");

  RiskLedger off;
  off.ResetForFrame(10);
  off.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 2.0, &off);
  ExpectTrue(confirm.hold().size() == 1, "new WARNING after fall");

  RiskLedger on;
  on.ResetForFrame(11);
  ApplyAt(&confirm, true, true, 2.1, &on, EmptyWorld(), 1.5, 3);
  ExpectTrue(on.evidences().front().severity == RiskSeverity::IMMINENT,
             "re-arm on new rising edge");
}

void TestIndependentConfirmRisingEdges() {
  ObserverEmergencyConfirm hazard_confirm;
  RiskLedger lead_already_on;
  lead_already_on.ResetForFrame(1);
  ApplyAtSignals(&hazard_confirm, true, false, true, 1.0, &lead_already_on);

  RiskLedger warning_while_lead_on;
  warning_while_lead_on.ResetForFrame(2);
  warning_while_lead_on.AddEvidence(
      MakeNearWarning(RiskType::SIDE_SQUEEZE, "side-hazard"));
  ApplyAtSignals(&hazard_confirm, true, false, true, 1.1,
                 &warning_while_lead_on);
  ExpectTrue(warning_while_lead_on.evidences().front().severity ==
                 RiskSeverity::WARNING,
             "held lead request alone does not upgrade a later WARNING");

  RiskLedger hazard_rises_while_lead_on;
  hazard_rises_while_lead_on.ResetForFrame(3);
  const auto hazard_result =
      ApplyAtSignals(&hazard_confirm, true, true, true, 1.2,
                     &hazard_rises_while_lead_on);
  const RiskEvidence* hazard_upgraded =
      FindByType(hazard_rises_while_lead_on, RiskType::SIDE_SQUEEZE);
  ExpectTrue(hazard_result.hazard_rising &&
                 !hazard_result.lead_safe_stop_rising &&
                 hazard_result.upgrade_started,
             "hazard edge triggers independently while "
                 "lead request stays high");
  ExpectTrue(hazard_upgraded != nullptr &&
                 hazard_upgraded->severity == RiskSeverity::IMMINENT &&
                 hazard_upgraded->upgraded_by_observer_emergency,
             "hazard edge upgrades held side squeeze WARNING");

  ObserverEmergencyConfirm lead_confirm;
  RiskLedger hazard_already_on;
  hazard_already_on.ResetForFrame(1);
  ApplyAtSignals(&lead_confirm, true, true, false, 1.0, &hazard_already_on);

  RiskLedger warning_while_hazard_on;
  warning_while_hazard_on.ResetForFrame(2);
  warning_while_hazard_on.AddEvidence(
      MakeNearWarning(RiskType::SIDE_SQUEEZE, "side-lead"));
  ApplyAtSignals(&lead_confirm, true, true, false, 1.1,
                 &warning_while_hazard_on);

  RiskLedger lead_rises_while_hazard_on;
  lead_rises_while_hazard_on.ResetForFrame(3);
  const auto lead_result =
      ApplyAtSignals(&lead_confirm, true, true, true, 1.2,
                     &lead_rises_while_hazard_on);
  const RiskEvidence* lead_upgraded =
      FindByType(lead_rises_while_hazard_on, RiskType::SIDE_SQUEEZE);
  ExpectTrue(!lead_result.hazard_rising &&
                 lead_result.lead_safe_stop_rising &&
                 lead_result.upgrade_started,
             "lead request edge triggers independently while "
                 "hazard stays high");
  ExpectTrue(lead_upgraded != nullptr &&
                 lead_upgraded->severity == RiskSeverity::IMMINENT &&
                 lead_upgraded->upgraded_by_observer_emergency,
             "lead request edge upgrades held side squeeze WARNING");
}

void TestMergeKeepsFrontAddsSide() {
  ObserverEmergencyConfirm confirm;
  RiskLedger frame1;
  frame1.ResetForFrame(1);
  frame1.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE, "front"));
  ApplyAt(&confirm, true, false, 1.0, &frame1);

  RiskLedger frame2;
  frame2.ResetForFrame(2);
  auto side = MakeNearWarning(RiskType::SIDE_SQUEEZE, "side");
  side.reason = "side-new";
  frame2.AddEvidence(side);
  ApplyAt(&confirm, true, false, 1.1, &frame2);

  ExpectTrue(confirm.hold().size() == 2, "front keep + side add");
}

void TestComposeBKeepsRawOthers() {
  ObserverEmergencyConfirm confirm;
  RiskLedger seed;
  seed.ResetForFrame(1);
  seed.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 1.0, &seed);

  RiskLedger rise;
  rise.ResetForFrame(2);
  rise.AddEvidence(MakeSeverity(RiskType::FRONT_VRU, RiskSeverity::IMMINENT));
  rise.AddEvidence(MakeSeverity(RiskType::EGO_HARD_STEERING,
                                RiskSeverity::WARNING));
  ApplyAt(&confirm, true, true, 1.1, &rise, EmptyWorld(), 1.5, 3);

  const auto* front = FindByType(rise, RiskType::FRONT_VEHICLE);
  const auto* vru = FindByType(rise, RiskType::FRONT_VRU);
  const auto* hard = FindByType(rise, RiskType::EGO_HARD_STEERING);
  ExpectTrue(front != nullptr && front->severity == RiskSeverity::IMMINENT,
             "hold WARNING upgraded");
  ExpectTrue(vru != nullptr && vru->severity == RiskSeverity::IMMINENT,
             "raw IMMINENT kept");
  ExpectTrue(hard != nullptr && hard->severity == RiskSeverity::WARNING,
             "non-whitelist raw kept");
}

void TestWhitelistAndNonUpgrade() {
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::FRONT_VEHICLE),
             "FRONT_VEHICLE upgradeable");
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::SIDE_SQUEEZE),
             "SIDE_SQUEEZE upgradeable");
  ExpectTrue(!IsObserverEmergencyUpgradeableType(RiskType::EGO_HARD_STEERING),
             "EGO_HARD_STEERING not upgradeable");

  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  ledger.AddEvidence(MakeEgoWarning(RiskType::EGO_SWAY));
  ledger.AddEvidence(MakeEgoWarning(RiskType::EGO_HARD_STEERING));
  ApplyAt(&confirm, true, false, 1.0, &ledger);
  ExpectTrue(confirm.hold().size() == 1, "only whitelist WARNING held");
}

void TestRearContactBlocksObserverUpgrade() {
  for (auto region : {CollisionContactRegion::REAR,
                      CollisionContactRegion::REAR_LEFT,
                      CollisionContactRegion::REAR_RIGHT}) {
    WorldModel world;
    world.processed_prediction_obstacles.push_back(
        MakeObstacle(1, region, /*x=*/5.0));

    ObserverEmergencyConfirm confirm;
    RiskLedger seed;
    seed.ResetForFrame(1);
    seed.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
    ApplyAt(&confirm, true, false, 1.0, &seed, world);
    ExpectTrue(confirm.hold().empty(),
               "rear-contact WARNING does not enter hold");

    RiskLedger rise;
    rise.ResetForFrame(2);
    rise.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
    ApplyAt(&confirm, true, true, 1.1, &rise, world, 1.5, 3);
    ExpectTrue(rise.evidences().front().severity == RiskSeverity::WARNING &&
                   !rise.evidences().front().upgraded_by_observer_emergency,
               "rear-contact WARNING stays WARNING on rising edge");
    ExpectTrue(confirm.frames_remaining() == 0, "no upgrade window for rear");
  }
}

void TestFarBehindBlocksObserverUpgrade() {
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      false, DefaultGeometry().trailer, DefaultGeometry().ego_rear_offset_m);
  WorldModel world;
  world.processed_prediction_obstacles.push_back(MakeObstacle(
      1, CollisionContactRegion::FRONT,
      rear_x - classified_alarm::kObserverUpgradeMaxBehindRearM - 0.1));

  ObserverEmergencyConfirm confirm;
  RiskLedger seed;
  seed.ResetForFrame(1);
  seed.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 1.0, &seed, world);
  ExpectTrue(confirm.hold().empty(), "far-behind WARNING does not enter hold");

  RiskLedger rise;
  rise.ResetForFrame(2);
  rise.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, true, 1.1, &rise, world, 1.5, 3);
  ExpectTrue(rise.evidences().front().severity == RiskSeverity::WARNING,
             "far-behind WARNING stays WARNING on rising edge");
}

void TestFrontContactStillUpgrades() {
  WorldModel world;
  world.processed_prediction_obstacles.push_back(
      MakeObstacle(1, CollisionContactRegion::FRONT, /*x=*/8.0));

  ObserverEmergencyConfirm confirm;
  RiskLedger seed;
  seed.ResetForFrame(1);
  seed.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 1.0, &seed, world);
  ExpectTrue(confirm.hold().size() == 1, "front-contact WARNING enters hold");

  RiskLedger rise;
  rise.ResetForFrame(2);
  ApplyAt(&confirm, true, true, 1.1, &rise, world, 1.5, 3);
  ExpectTrue(rise.evidences().front().severity == RiskSeverity::IMMINENT &&
                 rise.evidences().front().upgraded_by_observer_emergency,
             "front-contact WARNING upgrades on rising edge");
}

void TestComposeRechecksRearContact() {
  WorldModel open_world;
  open_world.processed_prediction_obstacles.push_back(
      MakeObstacle(1, CollisionContactRegion::FRONT, /*x=*/8.0));

  ObserverEmergencyConfirm confirm;
  RiskLedger seed;
  seed.ResetForFrame(1);
  seed.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, false, 1.0, &seed, open_world);
  ExpectTrue(confirm.hold().size() == 1, "precondition hold before rear");

  WorldModel rear_world;
  rear_world.processed_prediction_obstacles.push_back(
      MakeObstacle(1, CollisionContactRegion::REAR_LEFT, /*x=*/8.0));
  RiskLedger rise;
  rise.ResetForFrame(2);
  rise.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ApplyAt(&confirm, true, true, 1.1, &rise, rear_world, 1.5, 3);
  ExpectTrue(rise.evidences().front().severity == RiskSeverity::WARNING &&
                   !rise.evidences().front().upgraded_by_observer_emergency,
               "compose recheck keeps rear-contact raw WARNING");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(observer_emergency_confirm_unit_test, TestEnabledOffNoUpgrade) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestEnabledOffNoUpgrade();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestWarningHoldWithoutConfirm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWarningHoldWithoutConfirm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestRisingEdgeUpgradesThenClears) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRisingEdgeUpgradesThenClears();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestRisingIgnoredWhenHoldEmpty) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRisingIgnoredWhenHoldEmpty();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestReArmRequiresFallingThenRising) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestReArmRequiresFallingThenRising();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestIndependentConfirmRisingEdges) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestIndependentConfirmRisingEdges();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestMergeKeepsFrontAddsSide) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMergeKeepsFrontAddsSide();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestComposeBKeepsRawOthers) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestComposeBKeepsRawOthers();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestWhitelistAndNonUpgrade) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestWhitelistAndNonUpgrade();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestRearContactBlocksObserverUpgrade) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRearContactBlocksObserverUpgrade();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestFarBehindBlocksObserverUpgrade) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFarBehindBlocksObserverUpgrade();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestFrontContactStillUpgrades) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrontContactStillUpgrades();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(observer_emergency_confirm_unit_test, TestComposeRechecksRearContact) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestComposeRechecksRearContact();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

