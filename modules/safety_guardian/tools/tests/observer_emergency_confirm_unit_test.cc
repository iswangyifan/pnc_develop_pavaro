/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <string>

#include "common/risk/observer_emergency_confirm.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_identity.h"
#include "common/risk/risk_ledger.h"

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

const RiskEvidence* FindByType(const RiskLedger& ledger, RiskType type) {
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.type == type) {
      return &evidence;
    }
  }
  return nullptr;
}

void TestEnabledOffNoUpgrade() {
  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  ledger.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));

  confirm.Apply(/*enabled=*/false, /*brake=*/true, &ledger);

  ExpectTrue(confirm.hold().empty(), "enabled off clears hold");
  ExpectTrue(ledger.evidences().size() == 1, "enabled off keeps raw size");
  ExpectTrue(ledger.evidences().front().severity == RiskSeverity::WARNING,
             "enabled off does not upgrade");
}

void TestHoldRefreshAndKeepWithBrake() {
  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  auto front = MakeWarning(RiskType::FRONT_VEHICLE, "front");
  front.reason = "frame1";
  ledger.AddEvidence(front);

  confirm.Apply(/*enabled=*/true, /*brake=*/true, &ledger);
  ExpectTrue(confirm.hold().size() == 1, "WARNING + brake holds one");
  ExpectTrue(confirm.hold().front().severity == RiskSeverity::WARNING,
             "hold memory stays WARNING");
  ExpectTrue(!confirm.hold().front().upgraded_by_manual_emergency_brake,
             "hold memory not flagged as upgraded");
  ExpectTrue(ledger.evidences().front().severity == RiskSeverity::IMMINENT,
             "brake upgrades written severity");
  ExpectTrue(ledger.evidences().front().upgraded_by_manual_emergency_brake,
             "upgraded write sets manual_emergency_brake flag");

  // Next frame: WARNING flickers off; brake stays true → hold kept.
  RiskLedger empty;
  empty.ResetForFrame(2);
  confirm.Apply(/*enabled=*/true, /*brake=*/true, &empty);
  ExpectTrue(confirm.hold().size() == 1, "missing WARNING keeps hold");
  ExpectTrue(empty.evidences().size() == 1, "held item still written");
  ExpectTrue(empty.evidences().front().severity == RiskSeverity::IMMINENT,
             "held item still upgraded");
  ExpectTrue(empty.evidences().front().upgraded_by_manual_emergency_brake,
             "held upgrade still flagged");
}

void TestMergeKeepsFrontAddsSide() {
  ObserverEmergencyConfirm confirm;
  RiskLedger frame1;
  frame1.ResetForFrame(1);
  frame1.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE, "front"));
  confirm.Apply(/*enabled=*/true, /*brake=*/true, &frame1);
  ExpectTrue(confirm.hold().size() == 1, "seed front hold");

  RiskLedger frame2;
  frame2.ResetForFrame(2);
  auto side = MakeNearWarning(RiskType::SIDE_SQUEEZE, "side");
  side.reason = "side-new";
  frame2.AddEvidence(side);
  confirm.Apply(/*enabled=*/true, /*brake=*/true, &frame2);

  ExpectTrue(confirm.hold().size() == 2,
             "side refresh + front keep → two hold items");
  bool has_front = false;
  bool has_side = false;
  for (const auto& held : confirm.hold()) {
    if (held.type == RiskType::FRONT_VEHICLE) {
      has_front = true;
    }
    if (held.type == RiskType::SIDE_SQUEEZE) {
      has_side = true;
      ExpectTrue(held.reason == "side-new", "side hold refreshed");
    }
  }
  ExpectTrue(has_front && has_side, "hold has front and side");
}

void TestSameKeyRefresh() {
  ObserverEmergencyConfirm confirm;
  RiskLedger frame1;
  frame1.ResetForFrame(1);
  auto first = MakeWarning(RiskType::FRONT_VEHICLE, "1");
  first.reason = "old";
  frame1.AddEvidence(first);
  confirm.Apply(/*enabled=*/true, /*brake=*/true, &frame1);

  RiskLedger frame2;
  frame2.ResetForFrame(2);
  auto second = MakeWarning(RiskType::FRONT_VEHICLE, "1");
  second.reason = "new";
  frame2.AddEvidence(second);
  confirm.Apply(/*enabled=*/true, /*brake=*/true, &frame2);

  ExpectTrue(confirm.hold().size() == 1, "same key does not duplicate hold");
  ExpectTrue(confirm.hold().front().reason == "new", "same key refreshes");
}

void TestComposeBKeepsRawOthers() {
  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  ledger.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  ledger.AddEvidence(MakeSeverity(RiskType::FRONT_VRU, RiskSeverity::IMMINENT));
  ledger.AddEvidence(MakeSeverity(RiskType::EGO_HARD_STEERING,
                                  RiskSeverity::WARNING));

  confirm.Apply(/*enabled=*/true, /*brake=*/true, &ledger);

  const auto* front = FindByType(ledger, RiskType::FRONT_VEHICLE);
  const auto* vru = FindByType(ledger, RiskType::FRONT_VRU);
  const auto* hard = FindByType(ledger, RiskType::EGO_HARD_STEERING);
  ExpectTrue(front != nullptr && front->severity == RiskSeverity::IMMINENT,
             "B upgrades hold WARNING");
  ExpectTrue(front != nullptr && front->upgraded_by_manual_emergency_brake,
             "B upgraded entry is flagged");
  ExpectTrue(vru != nullptr && vru->severity == RiskSeverity::IMMINENT,
             "B keeps raw IMMINENT");
  ExpectTrue(vru != nullptr && !vru->upgraded_by_manual_emergency_brake,
             "raw IMMINENT is not flagged");
  ExpectTrue(hard != nullptr && hard->severity == RiskSeverity::WARNING,
             "B keeps non-whitelist raw WARNING");
  ExpectTrue(hard != nullptr && !hard->upgraded_by_manual_emergency_brake,
             "non-upgrade raw is not flagged");
  ExpectTrue(ledger.evidences().size() == 3, "B does not drop raw others");
}

void TestBrakeOffClearsHold() {
  ObserverEmergencyConfirm confirm;
  RiskLedger on;
  on.ResetForFrame(1);
  on.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  confirm.Apply(/*enabled=*/true, /*brake=*/true, &on);
  ExpectTrue(!confirm.hold().empty(), "precondition hold");

  RiskLedger off;
  off.ResetForFrame(2);
  off.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  confirm.Apply(/*enabled=*/true, /*brake=*/false, &off);

  ExpectTrue(confirm.hold().empty(), "brake off clears hold");
  ExpectTrue(off.evidences().front().severity == RiskSeverity::WARNING,
             "brake off leaves raw WARNING");
}

void TestEgoBodyBrakeDoesNotMatter() {
  // Apply only sees the V2V brake flag passed in; ego body is never consulted.
  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  ledger.AddEvidence(MakeWarning(RiskType::FRONT_VEHICLE));
  confirm.Apply(/*enabled=*/true, /*v2v_brake=*/false, &ledger);
  ExpectTrue(ledger.evidences().front().severity == RiskSeverity::WARNING,
             "false V2V brake does not upgrade");
  ExpectTrue(confirm.hold().empty(), "false V2V brake clears hold");
}

void TestWhitelistAndNonUpgrade() {
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::FRONT_VEHICLE),
             "FRONT_VEHICLE upgradeable");
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::FRONT_BLIND_ZONE),
             "FRONT_BLIND_ZONE upgradeable");
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::EGO_CROSSLANE),
             "EGO_CROSSLANE upgradeable");
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::EGO_ROAD_DEPARTURE),
             "EGO_ROAD_DEPARTURE upgradeable");
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::EGO_SWAY),
             "EGO_SWAY upgradeable");
  ExpectTrue(IsObserverEmergencyUpgradeableType(RiskType::PLATOON_LEAD_FCW),
             "PLATOON_LEAD_FCW upgradeable");
  ExpectTrue(!IsObserverEmergencyUpgradeableType(RiskType::EGO_HARD_STEERING),
             "EGO_HARD_STEERING not upgradeable");
  ExpectTrue(!IsObserverEmergencyUpgradeableType(RiskType::OCC_BODY_COLLISION),
             "OCC_BODY_COLLISION not upgradeable");
  ExpectTrue(!IsObserverEmergencyUpgradeableType(RiskType::EGO_ROLLOVER),
             "EGO_ROLLOVER not upgradeable");

  ObserverEmergencyConfirm confirm;
  RiskLedger ledger;
  ledger.ResetForFrame(1);
  ledger.AddEvidence(MakeEgoWarning(RiskType::EGO_SWAY));
  ledger.AddEvidence(MakeSeverity(RiskType::FRONT_VEHICLE,
                                  RiskSeverity::CRITICAL));
  ledger.AddEvidence(MakeEgoWarning(RiskType::EGO_HARD_STEERING));

  confirm.Apply(/*enabled=*/true, /*brake=*/true, &ledger);

  const auto* sway = FindByType(ledger, RiskType::EGO_SWAY);
  const auto* front = FindByType(ledger, RiskType::FRONT_VEHICLE);
  const auto* hard = FindByType(ledger, RiskType::EGO_HARD_STEERING);
  ExpectTrue(sway != nullptr && sway->severity == RiskSeverity::IMMINENT,
             "EGO_SWAY WARNING upgrades");
  ExpectTrue(front != nullptr && front->severity == RiskSeverity::CRITICAL,
             "CRITICAL not changed");
  ExpectTrue(hard != nullptr && hard->severity == RiskSeverity::WARNING,
             "non-whitelist not upgraded");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  using deepway::safety_guardian::TestBrakeOffClearsHold;
  using deepway::safety_guardian::TestComposeBKeepsRawOthers;
  using deepway::safety_guardian::TestEgoBodyBrakeDoesNotMatter;
  using deepway::safety_guardian::TestEnabledOffNoUpgrade;
  using deepway::safety_guardian::TestHoldRefreshAndKeepWithBrake;
  using deepway::safety_guardian::TestMergeKeepsFrontAddsSide;
  using deepway::safety_guardian::TestSameKeyRefresh;
  using deepway::safety_guardian::TestWhitelistAndNonUpgrade;

  TestEnabledOffNoUpgrade();
  TestHoldRefreshAndKeepWithBrake();
  TestMergeKeepsFrontAddsSide();
  TestSameKeyRefresh();
  TestComposeBKeepsRawOthers();
  TestBrakeOffClearsHold();
  TestEgoBodyBrakeDoesNotMatter();
  TestWhitelistAndNonUpgrade();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures << " failure(s)"
              << std::endl;
    return 1;
  }
  std::cout << "All observer_emergency_confirm tests passed" << std::endl;
  return 0;
}
