/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_OBSERVER_EMERGENCY_CONFIRM_H_
#define SAFETY_GUARDIAN_COMMON_RISK_OBSERVER_EMERGENCY_CONFIRM_H_

#include <string>
#include <vector>

#include "common/risk/risk_evidence.h"
#include "common/risk/risk_identity.h"
#include "common/risk/risk_ledger.h"

namespace deepway {
namespace safety_guardian {

// Observer emergency confirm (Risk-side only):
// enabled → merge upgradeable WARNING into hold (refresh present, keep absent)
// manual_emergency_brake true → write B (hold↑IMMINENT + raw rest); hold stays WARNING
// manual_emergency_brake false → clear hold; ledger stays raw
class ObserverEmergencyConfirm {
 public:
  void Reset() { hold_.clear(); }

  const std::vector<RiskEvidence>& hold() const { return hold_; }

  void Apply(bool enabled, bool manual_emergency_brake, RiskLedger* ledger) {
    if (ledger == nullptr) {
      return;
    }
    if (!enabled) {
      hold_.clear();
      return;
    }

    MergeHold(*ledger);

    if (manual_emergency_brake) {
      ComposeUpgradedLedger(ledger);
      return;
    }

    hold_.clear();
  }

 private:
  static std::string EvidenceHoldKey(const RiskEvidence& evidence) {
    if (!evidence.evidence_key.empty()) {
      return evidence.evidence_key;
    }
    return BuildRiskEvidenceKey(evidence);
  }

  static bool HoldKeyEquals(const RiskEvidence& a, const RiskEvidence& b) {
    return EvidenceHoldKey(a) == EvidenceHoldKey(b) && a.type == b.type;
  }

  void MergeHold(const RiskLedger& ledger) {
    for (const auto& evidence : ledger.evidences()) {
      if (!IsObserverEmergencyUpgradeableType(evidence.type) ||
          evidence.severity != RiskSeverity::WARNING) {
        continue;
      }
      RiskEvidence stored = evidence;
      if (stored.evidence_key.empty()) {
        stored.evidence_key = BuildRiskEvidenceKey(stored);
      }
      // Hold always stores pre-upgrade WARNING.
      stored.upgraded_by_manual_emergency_brake = false;
      bool refreshed = false;
      for (auto& held : hold_) {
        if (HoldKeyEquals(held, stored)) {
          held = stored;
          refreshed = true;
          break;
        }
      }
      if (!refreshed) {
        hold_.push_back(std::move(stored));
      }
    }
  }

  void ComposeUpgradedLedger(RiskLedger* ledger) const {
    std::vector<RiskEvidence> composed;
    composed.reserve(hold_.size() + ledger->evidences().size());

    for (const auto& held : hold_) {
      RiskEvidence upgraded = held;
      if (upgraded.evidence_key.empty()) {
        upgraded.evidence_key = BuildRiskEvidenceKey(upgraded);
      }
      // Hold memory stays WARNING; only the written copy is IMMINENT + flagged.
      upgraded.severity = RiskSeverity::IMMINENT;
      upgraded.upgraded_by_manual_emergency_brake = true;
      composed.push_back(std::move(upgraded));
    }

    for (const auto& raw : ledger->evidences()) {
      bool covered_by_hold = false;
      for (const auto& held : hold_) {
        if (HoldKeyEquals(held, raw)) {
          covered_by_hold = true;
          break;
        }
      }
      if (covered_by_hold) {
        continue;
      }
      composed.push_back(raw);
    }

    ledger->Clear();
    for (const auto& evidence : composed) {
      ledger->AddEvidence(evidence);
    }
  }

  std::vector<RiskEvidence> hold_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_OBSERVER_EMERGENCY_CONFIRM_H_
