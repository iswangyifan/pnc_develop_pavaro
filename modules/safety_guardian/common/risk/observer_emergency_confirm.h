/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_OBSERVER_EMERGENCY_CONFIRM_H_
#define SAFETY_GUARDIAN_COMMON_RISK_OBSERVER_EMERGENCY_CONFIRM_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_identity.h"
#include "common/risk/risk_ledger.h"
#include "common/world/world_model.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

// Observer emergency confirm (Risk-side only):
// 1) enabled → merge upgradeable WARNING into Hold (refresh present, keep
//    absent). Each entry expires warning_hold_sec after last refresh (default
//    1.5s). Hold is memory only; ledger stays raw unless upgrading.
//    Obstacle WARNINGs blocked by rear contact / far-behind rear bumper do
//    not enter Hold.
// 2) either source rising edge while Hold is non-empty → write scheme
//    B (Hold↑IMMINENT) for upgrade_hold_frames (default 3), then clear Hold;
//    ledger back to raw. Blocked targets are re-checked and stay WARNING.
// 3) confirm level / falling edge / rising edge with empty Hold → no effect.
class ObserverEmergencyConfirm {
 public:
  struct ApplyResult {
    bool hazard_rising = false;
    bool lead_safe_stop_rising = false;
    bool upgrade_started = false;
    bool upgrade_active = false;
  };

  void Reset() {
    hold_.clear();
    last_seen_sec_.clear();
    frames_remaining_ = 0;
    last_hazard_on_ = false;
    last_lead_safe_stop_on_ = false;
  }

  const std::vector<RiskEvidence>& hold() const { return hold_; }

  std::size_t frames_remaining() const { return frames_remaining_; }

  // warning_hold_sec: TTL after last WARNING refresh. <0 treated as 0.
  // upgrade_hold_frames: IMMINENT write frames after either source rising edge;
  // values <1 are clamped to 1.
  ApplyResult Apply(bool enabled, bool hazard_on, bool lead_safe_stop_on,
                    double timestamp_sec, RiskLedger* ledger,
                    const WorldModel& world,
                    const EgoGeometryConfig& ego_geometry, bool trailer_jointed,
                    double warning_hold_sec = 1.5,
                    std::size_t upgrade_hold_frames = 3) {
    ApplyResult result;
    if (ledger == nullptr) {
      return result;
    }
    if (!enabled) {
      Reset();
      return result;
    }

    result.hazard_rising = hazard_on && !last_hazard_on_;
    result.lead_safe_stop_rising =
        lead_safe_stop_on && !last_lead_safe_stop_on_;
    last_hazard_on_ = hazard_on;
    last_lead_safe_stop_on_ = lead_safe_stop_on;
    const bool rising = result.hazard_rising || result.lead_safe_stop_rising;

    MergeHold(*ledger, timestamp_sec, world, ego_geometry, trailer_jointed);
    ExpireHold(timestamp_sec, warning_hold_sec);

    if (frames_remaining_ > 0) {
      result.upgrade_active = true;
      WriteUpgradeWindow(ledger, world, ego_geometry, trailer_jointed);
      return result;
    }

    if (rising && !hold_.empty()) {
      result.upgrade_started = true;
      result.upgrade_active = true;
      frames_remaining_ =
          std::max<std::size_t>(1U, upgrade_hold_frames);
      WriteUpgradeWindow(ledger, world, ego_geometry, trailer_jointed);
      return result;
    }
    return result;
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

  void EraseHoldMatches(const RiskEvidence& evidence) {
    for (std::size_t i = 0; i < hold_.size();) {
      if (HoldKeyEquals(hold_[i], evidence)) {
        hold_.erase(hold_.begin() + static_cast<std::ptrdiff_t>(i));
        last_seen_sec_.erase(last_seen_sec_.begin() +
                             static_cast<std::ptrdiff_t>(i));
        continue;
      }
      ++i;
    }
  }

  void MergeHold(const RiskLedger& ledger, double timestamp_sec,
                 const WorldModel& world, const EgoGeometryConfig& ego_geometry,
                 bool trailer_jointed) {
    for (const auto& evidence : ledger.evidences()) {
      if (!IsObserverEmergencyUpgradeableType(evidence.type) ||
          evidence.severity != RiskSeverity::WARNING) {
        continue;
      }
      if (classified_alarm::EvidenceBlocksObserverEmergencyUpgrade(
              world, evidence, ego_geometry, trailer_jointed)) {
        EraseHoldMatches(evidence);
        continue;
      }
      RiskEvidence stored = evidence;
      if (stored.evidence_key.empty()) {
        stored.evidence_key = BuildRiskEvidenceKey(stored);
      }
      stored.upgraded_by_observer_emergency = false;
      bool refreshed = false;
      for (std::size_t i = 0; i < hold_.size(); ++i) {
        if (HoldKeyEquals(hold_[i], stored)) {
          hold_[i] = stored;
          last_seen_sec_[i] = timestamp_sec;
          refreshed = true;
          break;
        }
      }
      if (!refreshed) {
        hold_.push_back(std::move(stored));
        last_seen_sec_.push_back(timestamp_sec);
      }
    }
  }

  void ExpireHold(double timestamp_sec, double warning_hold_sec) {
    // Do not expire mid-upgrade window; clear happens after N frames.
    if (frames_remaining_ > 0) {
      return;
    }
    const double hold_sec = std::max(0.0, warning_hold_sec);
    if (!std::isfinite(timestamp_sec)) {
      return;
    }
    std::vector<RiskEvidence> kept;
    std::vector<double> kept_seen;
    kept.reserve(hold_.size());
    kept_seen.reserve(hold_.size());
    for (std::size_t i = 0; i < hold_.size(); ++i) {
      const double age = timestamp_sec - last_seen_sec_[i];
      if (std::isfinite(age) && age >= 0.0 && age < hold_sec) {
        kept.push_back(hold_[i]);
        kept_seen.push_back(last_seen_sec_[i]);
      } else if (!std::isfinite(age) || age < 0.0) {
        // Clock jump / invalid: keep until a valid expiry decision.
        kept.push_back(hold_[i]);
        kept_seen.push_back(last_seen_sec_[i]);
      }
    }
    hold_.swap(kept);
    last_seen_sec_.swap(kept_seen);
  }

  void WriteUpgradeWindow(RiskLedger* ledger, const WorldModel& world,
                          const EgoGeometryConfig& ego_geometry,
                          bool trailer_jointed) {
    ComposeUpgradedLedger(ledger, world, ego_geometry, trailer_jointed);
    if (frames_remaining_ == 0) {
      return;
    }
    --frames_remaining_;
    if (frames_remaining_ == 0) {
      hold_.clear();
      last_seen_sec_.clear();
    }
  }

  void ComposeUpgradedLedger(RiskLedger* ledger, const WorldModel& world,
                             const EgoGeometryConfig& ego_geometry,
                             bool trailer_jointed) const {
    std::vector<RiskEvidence> composed;
    composed.reserve(hold_.size() + ledger->evidences().size());

    for (const auto& held : hold_) {
      if (classified_alarm::EvidenceBlocksObserverEmergencyUpgrade(
              world, held, ego_geometry, trailer_jointed)) {
        continue;
      }
      RiskEvidence upgraded = held;
      if (upgraded.evidence_key.empty()) {
        upgraded.evidence_key = BuildRiskEvidenceKey(upgraded);
      }
      upgraded.severity = RiskSeverity::IMMINENT;
      upgraded.upgraded_by_observer_emergency = true;
      composed.push_back(std::move(upgraded));
    }

    for (const auto& raw : ledger->evidences()) {
      bool covered_by_hold = false;
      for (const auto& held : hold_) {
        if (!HoldKeyEquals(held, raw)) {
          continue;
        }
        if (classified_alarm::EvidenceBlocksObserverEmergencyUpgrade(
                world, held, ego_geometry, trailer_jointed)) {
          continue;
        }
        covered_by_hold = true;
        break;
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
  std::vector<double> last_seen_sec_;
  std::size_t frames_remaining_ = 0;
  bool last_hazard_on_ = false;
  bool last_lead_safe_stop_on_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_OBSERVER_EMERGENCY_CONFIRM_H_
