/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/risk/risk_ledger.h"

#include <algorithm>
#include <utility>

#include "common/risk/risk_identity.h"
#include "common/risk/risk_ordering.h"

namespace deepway {
namespace safety_guardian {

void RiskLedger::ResetForFrame(uint64_t frame_sequence_num) {
  frame_sequence_num_ = frame_sequence_num;
  Clear();
}

void RiskLedger::Clear() { evidences_.clear(); }

void RiskLedger::AddEvidence(const RiskEvidence& evidence) {
  RiskEvidence stored = evidence;
  AssignRiskEvidenceIdentity(frame_sequence_num_, evidences_, &stored);
  evidences_.emplace_back(std::move(stored));
}

RiskSeverity RiskLedger::MaxSeverity() const {
  RiskSeverity max_severity = RiskSeverity::NONE;
  for (const auto& evidence : evidences_) {
    if (static_cast<int>(evidence.severity) > static_cast<int>(max_severity)) {
      max_severity = evidence.severity;
    }
  }
  return max_severity;
}

const RiskEvidence* RiskLedger::HighestSeverityEvidence() const {
  return SelectPrimaryRiskEvidence(evidences_);
}

const RiskEvidence* RiskLedger::FindEvidence(
    const std::string& evidence_id) const {
  for (const auto& evidence : evidences_) {
    if (evidence.evidence_id == evidence_id) {
      return &evidence;
    }
  }
  return nullptr;
}

RiskEvidence* RiskLedger::FindMutableEvidence(
    const std::string& evidence_id) {
  for (auto& evidence : evidences_) {
    if (evidence.evidence_id == evidence_id) {
      return &evidence;
    }
  }
  return nullptr;
}

}  // namespace safety_guardian
}  // namespace deepway
