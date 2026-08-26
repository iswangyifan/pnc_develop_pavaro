/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_RISK_LEDGER_RISK_LEDGER_H_
#define SAFETY_GUARDIAN_RISK_LEDGER_RISK_LEDGER_H_

#include <cstdint>
#include <string>
#include <vector>

#include "common/risk/risk_evidence.h"

namespace deepway {
namespace safety_guardian {

class RiskLedger {
 public:
  void ResetForFrame(uint64_t frame_sequence_num);
  void Clear();
  void AddEvidence(const RiskEvidence& evidence);
  RiskSeverity MaxSeverity() const;
  const RiskEvidence* HighestSeverityEvidence() const;
  const RiskEvidence* FindEvidence(const std::string& evidence_id) const;
  RiskEvidence* FindMutableEvidence(const std::string& evidence_id);
  const std::vector<RiskEvidence>& evidences() const { return evidences_; }
  std::vector<RiskEvidence>* mutable_evidences() { return &evidences_; }

 private:
  uint64_t frame_sequence_num_ = 0;
  std::vector<RiskEvidence> evidences_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_RISK_LEDGER_RISK_LEDGER_H_
