/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_RISK_ORDERING_H_
#define SAFETY_GUARDIAN_COMMON_RISK_RISK_ORDERING_H_

#include <vector>

#include "common/risk/risk_evidence.h"

namespace deepway {
namespace safety_guardian {

bool IsMeaningfulRiskMetric(double value);

double FiniteRiskMetric(double value);

int RiskSeverityPriority(RiskSeverity severity);

int RiskSourcePriority(RiskSource source);

double RiskEvidenceOrderingMetric(const RiskEvidence& evidence);

bool BetterRiskEvidence(const RiskEvidence& lhs,
                        const RiskEvidence& rhs);

const RiskEvidence* SelectPrimaryRiskEvidence(
    const std::vector<RiskEvidence>& evidences);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_RISK_ORDERING_H_
