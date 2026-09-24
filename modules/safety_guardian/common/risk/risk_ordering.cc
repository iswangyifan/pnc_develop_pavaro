/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/risk/risk_ordering.h"

#include <cmath>
#include <limits>

namespace deepway {
namespace safety_guardian {
namespace {

double FirstMeaningfulRiskMetric(double first, double second, double third,
                                 double fourth, double fallback) {
  if (IsMeaningfulRiskMetric(first)) {
    return first;
  }
  if (IsMeaningfulRiskMetric(second)) {
    return second;
  }
  if (IsMeaningfulRiskMetric(third)) {
    return third;
  }
  if (IsMeaningfulRiskMetric(fourth)) {
    return fourth;
  }
  return FiniteRiskMetric(fallback);
}

}  // namespace

bool IsMeaningfulRiskMetric(double value) {
  return std::isfinite(value) && std::fabs(value) < 1.0e8;
}

double FiniteRiskMetric(double value) {
  return IsMeaningfulRiskMetric(value)
             ? value
             : std::numeric_limits<double>::infinity();
}

int RiskSeverityPriority(RiskSeverity severity) {
  return static_cast<int>(severity);
}

int RiskTypePriority(RiskType type) {
  if (IsObstacleRiskType(type) && type != RiskType::PLATOON_LEAD_FCW) {
    return 85;
  }
  if (type == RiskType::PLATOON_LEAD_FCW) {
    return 75;
  }
  switch (type) {
    case RiskType::EGO_ROLLOVER:
    case RiskType::EGO_DRIFTING:
    case RiskType::EGO_SLIPPERY_ROAD:
    case RiskType::EGO_INSUFFICIENT_BRAKING:
      return 65;
    case RiskType::EGO_TRAJECTORY_SANITY:
    case RiskType::EGO_SWAY:
    case RiskType::EGO_CROSSLANE:
    case RiskType::EGO_HARD_STEERING:
    case RiskType::EGO_ROAD_DEPARTURE:
      return 55;
    case RiskType::UNKNOWN:
    default:
      return 0;
  }
}

double RiskEvidenceOrderingMetric(const RiskEvidence& evidence) {
  if (std::holds_alternative<ObstacleNearDetails>(evidence.details)) {
    return FirstMeaningfulRiskMetric(
        EvidenceTtcSec(evidence), EvidenceGapM(evidence),
        EvidenceLateralDistanceM(evidence),
        EvidenceLongitudinalDistanceM(evidence),
        EvidenceLateralDistanceM(evidence));
  }
  if (std::holds_alternative<ObstacleCollisionDetails>(evidence.details)) {
    return FirstMeaningfulRiskMetric(
        EvidenceTtcSec(evidence), EvidenceLongitudinalDistanceM(evidence),
        EvidenceLateralDistanceM(evidence), EvidenceCenterDistanceM(evidence),
        EvidenceCenterDistanceM(evidence));
  }
  if (const auto* planning =
          std::get_if<EgoPlanningDetails>(&evidence.details)) {
    return FirstMeaningfulRiskMetric(planning->metric_value, 1.0e9, 1.0e9,
                                     1.0e9, planning->metric_value);
  }
  if (const auto* dynamics =
          std::get_if<EgoDynamicsDetails>(&evidence.details)) {
    return FirstMeaningfulRiskMetric(dynamics->metric_value, 1.0e9, 1.0e9,
                                     1.0e9, dynamics->metric_value);
  }
  return std::numeric_limits<double>::infinity();
}

bool BetterRiskEvidence(const RiskEvidence& lhs, const RiskEvidence& rhs) {
  if (RiskSeverityPriority(lhs.severity) !=
      RiskSeverityPriority(rhs.severity)) {
    return RiskSeverityPriority(lhs.severity) >
           RiskSeverityPriority(rhs.severity);
  }
  if (RiskTypePriority(lhs.type) != RiskTypePriority(rhs.type)) {
    return RiskTypePriority(lhs.type) > RiskTypePriority(rhs.type);
  }
  const double lhs_metric = RiskEvidenceOrderingMetric(lhs);
  const double rhs_metric = RiskEvidenceOrderingMetric(rhs);
  if (std::fabs(lhs_metric - rhs_metric) > 1.0e-6) {
    return lhs_metric < rhs_metric;
  }
  return EvidenceConfidence(lhs) > EvidenceConfidence(rhs);
}

const RiskEvidence* SelectPrimaryRiskEvidence(
    const std::vector<RiskEvidence>& evidences) {
  const RiskEvidence* selected = nullptr;
  for (const auto& evidence : evidences) {
    if (selected == nullptr || BetterRiskEvidence(evidence, *selected)) {
      selected = &evidence;
    }
  }
  return selected;
}

}  // namespace safety_guardian
}  // namespace deepway
