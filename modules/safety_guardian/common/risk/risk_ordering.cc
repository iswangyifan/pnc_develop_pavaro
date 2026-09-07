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

int RiskSourcePriority(RiskSource source) {
  switch (source) {
    case RiskSource::COLLISION:
    case RiskSource::OCC_COLLISION:
      return 90;
    case RiskSource::CLASSIFIED:
      return 85;
    case RiskSource::PLATOON:
      return 75;
    case RiskSource::DYNAMICS:
      return 65;
    case RiskSource::PLANNING_TRAJECTORY:
      return 55;
    case RiskSource::WORLD_MODEL:
      return 45;
    case RiskSource::INPUT_HEALTH:
      return 35;
    case RiskSource::MAIN_FUNCTION:
      return 30;
    case RiskSource::NONE:
    default:
      return 0;
  }
}

double RiskEvidenceOrderingMetric(const RiskEvidence& evidence) {
  switch (evidence.source) {
    case RiskSource::COLLISION:
      return FirstMeaningfulRiskMetric(
          evidence.buffered_contour_distance_m, evidence.contour_distance_m,
          evidence.longitudinal_distance_m, evidence.center_distance_m,
          evidence.center_distance_m);
    case RiskSource::OCC_COLLISION:
      return FirstMeaningfulRiskMetric(
          evidence.buffered_contour_distance_m,
          evidence.stop_corridor_distance_m, evidence.contour_distance_m,
          evidence.center_distance_m, evidence.center_distance_m);
    case RiskSource::PLATOON:
      return FirstMeaningfulRiskMetric(
          evidence.longitudinal_distance_m, evidence.ttc_sec,
          evidence.center_distance_m, evidence.contour_distance_m,
          evidence.center_distance_m);
    case RiskSource::CLASSIFIED:
      return FirstMeaningfulRiskMetric(
          evidence.ttc_sec, evidence.longitudinal_distance_m,
          evidence.lateral_distance_m, evidence.center_distance_m,
          evidence.center_distance_m);
    default:
      return FirstMeaningfulRiskMetric(
          evidence.center_distance_m, evidence.contour_distance_m,
          evidence.longitudinal_distance_m, evidence.lateral_distance_m,
          evidence.center_distance_m);
  }
}

bool BetterRiskEvidence(const RiskEvidence& lhs,
                        const RiskEvidence& rhs) {
  if (RiskSeverityPriority(lhs.severity) !=
      RiskSeverityPriority(rhs.severity)) {
    return RiskSeverityPriority(lhs.severity) >
           RiskSeverityPriority(rhs.severity);
  }
  if (RiskSourcePriority(lhs.source) != RiskSourcePriority(rhs.source)) {
    return RiskSourcePriority(lhs.source) > RiskSourcePriority(rhs.source);
  }
  const double lhs_metric = RiskEvidenceOrderingMetric(lhs);
  const double rhs_metric = RiskEvidenceOrderingMetric(rhs);
  if (std::fabs(lhs_metric - rhs_metric) > 1.0e-6) {
    return lhs_metric < rhs_metric;
  }
  return lhs.confidence > rhs.confidence;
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
