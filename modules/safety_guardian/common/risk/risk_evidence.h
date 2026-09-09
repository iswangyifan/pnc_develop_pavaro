/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_
#define SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_

#include <string>

#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

struct RiskEvidence {
  std::string evidence_id;
  std::string evidence_key;
  RiskSource source = RiskSource::NONE;
  RiskSeverity severity = RiskSeverity::NONE;
  RiskDirection direction = RiskDirection::NONE;
  RiskHazardClass hazard_class = RiskHazardClass::NONE;
  std::string target_id;
  double ttc_sec = 1.0e9;
  double center_distance_m = 1.0e9;
  double contour_distance_m = 1.0e9;
  double buffered_contour_distance_m = 1.0e9;
  double stop_corridor_distance_m = 1.0e9;
  double longitudinal_distance_m = 1.0e9;
  double lateral_distance_m = 1.0e9;
  double time_to_overlap_sec = 1.0e9;
  double time_to_min_distance_sec = 1.0e9;
  double stop_margin_m = 1.0e9;
  double confidence = 0.0;
  bool allow_brake = true;
  bool forbid_left = false;
  bool forbid_right = false;
  std::string reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_RISK_EVIDENCE_H_
