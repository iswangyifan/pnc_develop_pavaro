/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_GUARDIAN_OUTPUT_H_
#define SAFETY_GUARDIAN_INTERFACES_GUARDIAN_OUTPUT_H_

#include <string>
#include <cstdint>

#include "common/guardian/guardian_state.h"
#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

struct GuardianOutput {
  RiskSeverity risk_severity = RiskSeverity::NONE;
  RiskType risk_source = RiskType::UNKNOWN;
  std::string risk_target_id;
  std::string primary_risk_evidence_id;
  std::string controlling_evidence_id;
  uint64_t selected_trajectory_id = 0;
  GuardianState state = GuardianState::OBSERVE;
  bool emergency_brake_required = false;
  bool emergency_steering_required = false;
  bool brake_prefill_required = false;
  bool decelerate_isvalid = false;
  bool steering_isvalid = false;
  double decelerate = 0.0;
  double steering = 0.0;
  double steering_rate = 0.0;
  std::string reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_GUARDIAN_OUTPUT_H_
