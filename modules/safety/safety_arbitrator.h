/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_SAFETY_ARBITRATOR_H_
#define SAFETY_SAFETY_ARBITRATOR_H_

#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class SafetyArbitrator {
 public:
  SafetyArbitrator() = default;
  ~SafetyArbitrator() = default;

  void Process(const pnc::SafetyOutput& lon_safety_output,
               const pnc::SafetyOutput& locp_output,
               const pnc::SafetyOutput& eaes_output,
               pnc::SafetyOutput* const safety_output) const;

 private:
  bool HasLongitudinalControl(const pnc::SafetyOutput& safety_output) const;
  bool HasLateralControl(const pnc::SafetyOutput& safety_output) const;
  bool HasRisk(const pnc::SafetyOutput& safety_output) const;
  bool IsLateralRisk(const pnc::SafetyOutput& safety_output) const;
  pnc::SafetyOutput::RiskLevel MaxRiskLevel(
      pnc::SafetyOutput::RiskLevel lhs,
      pnc::SafetyOutput::RiskLevel rhs) const;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_SAFETY_ARBITRATOR_H_
