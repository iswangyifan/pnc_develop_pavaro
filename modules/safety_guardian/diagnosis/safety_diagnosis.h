/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_DIAGNOSIS_SAFETY_DIAGNOSIS_H_
#define SAFETY_GUARDIAN_DIAGNOSIS_SAFETY_DIAGNOSIS_H_

#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"

namespace deepway {
namespace safety_guardian {

class SafetyDiagnosis {
 public:
  bool Init() { return true; }
  bool Proc(const Frame& frame, const GuardianOutput& output);
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_DIAGNOSIS_SAFETY_DIAGNOSIS_H_
