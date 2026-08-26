/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "diagnosis/safety_diagnosis.h"

namespace deepway {
namespace safety_guardian {

bool SafetyDiagnosis::Proc(const Frame& frame, const GuardianOutput& output) {
  (void)frame;
  (void)output;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
