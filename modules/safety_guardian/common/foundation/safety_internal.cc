/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/foundation/safety_internal.h"

namespace deepway {
namespace safety_guardian {

void SafetyInternal::Init() {
  sequence_num_ = 0;
  guardian_state_ = GuardianState::OBSERVE;
  reset_lateral_avoidance();
}

void SafetyInternal::ClearCycleDebug() {}

uint64_t SafetyInternal::NextSequence() { return ++sequence_num_; }

}  // namespace safety_guardian
}  // namespace deepway
