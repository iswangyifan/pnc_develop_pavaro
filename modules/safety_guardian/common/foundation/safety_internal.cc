/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/foundation/safety_internal.h"

namespace deepway {
namespace safety_guardian {

void SafetyInternal::Init() {
  risk_triggered_frenet_fit.Reset();
  hnp_control_grace_gate.Reset();
  sequence_num_ = 0;
  guardian_state_ = GuardianState::OBSERVE;
  tight_curve_brake_only = false;
  lateral_avoidance_started = false;
  tight_curve_clear_since = -1.0;
  tight_curve_last_time = -1.0;
  tight_curve_has_sequence = false;
  reset_search_fsm();
}

void SafetyInternal::ClearCycleDebug() {}

uint64_t SafetyInternal::NextSequence() { return ++sequence_num_; }

}  // namespace safety_guardian
}  // namespace deepway
