/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_

#include <cstdint>

#include "common/guardian/guardian_state.h"
#include "common/config/safety_guardian_config.h"

namespace deepway {
namespace safety_guardian {

class SafetyInternal {
 public:
  void Init();
  void ClearCycleDebug();
  uint64_t NextSequence();
  uint64_t sequence_num() const { return sequence_num_; }

  GuardianState guardian_state() const { return guardian_state_; }
  void set_guardian_state(GuardianState state) { guardian_state_ = state; }

  const SafetyGuardianConfig& config() const { return config_; }
  void set_config(const SafetyGuardianConfig& config) { config_ = config; }

 private:
  uint64_t sequence_num_ = 0;
  GuardianState guardian_state_ = GuardianState::OBSERVE;
  SafetyGuardianConfig config_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
