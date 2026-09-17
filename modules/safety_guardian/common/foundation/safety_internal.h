/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
#define SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_

#include <cstdint>

#include "common/guardian/guardian_state.h"
#include "common/config/safety_guardian_config.h"
#include "stanley_controller_conf.pb.h"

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

  const deepway::control::StanleyControllerConf& stanley_controller_conf()
      const {
    return stanley_controller_conf_;
  }
  void set_stanley_controller_conf(
      const deepway::control::StanleyControllerConf& conf) {
    stanley_controller_conf_ = conf;
    has_stanley_controller_conf_ = true;
  }
  bool has_stanley_controller_conf() const {
    return has_stanley_controller_conf_;
  }

 private:
  uint64_t sequence_num_ = 0;
  GuardianState guardian_state_ = GuardianState::OBSERVE;
  SafetyGuardianConfig config_;
  deepway::control::StanleyControllerConf stanley_controller_conf_;
  bool has_stanley_controller_conf_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_SAFETY_INTERNAL_H_
