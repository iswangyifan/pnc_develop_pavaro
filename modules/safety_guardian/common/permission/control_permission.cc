/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/permission/control_permission.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety_guardian {
namespace {

int LevelValue(ControlPermissionLevel level) {
  return static_cast<int>(level);
}

ControlPermissionLevel LowerLevel(ControlPermissionLevel lhs,
                                 ControlPermissionLevel rhs) {
  return LevelValue(lhs) < LevelValue(rhs) ? lhs : rhs;
}

ControlPermissionLevel NextLevel(ControlPermissionLevel level) {
  switch (level) {
    case ControlPermissionLevel::MONITOR_ONLY:
      return ControlPermissionLevel::ALERT_ONLY;
    case ControlPermissionLevel::ALERT_ONLY:
      return ControlPermissionLevel::LONGITUDINAL_BRAKE;
    case ControlPermissionLevel::LONGITUDINAL_BRAKE:
    case ControlPermissionLevel::LONGITUDINAL_LATERAL:
      return ControlPermissionLevel::LONGITUDINAL_LATERAL;
  }
  return ControlPermissionLevel::MONITOR_ONLY;
}

}  // namespace

const char* ControlPermissionLevelName(ControlPermissionLevel level) {
  switch (level) {
    case ControlPermissionLevel::MONITOR_ONLY:
      return "MONITOR_ONLY";
    case ControlPermissionLevel::ALERT_ONLY:
      return "ALERT_ONLY";
    case ControlPermissionLevel::LONGITUDINAL_BRAKE:
      return "LONGITUDINAL_BRAKE";
    case ControlPermissionLevel::LONGITUDINAL_LATERAL:
      return "LONGITUDINAL_LATERAL";
  }
  return "UNKNOWN";
}

void ControlPermissionStateMachine::Init(
    ControlPermissionLevel configured_level, double recovery_stable_sec) {
  configured_level_ = configured_level;
  recovery_stable_sec_ = std::max(0.0, recovery_stable_sec);
  Reset();
}

void ControlPermissionStateMachine::Reset() {
  effective_level_ = ControlPermissionLevel::ALERT_ONLY;
  recovery_target_ = ControlPermissionLevel::ALERT_ONLY;
  last_timestamp_sec_ = 0.0;
  state_since_sec_ = 0.0;
  recovery_since_sec_ = 0.0;
  last_transition_reason_.clear();
  initialized_ = false;
}

void ControlPermissionStateMachine::Update(
    double timestamp_sec, ControlPermissionLevel health_ceiling,
    ControlPermissionDecision* decision) {
  if (decision == nullptr) {
    return;
  }
  const double now_sec = std::isfinite(timestamp_sec) ? timestamp_sec : 0.0;
  const bool time_reset = initialized_ && now_sec < last_timestamp_sec_;
  if (!initialized_ || time_reset) {
    effective_level_ = ControlPermissionLevel::ALERT_ONLY;
    recovery_target_ = ControlPermissionLevel::ALERT_ONLY;
    state_since_sec_ = now_sec;
    recovery_since_sec_ = now_sec;
    initialized_ = true;
    last_transition_reason_ = time_reset ? "simulation_time_reset"
                                         : "state_machine_initialized";
  }

  const ControlPermissionLevel target =
      LowerLevel(configured_level_, health_ceiling);
  if (LevelValue(target) < LevelValue(effective_level_)) {
    effective_level_ = target;
    recovery_target_ = target;
    state_since_sec_ = now_sec;
    recovery_since_sec_ = now_sec;
    last_transition_reason_ = "health_or_configuration_downgrade";
  } else if (LevelValue(target) > LevelValue(effective_level_)) {
    const ControlPermissionLevel next = NextLevel(effective_level_);
    if (recovery_target_ != next) {
      recovery_target_ = next;
      recovery_since_sec_ = now_sec;
    }
    if (now_sec - recovery_since_sec_ >= recovery_stable_sec_) {
      effective_level_ = next;
      state_since_sec_ = now_sec;
      recovery_since_sec_ = now_sec;
      recovery_target_ = effective_level_;
      last_transition_reason_ = "stable_health_upgrade";
    }
  } else {
    recovery_target_ = effective_level_;
    recovery_since_sec_ = now_sec;
  }

  last_timestamp_sec_ = now_sec;
  decision->configured_level = configured_level_;
  decision->health_ceiling = health_ceiling;
  decision->effective_level = effective_level_;
  decision->released_level = effective_level_;
  decision->transition_reason = last_transition_reason_;
  decision->state_duration_sec = std::max(0.0, now_sec - state_since_sec_);
  decision->recovery_progress_sec =
      LevelValue(target) > LevelValue(effective_level_)
          ? std::max(0.0, now_sec - recovery_since_sec_)
          : 0.0;
}

}  // namespace safety_guardian
}  // namespace deepway
