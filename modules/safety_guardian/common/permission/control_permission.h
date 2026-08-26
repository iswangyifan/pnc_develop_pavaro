/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_CONTROL_CONTROL_PERMISSION_H_
#define SAFETY_GUARDIAN_COMMON_CONTROL_CONTROL_PERMISSION_H_

#include <string>
#include <vector>

namespace deepway {
namespace safety_guardian {

enum class ControlPermissionLevel {
  ALERT_ONLY = 0,
  LONGITUDINAL_BRAKE = 1,
  LONGITUDINAL_LATERAL = 2,
};

struct ControlPermissionBlocker {
  std::string code;
  std::string reason;
};

struct ControlPermissionDecision {
  ControlPermissionLevel configured_level =
      ControlPermissionLevel::LONGITUDINAL_BRAKE;
  ControlPermissionLevel health_ceiling = ControlPermissionLevel::ALERT_ONLY;
  ControlPermissionLevel effective_level = ControlPermissionLevel::ALERT_ONLY;
  ControlPermissionLevel released_level = ControlPermissionLevel::ALERT_ONLY;
  double state_duration_sec = 0.0;
  double recovery_progress_sec = 0.0;
  std::string transition_reason;
  std::vector<ControlPermissionBlocker> longitudinal_blockers;
  std::vector<ControlPermissionBlocker> lateral_blockers;
};

const char* ControlPermissionLevelName(ControlPermissionLevel level);

class ControlPermissionStateMachine {
 public:
  void Init(ControlPermissionLevel configured_level,
            double recovery_stable_sec);
  void Reset();
  void Update(double timestamp_sec, ControlPermissionLevel health_ceiling,
              ControlPermissionDecision* decision);

 private:
  ControlPermissionLevel configured_level_ =
      ControlPermissionLevel::LONGITUDINAL_BRAKE;
  ControlPermissionLevel effective_level_ = ControlPermissionLevel::ALERT_ONLY;
  ControlPermissionLevel recovery_target_ = ControlPermissionLevel::ALERT_ONLY;
  double recovery_stable_sec_ = 1.0;
  double last_timestamp_sec_ = 0.0;
  double state_since_sec_ = 0.0;
  double recovery_since_sec_ = 0.0;
  std::string last_transition_reason_;
  bool initialized_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_CONTROL_CONTROL_PERMISSION_H_
