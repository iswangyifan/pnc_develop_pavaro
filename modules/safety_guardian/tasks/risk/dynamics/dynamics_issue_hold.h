/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_ISSUE_HOLD_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_ISSUE_HOLD_H_

#include "tasks/risk/dynamics/dynamics_monitor_check.h"

namespace deepway {
namespace safety_guardian {

// Keeps a triggered issue and warning_active for hold_sec after the last raw hit.
class DynamicsIssueHold {
 public:
  void Reset();
  DynamicsMonitorCheckResult Apply(const DynamicsMonitorCheckResult& raw,
                                   double timestamp_sec, double hold_sec);

 private:
  DynamicsMonitorCheckResult last_triggered_;
  double last_trigger_sec_ = 0.0;
  bool has_last_ = false;
  double last_warning_sec_ = 0.0;
  bool has_warning_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_ISSUE_HOLD_H_
