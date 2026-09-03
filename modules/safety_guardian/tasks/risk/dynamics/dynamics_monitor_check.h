/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_CHECK_H_

#include <string>

namespace deepway {
namespace safety_guardian {

struct DynamicsMonitorCheckResult {
  bool triggered = false;
  bool warning_active = false;
  std::string code;
  std::string target_id;
  std::string reason;
  std::string metric_name;
  double metric = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
  std::string info;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_CHECK_H_
