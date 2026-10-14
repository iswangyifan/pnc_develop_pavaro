/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_CHECK_H_

#include <string>

namespace deepway {
namespace safety_guardian {

struct PlanningMonitorCheckResult {
  bool triggered = false;
  bool brake_triggered = false;
  std::string code;
  std::string side;
  std::string target_id;
  std::string reason;
  std::string metric_name;
  double metric = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
  // Predicted future road-departure TTC (seconds). > 0 means the departure
  // was detected from yaw-rate trajectory projection, not current geometry.
  double predicted_ttc_sec = 1.0e9;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_CHECK_H_
