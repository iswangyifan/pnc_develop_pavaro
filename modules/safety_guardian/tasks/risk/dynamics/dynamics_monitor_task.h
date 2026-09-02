/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_TASK_H_

#include <memory>

#include "common/safety_codriver/min_alarm_hold.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"
#include "tasks/risk/dynamics/insufficient_braking_check.h"
#include "tasks/risk/dynamics/slippery_road_check.h"
#include "tasks/risk/dynamics/vehicle_drifting_check.h"
#include "tasks/risk/dynamics/vehicle_rollover_check.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class DynamicsMonitorTask : public Task {
 public:
  explicit DynamicsMonitorTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~DynamicsMonitorTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  void RecordIssue(const DynamicsMonitorCheckResult& result,
                   Frame* frame) const;
  DynamicsMonitorCheckResult HoldIssue(
      TriggeredIssueHold<DynamicsMonitorCheckResult>* hold,
      const DynamicsMonitorCheckResult& raw, double timestamp_sec);

  SlipperyRoadCheck slippery_road_check_;
  VehicleRolloverCheck rollover_check_;
  VehicleDriftingCheck drifting_check_;
  InsufficientBrakingCheck insufficient_braking_check_;
  TriggeredIssueHold<DynamicsMonitorCheckResult> slippery_hold_;
  TriggeredIssueHold<DynamicsMonitorCheckResult> rollover_hold_;
  TriggeredIssueHold<DynamicsMonitorCheckResult> drifting_hold_;
  TriggeredIssueHold<DynamicsMonitorCheckResult> insufficient_braking_hold_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_DYNAMICS_MONITOR_TASK_H_
