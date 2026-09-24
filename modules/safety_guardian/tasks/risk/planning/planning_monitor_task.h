/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_TASK_H_

#include <memory>

#include "common/safety_codriver/min_alarm_hold.h"
#include "tasks/risk/planning/planner_crosslane_check.h"
#include "tasks/risk/planning/planner_hard_steering_check.h"
#include "tasks/risk/planning/planner_road_departure_check.h"
#include "tasks/risk/planning/planner_sway_check.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class PlanningMonitorTask : public Task {
 public:
  explicit PlanningMonitorTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~PlanningMonitorTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  void RecordIssue(const PlanningMonitorCheckResult& result,
                   Frame* frame) const;
  PlanningMonitorCheckResult HoldIssue(
      TriggeredIssueHold<PlanningMonitorCheckResult>* hold,
      const PlanningMonitorCheckResult& raw, double timestamp_sec);

  PlannerSwayCheck sway_check_;
  PlannerCrosslaneCheck crosslane_check_;
  PlannerHardSteeringCheck hard_steering_check_;
  PlannerRoadDepartureCheck road_departure_check_;
  TriggeredIssueHold<PlanningMonitorCheckResult> sway_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> sway_brake_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> crosslane_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> hard_steering_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> road_departure_hold_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_TASK_H_
