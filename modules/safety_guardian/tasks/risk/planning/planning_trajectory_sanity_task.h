/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_EVALUATORS_PLANNING_PLANNING_TRAJECTORY_SANITY_TASK_H_
#define SAFETY_GUARDIAN_TASKS_EVALUATORS_PLANNING_PLANNING_TRAJECTORY_SANITY_TASK_H_

#include <memory>
#include <string>

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class PlanningTrajectorySanityTask : public Task {
 public:
  explicit PlanningTrajectorySanityTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~PlanningTrajectorySanityTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  void RecordIssue(const std::string& code, const std::string& reason,
                   const std::string& metric_name, double metric_value,
                   const std::string& metric_unit, bool invalid, Frame* frame,
                   PrimaryDriverModel* model,
                   PlanningTrajectorySummary* summary) const;

  // A: HNP_CONTROL enter time; negative means inactive / not in control.
  double hnp_control_since_sec_ = -1.0;
  std::size_t input_miss_streak_ = 0;
  // C: lead-follow consecutive frames over lateral threshold.
  std::size_t lead_follow_streak_ = 0;
  // C: suppress_deviation_side hold-until time; negative means inactive.
  double deviation_suppress_until_sec_ = -1.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_EVALUATORS_PLANNING_PLANNING_TRAJECTORY_SANITY_TASK_H_
