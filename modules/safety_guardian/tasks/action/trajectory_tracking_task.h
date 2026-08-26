/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_TRACKING_TASK_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_TRACKING_TASK_H_

#include "tasks/action/lateral_escape/lateral_escape_tracker.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class TrajectoryTrackingTask : public Task {
 public:
  explicit TrajectoryTrackingTask(
      const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  LateralEscapeTracker lateral_tracker_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_TRAJECTORY_TRACKING_TASK_H_
