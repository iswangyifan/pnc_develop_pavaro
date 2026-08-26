/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_WORLD_MODEL_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_WORLD_MODEL_TASK_H_

#include "common/world/history_trajectory_tracker.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class WorldModelTask : public Task {
 public:
  explicit WorldModelTask(const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  void UpdateEgoHistoryPath(Frame* frame, WorldModel* world_model);
  void UpdateLeadHistoryPath(Frame* frame, WorldModel* world_model);

  HistoryTrajectoryTracker ego_history_tracker_;
  HistoryTrajectoryTracker lead_history_tracker_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_WORLD_MODEL_TASK_H_
