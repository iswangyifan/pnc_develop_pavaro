/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_FREESPACE_FREE_SPACE_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_FREESPACE_FREE_SPACE_TASK_H_

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class FreeSpaceTask : public Task {
 public:
  explicit FreeSpaceTask(const std::shared_ptr<DependencyInjector>& injector);
  ~FreeSpaceTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_FREESPACE_FREE_SPACE_TASK_H_
