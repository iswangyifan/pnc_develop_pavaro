/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_OCC_PROCESS_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_OCC_PROCESS_TASK_H_

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class OccProcessTask : public Task {
 public:
  explicit OccProcessTask(
      const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_PROCESSING_OCC_PROCESS_TASK_H_
