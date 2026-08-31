/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_EVALUATORS_COLLISION_OCC_COLLISION_TASK_H_
#define SAFETY_GUARDIAN_TASKS_EVALUATORS_COLLISION_OCC_COLLISION_TASK_H_

#include <memory>

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class OccCollisionTask : public Task {
 public:
  explicit OccCollisionTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~OccCollisionTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_EVALUATORS_COLLISION_OCC_COLLISION_TASK_H_
