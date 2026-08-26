/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_TASK_FACTORY_H_
#define SAFETY_GUARDIAN_TASKS_TASK_FACTORY_H_

#include <memory>
#include <vector>

#include "common/foundation/dependency_injector.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class TaskFactory {
 public:
  static std::vector<std::shared_ptr<Task>> CreateDefaultTasks(
      const std::shared_ptr<DependencyInjector>& injector);
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_TASK_FACTORY_H_
