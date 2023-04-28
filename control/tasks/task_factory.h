/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_TASK_FACTORY_H_
#define CONTROL_TASKS_TASK_FACTORY_H_

#include <memory>
#include <unordered_map>

#include "control/tasks/task.h"
#include "control_config.pb.h"
#include "task_config.pb.h"

namespace deepway {
namespace control {

class TaskFactory {
 public:
  static bool Init(const ControlConfig &config,
                   const std::shared_ptr<DependencyInjector> &injector);
  static std::shared_ptr<Task> CreateTask(
      const pnc::TaskConfig &task_config,
      const std::shared_ptr<DependencyInjector> &injector);

 private:
  static void RegisterTasks(
      const std::shared_ptr<DependencyInjector> &injector);

 private:
  static std::unordered_map<pnc::TaskType, pnc::TaskConfig, std::hash<int>>
      default_task_config_map_;
  static std::unordered_map<pnc::TaskType, std::shared_ptr<Task>> task_map_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_TASK_FACTORY_H_