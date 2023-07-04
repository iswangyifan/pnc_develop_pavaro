/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/task.h"

namespace deepway {
namespace control {
Task::Task(const pnc::TaskConfig& config) : config_(config) {}

Task::Task(const pnc::TaskConfig& config,
           const std::shared_ptr<DependencyInjector>& injector)
    : config_(config), injector_(injector) {
  name_ = pnc::TaskType_Name(config.task_type());
  // ADEBUG << "[Task] config.task_type(): " << config.task_type();
}

bool Task::Execute(const LocalView& local_view, ControlCommand* cmd) {
  // local_view_ = local_view;
  return true;
}

}  // namespace control
}  // namespace deepway