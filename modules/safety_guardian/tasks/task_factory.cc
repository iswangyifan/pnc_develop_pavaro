/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/task_factory.h"

#include "tasks/stages/context_build_task.h"
#include "tasks/stages/response_action_task.h"
#include "tasks/stages/risk_assessment_task.h"

namespace deepway {
namespace safety_guardian {

std::vector<std::shared_ptr<Task>> TaskFactory::CreateDefaultTasks(
    const std::shared_ptr<DependencyInjector>& injector) {
  std::vector<std::shared_ptr<Task>> tasks;
  tasks.emplace_back(std::make_shared<ContextBuildTask>(injector));
  tasks.emplace_back(std::make_shared<RiskAssessmentTask>(injector));
  tasks.emplace_back(std::make_shared<ResponseActionTask>(injector));
  return tasks;
}

}  // namespace safety_guardian
}  // namespace deepway
