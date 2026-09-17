/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/stages/response_action_task.h"

#include "tasks/action/search_space_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/stages/stage_info_log.h"

namespace deepway {
namespace safety_guardian {

ResponseActionTask::ResponseActionTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "ResponseActionTask";
  pipeline_.AddStep(std::make_shared<SearchSpaceTask>(injector));
  pipeline_.AddStep(std::make_shared<TrajectorySearchTask>(injector));
  pipeline_.AddStep(std::make_shared<TrajectoryTrackingTask>(injector));
}

bool ResponseActionTask::Init() { return pipeline_.Init(); }

void ResponseActionTask::Reset() { pipeline_.Reset(); }

bool ResponseActionTask::Execute(Frame* frame, GuardianOutput* output) {
  if (!pipeline_.Run(name_, frame, output)) {
    return false;
  }
  if (frame != nullptr && output != nullptr) {
    stage_info::LogResponseActionSummary(frame->safety_codriver_model(),
                                         *output);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
