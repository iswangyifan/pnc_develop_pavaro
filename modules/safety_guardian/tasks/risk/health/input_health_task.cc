/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/health/input_health_task.h"

namespace deepway {
namespace safety_guardian {

InputHealthTask::InputHealthTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "InputHealthTask";
}

bool InputHealthTask::Init() { return true; }

void InputHealthTask::Reset() {}

bool InputHealthTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  return frame != nullptr;
}

}  // namespace safety_guardian
}  // namespace deepway
