/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/platoon/platoon_safety_task.h"

namespace deepway {
namespace safety_guardian {

PlatoonSafetyTask::PlatoonSafetyTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PlatoonSafetyTask";
}

bool PlatoonSafetyTask::Init() { return true; }

void PlatoonSafetyTask::Reset() {}

bool PlatoonSafetyTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }
  // Temporarily disabled: only body-collision evidence within the prediction
  // horizon is retained (see PredictionObstacleCollisionTask).
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
