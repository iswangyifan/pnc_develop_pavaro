/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/ego_safety_envelope_task.h"

namespace deepway {
namespace safety_guardian {

EgoSafetyEnvelopeTask::EgoSafetyEnvelopeTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector), capability_limits_(injector) {
  name_ = "EgoSafetyEnvelopeTask";
}

bool EgoSafetyEnvelopeTask::Init() { return capability_limits_.Init(); }

void EgoSafetyEnvelopeTask::Reset() {
  capability_limits_.Reset();
}

bool EgoSafetyEnvelopeTask::Execute(Frame* frame, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr) {
    return false;
  }
  return capability_limits_.Execute(frame, output);
}

}  // namespace safety_guardian
}  // namespace deepway
