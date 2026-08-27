/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_EGO_SAFETY_ENVELOPE_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_EGO_SAFETY_ENVELOPE_TASK_H_

#include <memory>

#include "tasks/builders/ego_capability_limits_task.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Builds the ego capability limits used by action feasibility checks.
class EgoSafetyEnvelopeTask : public Task {
 public:
  explicit EgoSafetyEnvelopeTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~EgoSafetyEnvelopeTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  EgoCapabilityLimitsTask capability_limits_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_EGO_SAFETY_ENVELOPE_TASK_H_
