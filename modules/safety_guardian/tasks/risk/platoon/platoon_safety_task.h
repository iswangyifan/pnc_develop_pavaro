/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_EVALUATORS_PLATOON_PLATOON_SAFETY_TASK_H_
#define SAFETY_GUARDIAN_TASKS_EVALUATORS_PLATOON_PLATOON_SAFETY_TASK_H_

#include <cstddef>
#include <memory>

#include "common/risk/target_risk_confirmation.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Adapts a selected lead to the ordinary obstacle collision/risk functions.
// Retains upstream acceleration, lead identity and the PLATOON_LEAD_FCW alarm
// channel. Motion prediction uses the same measured-ego trajectory as FCW.
class PlatoonSafetyTask : public Task {
 public:
  explicit PlatoonSafetyTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~PlatoonSafetyTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  std::size_t consecutive_hit_frames_ = 0;
  TargetRiskConfirmation confirmation_;
  // WARNING hits must not contribute to IMMINENT confirmation.
  TargetRiskConfirmation imminent_confirmation_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_EVALUATORS_PLATOON_PLATOON_SAFETY_TASK_H_
