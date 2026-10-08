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

// Lead-vehicle front collision channel: path-collision vs the control-adjusted
// planning trajectory (planning x/y/theta and v/relative_time), sampled every
// 0.2 s, same HMI bits as FCW. Same-direction first; WARNING on path hit
// within warning_ttc_sec;
// IMMINENT / CRITICAL = path TTC AND required ego decel AND hard-brake
// proximity (driving-corridor FCW, no crossing, no gap ladder).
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
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_EVALUATORS_PLATOON_PLATOON_SAFETY_TASK_H_
