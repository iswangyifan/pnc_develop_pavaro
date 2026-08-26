/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_MULTIPLE_VRU_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_MULTIPLE_VRU_ALARM_TASK_H_

#include <cstddef>
#include <memory>

#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class MultipleVruAlarmTask : public Task {
 public:
  explicit MultipleVruAlarmTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~MultipleVruAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  std::size_t consecutive_hit_frames_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_MULTIPLE_VRU_ALARM_TASK_H_
