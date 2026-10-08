/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_MERGING_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_MERGING_ALARM_TASK_H_

#include <cstddef>
#include <memory>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"
#include "common/risk/target_risk_confirmation.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class SideMergingAlarmTask : public Task {
 public:
  explicit SideMergingAlarmTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~SideMergingAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  bool EvaluateLeft(const WorldModelObstacle& obstacle, const EgoState& ego,
                    const SideMergingAlarmConfig& config) const;
  bool EvaluateRight(const WorldModelObstacle& obstacle, const EgoState& ego,
                     const SideMergingAlarmConfig& config) const;

  std::size_t consecutive_hit_frames_ = 0;
  TargetRiskConfirmation confirmation_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_MERGING_ALARM_TASK_H_
