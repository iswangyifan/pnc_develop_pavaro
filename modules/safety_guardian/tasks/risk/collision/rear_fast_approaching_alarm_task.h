/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_REAR_FAST_APPROACHING_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_REAR_FAST_APPROACHING_ALARM_TASK_H_

#include <cstddef>
#include <memory>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"
#include "common/risk/target_risk_confirmation.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class RearFastApproachingAlarmTask : public Task {
 public:
  explicit RearFastApproachingAlarmTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~RearFastApproachingAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  bool EvaluateRear(const WorldModelObstacle& obstacle, const EgoState& ego,
                    const RearFastApproachingAlarmConfig& config,
                    double ego_rear_x) const;

  std::size_t consecutive_hit_frames_ = 0;
  TargetRiskConfirmation confirmation_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_REAR_FAST_APPROACHING_ALARM_TASK_H_
