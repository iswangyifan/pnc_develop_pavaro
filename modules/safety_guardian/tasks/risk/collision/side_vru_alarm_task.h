/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_VRU_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_VRU_ALARM_TASK_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>

#include "common/config/safety_guardian_config.h"
#include "common/world/world_model.h"
#include "common/risk/target_risk_confirmation.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Side VRU: VRU inside the 2m high-risk side band → alarm. Optional IMM from
// side-body collision TTC or body gap; longitudinally departing targets, and
// targets whose rear has not passed the IMM rear bumper (tractor rear, or full
// ego rear when the planning path has a lateral shift), stay at WARNING.
// Cut-out reuses side_squeeze.cutout_* to tighten gap-IMM and require the same
// confirm gap for coll IMM.
class SideVruAlarmTask : public Task {
 public:
  explicit SideVruAlarmTask(const std::shared_ptr<DependencyInjector>& injector);
  ~SideVruAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  std::size_t consecutive_hit_frames_ = 0;
  TargetRiskConfirmation confirmation_;
  // obstacle.id → wall-time until which cut-out gap tighten still applies.
  std::unordered_map<uint32_t, double> cutout_hold_until_sec_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_VRU_ALARM_TASK_H_
