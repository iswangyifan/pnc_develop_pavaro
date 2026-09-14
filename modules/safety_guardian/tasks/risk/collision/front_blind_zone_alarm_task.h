/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_BLIND_ZONE_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_BLIND_ZONE_ALARM_TASK_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_set>

#include "common/config/safety_guardian_config.h"
#include "common/risk/risk_ledger.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class FrontBlindZoneAlarmTask : public Task {
 public:
  explicit FrontBlindZoneAlarmTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~FrontBlindZoneAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  bool HasFrontCollisionForTarget(const RiskLedger& ledger,
                                  uint32_t obstacle_id) const;

  std::size_t consecutive_hit_frames_ = 0;
  // Last frame: processed ids in region.front_blind_area with is_debug==1.
  std::unordered_set<uint32_t> prev_debug1_in_blind_ids_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_BLIND_ZONE_ALARM_TASK_H_
