/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_BLIND_ZONE_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_BLIND_ZONE_ALARM_TASK_H_

#include <cstddef>
#include <memory>

#include "common/config/safety_guardian_config.h"
#include "common/risk/risk_ledger.h"
#include "common/world/world_model.h"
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
  bool IsEligibleTarget(const WorldModelObstacle& obstacle,
                        const FrontBlindZoneAlarmConfig& config) const;
  bool EvaluateBlindZone(const WorldModelObstacle& obstacle) const;
  bool HasFrontCollisionForTarget(const RiskLedger& ledger,
                                  uint32_t obstacle_id) const;

  std::size_t consecutive_hit_frames_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_BLIND_ZONE_ALARM_TASK_H_
