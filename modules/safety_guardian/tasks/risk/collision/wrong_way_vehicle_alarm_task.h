/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_WRONG_WAY_VEHICLE_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_WRONG_WAY_VEHICLE_ALARM_TASK_H_

#include <cstddef>
#include <memory>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"
#include "common/risk/target_risk_confirmation.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Oncoming vehicle in the front corridor. HMI latches on intercept (speed +
// opposite heading + body-overlap collision TTC). Ledger IMMINENT / CRITICAL
// use the same TTC AND required-decel AND hard-brake-distance gate as platoon
// lead FCW. Soft TTC (obstacle.ttc_sec) is unused.
class WrongWayVehicleAlarmTask : public Task {
 public:
  explicit WrongWayVehicleAlarmTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~WrongWayVehicleAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  bool EvaluateWrongWay(const WorldModelObstacle& obstacle, const EgoState& ego,
                        const WrongWayVehicleAlarmConfig& config) const;

  std::size_t consecutive_hit_frames_ = 0;
  TargetRiskConfirmation confirmation_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_WRONG_WAY_VEHICLE_ALARM_TASK_H_
