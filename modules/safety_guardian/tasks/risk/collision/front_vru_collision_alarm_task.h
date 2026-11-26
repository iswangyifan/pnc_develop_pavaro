/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_VRU_COLLISION_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_VRU_COLLISION_ALARM_TASK_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_set>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"
#include "common/risk/target_risk_confirmation.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class FrontVruCollisionAlarmTask : public Task {
 public:
  explicit FrontVruCollisionAlarmTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~FrontVruCollisionAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  bool EvaluateDrivingCorridor(
      const WorldModelObstacle& obstacle,
      const FrontVruCollisionAlarmConfig& config) const;
  bool EvaluateCrossing(const WorldModelObstacle& obstacle,
                        const FrontVruCollisionAlarmConfig& config) const;

  struct OpeningExemptResult {
    bool exempt = false;
    double v_open_mps = 0.0;
    double a_lon_mps2 = 0.0;
    double gap_th_m = 0.0;
  };
  // Whether a pure-front, opening VRU skips the gap / required-decel
  // IMMINENT upgrade. Records the result in next_opening_exempt_ids_.
  OpeningExemptResult EvaluateOpeningExempt(
      const WorldModelObstacle& obstacle, const EgoState& ego,
      double ego_front_offset_m, const FrontVruCollisionAlarmConfig& config,
      double response_time_sec, double ego_stop_decel_mps2);

  std::size_t consecutive_hit_frames_ = 0;
  TargetRiskConfirmation confirmation_;
  // WARNING hits must not contribute to IMMINENT confirmation.
  TargetRiskConfirmation imminent_confirmation_;
  // Hysteresis: ids exempt last frame stay exempt until the exit speed.
  std::unordered_set<uint32_t> opening_exempt_ids_;
  std::unordered_set<uint32_t> next_opening_exempt_ids_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_VRU_COLLISION_ALARM_TASK_H_
