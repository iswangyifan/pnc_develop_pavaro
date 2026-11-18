/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_SQUEEZE_ALARM_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_SQUEEZE_ALARM_TASK_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <unordered_set>

#include "common/config/safety_guardian_config.h"
#include "common/world/world_model.h"
#include "common/risk/target_risk_confirmation.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

// Side squeeze (vehicles): five-way OR — A wide-side dwell / B turn-signal
// wide-side / C soft TTC / D occupancy gap / E side collision (dyn TTC OR
// Frenet-fit arm). Crossing or longitudinally departing targets suppress
// motion paths C–E only.
class SideSqueezeAlarmTask : public Task {
 public:
  explicit SideSqueezeAlarmTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~SideSqueezeAlarmTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  std::size_t consecutive_hit_frames_ = 0;
  TargetRiskConfirmation confirmation_;
  // key = (obstacle.id << 1) | side (0=left, 1=right) → first side enter time.
  std::unordered_map<uint64_t, double> high_risk_dwell_first_sec_;
  // Same-ID A (wide-side dwell) pulses once after confirmation; B/C/D/E
  // paths are unaffected.
  std::unordered_set<uint32_t> high_risk_dwell_reported_ids_;
  // obstacle.id → wall-time until which cut-out tightening still applies
  // after the raw IsCutoutScenario drops (exit hysteresis).
  std::unordered_map<uint32_t, double> cutout_hold_until_sec_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_SQUEEZE_ALARM_TASK_H_
