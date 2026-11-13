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

// Side squeeze (vehicles): six-way OR — A high-risk dwell / B turn-signal
// high-risk / C soft TTC / D occupancy gap / E side collision / F fit_closing.
// Crossing or longitudinally departing targets suppress motion paths C–F only.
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
  TargetRiskConfirmation fit_closing_confirmation_;
  // key = (obstacle.id << 1) | side (0=left, 1=right) → first HR enter time.
  std::unordered_map<uint64_t, double> high_risk_dwell_first_sec_;
  // Same-ID A (high-risk dwell) pulses once after confirmation; B/C/D/E/F
  // paths are unaffected.
  std::unordered_set<uint32_t> high_risk_dwell_reported_ids_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_SIDE_SQUEEZE_ALARM_TASK_H_
