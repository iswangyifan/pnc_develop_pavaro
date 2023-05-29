/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_LATERAL_SHIFT_DECIDER_LATERAL_SHIFT_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_LATERAL_SHIFT_DECIDER_LATERAL_SHIFT_DECIDER_H_

#include "planning/tasks/task.h"
#include "planning/common/obstacle/obstacle.h"
namespace deepway {
namespace planning {

// #define UNIT_TEST_DEBUG
class LateralShiftDecider : public Task {
 public:
  LateralShiftDecider(const pnc::TaskConfig& config, 
                      const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(ReferenceLineInfo* const reference_line_info, 
      Frame* const frame) override;
 
 private:
  bool UpdateState(const ReferenceLineInfo& reference_line_info, 
      const Frame& frame);
  bool NeedPayAttention(const Obstacle& obstacle,
    const ReferenceLineInfo& reference_line_info) const;
 private:
  const Obstacle* target_obstacle_ = NULL;
  double adc_frenet_s_ = 0.0;
  double adc_frenet_l_ = 0.0;
  double adc_speed_ = 0.0;
  double tractor_heading_ = 0.0;
  double trailer_heading_ = 0.0;
  int safe_count_ = 0;
  int hold_on_count_ = 0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_LATERAL_SHIFT_DECIDER_LATERAL_SHIFT_DECIDER_H_
