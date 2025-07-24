/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PATTERNS_PLATOON_AUTONOMY_PATTERN_H_
#define PLANNING_PATTERNS_PLATOON_AUTONOMY_PATTERN_H_

#include "patterns/pattern.h"

#include <memory>
#include <string>
#include <unordered_map>

#include "scenarios/scenario_manager.h"
#include "scenarios/scenario.h"
#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "scenario_config.pb.h"

namespace deepway {
namespace planning {

class AutonomyPattern : public Pattern {
 public:
  AutonomyPattern(const PatternConfig& config,
                  std::shared_ptr<PlanningInternal>& internal);

  bool Init(std::shared_ptr<PlanningInternal>& internal);

  Status Process(
      Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  bool IsCurReferenceLineUsable(Frame* const frame);
  int emergency_counter_ = 0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PATTERNS_PLATOON_AUTONOMY_PATTERN_H_