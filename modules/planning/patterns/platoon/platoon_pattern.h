/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PATTERNS_PLATOON_PLATOON_PATTERN_H_
#define PLANNING_PATTERNS_PLATOON_PLATOON_PATTERN_H_

#include "patterns/pattern.h"

namespace deepway {
namespace planning {

class PlatoonPattern : public Pattern {
 public:
  PlatoonPattern(const PatternConfig& config,
                 std::shared_ptr<PlanningInternal>& internal);

  bool Init(std::shared_ptr<PlanningInternal>& internal);

  Status Process(
      Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  bool IsLeaderReferenceLineUsable(Frame* const frame);
  double CalculateTollGateDistance(Frame* const frame);
  int emergency_counter_ = 0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PATTERNS_PLATOON_PLATOON_PATTERN_H_