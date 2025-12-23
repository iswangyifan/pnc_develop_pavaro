/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PATTERNS_L2_PLUS_LEVEL_TWO_PLUS_PATTERN_H_
#define PLANNING_PATTERNS_L2_PLUS_LEVEL_TWO_PLUS_PATTERN_H_

#include "patterns/pattern.h"

namespace deepway {
namespace planning {

class LevelTwoPlusPattern : public Pattern {
  public:
   LevelTwoPlusPattern(const PatternConfig& config,
                 std::shared_ptr<PlanningInternal>& internal);

   bool Init(std::shared_ptr<PlanningInternal>& internal);

   Status Process(Frame* frame,
                  DiscretizedTrajectory* const adc_trajectory) override;
  private:
   bool IsCurReferenceLineUsable(Frame* const frame);
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PATTERNS_L2_PLUS_LEVEL_TWO_PLUS_PATTERN_H_