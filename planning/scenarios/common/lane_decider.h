/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
#define PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_

#include "planning/common/frame/frame.h"
#include "planning/common/planning_internal/planning_internal.h"
#include "lane_decider_config.pb.h"

namespace deepway {
namespace planning {

class LaneDecider {
 public:
  LaneDecider(std::shared_ptr<PlanningInternal>& internal);
  LaneDecider(const LaneDeciderConfig& config, std::shared_ptr<PlanningInternal>& internal);
  ~LaneDecider() = default;

  // TODO(mpt): lane decider, prioritize reference line
  void Process(Frame* frame) {}
 private:
  bool load_default_config_ = false;
  LaneDeciderConfig config_;
  std::shared_ptr<PlanningInternal> internal_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_