/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_SPEED_LIMIT_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_SPEED_LIMIT_DECIDER_H_
#include <deque>

#include "common/frame/frame.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/speed/speed_limit.h"
#include "common/planning_internal/planning_internal.h"

namespace deepway {
namespace planning {
class SpeedLimitDecider {
 public:
  SpeedLimitDecider(
      const StGraphDeciderConfig& st_graph_config,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
      Frame* const frame,
      const std::shared_ptr<PlanningInternal>& internal);

  bool GetSpeedLimit(SpeedLimit* const speed_limit);

 private:
  SpeedLimitDecider() = default;
  SpeedLimitDecider(const SpeedLimitDecider& speed_limit_decider);
  double MaxKappaInSlidingWindow(
      const std::vector<pnc::PathPoint>& planned_path, const int i);
  double MeanKappaInSlidingWindow(
      const std::vector<pnc::PathPoint>& planned_path, const int i);
  double CalMaxCentricAccelerationLimit(const double min_radius);

 private:
  const StGraphDeciderConfig& st_graph_config_;
  std::shared_ptr<ReferenceLineInfo> reference_line_info_;
  Frame* frame_;
  std::deque<int> index_q_;
  int sliding_window_size_;
  double mean_filter_sum_ = 0.0;
  std::shared_ptr<PlanningInternal> internal_;
};

} // namespace planning    
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_ST_GRAPH-DECIDER_SPEED_LIMIT_DECIDER_H_