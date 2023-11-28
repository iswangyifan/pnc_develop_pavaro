/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_COMMON_LANE_BREAK_DECIDER_H_
#define PLANNING_SCENARIOS_COMMON_LANE_BREAK_DECIDER_H_

#include <memory>

#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"

#include "planning/common/frame/frame.h"
#include "planning/common/obstacle/obstacle.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning/common/planning_internal/planning_internal.h"
#include "planning/common/reference_line_info/reference_line_info.h"
#include "planning/common/trajectory/discretized_trajectory.h"
#include "planning/common/speed/speed_data.h"

namespace deepway {
namespace planning {

class LaneBreakDecider {
 public:
  LaneBreakDecider(std::shared_ptr<PlanningInternal>& internal);
  ~LaneBreakDecider() = default;
  bool Process(Frame* const frame);

 private:
  void UpdateStatus(const LaneBreakDeciderStatus::Status& status_code);
  bool UpdateLaneBreakStatus(Frame* const frame);
  bool UpdateDriveReferenceLineInfoSpeedData(Frame* const frame);

 private:
  std::shared_ptr<PlanningInternal> internal_;
  bool is_first_run_ = true;
  pnc::TruckConfig truck_config_;
  // time counting
  int ego_start_counter_ = 0; 
  int ego_stop_counter_ = 0;
  int ego_final_point_stop_counter_ = 0;
  std::shared_ptr<ReferenceLineInfo> best_reference_line_info_ = nullptr;
};

} // namespace planning
} // namespace deepway

#endif  // PLANNING_SCENARIOS_COMMON_LANE_BREAK_DECIDER_H_