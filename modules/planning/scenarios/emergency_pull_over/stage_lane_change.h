/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_LANE_CHANGE_H_
#define PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_LANE_CHANGE_H_

#include "scenarios/stage.h"
#include "scenarios/common/lane_decider.h"
#include "scenarios/common/lane_break_decider.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class EmergencyPullOverStageLaneChange : public Stage {
 public:
  EmergencyPullOverStageLaneChange(const pnc::StageConfig& config,
                             std::shared_ptr<PlanningInternal>& internal);

  Stage::Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  Stage::Status FinishStage();
  Stage::Status GoToFinalStage();
  void UpdateStatus(const LaneChangeStatus::Status status_code,
                    const double timestamp,
                    const std::string& path_id);
  
 private:
  std::unique_ptr<LaneDecider> lane_decider_ptr_;
  std::unique_ptr<LaneBreakDecider> lane_break_decider_ptr_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_LANE_CHANGE_H_