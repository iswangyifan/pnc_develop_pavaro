/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_SLOW_DOWN_H_
#define PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_SLOW_DOWN_H_

#include "scenarios/stage.h"
#include "scenarios/common/lane_break_decider.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {
  
class EmergencyPullOverStageSlowDown : public Stage {
 public:
  EmergencyPullOverStageSlowDown(const pnc::StageConfig& config,
                             std::shared_ptr<PlanningInternal>& internal);

  Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;
 
 private:
  Stage::Status FinishStage();
  Stage::Status GoToFinalStage();
  std::unique_ptr<LaneBreakDecider> lane_break_decider_ptr_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_SLOW_DOWN_H_