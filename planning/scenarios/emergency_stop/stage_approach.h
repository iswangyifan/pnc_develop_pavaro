/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_APPROACH_H_
#define PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_APPROACH_H_

#include "planning/scenarios/stage.h"
#include "planning/scenarios/common/lane_decider.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class EmergencyStopStageApproach : public Stage {
 public:
  EmergencyStopStageApproach(const pnc::StageConfig& config,
                             std::shared_ptr<PlanningInternal>& internal);

  Stage::Status Process(Frame* frame) override;

 private:
  Stage::Status FinishStage();
  
 private:
  std::unique_ptr<LaneDecider> lane_decider_ptr_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_APPROACH_H_