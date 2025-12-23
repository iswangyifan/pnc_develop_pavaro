/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_APPROACH_H_
#define PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_APPROACH_H_

#include "scenarios/stage.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class EmergencyStopStageApproach : public Stage {
 public:
  EmergencyStopStageApproach(const pnc::StageConfig& config,
                             std::shared_ptr<PlanningInternal>& internal);

  Stage::Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  Stage::Status FinishStage();
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_EMERGENCY_STOP_STAGE_APPROACH_H_