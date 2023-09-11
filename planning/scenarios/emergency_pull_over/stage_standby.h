/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_STANDBY_H_
#define PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_STANDBY_H_

#include "planning/scenarios/stage.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {
  
class EmergencyPullOverStageStandby : public Stage {
 public:
  EmergencyPullOverStageStandby(const pnc::StageConfig& config,
                             std::shared_ptr<PlanningInternal>& internal);

  Status Process(Frame* frame) override;
 
 private:
  Stage::Status FinishStage();
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_STAGE_STANDBY_H_