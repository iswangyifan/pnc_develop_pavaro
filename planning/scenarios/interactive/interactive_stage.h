/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_INTERACTIVE_INTERACTIVE_STAGE_H_
#define PLANNING_SCENARIOS_INTERACTIVE_INTERACTIVE_STAGE_H_

#include <memory>

#include "scenarios/stage.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class InteractiveStage : public Stage {
 public:
  InteractiveStage(const pnc::StageConfig& config,
                   std::shared_ptr<PlanningInternal>& internal);
  
  Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_INTERACTIVE_INTERACTIVE_STAGE_H_