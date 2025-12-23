/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/interactive/interactive_stage.h"

#include "common/time/time.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

InteractiveStage::InteractiveStage(
    const pnc::StageConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {}

// TODO(mpt): refine
Stage::Status InteractiveStage::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  bool status = ProcessTaskOnInteractive(frame);
  if (status) {
    return Stage::Status::PROCESSING;
  } else {
    return Stage::Status::ERROR;
  }
}

} // namespace planning
} // namespace deepway