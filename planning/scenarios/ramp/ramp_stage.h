/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include <memory>

#include "scenarios/stage.h"
#include "scenarios/common/lane_decider.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class RampStage : public Stage {
 public:
  RampStage(const pnc::StageConfig& config,
            std::shared_ptr<PlanningInternal>& internal);
  
  Status Process(Frame* frame, DiscretizedTrajectory* const adc_trajectory) override;

 private:
  void UpdateStatus(const LaneChangeStatus::Status status_code,
                    const double timestamp,
                    const std::string& path_id);

  DiscretizedTrajectory GenerateStopTrajectory(Frame* frame) const;

 private:
  std::unique_ptr<LaneDecider> lane_decider_ptr_;
};

} // namespace planning
} // namespace deepway
