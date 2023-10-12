/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include <memory>

#include "planning/scenarios/stage.h"
#include "planning/scenarios/common/lane_decider.h"
#include "planning.pb.h"
#include "planning_status.pb.h"

namespace deepway {
namespace planning {

class RoadChangeStage : public Stage {
 public:
  RoadChangeStage(const pnc::StageConfig& config,
                  std::shared_ptr<PlanningInternal>& internal);
  
  Status Process(Frame* frame) override;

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
