/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/scenarios/common/lane_decider.h"

#include "planning/common/planning_gflags/planning_gflags.h"
#include "common/file/file.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

LaneDecider::LaneDecider(std::shared_ptr<PlanningInternal>& internal) 
    : internal_(internal) {
  pnc::File::GetProtoConfig<LaneDeciderConfig>(FLAGS_lane_decider_default_config_file, &config_);
  load_default_config_ = true;
}

LaneDecider::LaneDecider(const LaneDeciderConfig& config, std::shared_ptr<PlanningInternal>& internal) 
    : internal_(internal) {
  if (!load_default_config_) {
    pnc::File::GetProtoConfig<LaneDeciderConfig>(FLAGS_lane_decider_default_config_file, &config_);
    load_default_config_ = true;
  }
  config_.MergeFrom(config);
}

} // namespace planning
} // namespace deepway

