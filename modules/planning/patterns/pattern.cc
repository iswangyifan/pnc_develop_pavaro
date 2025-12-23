/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "patterns/pattern.h"

#include "common/file/file.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

Pattern::Pattern(const PatternConfig& config,
                 std::shared_ptr<PlanningInternal>& internal)
    : config_(config)
    , internal_(internal) {
  name_ = PatternType_Name(config.pattern_type());
}

bool Pattern::Init(
    std::shared_ptr<PlanningInternal>& internal) {
  ScenarioManager::Init(internal);
  pattern_status_ = Status::UNKNOWN;
  return true;
}

Pattern::Status Pattern::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  (void)adc_trajectory;
  ScenarioManager::Update(*frame);
  return Pattern::Status::FINISHED;
}

bool Pattern::LoadConfig(
    const std::string& config_file, PatternConfig* config) {
  if (pnc::File::GetProtoConfig<PatternConfig>(config_file, config)) {
    AINFO << config_file;
    AINFO << config->DebugString();
    return true;
  } else {
    AERROR << config_file << " LOAD FAILED!";
    return false;
  }
}

Pattern::Status Pattern::StatusTrans(const Scenario::Status& status) {
  if (status == Scenario::Status::FINISHED) {
    return Pattern::Status::FINISHED;
  } else if (status == Scenario::Status::PROCESSING) {
    return Pattern::Status::PROCESSING;
  } else {
    return Pattern::Status::UNKNOWN;
  }
}

} // namespace planning
} // namespace deepway