/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/eudm.h"

namespace deepway {
namespace planning {

EUDM::EUDM(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal) 
    : Task(config, internal) {
  task_config_ = config_.eudm_config();
}

void EUDM::Init(const pnc::TaskConfig& config) {
  config_ = config;
  task_config_ = config_.eudm_config();
}

void EUDM::Reset() {

}

bool EUDM::Process(Frame* const frame) {
  Task::Process(frame);
  ADEBUG << "EUDM::Process: " << task_config_.test();
  return true;
}

}  // namespace planning
}  // namespace deepway