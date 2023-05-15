/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/





#include "planning/tasks/deciders/st_graph_decider/st_graph_decider.h"




namespace {

}
namespace deepway {
namespace planning {
  


StGraphDecider::StGraphDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void StGraphDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void StGraphDecider::Reset() {
  reference_line_info_ = nullptr;
  frame_ = nullptr;
  
}

bool StGraphDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {

  return true;
}



} // namespace planning
} // namespace deepway
