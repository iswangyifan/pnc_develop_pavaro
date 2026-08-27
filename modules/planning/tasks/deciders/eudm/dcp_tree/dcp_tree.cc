/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/dcp_tree/dcp_tree.h"

namespace deepway {
namespace planning{

DcpTree::DcpTree(
    const DCPTreeConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : config_(config)
    , internal_(internal) {}

std::vector<ActionSequence> 
DcpTree::action_sequences() const {
  return action_sequences_;
}

void DcpTree::SetActionSequences(Frame* const frame) {
  auto* eudm_data = frame->mutable_eudm_data();
  for (const auto& action_sequence : action_sequences_) {
    auto* policy_ptr = eudm_data->add_action_sequences();
    policy_ptr->set_target_lane_id(action_sequence.target_lane_id());
    policy_ptr->set_main_lon_action(action_sequence.main_lon_action());
    policy_ptr->set_main_lat_action(action_sequence.main_lat_action());
    for (const auto& action : action_sequence.dcp_actions()) {
      policy_ptr->add_dcp_actions()->CopyFrom(action);
    }
  }
}

} // namespace planning
} // namespace deepway