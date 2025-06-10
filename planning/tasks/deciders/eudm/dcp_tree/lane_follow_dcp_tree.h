/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_DCP_TREE_LANE_FOLLOW_DCP_TREE_H_
#define PLANNING_TASKS_DECIDERS_EUDM_DCP_TREE_LANE_FOLLOW_DCP_TREE_H_

#include "tasks/deciders/eudm/dcp_tree/dcp_tree.h"

namespace deepway {
namespace planning {

class LaneFollowDcpTree : public DcpTree {
 public:
  LaneFollowDcpTree(
      const DCPTreeConfig& config,
      const std::shared_ptr<PlanningInternal>& internal); 
  
  bool CalculateOngoingAction(Frame* const frame) override;

  void UpdateOngoingAction(Frame* const frame) override;

  void CalculateMainIntention(Frame* const frame) override;

  bool Generate(Frame* const frame) override;

  bool Prune(Frame* const frame) override;

  DcpAction ConstructDcpAction(
      const EudmLonAction& lon_action,
      const EudmLatAction& lat_action, 
      const double duration);

  ActionSequence ConstructActionSequence(
      const std::string& target_lane_id,
      const EudmLonAction& lon_action,
      const EudmLatAction& lat_action,
      const std::vector<DcpAction>& dcp_actions);

 private:
  void CheckAloowLaneChange(
      Frame* const frame,
      bool* const allow_left,
      bool* const allow_right);

};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_DCP_TREE_LANE_FOLLOW_DCP_TREE_H_