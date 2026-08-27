/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_DCP_TREE_DCP_TREE_H_
#define PLANNING_TASKS_DECIDERS_EUDM_DCP_TREE_DCP_TREE_H_

#include <vector>

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class DcpTree {

 public:
  DcpTree(
      const DCPTreeConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  virtual ~DcpTree() = default;

  std::vector<ActionSequence> action_sequences() const;

  virtual bool CalculateOngoingAction(Frame* const frame) = 0;

  virtual void UpdateOngoingAction(Frame* const frame) = 0;

  virtual bool Generate(Frame* const frame) = 0;

  virtual bool Prune(Frame* const frame) = 0;

  virtual void CalculateMainIntention(Frame* const frame) = 0;
   
  void SetActionSequences(Frame* const frame);

 protected:
  DCPTreeConfig config_;
  std::shared_ptr<PlanningInternal> internal_;
  std::vector<EudmLonAction> lon_actions_;
  std::vector<EudmLatAction> lat_actions_;
  DcpAction ongoing_action_;
  DcpAction last_action_;
  std::vector<ActionSequence> action_sequences_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_DCP_TREE_DCP_TREE_H_