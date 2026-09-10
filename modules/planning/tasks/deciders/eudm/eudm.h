/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_EUDM_H_
#define PLANNING_TASKS_DECIDERS_EUDM_EUDM_H_

#include "tasks/task.h"
#include "tasks/deciders/eudm/dcp_tree/dcp_tree.h"
#include "tasks/deciders/eudm/key_scenarios/key_scenarios.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"
#include "tasks/deciders/eudm/evaluation/evaluation.h"

namespace deepway {
namespace planning {

class EUDM : public Task {
 public:
  EUDM(
      const pnc::TaskConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  void Init(const pnc::TaskConfig& config) override;
  
  void Reset() override;

  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame) override;

 private:
  void test(Frame* const frame);


  

 private:
  EUDMConfig task_config_;

  std::unique_ptr<DcpTree> dcp_tree_;
  std::unique_ptr<KeyScenarios> key_scenarios_;
  std::unique_ptr<ForwardSimulation> forward_simulation_;
  std::unique_ptr<Evaluation> evaluation_;

};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_EUDM_H_