/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_KEY_SCENARIOS_H_
#define PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_KEY_SCENARIOS_H_

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class KeyScenarios {
 public:
  KeyScenarios(
      const KeyScenariosConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  virtual ~KeyScenarios() = default;

  virtual bool Generate(Frame* const frame) = 0;

  void SetEudmKeyScenarios(Frame* const frame);

 protected:
  KeyScenariosConfig config_;
  std::shared_ptr<PlanningInternal> internal_;
  std::vector<EudmScenario> key_scenarios_;
};

} // namespace planning
} // namespace deepway

# endif // PLANNING_TASKS_DECIDERS_EUDM_KEY_SCENARIOS_KEY_SCENARIOS_H_