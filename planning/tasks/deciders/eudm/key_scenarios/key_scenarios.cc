/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/key_scenarios/key_scenarios.h"

namespace deepway {
namespace planning {

KeyScenarios::KeyScenarios(
    const KeyScenariosConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : config_(config)
    , internal_(internal) {}

void KeyScenarios::SetEudmKeyScenarios(Frame* const frame) {
  auto* eudm_data = frame->mutable_eudm_data();
  for (const auto& scenario : key_scenarios_) {
    eudm_data->add_key_scenarios()->CopyFrom(scenario);
  }
}

} // namespace planning
} // namespace deepway