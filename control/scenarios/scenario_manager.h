/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_SCENARIOS_SCENARIO_MANAGER_H_
#define CONTROL_SCENARIOS_SCENARIO_MANAGER_H_

#include <memory>
#include <unordered_map>

#include "control/common/dependency_injector.h"
#include "control/scenarios/scenario.h"
#include "control_config.pb.h"
#include "scenario_config.pb.h"


namespace deepway {
namespace control {

class ScenarioManager final {
 public:
  ScenarioManager() = default;
  ~ScenarioManager() = default;

  bool Init(const ControlConfig& control_config,
            const std::shared_ptr<DependencyInjector>& injector);
  void Update(const LocalView& local_view);

  Scenario* scenario_ptr() { return current_scenario_.get(); }  // add  const

 private:
  bool RegisterScenarios();
  std::unique_ptr<Scenario> CreateScenario(
      const pnc::ScenarioType& scenario_type);
  void ScenarioDispatch(const LocalView& local_view);
  pnc::ScenarioType SelectAlignScenario(const LocalView& local_view);

 private:
  std::shared_ptr<DependencyInjector> injector_;
  ControlConfig control_config_;
  pnc::ScenarioType default_scenario_type_;
  std::unique_ptr<Scenario> current_scenario_;

  // store configs of different control scenario type
  std::unordered_map<pnc::ScenarioType, pnc::ScenarioConfig, std::hash<int> >
      config_map_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_SCENARIOS_SCENARIO_MANAGER_H_