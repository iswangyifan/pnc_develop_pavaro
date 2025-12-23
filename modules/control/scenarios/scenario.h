/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_SCENARIOS_SCENARIO_H_
#define CONTROL_SCENARIOS_SCENARIO_H_

#include <memory>
#include <string>
#include <unordered_map>

#include "scenario_config.pb.h"
#include "task_config.pb.h"
#include "tasks/task.h"
#include "tasks/task_factory.h"


namespace deepway {
namespace control {

class Scenario {
 public:
  Scenario() = delete;
  Scenario(const pnc::ScenarioConfig& config,
           const std::shared_ptr<DependencyInjector>& injector);
  virtual ~Scenario() = default;

  static bool LoadConfig(const std::string& config_file,
                         pnc::ScenarioConfig* config);

  pnc::ScenarioType scenario_type() const { return config_.scenario_type(); }

  // virtual bool IsTransferable(const Scenario& other_scenario,
  //                             const LocalView& local_view) {
  //   return true;
  // }

  virtual bool Process(const LocalView& local_view, ControlCommand* cmd) = 0;

  virtual bool Init();

  const std::string& name() const { return name_; }

  virtual bool Reset();

 protected:
  std::string name_;
  pnc::ScenarioConfig config_;
  std::shared_ptr<Task> current_task_;
  std::shared_ptr<DependencyInjector> injector_;
  std::unordered_map<pnc::TaskType, std::shared_ptr<Task>> tasks_;
  std::vector<Task*> task_list_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_SCENARIOS_SCENARIO_H_