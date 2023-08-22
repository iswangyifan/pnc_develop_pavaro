/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/scenarios/scenario.h"

#include <unordered_map>

#include "common/file/file.h"

namespace deepway {
namespace control {
Scenario::Scenario(const pnc::ScenarioConfig& config,
                   const std::shared_ptr<DependencyInjector>& injector)
    : config_(config), injector_(injector) {
  name_ = pnc::ScenarioType_Name(config.scenario_type());
  ADEBUG << "[Scenario]  scenario name: " << name_;
  // ADEBUG << config_.ShortDebugString();

  // create task
  std::unordered_map<pnc::TaskType, const pnc::TaskConfig*, std::hash<int> >
      task_config_map;
  ADEBUG << "[Scenario] size of stage_config: " << config_.stage_config().size();
  ADEBUG << "[Scenario] size of stage type: " << config_.stage_type().size();

  for (const auto& task_config : config_.stage_config()[0].task_config()) {
    task_config_map[task_config.task_type()] = &task_config;
  }
  for (int i = 0; i < config_.stage_config()[0].task_type_size(); ++i) {
    auto task_type = config_.stage_config()[0].task_type(i);
    if (task_config_map.find(task_type) == task_config_map.end()) {
      ADEBUG << "[Scenario]  Task: " << pnc::TaskType_Name(task_type)
            << " used but not configured";
    }

    auto iter = tasks_.find(task_type);
    if (iter == tasks_.end()) {
      auto ptr =
          TaskFactory::CreateTask(*task_config_map[task_type], injector_);
      ADEBUG << "[Scenario] " << pnc::TaskType_Name(task_type)
            << " has been created! ";
      current_task_ = ptr;
      task_list_.push_back(ptr.get());
      tasks_[task_type] = std::move(ptr);
    } else {
      task_list_.push_back(iter->second.get());
    }
  }

  ADEBUG << "[Scenario] task_list size: " << task_list_.size();
  for (auto task : task_list_) {
    ADEBUG << "[Scenario] task in task list: " << task->name();
  }
}

bool Scenario::LoadConfig(const std::string& config_file,
                          pnc::ScenarioConfig* config) {
  pnc::File::GetProtoConfig<pnc::ScenarioConfig>(config_file, config);
  // ADEBUG << config_file;
  // ADEBUG << config->ShortDebugString();
  return true;
}

bool Scenario::Init() {
  if (config_.stage_config()[0].task_type().empty()) {
    AERROR << "[Scenario] config task type IS empty. ";
    return false;
  }
  return true;
}

bool Scenario::Process(const LocalView& local_view, ControlCommand* cmd) {
  // if (current_task_ == nullptr) {
  //   AERROR << "Current stage is a null pointer.11";
  // return false;
  // }

  // for (auto* task : task_list_) {
  //   auto ret = task->Execute(local_view, cmd);
  //   if (!ret) {
  //     AERROR << "11 Failed to run task: " << task->Name();
  //     return false;
  //     break;
  //   }
  // }

  return true;
}

}  // namespace control
}  // namespace deepway