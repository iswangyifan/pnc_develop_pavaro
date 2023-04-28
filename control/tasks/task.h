/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_TASK_H_
#define CONTROL_TASKS_TASK_H_

#include <memory>
#include <string>

#include "control.pb.h"
#include "control/common/dependency_injector.h"
#include "control/common/local_view.h"
#include "task_config.pb.h"

namespace deepway {
namespace control {

class Task {
 public:
  Task(const pnc::TaskConfig& config);
  Task(const pnc::TaskConfig& config,
       const std::shared_ptr<DependencyInjector>& injector);
  virtual ~Task() = default;
  virtual bool Init(const pnc::TaskConfig& config) = 0;
  virtual void Reset() = 0;
  virtual bool Execute(const LocalView& local_view, ControlCommand* cmd);

  const pnc::TaskConfig& Config() const { return config_; }
  const std::string& Name() const { return name_; };
  // const pnc::TaskType NextTask() const {
  //  return next_task_;}

 protected:
  LocalView local_view_;
  pnc::TaskConfig config_;
  std::string name_;
  std::shared_ptr<DependencyInjector> injector_;
  // pnc::TaskType next_task_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_TASK_H_