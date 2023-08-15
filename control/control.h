/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_CONTROL_H_
#define CONTROL_CONTROL_H_

#include <memory>
#include <string>

#include "control.pb.h"
#include "control/common/dependency_injector.h"
#include "control/common/local_view.h"
#include "control/processors/post_processor.h"
#include "control/processors/pre_processor.h"
#include "control/scenarios/scenario.h"
#include "control/scenarios/scenario_manager.h"
#include "control_config.pb.h"

namespace deepway {
namespace control {

class Control {
 public:
  Control() = default;
  ~Control() = default;
  bool Init(const std::string proto_config_file_path);
  bool Proc(LocalView& local_view, ControlCommand* const cmd);
  std::shared_ptr<DependencyInjector> Injector() { return injector_; }

 private:
  bool VehicleMotionControl(const LocalView& local_view,
                            ControlCommand* const cmd);

 private:
  std::shared_ptr<DependencyInjector> injector_;
  ControlConfig control_conf_;
  PreProcessor pre_processor_;
  PostProcessor post_processor_;
  ScenarioManager scenario_manager_;
  Scenario* scenario_ = nullptr;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_CONTROL_H_