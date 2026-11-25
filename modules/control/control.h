/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_CONTROL_H_
#define CONTROL_CONTROL_H_

#include <fstream>
#include <memory>
#include <string>

#include "common/dependency_injector.h"
#include "common/local_view.h"
#include "control.pb.h"
#include "control_config.pb.h"
#include "diagnosis/control_diagnosis.h"
#include "processors/post_processor.h"
#include "processors/pre_processor.h"
#include "scenarios/scenario.h"
#include "scenarios/scenario_manager.h"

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
  ControlDiagnosis diagnosis_;
  ScenarioManager scenario_manager_;
  Scenario* scenario_ = nullptr;
  std::ofstream control_final_log_file_;
  // bool enable_csv_ = false;
  unsigned long long control_final_log_frame_id_ = 0ULL;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_CONTROL_H_
