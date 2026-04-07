/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_CONTROL_H_
#define CONTROL_CONTROL_H_

#include <memory>
#include <string>

#include "control.pb.h"
#include "common/dependency_injector.h"
#include "common/local_view.h"
#include "processors/post_processor.h"
#include "processors/pre_processor.h"
#include "scenarios/scenario.h"
#include "scenarios/scenario_manager.h"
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
  void ReportTrackingErrorAlarms(const LocalView& local_view,
                                 const ControlCommand& cmd);
  bool VehicleMotionControl(const LocalView& local_view,
                            ControlCommand* const cmd);

 private:
  std::shared_ptr<DependencyInjector> injector_;
  ControlConfig control_conf_;
  PreProcessor pre_processor_;
  PostProcessor post_processor_;
  ScenarioManager scenario_manager_;
  Scenario* scenario_ = nullptr;
  double lateral_error_report_threshold_m_ = 0.0;
  double longitudinal_error_report_threshold_m_ = 0.0;
  double longitudinal_acc_response_error_report_threshold_mps2_ = 1.0;
  double deceleration_request_enable_threshold_mps2_ = -0.1;
  double longitudinal_acc_response_error_hold_ms_ = 500.0;
  double longitudinal_acc_response_error_min_speed_mps_ = 5.0 / 3.6;
  bool lateral_error_alarm_active_ = false;
  bool longitudinal_error_alarm_active_ = false;
  bool longitudinal_acc_response_error_alarm_active_ = false;
  double longitudinal_acc_response_error_start_ms_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_CONTROL_H_