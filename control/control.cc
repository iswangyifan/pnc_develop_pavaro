/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/control.h"

#include "common/file/file.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/common/control_gflags.h"
#include "control/tasks/task_factory.h"

namespace deepway {
namespace control {

bool Control::Init(const std::string& proto_config_file_path) {
  injector_ = std::make_shared<DependencyInjector>();

  // load control config and gflags
  pnc::File::GetProtoConfig(proto_config_file_path, &control_conf_);

  if (control_conf_.has_truck_state_config()) {
    pnc::TruckStateProvider::Init(control_conf_.truck_state_config());
  } else {
    AERROR << "Loss Truck State Config.";
    return false;
  }

  // TaskFactory init
  TaskFactory::Init(control_conf_, injector_);

  // scenario manager init
  if (!scenario_manager_.Init(control_conf_, injector_)) {
    AERROR << "ScenarioManager::Init Failed. ";
    return false;
  }

  // pre and post processor init
  if (!pre_processor_.Init(control_conf_.pre_processor_config(), injector_)) {
    AERROR << "PreProcessor::Init Failed. ";
    return false;
  }

  if (!post_processor_.Init(control_conf_.post_processor_config(), injector_)) {
    AERROR << "PostProcessor::Init Failed. ";
    return false;
  }

  AINFO << "Control::Init success. ";
  return true;
}

bool Control::Proc(LocalView& local_view, ControlCommand* cmd) {
  local_view_ = local_view;
  // const double start_timestamp = Time::NowInSecondes();

  // pre processor execute
  pre_processor_.Proc(&local_view_);

  ControlCommand control_command;
  // AINFO << "Control::Proc before task execution. ";

  // task execution.
  if (!injector_->estop()) {
    auto status = VehicleMotionControl(local_view_, &control_command);
    if (!status) {
      AERROR << "VehicleMotionControl Failed !";
      return false;
    }
  }
  // AINFO << "Control::Proc after task execution. ";

  // post process execution, a, steer angle to controlcommand
  post_processor_.Proc(&control_command);

  cmd = &control_command;

  AINFO << "Control::Proc success. ";
  return true;
}

bool Control::VehicleMotionControl(const LocalView& local_view,
                                   ControlCommand* cmd) {  // add const?
  scenario_manager_.Update(local_view);
  scenario_ = scenario_manager_.scenario_ptr();
  auto result = scenario_->Process(local_view, cmd);

  if (!result) {
    AERROR << "scenario_->Process Failed !";
    return false;
  }

  // update secnario manager
  // scenario_manager_.Update(local_view);

  return true;
}

}  // namespace control
}  // namespace deepway