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
    AERROR << "[control] Loss Truck State Config.";
    return false;
  }
  AINFO << "[control] before TaskFactory::Init.";
  // TaskFactory init
  TaskFactory::Init(control_conf_, injector_);
  AINFO << "[control] before scenario_manager_.Init.";

  // scenario manager init
  if (!scenario_manager_.Init(control_conf_, injector_)) {
    AERROR << "[control] ScenarioManager::Init Failed. ";
    return false;
  }
  AINFO << "[control] before pre_processor_.Init.";

  // pre and post processor init
  if (!pre_processor_.Init(control_conf_.pre_processor_config(), injector_)) {
    AERROR << "[control] PreProcessor::Init Failed. ";
    return false;
  }

  if (!post_processor_.Init(control_conf_.post_processor_config(), injector_)) {
    AERROR << "[control] PostProcessor::Init Failed. ";
    return false;
  }

  AINFO << "[control] Control::Init success. ";
  return true;
}

bool Control::Proc(LocalView& local_view, ControlCommand* cmd) {
  local_view_ = local_view;
  // const double start_timestamp = Time::NowInSeconds();

  // init estop and estop reason
  injector_->set_estop(false);
  injector_->estop_reason().clear();

  // pre processor execute
  pre_processor_.Proc(&local_view_);

  ControlCommand control_command;
  // AINFO << "Control::Proc before task execution. ";

  // task execution.
  if (!injector_->estop()) {
    auto status = VehicleMotionControl(local_view_, &control_command);
    if (!status) {
      AERROR << "[control] VehicleMotionControl Failed !";
      return false;
    }
  }
  // AINFO << "Control::Proc after task execution. ";

  // post process execution, a, steer angle to control command
  post_processor_.Proc(&control_command);

  cmd = &control_command;

  AINFO << "[control] Control::Proc success. ";
  return true;
}

bool Control::VehicleMotionControl(const LocalView& local_view,
                                   ControlCommand* cmd) {  // add const?
  scenario_manager_.Update(local_view);
  scenario_ = scenario_manager_.scenario();
  AINFO << "[control] current scenario name:" << scenario_->name();
  auto result = scenario_->Process(local_view, cmd);

  if (!result) {
    AERROR << "[control] scenario_->Process Failed !";
    return false;
  }

  // update secnario manager
  // scenario_manager_.Update(local_view);

  return true;
}

}  // namespace control
}  // namespace deepway