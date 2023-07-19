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

bool Control::Init(const std::string proto_config_file_path) {
  injector_ = std::make_shared<DependencyInjector>();

  // load control config and gflags
  pnc::File::GetProtoConfig(proto_config_file_path, &control_conf_);

  if (control_conf_.has_truck_state_config()) {
    pnc::TruckStateProvider::Init(control_conf_.truck_state_config());
  } else {
    AERROR << "[Control] Loss Truck State Config.";
    return false;
  }
  ADEBUG << "[Control] before TaskFactory::Init.";
  // TaskFactory init
  TaskFactory::Init(control_conf_, injector_);
  ADEBUG << "[Control] before scenario_manager_.Init.";

  // scenario manager init
  if (!scenario_manager_.Init(control_conf_, injector_)) {
    AERROR << "[Control] ScenarioManager::Init Failed. ";
    return false;
  }
  ADEBUG << "[Control] before pre_processor_.Init.";

  // pre and post processor init
  if (!pre_processor_.Init(control_conf_.pre_processor_config(), injector_)) {
    AERROR << "[Control] PreProcessor::Init Failed. ";
    return false;
  }

  if (!post_processor_.Init(control_conf_.post_processor_config(), injector_)) {
    AERROR << "[Control] PostProcessor::Init Failed. ";
    return false;
  }

  ADEBUG << "[Control] Control::Init success. ";
  return true;
}

bool Control::Proc(LocalView& local_view, ControlCommand* const cmd) {
  // pre processor execute
  pre_processor_.Proc(&local_view);

  // ADEBUG << "[Control] cmd->ShortDebugString:";
  // ADEBUG << cmd->ShortDebugString();
  // ADEBUG << cmd->mutable_debug()->ShortDebugString();
  // ADEBUG << cmd->mutable_debug()->mutable_mpc_debug()->ShortDebugString();

  // ADEBUG << "[Control] Control::Proc before task execution. ";
  if (!injector_->estop()) {
    auto status = VehicleMotionControl(local_view, cmd);
    if (!status) {
      AERROR << "[Control] VehicleMotionControl Failed !";
      injector_->set_estop(true);
      injector_->set_estop_reason("Tasks Calculated Failed!");
    }
  }
  // ADEBUG << "[Control] Control::Proc after task execution. ";

  // post process execution
  post_processor_.Proc(cmd);

  // ADEBUG << "[Control] Control::Proc success. ";
  return true;
}

bool Control::VehicleMotionControl(const LocalView& local_view,
                                   ControlCommand* const cmd) {
  scenario_manager_.Update(local_view);
  scenario_ = scenario_manager_.scenario();
  ADEBUG << "[Control] current scenario name:" << scenario_->name();
  auto result = scenario_->Process(local_view, cmd);

  if (!result) {
    AERROR << "[Control] scenario_->Process Failed !";
    return false;
  }

  // update scenario manager
  // scenario_manager_.Update(local_view);

  return true;
}

}  // namespace control
}  // namespace deepway