/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/control.h"

#include "chassis_msgs/msg/brake_info.hpp"
#include "chassis_msgs/msg/gear_box_info.hpp"
#include "chassis_msgs/msg/steer_info.hpp"
#include "chassis_msgs/msg/throttle_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "chassis_msgs/msg/vehicle_speed_info.hpp"
#include "chassis_msgs/msg/wheel_speed_info.hpp"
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
  // ADEBUG << "[Control] before TaskFactory::Init.";
  // TaskFactory init
  TaskFactory::Init(control_conf_, injector_);
  // ADEBUG << "[Control] before scenario_manager_.Init.";

  // scenario manager init
  if (!scenario_manager_.Init(control_conf_, injector_)) {
    AERROR << "[Control] ScenarioManager::Init Failed. ";
    return false;
  }
  // ADEBUG << "[Control] before pre_processor_.Init.";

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

bool Control::Proc(LocalView &local_view, ControlCommand *const cmd) {
  if (!FLAGS_real_vehicle_control_interface_test) {
    // pre processor execute
    pre_processor_.Proc(&local_view, cmd);

    if (!injector_->estop()) {
      auto status = VehicleMotionControl(local_view, cmd);
      if (!status) {
        AERROR << "[Control] VehicleMotionControl Failed !";
        injector_->set_estop(true);
        injector_->set_estop_reason("Tasks Calculated Failed!");
      }
    }
  } else {
    ADEBUG << "[Control] Control Real Vehicle Test !";
    // check update truck state
    if (!local_view.chassis_info->has_vehicle_speed_info()) {
      AERROR << "Invalid chassis input. chassis vehicle_speed_info is empty.";
    } else {
      const auto &vehicle_speed_info =
          local_view.chassis_info->vehicle_speed_info();
      if (!local_view.chassis_info->vehicle_speed_info().has_speed()) {
        AERROR << "Invalid vehicle_speed_info input. vehicle_speed_info "
                  "speed_ms is empty.";
      }

      if (!local_view.chassis_info->vehicle_speed_info().has_acceleration()) {
        AERROR << "Invalid vehicle_speed_info input. vehicle_speed_info "
                  "acceleration is empty.";
      }
    }

    if (!(local_view.chassis_info->has_gear_info() &&
          local_view.chassis_info->gear_info().has_gearbox_actual())) {
      AERROR << "chassis gear_position is empty. ";
    }

    if (!(local_view.chassis_info->has_steer_info() &&
          local_view.chassis_info->steer_info().has_steer_angle_actual())) {
      AERROR << "chassis steer position is empty. ";
    }

    if (!(local_view.chassis_info->has_vehicle_body_info() &&
          local_view.chassis_info->vehicle_body_info()
              .has_is_trailer_jointed())) {
      AERROR << "Invalid chassis input. chassis trailer_jointed is empty.";
    }

    if (!(local_view.chassis_info->has_vehicle_body_info() &&
          local_view.chassis_info->vehicle_body_info().has_vehicle_mass())) {
      AERROR << "Invalid chassis input. chassis mass is empty.";
    }
  }

  // post process execution
  post_processor_.Proc(cmd);

  return true;
}

bool Control::VehicleMotionControl(const LocalView &local_view,
                                   ControlCommand *const cmd) {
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