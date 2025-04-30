/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/task_factory.h"

#include "tasks/mass_identification.h"
#include "tasks/mpc_optimizer.h"
#include "tasks/mpc_sl_optimizer.h"
#include "tasks/lat_controller.h"
#include "tasks/lon_controller.h"
#include "tasks/steer_angle_optimizer.h"
#include "tasks/wheel_torque_optimizer.h"

namespace deepway {
namespace control {

std::unordered_map<pnc::TaskType, pnc::TaskConfig, std::hash<int>>
    TaskFactory::default_task_config_map_;
std::unordered_map<pnc::TaskType, std::shared_ptr<Task>> TaskFactory::task_map_;

void TaskFactory::RegisterTasks(
    const std::shared_ptr<DependencyInjector>& injector) {
  task_map_[pnc::TaskType::MPC_OPTIMIZER] = std::make_shared<MpcOptimizer>(
      default_task_config_map_[pnc::TaskType::MPC_OPTIMIZER], injector);

  task_map_[pnc::TaskType::MASS_IDENTIFICATION] =
      std::make_shared<MassIdentification>(
          default_task_config_map_[pnc::TaskType::MASS_IDENTIFICATION],
          injector);

  task_map_[pnc::TaskType::WHEEL_TORQUE_OPTIMIZER] =
      std::make_shared<WheelTorqueOptimizer>(
          default_task_config_map_[pnc::TaskType::WHEEL_TORQUE_OPTIMIZER],
          injector);

  task_map_[pnc::TaskType::STEER_ANGLE_OPTIMIZER] =
      std::make_shared<SteerAngleOptimizer>(
          default_task_config_map_[pnc::TaskType::STEER_ANGLE_OPTIMIZER],
          injector);

  task_map_[pnc::TaskType::MPC_SL_OPTIMIZER] = std::make_shared<MpcSlOptimizer>(
      default_task_config_map_[pnc::TaskType::MPC_SL_OPTIMIZER], injector);

  task_map_[pnc::TaskType::LAT_CONTROLLER] = std::make_shared<LatController>(
    default_task_config_map_[pnc::TaskType::LAT_CONTROLLER], injector);

  task_map_[pnc::TaskType::LON_CONTROLLER] = std::make_shared<LonController>(
      default_task_config_map_[pnc::TaskType::LON_CONTROLLER], injector);

  // other task...
}

bool TaskFactory::Init(const ControlConfig& config,
                       const std::shared_ptr<DependencyInjector>& injector) {
  for (const auto& default_task_config : config.default_task_config()) {
    default_task_config_map_[default_task_config.task_type()] =
        default_task_config;
  }
  RegisterTasks(injector);
  ADEBUG << "TaskFactory::Init Success";
  return true;
}

std::shared_ptr<Task> TaskFactory::CreateTask(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector) {
  auto task_iter = task_map_.find(config.task_type());
  if (task_iter == task_map_.end()) {
    AERROR << "TASK has not been Registered!";
    return nullptr;
  }
  auto default_task_config_iter =
      default_task_config_map_.find(config.task_type());
  if (default_task_config_iter == default_task_config_map_.end()) {
    return nullptr;
  }
  pnc::TaskConfig task_config = default_task_config_iter->second;
  task_config.MergeFrom(config);
  auto task_ptr = task_iter->second;
  task_ptr->Reset();

  if (!task_ptr->Init(task_config)) {
    AERROR << "task_ptr->Init(task_config) Failed !";
    return nullptr;
  }

  if (injector != nullptr) {
    //------------------
  }
  ADEBUG << "CreateTask success !";
  return task_ptr;
}

}  // namespace control
}  // namespace deepway
