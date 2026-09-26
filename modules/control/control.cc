/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control.h"

#include <iomanip>

#include "common/file/file.h"
#include "common/truck_state/truck_state_provider.h"
#include "tasks/task_factory.h"

namespace deepway {
namespace control {

bool Control::Init(const std::string proto_config_file_path) {
  injector_ = std::make_shared<DependencyInjector>();

  // load control config and gflags
  pnc::File::GetProtoConfig(proto_config_file_path, &control_conf_);
  AINFO << control_conf_.DebugString();

  if (control_conf_.has_truck_state_config()) {
    pnc::TruckStateProvider::Init(control_conf_.truck_state_config());
  } else {
    AERROR << "Loss Truck State Config.";
    return false;
  }
  // ADEBUG << "[Control] before TaskFactory::Init.";
  // TaskFactory init
  TaskFactory::Init(control_conf_, injector_);

  AlarmReportConfig alarm_report_config;
  if (control_conf_.has_alarm_report_config()) {
    alarm_report_config = control_conf_.alarm_report_config();
  }
  if (!diagnosis_.Init(alarm_report_config, injector_)) {
    AERROR << "ControlDiagnosis::Init Failed.";
    return false;
  }
  // ADEBUG << "[Control] before scenario_manager_.Init.";

  // scenario manager init
  if (!scenario_manager_.Init(control_conf_, injector_)) {
    AERROR << "ScenarioManager::Init Failed. ";
    return false;
  }
  // ADEBUG << "[Control] before pre_processor_.Init.";

  // pre and post processor init
  if (!pre_processor_.Init(control_conf_.pre_processor_config(), injector_)) {
    AERROR << "PreProcessor::Init Failed. ";
    return false;
  }

  if (!post_processor_.Init(control_conf_.post_processor_config(), injector_)) {
    AERROR << "PostProcessor::Init Failed. ";
    return false;
  }

  if (enable_csv_) {
    control_final_log_file_.close();
    control_final_log_file_.open("/deepway/log/control_final_log.csv", std::ios::out);
    control_final_log_file_ << "frame_id,wall_time_s,steer_cmd_final_deg"
                            << std::endl;
    control_final_log_frame_id_ = 0ULL;
  }

  ADEBUG << "Control::Init success. ";
  return true;
}

bool Control::Proc(LocalView &local_view, ControlCommand *const cmd) {
  pre_processor_.Proc(&local_view, cmd);
  bool control_success = false;

  if (!injector_->estop()) {
    // 只横向重规划时纵向是连续的，不复位，否则加速度滤波每帧清零、减速度下发不出去。
    if (local_view.trajectory->is_replan() &&
        local_view.trajectory->replan_reason() != "lane_break" &&
        local_view.trajectory->replan_reason() !=
            "laterally_for_safety_emergency_steering") {
      AINFO << "Reset reason: trajectory is replan.";
      scenario_manager_.Update(local_view);
      scenario_ = scenario_manager_.scenario();
      auto result = scenario_->Reset();
    }

    auto status = VehicleMotionControl(local_view, cmd);
    if (!status) {
      AERROR << "VehicleMotionControl Failed !";
      injector_->set_estop(true);
      injector_->set_estop_reason("Tasks Calculated Failed!");
    } else {
      control_success = true;
    }
  } else {
    cmd->set_vehicle_mass(injector_->vehicle_mass());

    scenario_manager_.Update(local_view);
    scenario_ = scenario_manager_.scenario();
    // auto result = scenario_->Reset();
    cmd->mutable_vehicle_body_control()->set_epb_request(
      local_view.trajectory->vehicle_body_control().epb_request());
    cmd->mutable_vehicle_body_control()->set_temporary_stop_request(
      local_view.trajectory->vehicle_body_control().temporary_stop_request());
  }

  post_processor_.Proc(local_view, cmd);
  if (control_success) {
    diagnosis_.Proc(local_view, *cmd);
  }

  if (enable_csv_ && control_final_log_file_.is_open()) {
    control_final_log_file_ << control_final_log_frame_id_++ << ","
                            << std::fixed << std::setprecision(9)
                            << cmd->header().timestamp_sec()
                            << std::defaultfloat << ","
                            << cmd->steering() << std::endl;
    control_final_log_file_.flush();
  }

  return true;
}

bool Control::VehicleMotionControl(const LocalView &local_view,
                                   ControlCommand *const cmd) {
  scenario_manager_.Update(local_view);
  scenario_ = scenario_manager_.scenario();
  ADEBUG << "==================" << scenario_->name() << "==================";
  auto result = scenario_->Process(local_view, cmd);

  if (!result) {
    AERROR << "scenario_->Process Failed !";
    return false;
  }

  // update scenario manager
  // scenario_manager_.Update(local_view);

  return true;
}

}  // namespace control
}  // namespace deepway