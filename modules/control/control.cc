/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control.h"

#include <cmath>
#include <iomanip>
#include <sstream>

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "common/file/file.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/control_gflags.h"
#include "guard_alarm_reporter/alarm_reporter.h"
#include "tasks/task_factory.h"

namespace deepway {
namespace control {

namespace {

constexpr char kAlarmModule[] = "control";
constexpr char kLateralErrorAlarmName[] = "/PNC/CONTROL_LATERAL_ERROR_EXCEED";
constexpr char kLongitudinalErrorAlarmName[] = "/PNC/CONTROL_LONGITUDINAL_ERROR_EXCEED";
constexpr char kLongitudinalAccResponseErrorAlarmName[] =
    "/PNC/CONTROL_LONGITUDINAL_ACCELERATION_RESPONSE_ERROR_EXCEED";
constexpr double kLateralErrorReportThresholdM = 0.5;
constexpr double kLongitudinalErrorReportThresholdM = 6.0;
constexpr double kLongitudinalAccResponseErrorReportThresholdMps2 = 1.0;
constexpr double kDecelerationRequestEnableThresholdMps2 = -0.1;
constexpr double kLongitudinalAccResponseErrorHoldMs = 500.0;
constexpr double kLongitudinalAccResponseErrorMinSpeedKph = 5.0;

std::string BuildTrackingErrorMessage(const std::string& axis,
                                      const double error_m,
                                      const double threshold_m) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << axis << " tracking error too large: " << error_m
      << " m, threshold: " << threshold_m << " m";
  return oss.str();
}

std::string BuildTrackingRestoreMessage(const std::string& axis,
                                        const double error_m,
                                        const double threshold_m) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << axis << " tracking error restored: " << error_m
      << " m, threshold: " << threshold_m << " m";
  return oss.str();
}

std::string BuildLongitudinalAccResponseErrorMessage(
    const double request_deceleration_mps2,
    const double actual_deceleration_mps2,
    const double error_mps2,
    const double threshold_mps2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Longitudinal acceleration response error too large: request deceleration="
      << request_deceleration_mps2 << " m/s2, actual deceleration="
      << actual_deceleration_mps2 << " m/s2, abs error=" << error_mps2
      << " m/s2, threshold=" << threshold_mps2 << " m/s2";
  return oss.str();
}

std::string BuildLongitudinalAccResponseRestoreMessage(
    const double request_deceleration_mps2,
    const double actual_deceleration_mps2,
    const double error_mps2,
    const double threshold_mps2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Longitudinal acceleration response error restored: request deceleration="
      << request_deceleration_mps2 << " m/s2, actual deceleration="
      << actual_deceleration_mps2 << " m/s2, abs error=" << error_mps2
      << " m/s2, threshold=" << threshold_mps2 << " m/s2";
  return oss.str();
}

void ReportAlarmOnStateChange(const bool has_error,
                              const std::string& error_name,
                              const std::string& error_message,
                              const std::string& restore_message,
                              bool* const alarm_active) {
  if (alarm_active == nullptr) {
    return;
  }
  auto& reporter = dpw::guard::reporter::AlarmReporter::get_instance();
  if (has_error && !(*alarm_active)) {
    reporter.report(kAlarmModule, error_name, error_message, false);
    *alarm_active = true;
    AINFO << kAlarmModule <<  error_name << error_message << "false";
  } else if (!has_error && *alarm_active) {
    reporter.report(kAlarmModule, error_name, restore_message, true);
    *alarm_active = false;
    AINFO << kAlarmModule <<  error_name << restore_message << "true";
  }
}

}  // namespace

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
  lateral_error_report_threshold_m_ = kLateralErrorReportThresholdM;
  longitudinal_error_report_threshold_m_ = kLongitudinalErrorReportThresholdM;
  longitudinal_acc_response_error_report_threshold_mps2_ =
      kLongitudinalAccResponseErrorReportThresholdMps2;
  deceleration_request_enable_threshold_mps2_ =
      kDecelerationRequestEnableThresholdMps2;
  longitudinal_acc_response_error_hold_ms_ =
      kLongitudinalAccResponseErrorHoldMs;
  longitudinal_acc_response_error_min_speed_mps_ =
      kLongitudinalAccResponseErrorMinSpeedKph / 3.6;
  if (control_conf_.has_alarm_report_config()) {
    const auto& alarm_report_config = control_conf_.alarm_report_config();
    lateral_error_report_threshold_m_ =
        alarm_report_config.lateral_error_report_threshold_m();
    longitudinal_error_report_threshold_m_ =
        alarm_report_config.longitudinal_error_report_threshold_m();
    longitudinal_acc_response_error_report_threshold_mps2_ =
        alarm_report_config.longitudinal_acc_response_error_report_threshold_mps2();
    deceleration_request_enable_threshold_mps2_ =
        alarm_report_config.deceleration_request_enable_threshold_mps2();
    longitudinal_acc_response_error_hold_ms_ =
        alarm_report_config.longitudinal_acc_response_error_hold_ms();
    longitudinal_acc_response_error_min_speed_mps_ =
        alarm_report_config.longitudinal_acc_response_error_min_speed_kph() /
        3.6;
  }
  AINFO << "Control alarm thresholds, lateral_error_report_threshold_m: "
        << lateral_error_report_threshold_m_
        << ", longitudinal_error_report_threshold_m: "
        << longitudinal_error_report_threshold_m_
        << ", longitudinal_acc_response_error_report_threshold_mps2: "
        << longitudinal_acc_response_error_report_threshold_mps2_
        << ", deceleration_request_enable_threshold_mps2: "
        << deceleration_request_enable_threshold_mps2_
        << ", longitudinal_acc_response_error_hold_ms: "
        << longitudinal_acc_response_error_hold_ms_
        << ", longitudinal_acc_response_error_min_speed_kph: "
        << longitudinal_acc_response_error_min_speed_mps_ * 3.6;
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

  ADEBUG << "Control::Init success. ";
  return true;
}

bool Control::Proc(LocalView &local_view, ControlCommand *const cmd) {
  pre_processor_.Proc(&local_view, cmd);
  bool control_success = false;

  if (!injector_->estop()) {
    if (local_view.trajectory->is_replan() &&
        local_view.trajectory->replan_reason() != "lane_break") {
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
  }

  post_processor_.Proc(local_view, cmd);
  if (control_success) {
    ReportTrackingErrorAlarms(local_view, *cmd);
  }

  return true;
}

void Control::ReportTrackingErrorAlarms(const LocalView& local_view,
                                        const ControlCommand& cmd) {
  if (local_view.hnp_status == nullptr ||
      local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    lateral_error_alarm_active_ = false;
    longitudinal_error_alarm_active_ = false;
    longitudinal_acc_response_error_alarm_active_ = false;
    longitudinal_acc_response_error_start_ms_ = 0.0;
    return;
  }

  if (!cmd.has_debug() || !cmd.debug().has_mpc_sl_debug()) {
    return;
  }
  const auto& debug = cmd.debug().mpc_sl_debug();

  if (lateral_error_report_threshold_m_ > 0.0 && debug.has_mpc_l_error()) {
    const double lateral_error = std::fabs(debug.mpc_l_error());
    const bool has_lateral_error =
        lateral_error > lateral_error_report_threshold_m_;
    ReportAlarmOnStateChange(
        has_lateral_error, kLateralErrorAlarmName,
        BuildTrackingErrorMessage("Lateral", lateral_error,
                                  lateral_error_report_threshold_m_),
        BuildTrackingRestoreMessage("Lateral", lateral_error,
                                    lateral_error_report_threshold_m_),
        &lateral_error_alarm_active_);
  }

  if (longitudinal_error_report_threshold_m_ > 0.0 && debug.has_mpc_s_error()) {
    const double longitudinal_error = std::fabs(debug.mpc_s_error());
    const bool has_longitudinal_error =
        longitudinal_error > longitudinal_error_report_threshold_m_;
    ReportAlarmOnStateChange(
        has_longitudinal_error, kLongitudinalErrorAlarmName,
        BuildTrackingErrorMessage("Longitudinal", longitudinal_error,
                                  longitudinal_error_report_threshold_m_),
        BuildTrackingRestoreMessage("Longitudinal", longitudinal_error,
                                    longitudinal_error_report_threshold_m_),
        &longitudinal_error_alarm_active_);
  }

  if (local_view.chassis_info == nullptr || !local_view.chassis_info->has_brake_info() ||
      !cmd.has_decelerate()) {
    longitudinal_acc_response_error_start_ms_ = 0.0;
    longitudinal_acc_response_error_alarm_active_ = false;
    return;
  }

  const double request_deceleration = cmd.decelerate();
  const double actual_deceleration =
      local_view.chassis_info->brake_info().deceleration_actual();
  const double longitudinal_acc_response_error =
      std::fabs(request_deceleration - actual_deceleration);
  const double vehicle_speed = pnc::TruckStateProvider::speed();
  const bool enable_acc_response_check =
      vehicle_speed > longitudinal_acc_response_error_min_speed_mps_ &&
      request_deceleration < deceleration_request_enable_threshold_mps2_;
  const bool has_longitudinal_acc_response_error =
      enable_acc_response_check &&
      longitudinal_acc_response_error >
          longitudinal_acc_response_error_report_threshold_mps2_;

  if (has_longitudinal_acc_response_error) {
    if (longitudinal_acc_response_error_start_ms_ <= 0.0) {
      longitudinal_acc_response_error_start_ms_ =
          pnc::Time::NowInMilliSeconds();
    }
  } else {
    longitudinal_acc_response_error_start_ms_ = 0.0;
  }

  const bool report_longitudinal_acc_response_error =
      has_longitudinal_acc_response_error &&
      (pnc::Time::NowInMilliSeconds() -
       longitudinal_acc_response_error_start_ms_) >=
          longitudinal_acc_response_error_hold_ms_;
  ReportAlarmOnStateChange(
      report_longitudinal_acc_response_error,
      kLongitudinalAccResponseErrorAlarmName,
      BuildLongitudinalAccResponseErrorMessage(
          request_deceleration, actual_deceleration,
          longitudinal_acc_response_error,
          longitudinal_acc_response_error_report_threshold_mps2_),
      BuildLongitudinalAccResponseRestoreMessage(
          request_deceleration, actual_deceleration,
          longitudinal_acc_response_error,
          longitudinal_acc_response_error_report_threshold_mps2_),
      &longitudinal_acc_response_error_alarm_active_);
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