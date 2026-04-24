/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control.h"

#include <cmath>
#include <iomanip>
#include <sstream>

// #include "chassis_msgs/msg/chassis_info.hpp"
// #include "chassis_msgs/msg/vehicle_body_info.hpp"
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
constexpr char kHeadingErrorAlarmName[] = "/PNC/CONTROL_HEADING_ERROR_EXCEED";
constexpr char kBrakeOutputExcessiveRiskAlarmName[] =
    "/PNC/CONTROL_BRAKE_OUTPUT_EXCESSIVE_RISK";
constexpr char kBrakeOutputInsufficientRiskAlarmName[] =
    "/PNC/CONTROL_BRAKE_OUTPUT_INSUFFICIENT_RISK";
constexpr char kEhpsSteeringOutputExcessiveRiskAlarmName[] =
    "/PNC/CONTROL_EHPS_STEERING_OUTPUT_EXCESSIVE_RISK";
constexpr char kEhpsSteeringOutputInsufficientRiskAlarmName[] =
    "/PNC/CONTROL_EHPS_STEERING_OUTPUT_INSUFFICIENT_RISK";
constexpr char kVdcuDriveOutputExcessiveRiskAlarmName[] =
    "/PNC/CONTROL_VDCU_DRIVE_OUTPUT_EXCESSIVE_RISK";
constexpr char kVdcuDriveOutputInsufficientRiskAlarmName[] =
    "/PNC/CONTROL_VDCU_DRIVE_OUTPUT_INSUFFICIENT_RISK";
constexpr double kLateralErrorReportThresholdM = 0.5;
constexpr double kLongitudinalErrorReportThresholdM = 6.0;
constexpr double kHeadingErrorReportThresholdDeg = 5.0;
constexpr double kLongitudinalAccResponseErrorReportThresholdMps2 = 2.0;
constexpr double kDecelerationRequestEnableThresholdMps2 = -0.1;
constexpr double kLongitudinalAccResponseErrorHoldMs = 200.0;
constexpr double kLongitudinalAccResponseErrorMinSpeedKph = 5.0;
constexpr double kEhpsSteeringResponseErrorThresholdDeg = 20.0;
constexpr double kEhpsSteeringResponseErrorHoldMs = 200.0;
constexpr double kVdcuTorqueResponseErrorThresholdNm = 2000.0;
constexpr double kVdcuTorqueResponseErrorHoldMs = 200.0;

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

std::string BuildHeadingErrorMessage(const double error_deg,
                                     const double threshold_deg) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Heading error too large: " << error_deg
      << " deg, threshold: " << threshold_deg << " deg";
  return oss.str();
}

std::string BuildHeadingRestoreMessage(const double error_deg,
                                       const double threshold_deg) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Heading error restored: " << error_deg
      << " deg, threshold: " << threshold_deg << " deg";
  return oss.str();
}

std::string BuildBrakeResponseRiskMessage(
    const std::string& risk_label,
    const double request_deceleration_mps2,
    const double actual_deceleration_mps2,
    const double error_mps2,
    const double threshold_mps2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Brake " << risk_label
      << ": request deceleration=" 
      << request_deceleration_mps2 << " m/s2, actual deceleration="
      << actual_deceleration_mps2
      << " m/s2, abs(actual)-abs(request)=" << error_mps2
      << " m/s2, threshold=" << threshold_mps2 << " m/s2";
  return oss.str();
}

std::string BuildBrakeResponseRiskRestoreMessage(
    const std::string& risk_label,
    const double request_deceleration_mps2,
    const double actual_deceleration_mps2,
    const double error_mps2,
    const double threshold_mps2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Brake " << risk_label
      << " restored: request deceleration="
      << request_deceleration_mps2 << " m/s2, actual deceleration="
      << actual_deceleration_mps2
      << " m/s2, abs(actual)-abs(request)=" << error_mps2
      << " m/s2, threshold=" << threshold_mps2 << " m/s2";
  return oss.str();
}

std::string BuildEhpsSteeringResponseRiskMessage(
    const std::string& risk_label,
    const double request_steering_deg,
    const double actual_steering_deg,
    const double response_error_deg,
    const double threshold_deg) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "EHPS steering " << risk_label
      << ": request steering=" << request_steering_deg
      << " deg, actual steering=" << actual_steering_deg
      << " deg, abs(request)-abs(actual)=" << response_error_deg
      << " deg, threshold=" << threshold_deg << " deg";
  return oss.str();
}

std::string BuildEhpsSteeringResponseRiskRestoreMessage(
    const std::string& risk_label,
    const double request_steering_deg,
    const double actual_steering_deg,
    const double response_error_deg,
    const double threshold_deg) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "EHPS steering " << risk_label
      << " restored: request steering=" << request_steering_deg
      << " deg, actual steering=" << actual_steering_deg
      << " deg, abs(request)-abs(actual)=" << response_error_deg
      << " deg, threshold=" << threshold_deg << " deg";
  return oss.str();
}

std::string BuildVdcuTorqueResponseRiskMessage(const std::string& risk_label,
                                               const double request_torque_nm,
                                               const double actual_torque_nm,
                                               const double response_error_nm,
                                               const double threshold_nm) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "VDCU drive " << risk_label << ": request torque="
      << request_torque_nm << " Nm, actual torque=" << actual_torque_nm
      << " Nm, abs(actual)-abs(request)=" << response_error_nm
      << " Nm, threshold=" << threshold_nm << " Nm";
  return oss.str();
}

std::string BuildVdcuTorqueResponseRiskRestoreMessage(
    const std::string& risk_label,
    const double request_torque_nm,
    const double actual_torque_nm,
    const double response_error_nm,
    const double threshold_nm) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "VDCU drive " << risk_label
      << " restored: request torque=" << request_torque_nm
      << " Nm, actual torque=" << actual_torque_nm
      << " Nm, abs(actual)-abs(request)=" << response_error_nm
      << " Nm, threshold=" << threshold_nm << " Nm";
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
  heading_error_report_threshold_deg_ = kHeadingErrorReportThresholdDeg;
  longitudinal_acc_response_error_report_threshold_mps2_ =
      kLongitudinalAccResponseErrorReportThresholdMps2;
  deceleration_request_enable_threshold_mps2_ =
      kDecelerationRequestEnableThresholdMps2;
  longitudinal_acc_response_error_hold_ms_ =
      kLongitudinalAccResponseErrorHoldMs;
  longitudinal_acc_response_error_min_speed_mps_ =
      kLongitudinalAccResponseErrorMinSpeedKph / 3.6;
  ehps_steering_response_error_threshold_deg_ =
      kEhpsSteeringResponseErrorThresholdDeg;
  ehps_steering_response_error_hold_ms_ = kEhpsSteeringResponseErrorHoldMs;
  vdcu_torque_response_error_threshold_nm_ =
      kVdcuTorqueResponseErrorThresholdNm;
  vdcu_torque_response_error_hold_ms_ = kVdcuTorqueResponseErrorHoldMs;
  if (control_conf_.has_alarm_report_config()) {
    const auto& alarm_report_config = control_conf_.alarm_report_config();
    lateral_error_report_threshold_m_ =
        alarm_report_config.lateral_error_report_threshold_m();
    longitudinal_error_report_threshold_m_ =
        alarm_report_config.longitudinal_error_report_threshold_m();
    heading_error_report_threshold_deg_ =
        alarm_report_config.heading_error_report_threshold_deg();
    longitudinal_acc_response_error_report_threshold_mps2_ =
        alarm_report_config.longitudinal_acc_response_error_report_threshold_mps2();
    deceleration_request_enable_threshold_mps2_ =
        alarm_report_config.deceleration_request_enable_threshold_mps2();
    longitudinal_acc_response_error_hold_ms_ =
        alarm_report_config.longitudinal_acc_response_error_hold_ms();
    longitudinal_acc_response_error_min_speed_mps_ =
        alarm_report_config.longitudinal_acc_response_error_min_speed_kph() /
        3.6;
    ehps_steering_response_error_threshold_deg_ =
        alarm_report_config.ehps_steering_response_error_threshold_deg();
    ehps_steering_response_error_hold_ms_ =
        alarm_report_config.ehps_steering_response_error_hold_ms();
    vdcu_torque_response_error_threshold_nm_ =
        alarm_report_config.vdcu_torque_response_error_threshold_nm();
    vdcu_torque_response_error_hold_ms_ =
        alarm_report_config.vdcu_torque_response_error_hold_ms();
  }
  AINFO << "Control alarm thresholds, lateral_error_report_threshold_m: "
        << lateral_error_report_threshold_m_
        << ", longitudinal_error_report_threshold_m: "
        << longitudinal_error_report_threshold_m_
        << ", heading_error_report_threshold_deg: "
        << heading_error_report_threshold_deg_
        << ", longitudinal_acc_response_error_report_threshold_mps2: "
        << longitudinal_acc_response_error_report_threshold_mps2_
        << ", deceleration_request_enable_threshold_mps2: "
        << deceleration_request_enable_threshold_mps2_
        << ", longitudinal_acc_response_error_hold_ms: "
        << longitudinal_acc_response_error_hold_ms_
        << ", longitudinal_acc_response_error_min_speed_kph: "
        << longitudinal_acc_response_error_min_speed_mps_ * 3.6
        << ", ehps_steering_response_error_threshold_deg: "
        << ehps_steering_response_error_threshold_deg_
        << ", ehps_steering_response_error_hold_ms: "
        << ehps_steering_response_error_hold_ms_
        << ", vdcu_torque_response_error_threshold_nm: "
        << vdcu_torque_response_error_threshold_nm_
        << ", vdcu_torque_response_error_hold_ms: "
        << vdcu_torque_response_error_hold_ms_;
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
    heading_error_alarm_active_ = false;
    brake_output_excessive_risk_alarm_active_ = false;
    brake_output_insufficient_risk_alarm_active_ = false;
    ehps_steering_output_excessive_risk_alarm_active_ = false;
    ehps_steering_output_insufficient_risk_alarm_active_ = false;
    vdcu_drive_output_excessive_risk_alarm_active_ = false;
    vdcu_drive_output_insufficient_risk_alarm_active_ = false;
    brake_output_excessive_risk_start_ms_ = 0.0;
    brake_output_insufficient_risk_start_ms_ = 0.0;
    ehps_steering_output_excessive_risk_start_ms_ = 0.0;
    ehps_steering_output_insufficient_risk_start_ms_ = 0.0;
    vdcu_drive_output_excessive_risk_start_ms_ = 0.0;
    vdcu_drive_output_insufficient_risk_start_ms_ = 0.0;
    return;
  }

  if (cmd.has_debug() && cmd.debug().has_mpc_sl_debug()) {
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

    if (longitudinal_error_report_threshold_m_ > 0.0 &&
        debug.has_mpc_s_error()) {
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

    if (heading_error_report_threshold_deg_ > 0.0 &&
        debug.has_heading_error()) {
      const double heading_error_deg =
          std::fabs(debug.heading_error()) * 180.0 / M_PI;
      const bool has_heading_error =
          heading_error_deg > heading_error_report_threshold_deg_;
      ReportAlarmOnStateChange(
          has_heading_error, kHeadingErrorAlarmName,
          BuildHeadingErrorMessage(heading_error_deg,
                                   heading_error_report_threshold_deg_),
          BuildHeadingRestoreMessage(heading_error_deg,
                                     heading_error_report_threshold_deg_),
          &heading_error_alarm_active_);
    }
  }

  const double now_ms = pnc::Time::NowInMilliSeconds();

  if (local_view.chassis_info == nullptr || !local_view.chassis_info->has_brake_info() ||
      !cmd.has_decelerate()) {
    brake_output_excessive_risk_start_ms_ = 0.0;
    brake_output_insufficient_risk_start_ms_ = 0.0;
    brake_output_excessive_risk_alarm_active_ = false;
    brake_output_insufficient_risk_alarm_active_ = false;
  } else {
    const double request_deceleration = cmd.decelerate();
    const double actual_deceleration =
        local_view.chassis_info->brake_info().deceleration_actual();
    const double brake_response_error =
        std::fabs(actual_deceleration) - std::fabs(request_deceleration);
    const double vehicle_speed = pnc::TruckStateProvider::speed();
    const bool enable_acc_response_check =
        vehicle_speed > longitudinal_acc_response_error_min_speed_mps_ &&
        request_deceleration < deceleration_request_enable_threshold_mps2_;
    const bool has_brake_output_excessive_risk =
        enable_acc_response_check &&
        brake_response_error >
            longitudinal_acc_response_error_report_threshold_mps2_;
    const bool has_brake_output_insufficient_risk =
        enable_acc_response_check &&
        brake_response_error <
            -longitudinal_acc_response_error_report_threshold_mps2_;

    if (has_brake_output_excessive_risk) {
      if (brake_output_excessive_risk_start_ms_ <= 0.0) {
        brake_output_excessive_risk_start_ms_ = now_ms;
      }
    } else {
      brake_output_excessive_risk_start_ms_ = 0.0;
    }

    if (has_brake_output_insufficient_risk) {
      if (brake_output_insufficient_risk_start_ms_ <= 0.0) {
        brake_output_insufficient_risk_start_ms_ = now_ms;
      }
    } else {
      brake_output_insufficient_risk_start_ms_ = 0.0;
    }

    const bool report_brake_output_excessive_risk =
        has_brake_output_excessive_risk &&
        (now_ms - brake_output_excessive_risk_start_ms_) >=
            longitudinal_acc_response_error_hold_ms_;
    const bool report_brake_output_insufficient_risk =
        has_brake_output_insufficient_risk &&
        (now_ms - brake_output_insufficient_risk_start_ms_) >=
            longitudinal_acc_response_error_hold_ms_;

    ReportAlarmOnStateChange(
        report_brake_output_excessive_risk,
        kBrakeOutputExcessiveRiskAlarmName,
        BuildBrakeResponseRiskMessage(
            "output excessive risk", request_deceleration, actual_deceleration,
            brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        BuildBrakeResponseRiskRestoreMessage(
            "output excessive risk", request_deceleration, actual_deceleration,
            brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        &brake_output_excessive_risk_alarm_active_);
    ReportAlarmOnStateChange(
        report_brake_output_insufficient_risk,
        kBrakeOutputInsufficientRiskAlarmName,
        BuildBrakeResponseRiskMessage(
            "output insufficient risk",
            request_deceleration, actual_deceleration,
            brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        BuildBrakeResponseRiskRestoreMessage(
            "output insufficient risk",
            request_deceleration, actual_deceleration,
            brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        &brake_output_insufficient_risk_alarm_active_);
  }

  if (local_view.chassis_info == nullptr ||
      !local_view.chassis_info->has_steer_info() || !cmd.has_steering()) {
    ehps_steering_output_excessive_risk_start_ms_ = 0.0;
    ehps_steering_output_insufficient_risk_start_ms_ = 0.0;
    ehps_steering_output_excessive_risk_alarm_active_ = false;
    ehps_steering_output_insufficient_risk_alarm_active_ = false;
  } else {
    const double request_steering_deg = cmd.steering();
    const double actual_steering_deg =
        local_view.chassis_info->steer_info().steer_angle_actual();
    const double ehps_steering_response_error_deg =
        std::fabs(request_steering_deg) - std::fabs(actual_steering_deg);
    const bool has_ehps_steering_output_excessive_risk =
        ehps_steering_response_error_deg >
        ehps_steering_response_error_threshold_deg_;
    const bool has_ehps_steering_output_insufficient_risk =
        ehps_steering_response_error_deg <
        -ehps_steering_response_error_threshold_deg_;

    if (has_ehps_steering_output_excessive_risk) {
      if (ehps_steering_output_excessive_risk_start_ms_ <= 0.0) {
        ehps_steering_output_excessive_risk_start_ms_ = now_ms;
      }
    } else {
      ehps_steering_output_excessive_risk_start_ms_ = 0.0;
    }

    if (has_ehps_steering_output_insufficient_risk) {
      if (ehps_steering_output_insufficient_risk_start_ms_ <= 0.0) {
        ehps_steering_output_insufficient_risk_start_ms_ = now_ms;
      }
    } else {
      ehps_steering_output_insufficient_risk_start_ms_ = 0.0;
    }

    const bool report_ehps_steering_output_excessive_risk =
        has_ehps_steering_output_excessive_risk &&
        (now_ms - ehps_steering_output_excessive_risk_start_ms_) >=
            ehps_steering_response_error_hold_ms_;
    const bool report_ehps_steering_output_insufficient_risk =
        has_ehps_steering_output_insufficient_risk &&
        (now_ms - ehps_steering_output_insufficient_risk_start_ms_) >=
            ehps_steering_response_error_hold_ms_;

    ReportAlarmOnStateChange(
        report_ehps_steering_output_excessive_risk,
        kEhpsSteeringOutputExcessiveRiskAlarmName,
        BuildEhpsSteeringResponseRiskMessage(
            "output excessive risk", request_steering_deg,
            actual_steering_deg, ehps_steering_response_error_deg,
            ehps_steering_response_error_threshold_deg_),
        BuildEhpsSteeringResponseRiskRestoreMessage(
            "output excessive risk", request_steering_deg,
            actual_steering_deg, ehps_steering_response_error_deg,
            ehps_steering_response_error_threshold_deg_),
        &ehps_steering_output_excessive_risk_alarm_active_);
    ReportAlarmOnStateChange(
        report_ehps_steering_output_insufficient_risk,
        kEhpsSteeringOutputInsufficientRiskAlarmName,
        BuildEhpsSteeringResponseRiskMessage(
            "output insufficient risk", request_steering_deg,
            actual_steering_deg, ehps_steering_response_error_deg,
            ehps_steering_response_error_threshold_deg_),
        BuildEhpsSteeringResponseRiskRestoreMessage(
            "output insufficient risk", request_steering_deg,
            actual_steering_deg, ehps_steering_response_error_deg,
            ehps_steering_response_error_threshold_deg_),
        &ehps_steering_output_insufficient_risk_alarm_active_);
  }

  if (local_view.chassis_info == nullptr ||
      !local_view.chassis_info->has_throttle_info() || !cmd.has_wheel_torque()) {
    vdcu_drive_output_excessive_risk_start_ms_ = 0.0;
    vdcu_drive_output_insufficient_risk_start_ms_ = 0.0;
    vdcu_drive_output_excessive_risk_alarm_active_ = false;
    vdcu_drive_output_insufficient_risk_alarm_active_ = false;
  } else {
    const double request_torque_nm = cmd.wheel_torque();
    const double actual_torque_nm =
        local_view.chassis_info->throttle_info().motor_torque_actual();
    const double vdcu_torque_response_error_nm =
        std::fabs(actual_torque_nm) - std::fabs(request_torque_nm);
    const bool has_vdcu_drive_output_excessive_risk =
        vdcu_torque_response_error_nm >
        vdcu_torque_response_error_threshold_nm_;
    const bool has_vdcu_drive_output_insufficient_risk =
        vdcu_torque_response_error_nm <
        -vdcu_torque_response_error_threshold_nm_;

    if (has_vdcu_drive_output_excessive_risk) {
      if (vdcu_drive_output_excessive_risk_start_ms_ <= 0.0) {
        vdcu_drive_output_excessive_risk_start_ms_ = now_ms;
      }
    } else {
      vdcu_drive_output_excessive_risk_start_ms_ = 0.0;
    }

    if (has_vdcu_drive_output_insufficient_risk) {
      if (vdcu_drive_output_insufficient_risk_start_ms_ <= 0.0) {
        vdcu_drive_output_insufficient_risk_start_ms_ = now_ms;
      }
    } else {
      vdcu_drive_output_insufficient_risk_start_ms_ = 0.0;
    }

    const bool report_vdcu_drive_output_excessive_risk =
        has_vdcu_drive_output_excessive_risk &&
        (now_ms - vdcu_drive_output_excessive_risk_start_ms_) >=
            vdcu_torque_response_error_hold_ms_;
    const bool report_vdcu_drive_output_insufficient_risk =
        has_vdcu_drive_output_insufficient_risk &&
        (now_ms - vdcu_drive_output_insufficient_risk_start_ms_) >=
            vdcu_torque_response_error_hold_ms_;

    ReportAlarmOnStateChange(
        report_vdcu_drive_output_excessive_risk,
        kVdcuDriveOutputExcessiveRiskAlarmName,
        BuildVdcuTorqueResponseRiskMessage(
            "output excessive risk", request_torque_nm, actual_torque_nm,
            vdcu_torque_response_error_nm,
            vdcu_torque_response_error_threshold_nm_),
        BuildVdcuTorqueResponseRiskRestoreMessage(
            "output excessive risk", request_torque_nm, actual_torque_nm,
            vdcu_torque_response_error_nm,
            vdcu_torque_response_error_threshold_nm_),
        &vdcu_drive_output_excessive_risk_alarm_active_);
    ReportAlarmOnStateChange(
        report_vdcu_drive_output_insufficient_risk,
        kVdcuDriveOutputInsufficientRiskAlarmName,
        BuildVdcuTorqueResponseRiskMessage(
            "output insufficient risk", request_torque_nm, actual_torque_nm,
            vdcu_torque_response_error_nm,
            vdcu_torque_response_error_threshold_nm_),
        BuildVdcuTorqueResponseRiskRestoreMessage(
            "output insufficient risk", request_torque_nm, actual_torque_nm,
            vdcu_torque_response_error_nm,
            vdcu_torque_response_error_threshold_nm_),
        &vdcu_drive_output_insufficient_risk_alarm_active_);
  }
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