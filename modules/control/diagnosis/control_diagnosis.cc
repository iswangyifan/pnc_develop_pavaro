/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "diagnosis/control_diagnosis.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "guard_alarm_reporter/alarm_reporter.h"

namespace deepway {
namespace control {

namespace {

constexpr char kAlarmModule[] = "control";
constexpr char kLateralErrorAlarmName[] = "/PNC/CONTROL_LATERAL_ERROR_EXCEED";
constexpr char kLongitudinalErrorAlarmName[] =
    "/PNC/CONTROL_LONGITUDINAL_ERROR_EXCEED";
constexpr char kHeadingErrorAlarmName[] = "/PNC/CONTROL_HEADING_ERROR_EXCEED";
constexpr char kSpeedErrorAlarmName[] = "/PNC/CONTROL_SPEED_ERROR_EXCEED";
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
constexpr char kControlEstopAlarmName[] = 
    "/PNC/CONTROL_ESTOP_WITHOUT_PLANNING_ERROR";

std::string BuildTrackingErrorMessage(const std::string& axis,
                                      const double error_m,
                                      const double threshold_m) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << axis
      << " tracking error too large: " << error_m
      << " m, threshold: " << threshold_m << " m";
  return oss.str();
}

std::string BuildTrackingRestoreMessage(const std::string& axis,
                                        const double error_m,
                                        const double threshold_m) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << axis
      << " tracking error restored: " << error_m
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
  oss << std::fixed << std::setprecision(3) << "Heading error restored: "
      << error_deg << " deg, threshold: " << threshold_deg << " deg";
  return oss.str();
}

std::string BuildSpeedErrorMessage(const double error_mps,
                                   const double threshold_mps) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Speed error too large: " << error_mps
      << " m/s, threshold: " << threshold_mps << " m/s";
  return oss.str();
}

std::string BuildSpeedRestoreMessage(const double error_mps,
                                     const double threshold_mps) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "Speed error restored: "
      << error_mps << " m/s, threshold: " << threshold_mps << " m/s";
  return oss.str();
}

std::string BuildBrakeResponseRiskMessage(const std::string& risk_label,
                                          const double request_mps2,
                                          const double actual_mps2,
                                          const double error_mps2,
                                          const double threshold_mps2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "Brake " << risk_label
      << ": request deceleration=" << request_mps2
      << " m/s2, actual deceleration=" << actual_mps2
      << " m/s2, abs(actual)-abs(request)=" << error_mps2
      << " m/s2, threshold=" << threshold_mps2 << " m/s2";
  return oss.str();
}

std::string BuildBrakeResponseRiskRestoreMessage(
    const std::string& risk_label, const double request_mps2,
    const double actual_mps2, const double error_mps2,
    const double threshold_mps2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "Brake " << risk_label
      << " restored: request deceleration=" << request_mps2
      << " m/s2, actual deceleration=" << actual_mps2
      << " m/s2, abs(actual)-abs(request)=" << error_mps2
      << " m/s2, threshold=" << threshold_mps2 << " m/s2";
  return oss.str();
}

std::string BuildEhpsSteeringResponseRiskMessage(
    const std::string& risk_label, const double request_deg,
    const double actual_deg, const double error_deg,
    const double threshold_deg, const double filtered_request_deg,
    const double request_rate_degps) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "EHPS steering " << risk_label
      << ": request steering=" << request_deg
      << " deg, filtered request=" << filtered_request_deg
      << " deg, request rate=" << request_rate_degps
      << " deg/s, actual steering=" << actual_deg
      << " deg, abs(request)-abs(actual)=" << error_deg
      << " deg, threshold=" << threshold_deg << " deg";
  return oss.str();
}

std::string BuildEhpsSteeringResponseRiskRestoreMessage(
    const std::string& risk_label, const double request_deg,
    const double actual_deg, const double error_deg,
    const double threshold_deg, const double filtered_request_deg,
    const double request_rate_degps) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "EHPS steering " << risk_label
      << " restored: request steering=" << request_deg
      << " deg, filtered request=" << filtered_request_deg
      << " deg, request rate=" << request_rate_degps
      << " deg/s, actual steering=" << actual_deg
      << " deg, abs(request)-abs(actual)=" << error_deg
      << " deg, threshold=" << threshold_deg << " deg";
  return oss.str();
}

std::string BuildVdcuTorqueResponseRiskMessage(const std::string& risk_label,
                                               const double request_nm,
                                               const double actual_nm,
                                               const double error_nm,
                                               const double threshold_nm) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "VDCU drive " << risk_label
      << ": request torque=" << request_nm << " Nm, actual torque=" << actual_nm
      << " Nm, abs(actual)-abs(request)=" << error_nm
      << " Nm, threshold=" << threshold_nm << " Nm";
  return oss.str();
}

std::string BuildVdcuTorqueResponseRiskRestoreMessage(
    const std::string& risk_label, const double request_nm,
    const double actual_nm, const double error_nm,
    const double threshold_nm) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "VDCU drive " << risk_label
      << " restored: request torque=" << request_nm
      << " Nm, actual torque=" << actual_nm
      << " Nm, abs(actual)-abs(request)=" << error_nm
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
    AINFO << kAlarmModule << error_name << error_message << "false";
  } else if (!has_error && *alarm_active) {
    reporter.report(kAlarmModule, error_name, restore_message, true);
    *alarm_active = false;
    AINFO << kAlarmModule << error_name << restore_message << "true";
  }
}

}  // namespace

bool ControlDiagnosis::Init(const AlarmReportConfig& control_conf) {
  control_conf_ = control_conf;
  lateral_error_report_threshold_m_ =
      control_conf_.lateral_error_report_threshold_m();
  // zjc@20261112 Optimize the judgment logic for lateral_error_report
  lateral_error_report_turn_threshold_m_ = 
      control_conf_.lateral_error_report_turn_threshold_m();  
  lateral_error_report_turn_kappa_threshold_ = 
      control_conf_.lateral_error_report_turn_kappa_threshold();
  lateral_error_report_error_hold_ms_ = 
      control_conf_.lateral_error_report_error_hold_ms();
  longitudinal_error_report_threshold_m_ =
      control_conf_.longitudinal_error_report_threshold_m();
  heading_error_report_threshold_deg_ =
      control_conf_.heading_error_report_threshold_deg();
  heading_error_report_min_speed_mps_ =
      control_conf_.heading_error_report_min_speed_kph() / 3.6;
  speed_error_report_threshold_mps_ =
      control_conf_.speed_error_report_threshold_mps();
  longitudinal_acc_response_error_report_threshold_mps2_ =
      control_conf_.longitudinal_acc_response_error_report_threshold_mps2();
  deceleration_request_enable_threshold_mps2_ =
      control_conf_.deceleration_request_enable_threshold_mps2();
  longitudinal_acc_response_error_hold_ms_ =
      control_conf_.longitudinal_acc_response_error_hold_ms();
  longitudinal_acc_response_error_min_speed_mps_ =
      control_conf_.longitudinal_acc_response_error_min_speed_kph() / 3.6;
  ehps_steering_response_error_threshold_deg_ =
      control_conf_.ehps_steering_response_error_threshold_deg();
  ehps_steering_response_error_hold_ms_ =
      control_conf_.ehps_steering_response_error_hold_ms();
  ehps_steering_response_delay_ms_ =
      control_conf_.ehps_steering_response_delay_ms();
  // zjc@20261113 Optimize the judgment logic for ehps_steering_response_error
  ehps_steering_response_error_min_speed_mps_ = 
      control_conf_.ehps_steering_response_error_min_speed_kph() / 3.6;
  ehps_steering_response_error_ratio_ =
      control_conf_.ehps_steering_response_error_ratio();
  vdcu_torque_response_error_threshold_nm_ =
      control_conf_.vdcu_torque_response_error_threshold_nm();
  vdcu_torque_response_error_hold_ms_ =
      control_conf_.vdcu_torque_response_error_hold_ms();

  AINFO << "Control diagnosis thresholds, lateral_error_report_threshold_m: "
        << lateral_error_report_threshold_m_
        << ", lateral_error_report_turn_threshold_m: "
        << lateral_error_report_turn_threshold_m_
        << ", lateral_error_report_turn_kappa_threshold: "
        << lateral_error_report_turn_kappa_threshold_
        << ", lateral_error_report_error_hold_ms: "
        << lateral_error_report_error_hold_ms_
        << ", longitudinal_error_report_threshold_m: "
        << longitudinal_error_report_threshold_m_
        << ", heading_error_report_threshold_deg: "
        << heading_error_report_threshold_deg_
        << ", heading_error_report_min_speed_kph: "
        << heading_error_report_min_speed_mps_ * 3.6
        << ", speed_error_report_threshold_mps: "
        << speed_error_report_threshold_mps_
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
        << ", ehps_steering_response_delay_ms: "
        << ehps_steering_response_delay_ms_
        << ", ehps_steering_response_error_ratio: "
        << ehps_steering_response_error_ratio_
        << ", ehps_steering_response_error_min_speed_kph: "
        << ehps_steering_response_error_min_speed_mps_ * 3.6
        << ", vdcu_torque_response_error_threshold_nm: "
        << vdcu_torque_response_error_threshold_nm_
        << ", vdcu_torque_response_error_hold_ms: "
        << vdcu_torque_response_error_hold_ms_;

  return true;
}

bool ControlDiagnosis::Init(
    const AlarmReportConfig& control_conf,
    const std::shared_ptr<DependencyInjector>& injector) {
  injector_ = injector;
  return Init(control_conf);
}

// zjc@20261114 Add log for control diagnosis
bool ControlDiagnosis::Proc(const LocalView& local_view,
                            ControlCommand& control_command) {
  // Report non-planning-trajectory estop to fault diagnosis module.
  {
    const bool is_non_planning_estop =
        injector_ != nullptr && injector_->estop() &&
        injector_->planning_estop_type() == PlanningEstopType::kNone;
    std::string trigger_msg;
    std::string restore_msg = "Control estop restored.";
    if (is_non_planning_estop) {
      const std::string& reason = injector_->estop_reason();
      trigger_msg = "Control estop triggered";
      if (!reason.empty()) {
        trigger_msg += ", reason: " + reason;
      }
      
    }
    ReportAlarmOnStateChange(is_non_planning_estop, kControlEstopAlarmName,
                             trigger_msg, restore_msg,
                             &control_estop_alarm_active_);
    ADEBUG << "control_diagnosis: " 
           << "is_non_planning_estop = " << is_non_planning_estop
           << "trigger_msg = " << trigger_msg;
  }

  // zjc@20261120 DEBUG: Receive safety_guardian signal in Controller to replace safety_control
  const bool safety_control_active =
      local_view.safety_guardian.get() != nullptr &&
      local_view.safety_guardian->has_control() &&
      (local_view.safety_guardian->control().emergency_brake_required() ||
       local_view.safety_guardian->control().emergency_steering_required());
  if (local_view.hnp_status == nullptr ||
      local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL ||
      safety_control_active) {
    lateral_error_alarm_active_ = false;
    longitudinal_error_alarm_active_ = false;
    heading_error_alarm_active_ = false;
    speed_error_alarm_active_ = false;
    brake_output_excessive_risk_alarm_active_ = false;
    brake_output_insufficient_risk_alarm_active_ = false;
    ehps_steering_output_excessive_risk_alarm_active_ = false;
    ehps_steering_output_insufficient_risk_alarm_active_ = false;
    vdcu_drive_output_excessive_risk_alarm_active_ = false;
    vdcu_drive_output_insufficient_risk_alarm_active_ = false;
    // zjc@20261112 Optimize the judgment logic for lateral_error_report
    straight_road_lateral_error_risk_start_ms_ = 0.0;
    turn_road_lateral_error_risk_start_ms_ = 0.0;
    prev_is_large_kappa_ = false;
    is_turn_threshold_delay_ = false;
    brake_output_excessive_risk_start_ms_ = 0.0;
    brake_output_insufficient_risk_start_ms_ = 0.0;
    ehps_steering_output_excessive_risk_start_ms_ = 0.0;
    ehps_steering_output_insufficient_risk_start_ms_ = 0.0;
    vdcu_drive_output_excessive_risk_start_ms_ = 0.0;
    vdcu_drive_output_insufficient_risk_start_ms_ = 0.0;
    ClearSteeringRequestHistory();
    return true;
  }

  // zjc@20261114 Add log for control diagnosis
  auto* vis_debug = control_command.mutable_visualization_debug();
  nv_ptr_ = vis_debug->mutable_name_value1();

  // zjc@20261112 Optimize the judgment logic for lateral_error_report
  const double now_ms = pnc::Time::NowInMilliSeconds();
  if (!control_command.has_debug() ||
      !control_command.debug().has_mpc_sl_debug()) {
    straight_road_lateral_error_risk_start_ms_ = 0.0;
    turn_road_lateral_error_risk_start_ms_ = 0.0;
    prev_is_large_kappa_ = false;
    is_turn_threshold_delay_ = false;
    lateral_error_alarm_active_ = false;
  } else {
    const auto& debug = control_command.debug().mpc_sl_debug();
    if (!debug.has_mpc_l_error()) {
      straight_road_lateral_error_risk_start_ms_ = 0.0;
      turn_road_lateral_error_risk_start_ms_ = 0.0;
      prev_is_large_kappa_ = false;
      is_turn_threshold_delay_ = false;
      lateral_error_alarm_active_ = false;
    } else {
      const double lateral_error = std::fabs(debug.mpc_l_error());

      // zjc@20261123 Optimize turn→straight transition lateral_error_report logic
      const bool is_large_kappa =
          debug.has_matched_position_point() &&
          std::fabs(debug.matched_position_point().path_point().kappa()) >
              lateral_error_report_turn_kappa_threshold_;
      const double kMinLateralErrorReportThreshold = 0.1;
      if (is_large_kappa) {
        is_turn_threshold_delay_ = false;
      } else if (prev_is_large_kappa_) {
        is_turn_threshold_delay_ = 
          lateral_error > std::max(lateral_error_report_threshold_m_ - 0.2, kMinLateralErrorReportThreshold + 0.1);
      } else if (is_turn_threshold_delay_) {
        if (lateral_error < std::max(lateral_error_report_threshold_m_ - 0.3, kMinLateralErrorReportThreshold)) {
          is_turn_threshold_delay_ = false;
        }
      }
      prev_is_large_kappa_ = is_large_kappa;
      ADEBUG << "diag_laterr_current: " << lateral_error;
      ADEBUG << "is_large_kappa: " << is_large_kappa;
      ADEBUG << "is_turn_threshold_delay: " << is_turn_threshold_delay_;
 
      if (is_large_kappa || is_turn_threshold_delay_) {
        // 大曲率弯道
        straight_road_lateral_error_risk_start_ms_ = 0.0;
        if (lateral_error_report_turn_threshold_m_ > 0.0 &&
            lateral_error_report_error_hold_ms_ > 0.0) {
          const bool has_lateral_error = 
                lateral_error > lateral_error_report_turn_threshold_m_;
          if (has_lateral_error) {
            if (turn_road_lateral_error_risk_start_ms_ <= 0.0) {
              turn_road_lateral_error_risk_start_ms_ = now_ms;
            }
          } else {
            turn_road_lateral_error_risk_start_ms_ = 0.0;
          }
          const bool turn_road_has_lateral_error =
            has_lateral_error &&
            (now_ms - turn_road_lateral_error_risk_start_ms_) >=
              lateral_error_report_error_hold_ms_;
          ReportAlarmOnStateChange(
            turn_road_has_lateral_error, kLateralErrorAlarmName,
            BuildTrackingErrorMessage("Turn Road Lateral", lateral_error,
                                    lateral_error_report_turn_threshold_m_),
            BuildTrackingRestoreMessage("Turn Road Lateral", lateral_error,
                                      lateral_error_report_turn_threshold_m_),
            &lateral_error_alarm_active_);
          // zjc@20261114 Add log for control diagnosis
          if(nv_ptr_ != nullptr) {
            (*nv_ptr_)["diag_laterr_threshold"] = lateral_error_report_turn_threshold_m_;
            (*nv_ptr_)["diag_laterr_hold_time"] = (now_ms - turn_road_lateral_error_risk_start_ms_) / 1000.0;
            (*nv_ptr_)["diag_laterr_alarm_status"] = turn_road_has_lateral_error;
          }
          ADEBUG << "diag_laterr_threshold: " << lateral_error_report_turn_threshold_m_;
          ADEBUG << "diag_laterr_hold_time: " << (now_ms - turn_road_lateral_error_risk_start_ms_) / 1000.0;
          ADEBUG << "diag_laterr_alarm_status: " << turn_road_has_lateral_error;
        }
      } else {
        // 无曲率参考时也按直道处理
        turn_road_lateral_error_risk_start_ms_ = 0.0;
        if (lateral_error_report_threshold_m_ > 0.0 &&
            lateral_error_report_error_hold_ms_ > 0.0) {
          const bool has_lateral_error =
                lateral_error > lateral_error_report_threshold_m_;
          if (has_lateral_error) {
            if (straight_road_lateral_error_risk_start_ms_ <= 0.0) {
              straight_road_lateral_error_risk_start_ms_ = now_ms;
            }
          } else {
            straight_road_lateral_error_risk_start_ms_ = 0.0;
          }
          const bool straight_road_has_lateral_error =
            has_lateral_error &&
            (now_ms - straight_road_lateral_error_risk_start_ms_) >=
              lateral_error_report_error_hold_ms_;
          ReportAlarmOnStateChange(
            straight_road_has_lateral_error, kLateralErrorAlarmName,
            BuildTrackingErrorMessage("Straight Road Lateral", lateral_error,
                                    lateral_error_report_threshold_m_),
            BuildTrackingRestoreMessage("Straight Road Lateral", lateral_error,
                                      lateral_error_report_threshold_m_),
            &lateral_error_alarm_active_);
          // zjc@20261114 Add log for control diagnosis
          if(nv_ptr_ != nullptr) {
            (*nv_ptr_)["diag_laterr_threshold"] = lateral_error_report_threshold_m_;
            (*nv_ptr_)["diag_laterr_hold_time"] = (now_ms - straight_road_lateral_error_risk_start_ms_) / 1000.0;
            (*nv_ptr_)["diag_laterr_alarm_status"] = straight_road_has_lateral_error;
          }
          ADEBUG << "diag_laterr_threshold: " << lateral_error_report_threshold_m_;
          ADEBUG << "diag_laterr_hold_time: " << (now_ms - straight_road_lateral_error_risk_start_ms_) / 1000.0;
          ADEBUG << "diag_laterr_alarm_status: " << straight_road_has_lateral_error;
        }
      }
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
      const bool enable_heading_error_check =
          pnc::TruckStateProvider::speed() >
          heading_error_report_min_speed_mps_;
      const bool has_heading_error =
          enable_heading_error_check &&
          heading_error_deg > heading_error_report_threshold_deg_;
      ReportAlarmOnStateChange(
          has_heading_error, kHeadingErrorAlarmName,
          BuildHeadingErrorMessage(heading_error_deg,
                                   heading_error_report_threshold_deg_),
          BuildHeadingRestoreMessage(heading_error_deg,
                                     heading_error_report_threshold_deg_),
          &heading_error_alarm_active_);
    }

    if (speed_error_report_threshold_mps_ > 0.0 && debug.has_speed_error()) {
      const double speed_error_mps = std::fabs(debug.speed_error());
      const bool has_speed_error =
          speed_error_mps > speed_error_report_threshold_mps_;
      ReportAlarmOnStateChange(
          has_speed_error, kSpeedErrorAlarmName,
          BuildSpeedErrorMessage(speed_error_mps,
                                 speed_error_report_threshold_mps_),
          BuildSpeedRestoreMessage(speed_error_mps,
                                   speed_error_report_threshold_mps_),
          &speed_error_alarm_active_);
    }
  }

  if (local_view.localization == nullptr ||
      !local_view.localization->has_linear_acceleration() ||
      !control_command.has_decelerate()) {
    brake_output_excessive_risk_start_ms_ = 0.0;
    brake_output_insufficient_risk_start_ms_ = 0.0;
    brake_output_excessive_risk_alarm_active_ = false;
    brake_output_insufficient_risk_alarm_active_ = false;
  } else {
    const double request_deceleration = control_command.decelerate();
    // Same source as Foxglove Chassis overlay "a":
    // localization.local_localize_result.linear_acceleration_in_vehicle.x
    const double actual_deceleration =
        local_view.localization->linear_acceleration().x();
    const double brake_response_error =
        std::fabs(actual_deceleration) - std::fabs(request_deceleration);
    const double vehicle_speed = pnc::TruckStateProvider::speed();
    const bool enable_brake_response_check =
        vehicle_speed > longitudinal_acc_response_error_min_speed_mps_ &&
        request_deceleration < deceleration_request_enable_threshold_mps2_;
    const bool has_brake_output_excessive_risk =
        enable_brake_response_check &&
        brake_response_error >
            longitudinal_acc_response_error_report_threshold_mps2_;
    const bool has_brake_output_insufficient_risk =
        enable_brake_response_check &&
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
            "output excessive risk", request_deceleration,
            actual_deceleration, brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        BuildBrakeResponseRiskRestoreMessage(
            "output excessive risk", request_deceleration,
            actual_deceleration, brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        &brake_output_excessive_risk_alarm_active_);
    ReportAlarmOnStateChange(
        report_brake_output_insufficient_risk,
        kBrakeOutputInsufficientRiskAlarmName,
        BuildBrakeResponseRiskMessage(
            "output insufficient risk", request_deceleration,
            actual_deceleration, brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        BuildBrakeResponseRiskRestoreMessage(
            "output insufficient risk", request_deceleration,
            actual_deceleration, brake_response_error,
            longitudinal_acc_response_error_report_threshold_mps2_),
        &brake_output_insufficient_risk_alarm_active_);
  }

  if (local_view.chassis_info == nullptr ||
      !local_view.chassis_info->has_steer_info() ||
      !control_command.has_steering()) {
    ehps_steering_output_excessive_risk_start_ms_ = 0.0;
    ehps_steering_output_insufficient_risk_start_ms_ = 0.0;
    ehps_steering_output_excessive_risk_alarm_active_ = false;
    ehps_steering_output_insufficient_risk_alarm_active_ = false;
    ClearSteeringRequestHistory();
  } else {
    const double request_steering_deg = control_command.steering();
    const double filtered_request_steering_deg =
        UpdateFilteredSteeringRequest(now_ms, request_steering_deg);
    PushSteeringRequestSample(now_ms, filtered_request_steering_deg);

    double delayed_request_steering_deg = 0.0;
    const bool has_delayed_request =
        LookupDelayedSteeringRequest(now_ms, &delayed_request_steering_deg);
    if (!has_delayed_request) {
      ehps_steering_output_excessive_risk_start_ms_ = 0.0;
      ehps_steering_output_insufficient_risk_start_ms_ = 0.0;
    } else {
      const double actual_steering_deg =
          local_view.chassis_info->steer_info().steer_angle_actual() * 57.3;
      // Compare delayed filtered request with current actual to tolerate EHPS lag.
      // zjc@20261113 Optimize the judgment logic for ehps_steering_response_error
      const double ehps_steering_response_error_deg =
            delayed_request_steering_deg - actual_steering_deg;
      const double ehps_steering_response_error_threshold_eff_deg = std::max(
          {ehps_steering_response_error_threshold_deg_,     // 30° 改为 50°
           ehps_steering_response_error_ratio_ *            // 请求的20%
               std::fabs(delayed_request_steering_deg),
           std::min(std::fabs(ehps_steering_request_rate_degps_), 100.0)     // 请求的角速度deg/s(转向延迟超过1s)，添加限制最大100
          });
      const bool enable_ehps_steering_response_error_check = 
                pnc::TruckStateProvider::speed() > ehps_steering_response_error_min_speed_mps_;
      bool has_ehps_steering_output_excessive_risk = false;
      bool has_ehps_steering_output_insufficient_risk = false;
      if (enable_ehps_steering_response_error_check && 
          (std::fabs(ehps_steering_response_error_deg) > 
            ehps_steering_response_error_threshold_eff_deg)) {
        if ((delayed_request_steering_deg * actual_steering_deg > 0.0)  &&
            (std::fabs(actual_steering_deg) > 
             std::fabs(delayed_request_steering_deg))) {
          has_ehps_steering_output_excessive_risk = true;
        } else {
          if (std::fabs(delayed_request_steering_deg) < 5.0) {
            has_ehps_steering_output_excessive_risk = true;
          } else {
            has_ehps_steering_output_insufficient_risk = true;
          }
        }
      }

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
              "output excessive risk", delayed_request_steering_deg,
              actual_steering_deg, ehps_steering_response_error_deg,
              ehps_steering_response_error_threshold_eff_deg,
              filtered_request_steering_deg,
              ehps_steering_request_rate_degps_),
          BuildEhpsSteeringResponseRiskRestoreMessage(
              "output excessive risk", delayed_request_steering_deg,
              actual_steering_deg, ehps_steering_response_error_deg,
              ehps_steering_response_error_threshold_eff_deg,
              filtered_request_steering_deg,
              ehps_steering_request_rate_degps_),
          &ehps_steering_output_excessive_risk_alarm_active_);
      ReportAlarmOnStateChange(
          report_ehps_steering_output_insufficient_risk,
          kEhpsSteeringOutputInsufficientRiskAlarmName,
          BuildEhpsSteeringResponseRiskMessage(
              "output insufficient risk", delayed_request_steering_deg,
              actual_steering_deg, ehps_steering_response_error_deg,
              ehps_steering_response_error_threshold_eff_deg,
              filtered_request_steering_deg,
              ehps_steering_request_rate_degps_),
          BuildEhpsSteeringResponseRiskRestoreMessage(
              "output insufficient risk", delayed_request_steering_deg,
              actual_steering_deg, ehps_steering_response_error_deg,
              ehps_steering_response_error_threshold_eff_deg,
              filtered_request_steering_deg,
              ehps_steering_request_rate_degps_),
          &ehps_steering_output_insufficient_risk_alarm_active_);
      // zjc@20261114 Add log for control diagnosis
      if(nv_ptr_ != nullptr) {
        (*nv_ptr_)["diag_delayed_request_steering_deg"] = delayed_request_steering_deg;
        (*nv_ptr_)["diag_ehps_steering_response_error_deg"] = ehps_steering_response_error_deg;
        (*nv_ptr_)["diag_ehps_steering_response_error_threshold"] = 
            ehps_steering_response_error_threshold_eff_deg;
        (*nv_ptr_)["diag_ehps_excessive_hold_time"] = 
            (now_ms - ehps_steering_output_excessive_risk_start_ms_) / 1000.0;
        (*nv_ptr_)["diag_ehps_insufficient_hold_time"] = 
            (now_ms - ehps_steering_output_insufficient_risk_start_ms_) / 1000.0;
        (*nv_ptr_)["diag_ehps_excessive_alarm_active"] = report_ehps_steering_output_excessive_risk;
        (*nv_ptr_)["diag_ehps_insufficient_alarm_active"] = report_ehps_steering_output_insufficient_risk;
      }
      ADEBUG << "diag_delayed_request_steering_deg: " << delayed_request_steering_deg;
      ADEBUG << "diag_ehps_steering_response_error_deg: " << ehps_steering_response_error_deg;
      ADEBUG << "diag_ehps_steering_response_error_threshold: " << ehps_steering_response_error_threshold_eff_deg;
      ADEBUG << "diag_ehps_excessive_hold_time: " << (now_ms - ehps_steering_output_excessive_risk_start_ms_) / 1000.0;
      ADEBUG << "diag_ehps_insufficient_hold_time: " << (now_ms - ehps_steering_output_insufficient_risk_start_ms_) / 1000.0;
      ADEBUG << "diag_ehps_excessive_alarm_active: " << report_ehps_steering_output_excessive_risk;
      ADEBUG << "diag_ehps_insufficient_alarm_active: " << report_ehps_steering_output_insufficient_risk;
    }
  }

  if (local_view.chassis_info == nullptr ||
      !local_view.chassis_info->has_throttle_info() ||
      !control_command.has_wheel_torque()) {
    vdcu_drive_output_excessive_risk_start_ms_ = 0.0;
    vdcu_drive_output_insufficient_risk_start_ms_ = 0.0;
    vdcu_drive_output_excessive_risk_alarm_active_ = false;
    vdcu_drive_output_insufficient_risk_alarm_active_ = false;
  } else {
    const double request_torque_nm = control_command.wheel_torque();
    const double actual_torque_nm =
        local_view.chassis_info->throttle_info().motor_torque_actual();
    const double vdcu_torque_response_error_nm =
        std::fabs(actual_torque_nm) - std::fabs(request_torque_nm);
    // EBS 制动时扭矩会主动置 0，不参与 VDCU 扭矩响应诊断（与刹车诊断使能阈值共用）
    const bool enable_vdcu_torque_response_check =
        !(control_command.has_decelerate() &&
          control_command.decelerate() <
              deceleration_request_enable_threshold_mps2_);
    const bool has_vdcu_drive_output_excessive_risk =
        enable_vdcu_torque_response_check &&
        vdcu_torque_response_error_nm >
            vdcu_torque_response_error_threshold_nm_;
    const bool has_vdcu_drive_output_insufficient_risk =
        enable_vdcu_torque_response_check &&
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

  return true;
}

void ControlDiagnosis::PushSteeringRequestSample(double time_ms,
                                                 double steering_deg) {
  ehps_steering_request_history_.push_back(
      SteeringRequestSample{time_ms, steering_deg});
  const double keep_horizon_ms =
      std::max(0.0, ehps_steering_response_delay_ms_) + 200.0;
  while (!ehps_steering_request_history_.empty() &&
         (time_ms - ehps_steering_request_history_.front().time_ms) >
             keep_horizon_ms) {
    ehps_steering_request_history_.pop_front();
  }
}

bool ControlDiagnosis::LookupDelayedSteeringRequest(
    double now_ms, double* delayed_steering_deg) const {
  if (delayed_steering_deg == nullptr ||
      ehps_steering_request_history_.empty()) {
    return false;
  }
  const double target_ms = now_ms - ehps_steering_response_delay_ms_;
  if (ehps_steering_request_history_.front().time_ms > target_ms) {
    return false;
  }
  // Latest sample at or before the delayed timestamp.
  for (auto it = ehps_steering_request_history_.rbegin();
       it != ehps_steering_request_history_.rend(); ++it) {
    if (it->time_ms <= target_ms) {
      *delayed_steering_deg = it->steering_deg;
      return true;
    }
  }
  return false;
}

void ControlDiagnosis::ClearSteeringRequestHistory() {
  ehps_steering_request_history_.clear();
  ehps_steering_request_filter_initialized_ = false;
  ehps_steering_request_filter_time_ms_ = 0.0;
  ehps_steering_request_filtered_deg_ = 0.0;
  ehps_steering_request_rate_degps_ = 0.0;
}

double ControlDiagnosis::UpdateFilteredSteeringRequest(double time_ms,
                                                       double steering_deg) {
  if (!ehps_steering_request_filter_initialized_) {
    ehps_steering_request_filter_initialized_ = true;
    ehps_steering_request_filter_time_ms_ = time_ms;
    ehps_steering_request_filtered_deg_ = steering_deg;
    ehps_steering_request_rate_degps_ = 0.0;
    return ehps_steering_request_filtered_deg_;
  }

  const double dt_sec =
      std::max(1.0e-3, (time_ms - ehps_steering_request_filter_time_ms_) * 1.0e-3);
  const double previous_filtered_deg = ehps_steering_request_filtered_deg_;
  const double alpha =
      std::min(1.0, std::max(0.0, ehps_steering_request_filter_alpha_));
  ehps_steering_request_filtered_deg_ =
      alpha * steering_deg + (1.0 - alpha) * previous_filtered_deg;
  ehps_steering_request_rate_degps_ =
      (ehps_steering_request_filtered_deg_ - previous_filtered_deg) / dt_sec;
  ehps_steering_request_filter_time_ms_ = time_ms;
  return ehps_steering_request_filtered_deg_;
}

}  // namespace control
}  // namespace deepway
