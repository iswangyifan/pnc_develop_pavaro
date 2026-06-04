/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_DIAGNOSIS_CONTROL_DIAGNOSIS_H_
#define CONTROL_DIAGNOSIS_CONTROL_DIAGNOSIS_H_

#include <memory>

#include "common/dependency_injector.h"
#include "common/local_view.h"
#include "control.pb.h"
#include "control_config.pb.h"

namespace deepway {
namespace control {

class ControlDiagnosis {
 public:
  bool Init(const AlarmReportConfig& control_conf);
  bool Init(const AlarmReportConfig& control_conf,
            const std::shared_ptr<DependencyInjector>& injector);
  bool Proc(const LocalView& local_view, const ControlCommand& control_command);

 private:
  AlarmReportConfig control_conf_;
  std::shared_ptr<DependencyInjector> injector_;

  double lateral_error_report_threshold_m_ = 0.5;
  double longitudinal_error_report_threshold_m_ = 6.0;
  double heading_error_report_threshold_deg_ = 5.0;
  double speed_error_report_threshold_mps_ = 2.0;
  double longitudinal_acc_response_error_report_threshold_mps2_ = 2.0;
  double deceleration_request_enable_threshold_mps2_ = -0.1;
  double longitudinal_acc_response_error_hold_ms_ = 200.0;
  double longitudinal_acc_response_error_min_speed_mps_ = 5.0 / 3.6;
  double ehps_steering_response_error_threshold_deg_ = 20.0;
  double ehps_steering_response_error_hold_ms_ = 200.0;
  double vdcu_torque_response_error_threshold_nm_ = 2000.0;
  double vdcu_torque_response_error_hold_ms_ = 200.0;

  bool lateral_error_alarm_active_ = false;
  bool longitudinal_error_alarm_active_ = false;
  bool heading_error_alarm_active_ = false;
  bool speed_error_alarm_active_ = false;
  bool brake_output_excessive_risk_alarm_active_ = false;
  bool brake_output_insufficient_risk_alarm_active_ = false;
  bool ehps_steering_output_excessive_risk_alarm_active_ = false;
  bool ehps_steering_output_insufficient_risk_alarm_active_ = false;
  bool vdcu_drive_output_excessive_risk_alarm_active_ = false;
  bool vdcu_drive_output_insufficient_risk_alarm_active_ = false;

  double brake_output_excessive_risk_start_ms_ = 0.0;
  double brake_output_insufficient_risk_start_ms_ = 0.0;
  double ehps_steering_output_excessive_risk_start_ms_ = 0.0;
  double ehps_steering_output_insufficient_risk_start_ms_ = 0.0;
  double vdcu_drive_output_excessive_risk_start_ms_ = 0.0;
  double vdcu_drive_output_insufficient_risk_start_ms_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_DIAGNOSIS_CONTROL_DIAGNOSIS_H_
