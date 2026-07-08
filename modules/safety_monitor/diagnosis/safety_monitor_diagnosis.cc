/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "diagnosis/safety_monitor_diagnosis.h"

#include <sstream>

#include "common/time/time.h"
#include "guard_alarm_reporter/alarm_reporter.h"
#include "common/logger/logger.h"


namespace deepway {
namespace safety {

namespace {
constexpr char kAlarmModule[] = "safety_monitor";
constexpr char kTrajectoryOverlapAlarmName[] = "/PNC/SAFETY_MONITOR_TRAJECTORY_OVERLAP_RISK";
constexpr char kOccTrajectoryOverlapAlarmName[] = "/PNC/SAFETY_MONITOR_OCC_TRAJECTORY_OVERLAP_RISK";
constexpr char kPlannerSwayAlarmName[] = "/PNC/SAFETY_MONITOR_PLANNER_SWAY_ERROR";
constexpr char kPlannerCrosslaneAlarmName[] = "/PNC/SAFETY_MONITOR_PLANNER_CROSSLANE_ERROR";

std::string BuildOverlapMessage(const std::string& type, const std::string& status) {
  std::ostringstream oss;
  oss << type << " trajectory overlap " << status;
  return oss.str();
}

std::string BuildPlannerMessage(const std::string& error_type, const std::string& status) {
  std::ostringstream oss;
  oss << "Planner " << error_type << " " << status;
  return oss.str();
}
}  // namespace

// 实现 ReportAlarmOnStateChange（必须是类外定义，不加匿名命名空间）
void safetymonitorDiagnosis::ReportAlarmOnStateChange(bool has_risk,
                                                      const std::string& alarm_name,
                                                      const std::string& trigger_message,
                                                      const std::string& restore_message,
                                                      bool* alarm_active) {
  if (alarm_active == nullptr) return;
  auto& reporter = dpw::guard::reporter::AlarmReporter::get_instance();
  if (has_risk && !(*alarm_active)) {
    reporter.report(kAlarmModule, alarm_name, trigger_message, false);
    *alarm_active = true;
    AINFO << "[SafetyMonitor] " << alarm_name << " triggered: " << trigger_message;
  } else if (!has_risk && *alarm_active) {
    reporter.report(kAlarmModule, alarm_name, restore_message, true);
    *alarm_active = false;
    AINFO << "[SafetyMonitor] " << alarm_name << " restored: " << restore_message;
  }
}

// 实现 Proc
bool safetymonitorDiagnosis::Proc(const std::shared_ptr<deepway::pnc::SafetyOutput>& safety_output) {
  const double now_ms = pnc::Time::NowInMilliSeconds();

  // 检查 SafetyOutput 消息是否有效
  if (!safety_output) {
    // 没有 SafetyOutput 消息，无法判断风险，清空计时器和告警状态
    trajectory_overlap_risk_start_ms_ = 0.0;
    occ_trajectory_overlap_risk_start_ms_ = 0.0;
    planner_sway_error_start_ms_ = 0.0;
    planner_crosslane_error_start_ms_ = 0.0;
    if (trajectory_overlap_risk_alarm_active_) {
      ReportAlarmOnStateChange(false, kTrajectoryOverlapAlarmName,
                               "", BuildOverlapMessage("Trajectory", "risk cleared"),
                               &trajectory_overlap_risk_alarm_active_);
    AINFO << "[SafetyMonitor] trajectory_overlap_risk_alarm_active" << trajectory_overlap_risk_alarm_active_;
    }
    if (occ_trajectory_overlap_risk_alarm_active_) {
      ReportAlarmOnStateChange(false, kOccTrajectoryOverlapAlarmName,
                               "", BuildOverlapMessage("OCC trajectory", "risk cleared"),
                               &occ_trajectory_overlap_risk_alarm_active_);
    AINFO << "[SafetyMonitor] occ_trajectory_overlap_risk_alarm_active" << occ_trajectory_overlap_risk_alarm_active_;
    }
    if (planner_sway_error_alarm_active_) {
      ReportAlarmOnStateChange(false, kPlannerSwayAlarmName,
                               "", BuildPlannerMessage("sway", "risk cleared"),
                               &planner_sway_error_alarm_active_);
      AINFO << "[SafetyMonitor] planner_sway_risk_alarm_active" << planner_sway_error_alarm_active_;
    }
    // 新增：清除跨车道告警
    if (planner_crosslane_error_alarm_active_) {
      ReportAlarmOnStateChange(false, kPlannerCrosslaneAlarmName,
                               "", BuildPlannerMessage("crosslane", "risk cleared"),
                               &planner_crosslane_error_alarm_active_);
      AINFO << "[SafetyMonitor] planner_crosslane_risk_alarm_active" << planner_crosslane_error_alarm_active_;
    }
    return true;
  }

  // 获取 SafetyMonitorDebug 子消息
  const auto& safety_monitor_debug = safety_output->safety_monitor_debug();

  // 获取轨迹重叠标志（普通重叠和占用网格重叠）
  bool has_trajectory_overlap = safety_monitor_debug.has_is_overlap() &&
                                safety_monitor_debug.is_overlap();
  bool has_occ_trajectory_overlap = safety_monitor_debug.has_is_overlap_occ() &&
                                    safety_monitor_debug.is_overlap_occ();
  bool has_planner_sway = safety_monitor_debug.has_is_sway() &&
                          safety_monitor_debug.is_sway();
  bool has_planner_crosslane = safety_monitor_debug.has_is_crosslane() &&
                            safety_monitor_debug.is_crosslane();

  // ----- 处理普通轨迹重叠风险 -----
  if (has_trajectory_overlap) {
    if (trajectory_overlap_risk_start_ms_ <= 0.0) {
      trajectory_overlap_risk_start_ms_ = now_ms;
    }
  } else {
    trajectory_overlap_risk_start_ms_ = 0.0;
  }

  bool report_trajectory_overlap = has_trajectory_overlap &&
      (now_ms - trajectory_overlap_risk_start_ms_) >= trajectory_overlap_risk_hold_ms_;

  ReportAlarmOnStateChange(report_trajectory_overlap,
                           kTrajectoryOverlapAlarmName,
                           BuildOverlapMessage("Trajectory", "risk detected"),
                           BuildOverlapMessage("Trajectory", "risk cleared"),
                           &trajectory_overlap_risk_alarm_active_);

  // ----- 处理占用网格（OCC）轨迹重叠风险 -----
  if (has_occ_trajectory_overlap) {
    if (occ_trajectory_overlap_risk_start_ms_ <= 0.0) {
      occ_trajectory_overlap_risk_start_ms_ = now_ms;
    }
  } else {
    occ_trajectory_overlap_risk_start_ms_ = 0.0;
  }

  bool report_occ_trajectory_overlap = has_occ_trajectory_overlap &&
      (now_ms - occ_trajectory_overlap_risk_start_ms_) >= occ_trajectory_overlap_risk_hold_ms_;

  ReportAlarmOnStateChange(report_occ_trajectory_overlap,
                           kOccTrajectoryOverlapAlarmName,
                           BuildOverlapMessage("OCC trajectory", "risk detected"),
                           BuildOverlapMessage("OCC trajectory", "risk cleared"),
                           &occ_trajectory_overlap_risk_alarm_active_);

  // ===== Planner Sway Error 诊断 =====
  if (has_planner_sway) {
    if (planner_sway_error_start_ms_ <= 0.0) {
      planner_sway_error_start_ms_ = now_ms;
    }
  } else {
    planner_sway_error_start_ms_ = 0.0;
  }

  bool report_planner_sway = has_planner_sway &&
      (now_ms - planner_sway_error_start_ms_) >= planner_sway_error_hold_ms_;

  ReportAlarmOnStateChange(report_planner_sway,
                           kPlannerSwayAlarmName,
                           BuildPlannerMessage("sway", "risk detected"),
                           BuildPlannerMessage("sway", "risk cleared"),
                           &planner_sway_error_alarm_active_);

  // ===== Planner Crosslane Error 诊断 =====
  if (has_planner_crosslane) {
      if (planner_crosslane_error_start_ms_ <= 0.0) {
        planner_crosslane_error_start_ms_ = now_ms;
      }
  } else {
    planner_crosslane_error_start_ms_ = 0.0;
  }

  bool report_planner_crosslane = has_planner_crosslane &&
      (now_ms - planner_crosslane_error_start_ms_) >= planner_crosslane_error_hold_ms_;

  ReportAlarmOnStateChange(report_planner_crosslane,
                           kPlannerCrosslaneAlarmName,
                           BuildPlannerMessage("crosslane", "risk detected"),
                           BuildPlannerMessage("crosslane", "risk cleared"),
                           &planner_crosslane_error_alarm_active_);
  return true;
}

}  // namespace safety
}  // namespace deepway