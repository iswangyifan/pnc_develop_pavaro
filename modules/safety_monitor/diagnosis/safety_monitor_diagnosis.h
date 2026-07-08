/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_MONITOR_DIAGNOSIS_H_
#define SAFETY_MONITOR_DIAGNOSIS_H_

#include <memory>
#include <string> 
#include "common/local_view.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class safetymonitorDiagnosis {
 public:
  // 处理函数，接收 SafetyOutput 消息（shared_ptr）
  bool Proc(const std::shared_ptr<deepway::pnc::SafetyOutput>& safety_output);

 private:
  // 上报告警状态变化（边缘触发）
  void ReportAlarmOnStateChange(bool has_risk,
                                const std::string& alarm_name,
                                const std::string& trigger_message,
                                const std::string& restore_message,
                                bool* alarm_active);

  // 轨迹重叠风险上报延迟（毫秒），避免瞬时误报
  double trajectory_overlap_risk_hold_ms_ = 200.0;
  double occ_trajectory_overlap_risk_hold_ms_ = 200.0;
  double planner_sway_error_hold_ms_ = 200.0;
  double planner_crosslane_error_hold_ms_ = 200.0;

  // 各风险状态开始时间（毫秒），0 表示未激活
  double trajectory_overlap_risk_start_ms_ = 0.0;
  double occ_trajectory_overlap_risk_start_ms_ = 0.0;
  double planner_sway_error_start_ms_ = 0.0;
  double planner_crosslane_error_start_ms_ = 0.0;

  // 告警是否已上报（用于边缘触发）
  bool trajectory_overlap_risk_alarm_active_ = false;
  bool occ_trajectory_overlap_risk_alarm_active_ = false;
  bool planner_sway_error_alarm_active_ = false;
  bool planner_crosslane_error_alarm_active_ = false;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_MONITOR_DIAGNOSIS_H_