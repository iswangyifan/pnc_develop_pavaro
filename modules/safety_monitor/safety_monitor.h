/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_MONITOR_SAFETY_MONITOR_H_
#define SAFETY_MONITOR_SAFETY_MONITOR_H_

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "safety_monitor_config.pb.h"
#include "diagnosis/safety_monitor_diagnosis.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class SafetyMonitor {
 public:
  SafetyMonitor() = default;
  ~SafetyMonitor() = default;

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, pnc::SafetyOutput* const safety);

 private:
  bool CheckInput();
  bool CheckPlanningTrajectory(pnc::SafetyOutput* const safety);
  bool CheckOccPlanningTrajectory(pnc::SafetyOutput* const safety);
  bool CheckPlanningPlannerSway(pnc::SafetyOutput* const safety);
  bool CheckPlanningPlannerCrosslane(pnc::SafetyOutput* const safety);
  bool CheckInsufficientBrakingCapacity(pnc::SafetyOutput* const safety);
  bool CheckSlipperyRoadCondition(pnc::SafetyOutput* const safety);
  bool CheckVehicleRolloverCondition(pnc::SafetyOutput* const safety);
  bool CheckVehicleDriftingCondition(pnc::SafetyOutput* const safety);
  bool CheckVehicleHardSteeringCondition(pnc::SafetyOutput* const safety);

  // 轨迹偏差监控
  bool CheckTrajectoryDeviation(pnc::SafetyOutput* const safety);
  bool CheckCurrentPointDeviation(pnc::SafetyOutput* const safety);  // 当前点检查
  bool CheckFuturePointDeviation(pnc::SafetyOutput* const safety);   // 未来点检查
  bool CheckHistoryPointDeviation(pnc::SafetyOutput* const safety);  // 历史点检查

  void FillHeader(pnc::SafetyOutput* const safety);
  bool IsHNPStatusReady();

  void InformationStatistics(pnc::SafetyOutput* const safety);

  bool KeepActiveWithHold(bool is_active, double* start_time_ms);

 private:
  uint32_t sequence_num_ = 0;
  SafetyMonitorConfig config_;
  LocalView local_view_;
  safetymonitorDiagnosis safetymonitordiagnosis_;

  double wheel_base_tractor_ = 5.0;
  double relative_time_ = 0.0;

  bool is_overlap_ = false;
  bool is_overlap_occ_ = false;
  uint32_t is_overlap_timer_ = 0;
  uint32_t is_overlap_occ_timer_ = 0;
  double active_start_time_ms_ = 0.0;
  double active_occ_start_time_ms_ = 0.0;
  double active_sway_start_time_ms_ = 0.0;
  double active_sway_brake_start_time_ms_ = 0.0;
  double active_crosslane_start_time_ms_ = 0.0;
  double active_slippery_start_time_ms_ = 0.0;
  double active_braking_start_time_ms_ = 0.0;
  double active_rollover_start_time_ms_ = 0.0;
  double active_drifting_start_time_ms_ = 0.0;
  double active_hard_steering_start_time_ms_ = 0.0;
  double active_deviation_start_time_ms_ = 0.0;

  bool is_first_hit_ = true;
  bool vehicle_mass_estimated_flg_ = false;
  uint32_t vehicle_mass_estimated_timer_ = 0;
  uint32_t insufficient_braking_timer_ = 0;

  uint32_t high_speed_wiper_timer_ = 0;

  uint32_t vehicle_rollover_timer_ = 0;

  uint32_t front_left_slip_rate_timer_ = 0;
  uint32_t front_right_slip_rate_timer_ = 0;
  uint32_t rear_left_slip_rate_timer_ = 0;
  uint32_t rear_right_slip_rate_timer_ = 0;

  uint32_t vehicle_drifting_timer_ = 0;
  uint32_t vehicle_hard_steering_timer_ = 0;

  double last_occ_x_ = 0.0;
  double last_occ_y_ = 0.0;

  uint32_t control_monitor_timer_ = 0;

  pnc::SafetyOutput::RiskLevel last_risk_level_ = pnc::SafetyOutput::NO_RISK;
  // pnc::SafetyOutput::RiskType last_risk_type_ =
  // pnc::SafetyOutput::NO_RISK_TYPE;

  uint32_t check_planning_trajectory_warning_count_ = 0;
  uint32_t check_occ_planning_trajectory_warning_count_ = 0;
  uint32_t check_vehicle_rollover_warning_count_ = 0;
  uint32_t check_vehicle_drifting_warning_count_ = 0;
  uint32_t check_insufficient_braking_warning_count_ = 0;
  uint32_t check_slippery_warning_count_ = 0;
  uint32_t check_planning_planner_sway_error_count_ = 0;
  uint32_t check_planning_planner_sway_brake_count_ = 0;
  uint32_t check_planning_planner_crosslane_error_count_ = 0;
  uint32_t check_planning_trajectory_deviate_count_ = 0;
  uint32_t check_vehicle_hard_steering_warning_count_ = 0;
  uint32_t check_unknown_type_count_ = 0;

  bool vehicle_in_toll_station_ = false;

  // PlannerSway
  struct SwayEvent {
    double timestamp;
  };
  std::vector<SwayEvent> sway_events_;   // 存储摆动事件时间戳
  double last_left_exceed_time_ = 0.0;   // 上一次左转超过阈值的时间
  double last_right_exceed_time_ = 0.0;  // 上一次右转超过阈值的时间
  int current_sway_state_ = 0;           // 0:无方向, 1:左转超阈值, 2:右转超阈值

  // PlannerCrosslane
  uint32_t cross_lane_continuous_counter_ = 0;   // 连续压线计数（每帧+1，不压线清零）
  std::vector<double> cross_lane_history_;       // 记录最近压线的时间戳（秒）

  // 轨迹偏差监控相关
  struct TrajectorySnapshot {double timestamp;                            // 快照时间戳
    std::vector<pnc::TrajectoryPoint> trajectory; // 轨迹点
    pnc::PathPoint ego_pose;                     // 当时车辆位姿
  };
  std::deque<TrajectorySnapshot> trajectory_history_;  // 历史轨迹缓存队列
  
  // 偏差检查结果
  bool current_point_deviation_exceeded_ = false;
  bool future_point_deviation_exceeded_ = false;
  bool history_point_deviation_exceeded_ = false;
  
  // 连续超限计数（用于防抖）
  uint32_t current_point_exceed_counter_ = 0;
  uint32_t future_point_exceed_counter_ = 0;
  uint32_t history_point_exceed_counter_ = 0;

};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_MONITOR_SAFETY_MONITOR_H_
