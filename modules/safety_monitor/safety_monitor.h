/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_MONITOR_SAFETY_MONITOR_H_
#define SAFETY_MONITOR_SAFETY_MONITOR_H_

#include <memory>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "safety_monitor_config.pb.h"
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

  bool CheckInsufficientBrakingCapacity(pnc::SafetyOutput* const safety);
  bool CheckSlipperyRoadCondition(pnc::SafetyOutput* const safety);
  bool CheckVehicleRolloverCondition(pnc::SafetyOutput* const safety);
  bool CheckVehicleDriftingCondition(pnc::SafetyOutput* const safety);

  void FillHeader(pnc::SafetyOutput* const safety);
  bool IsHNPStatusReady();

  void InformationStatistics(pnc::SafetyOutput* const safety);

 private:
  uint32_t sequence_num_ = 0;
  SafetyMonitorConfig config_;
  LocalView local_view_;

  double wheel_base_tractor_ = 5.0;
  double relative_time_ = 0.0;
  double last_relative_time_ = -1.0;

  bool is_overlap_ = false;
  bool is_overlap_occ_ = false;
  uint32_t is_overlap_occ_timer_ = 0;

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

  double last_path_point_x_ = 0;
  uint32_t vehicle_drifting_timer_ = 0;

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
  uint32_t check_unknown_type_count_ = 0;

  bool vehicle_in_toll_station_ = false;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_MONITOR_SAFETY_MONITOR_H_
