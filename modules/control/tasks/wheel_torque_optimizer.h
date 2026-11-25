/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_
#define CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_

#include <deque>

#include "common/filter/first_order_lowpass_filter.h"
#include "common/filter/second_order_lowpass_filter.h"
#include "common/math/interpolation_2d.h"
#include "common/trajectory_analyzer.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "tasks/task.h"

#include "common/kalman_filter.h"

namespace deepway {
namespace control {
class WheelTorqueOptimizer : public Task {
 public:
  WheelTorqueOptimizer(const pnc::TaskConfig& config,
                       const std::shared_ptr<DependencyInjector>& injector);
  ~WheelTorqueOptimizer();
  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

 private:
  void InitFilters();
  void InitKalmanFilter();
  void CalculateCommandByPathRemain(LongitudinalDebug* const debug,
                                    double* const acceleration_cmd);
  void GetPathRemain(LongitudinalDebug* const debug);

  double InverseLongitudinalModel(LongitudinalDebug* const debug,
                                  const LocalView& local_view,
                                  const double& acceleration_cmd);
  void CalculateGearPositionCommand(const LocalView& local_view,
                                    ControlCommand* const cmd);
  bool LoadScheduler();

 private:
  WheelTorqueOptimizerConfig config_;
  pnc::TruckConfig truck_param_;

  const planning::ADCTrajectory* trajectory_message_ = nullptr;
  double previous_acceleration_cmd_ = 0.0;
  double previous_acceleration_cmd2_ = 0.0;
  double previous_wheel_torque_cmd_ = 0.0;
  int start_control_counter_ = 0;
  bool last_stop_flag_ = 0;

  TrajectoryAnalyzer trajectory_analyzer_;
  double path_remain_;
  double preview_speed_reference_;
  double preview_acceleration_reference_;
  double previous_sim_acc_ = 0.0;

  pnc::TrajectoryPoint preview_point_;

  pnc::SecondOrderLowPassFilter brake_filter_;
  pnc::SecondOrderLowPassFilter acceleration_filter_;
  pnc::MeanFilter acceleration_mean_filter_;
  pnc::SecondOrderLowPassFilter wheel_torque_filter_;
  pnc::SecondOrderLowPassFilter pitch_angle_filter_;

  bool full_stop_ = false;
  uint32_t enter_full_stop_count_ = 0;
  uint32_t quit_full_stop_count_ = 0;
  double acceleration_cmd_kinematic_ = 0.0;
  int vehicle_acceleration_count_ = 0;
  int vehicle_deceleration_count_ = 0;

  // acceleration switch to deceleration
  int count_acc2dec_ = 0;
  // deceleration switch to acceleration
  int count_dec2acc_ = 0;

  double pre_current_control_time_ = 0.0;
  std::unique_ptr<pnc::Interpolation2D> resistance_force_interpolation_;

  double pre_acceleration_cmd_ = 0.0;
  double previous_brake_acceleration_cmd_ = 0.0;

  // kalman filter
  KalmanFilter torque_kalman_filter_;
  bool is_torque_observer_initialized_ = false;

  KalmanFilter acc_kalman_filter_;
  bool is_acc_observer_initialized_ = false;

  bool flag_use_ebs_brake_ = false;
  bool ebs_brake_was_active_ = false;
  double ebs_active_time_ = 0.0;
  bool is_in_lane_break_hold_mode_ = false;
  bool speed_exit_hold_condition_ = false;
  double slope_stop_enter_time_ = 0.0;
  double slope_stop_exit_time_ = 0.0;  // 退出坡停时刻，起步阶段防抖
  bool slope_stop_epb_applied_ = false;
  bool slope_stop_epb_release_pending_ = false;
  double slope_stop_epb_feedback_time_ = 0.0;
  bool slope_stop_epb_hold_active_ = false;
  double planning_epb_apply_time_ = 0.0;
  bool emergency_brake_active_ = false;
  double emergency_brake_start_time_ = 0.0;

  pnc::EpbRequest epb_request_ = pnc::EpbRequest::INVALID;
  pnc::BrakeInfo::EpbStatus last_epb_feedback_ =
      pnc::BrakeInfo::PROPORTIONAL_BRAKING;

  bool flag_use_negative_torque_ = true;
  
  // Deceleration feedback PI controller state
  double decel_error_integral_ = 0.0;
  double filtered_acc_ = 0.0;
  bool filtered_acc_initialized_ = false;
  bool is_decel_feedback_enabled = false;

  // 执行器延时补偿：存储历史加速度指令的环形缓冲区
  std::deque<double> accel_cmd_history_;

  uint16_t theshold_switching_stop_point_ = 5;

  // 停车点距离
  double stop_point_distance_remaining_ = 0.0;
  double min_stop_distance_ = 0.0;

  // 可视化调试数据
  google::protobuf::Map<std::string, double>* nv_ptr_ = nullptr;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_WHEEL_TORQUE_OPTIMIZER_H_
