/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_
#define CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_

#include "common/filter/first_order_lowpass_filter.h"
#include "common/leadlag_controller.h"
#include "common/math/interpolation_1d_linear.h"
#include "common/math/math_utils.h"
#include "common/steering_offset_estimator.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "tasks/task.h"

namespace deepway {
namespace control {
class SteerAngleOptimizer : public Task {
 public:
  SteerAngleOptimizer(const pnc::TaskConfig& config,
                      const std::shared_ptr<DependencyInjector>& injector);
  ~SteerAngleOptimizer();
  bool Execute(const LocalView& local_view, ControlCommand* const cmd) override;

  bool Init(const pnc::TaskConfig& config) override;
  void Reset() override;

 private:
  bool LoadSteerLimitTable();
  double ApplyStopVariableFilter(const double target_steer_angle,
                                 const double initial_steer_angle,
                                 const bool stop_flg,
                                 const bool use_stop_min_alpha);

 private:
  SteerAngleOptimizerConfig config_;

  double steer_ratio_;
  double steer_single_direction_max_degree_;
  double max_steer_degree_;
  double max_steer_rate_;
  pnc::TruckConfig truck_param_;

  pnc::FirstOrderLowPassFilter steer_angle_filter_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_angle_limit_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_rate_limit_table_;

  LeadlagController leadlag_controller_;

  double pre_steering_angle_ = 0.0;

  bool first_frame_ = true;
  bool stop_filter_initialized_ = false;
  double stop_filter_alpha_ = 0.0;
  double stop_filter_steering_angle_ = 0.0;

  double previous_sim_steering_ = 0.0;

  bool enable_steering_offset_ = false;
  std::shared_ptr<SteeringOffsetEstimator> steering_offset_estimator_ = nullptr;
  bool is_eps_alarm_start_ = false;
  double eps_alarm_start_time_ = 0.0;

  // zjc@20260721: Add debug info 
  google::protobuf::Map<std::string, double>* nv_ptr_ = nullptr;
  
  // zjc@20260721: Optimize steering limit by speed
  double wheel_base_ = 0.0;

  // zjc@20260817: Add steering angle step limit when safety control exit
  bool prev_emergency_steering_required_ = false;
  double prev_emergency_steering_angle_ = 0.0;
  int safety_exit_limit_frame_cnt_ = 0;

  // zjc@20260818: After re-planning, the steering is no longer locked even stopping
  bool is_need_to_release_steering_ = false;
  int release_steering_cnt_ = 0;
  // 当前控制指令请求的方向盘角度与实际方向盘角度的差值（方向盘deg）
  double real_steering_angle_error_ = 0.0;

  // zjc@20261105 Steering rate limit during emergency braking
  int cmd_emergency_braking_cnt_ = 0;
  int aeb_emergency_braking_cnt_ = 0;

};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_
