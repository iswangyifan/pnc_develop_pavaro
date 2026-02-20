/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_STEERING_OFFSET_ESTIMATOR_H_
#define CONTROL_COMMON_STEERING_OFFSET_ESTIMATOR_H_

#include <cmath>
#include <deque>
#include <vector>

#include "common/cybernetics/continuous_system.h"
#include "common/filter/second_order_lowpass_filter.h"
#include "common/local_view.h"
#include "common/math/interpolation_1d_linear.h"
#include "common/truck_state/truck_state_provider.h"
#include "control.pb.h"
#include "localization.pb.h"

namespace deepway {
namespace control {

class SteeringOffsetEstimator {
 public:
  SteeringOffsetEstimator(const int average_num, const double vel_thres,
                          const double steer_thres, const double offset_limit);
  ~SteeringOffsetEstimator() = default;

  double SteeringOffset() const;
  void UpdateSteeringOffset(
      const std::shared_ptr<pnc::Localization> localization,
      const double steering);
  bool Init();
  double UpdateSteeringOffsetTwo(const LocalView& local_view,
                               ControlCommand* const cmd);
  double MeanSteeringOffset(const std::shared_ptr<pnc::Localization> localization,
      const double steering);

 private:
  bool EstimateYawRateModel();

 private:
  // parameters
  double wheel_base_ = 5.175;
  int average_num_ = 1000;
  double update_vel_threshold_ = 13.88;
  double update_steer_threshold_ = 0.02;
  double offset_limit_ = 0.01;

  uint32_t run_count_ = 0;
  double time_diff_s_ = 0.0;
  double timestamp_last_ = 0.0;

  LocalView local_view_;
  ControlCommand* control_command_;
  pnc::SecondOrderLowPassFilter ay_filter_;
  pnc::SecondOrderLowPassFilter yaw_rate_filter_;
  pnc::SecondOrderLowPassFilter yaw_rate_filter1_;

  // yaw rate model
  std::unique_ptr<pnc::Interpolation1DLinear> roll_gain_v_interpolation_;
  std::unique_ptr<pnc::Interpolation1DLinear> roll_gain_interpolation_;

  double yaw_rate_debug_ = 0.0;
  double yaw_rate_sim_dynamic_debug_ = 0.0;
  double yaw_rate_sim_kinetic_debug_ = 0.0;
  bool use_dynamics_model_ = false;

  double steer_ratio_ = 24.85;
  double k_v_ = 0.012;
  // 短时矫正
  double sum_wheel_angle_offset_short_ = 0;
  double wheel_angle_offset_short_ = 0;
  std::deque<double> deque_wheel_angle_offset_short_;
  // 长时矫正
  double sum_wheel_angle_offset_long_ = 0;
  double wheel_angle_offset_long_ = 0;
  std::deque<double> deque_wheel_angle_offset_long_;

  std::shared_ptr<pnc::SystemModel> yaw_rate_dynamics_;
  bool use_dynamics_model = false;  // true, false

  // results
  std::deque<double> steering_offset_storage_;
  double steering_offset_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_STEERING_OFFSET_ESTIMATOR_H_
