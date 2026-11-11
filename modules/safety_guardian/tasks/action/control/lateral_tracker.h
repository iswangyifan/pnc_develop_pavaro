/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_CONTROL_LATERAL_TRACKER_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_CONTROL_LATERAL_TRACKER_H_

#include <memory>

#include "common/action/trajectory_tracking_control.h"
#include "common/action/trajectory_response.h"
#include "common/config/safety_guardian_config.h"
#include "common/filter/digital_filter.h"
#include "common/filter/mean_filter.h"
#include "common/frame/frame.h"
#include "common/math/interpolation_1d.h"
#include "common/math/interpolation_1d_linear.h"
#include "common/math/interpolation_2d.h"
#include "stanley_controller_conf.pb.h"

namespace deepway {
namespace safety_guardian {

class LateralTracker {
 public:
  TrajectoryTrackingControl Evaluate(
      const Frame& frame,
      const SelectedTrajectory& trajectory,
      const LateralEscapeConfig& escape_config,
      const ElkaConfig& elka_config = ElkaConfig{});

  bool Init(const deepway::control::StanleyControllerConf& conf);
  void Reset();

 private:
  bool EnsureInitialized(const Frame& frame,
                         const LateralEscapeConfig& escape_config);
  void InitFilters();
  bool LoadGainSchedulers(
      const deepway::control::StanleyControllerConf& conf);
  double PidControl(double error);
  void ResetPid();
  double YawRatePidControl(double error);
  void ResetYawRatePid();
  double ComputeYawRateFeedbackDeg(double speed_mps, double speed_kph,
                                   double yaw_rate_radps, double kappa,
                                   double max_abs_kappa, double wheelbase_m,
                                   double steer_ratio, double current_steer_deg,
                                   double vehicle_mass_kg,
                                   TrajectoryTrackingControl* debug);
  double ComputeSteerDerivativeFeedbackDeg(const Frame& frame);
  double ComputeEffectiveWheelbaseM(double geometric_wheelbase_m,
                                    double speed_mps,
                                    double vehicle_mass_kg) const;

  bool initialized_ = false;
  deepway::control::StanleyControllerConf conf_;

  double ts_ = 0.01;
  double minimum_speed_protection_ = 3.0;
  int cutoff_freq_ = 10;

  pnc::DigitalFilter digital_filter_;
  std::unique_ptr<pnc::Interpolation2D> lat_err_interpolation_;
  std::unique_ptr<pnc::Interpolation2D> preview_time_interpolation_;
  std::unique_ptr<pnc::Interpolation1D> heading_err_interpolation_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_angle_limit_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_rate_limit_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> heading_steer_limit_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> lateral_error_input_limit_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> steer_derivative_limit_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> yaw_rate_err_gain_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> yaw_rate_steer_limit_table_;
  std::unique_ptr<pnc::Interpolation1DLinear> k_delta_table_;

  bool enable_yaw_rate_feedback_ = false;
  bool enable_curvature_feedforward_ = false;
  double curvature_feedforward_preview_time_ = 0.5;
  double curvature_feedforward_wheel_base_ = 0.0;
  pnc::MeanFilter yaw_rate_error_filter_;
  double yaw_rate_blend_weight_ = 0.0;
  bool yaw_rate_integrator_enabled_ = true;
  double yaw_rate_kp_ = 0.7;
  double yaw_rate_ki_ = 0.3;
  double yaw_rate_kd_ = 0.0;
  double yaw_rate_integrator_saturation_ = 0.006;
  double yaw_rate_integral_ = 0.0;
  bool yaw_rate_first_pid_hit_ = true;
  double yaw_rate_previous_error_ = 0.0;
  double yaw_rate_previous_output_ = 0.0;

  bool integrator_enabled_ = true;
  double kp_ = 0.0;
  double ki_ = 0.07;
  double kd_ = 0.0;
  double integrator_saturation_ = 1.0;
  double integral_ = 0.0;
  bool first_pid_hit_ = true;
  double previous_pid_error_ = 0.0;
  double previous_pid_output_ = 0.0;

  bool has_previous_command_ = false;
  double previous_timestamp_sec_ = 0.0;
  double previous_steering_deg_ = 0.0;
  double pre_steer_percentage_ = 0.0;
  double kd_steer_ = 0.2;
  bool has_previous_measured_steer_ = false;
  double previous_measured_steer_deg_ = 0.0;
  double steer_angle_not_move_threshold_ = 0.15;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_CONTROL_LATERAL_TRACKER_H_
