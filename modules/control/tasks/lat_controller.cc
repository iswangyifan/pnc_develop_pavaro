/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lat_controller.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "common/control_gflags.h"
#include "common/logger.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace control {

namespace {
constexpr double kRadToDeg = 180.0 / M_PI;
// zjc@20261110 Keep steer_ratio consistent with the configuration file
constexpr double kRadToSteerDeg = kRadToDeg * 24.85;
constexpr double kCartesianMpcSteerWheelBoundDeg = 1000.0;

std::string SerializeDoubleVector(const std::vector<double>& values,
                                  const double scale = 1.0,
                                  const int precision = 6) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  for (size_t i = 0; i < values.size(); ++i) {
    oss << values[i] * scale;
    if (i + 1 < values.size()) {
      oss << ';';
    }
  }
  return oss.str();
}

std::string SerializeControlComponentVector(
    const std::vector<double>& controls,
    const int control_dim,
    const int component_index,
    const double scale = 1.0,
    const int precision = 6) {
  if (control_dim <= 0 || component_index < 0 || component_index >= control_dim) {
    return "";
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  bool first = true;
  for (size_t i = static_cast<size_t>(component_index); i < controls.size();
       i += static_cast<size_t>(control_dim)) {
    if (!first) {
      oss << ';';
    }
    first = false;
    oss << controls[i] * scale;
  }
  return oss.str();
}

std::string SerializeVectorXdComponentVector(
    const std::vector<Eigen::VectorXd>& values,
    const int component_index,
    const double scale = 1.0,
    const int precision = 6) {
  if (component_index < 0) {
    return "";
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  bool first = true;
  for (const auto& vec : values) {
    if (component_index >= vec.size()) {
      continue;
    }
    if (!first) {
      oss << ';';
    }
    first = false;
    oss << vec(component_index) * scale;
  }
  return oss.str();
}

std::string SerializeTrajectoryPoints(
    const std::vector<pnc::TrajectoryPoint>& points,
    const int precision = 6) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& point = points[i];
    oss << point.path_point().x() << '|'
        << point.path_point().y() << '|'
        << point.path_point().theta() << '|'
        << point.path_point().kappa() << '|'
        << point.v() << '|'
        << point.relative_time();
    if (i + 1 < points.size()) {
      oss << ';';
    }
  }
  return oss.str();
}

std::string SerializeTrajectoryPointsWithSpeedFloor(
    const std::vector<pnc::TrajectoryPoint>& points,
    const double speed_floor,
    const int precision = 6) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& point = points[i];
    oss << point.path_point().x() << '|'
        << point.path_point().y() << '|'
        << point.path_point().theta() << '|'
        << point.path_point().kappa() << '|'
        << std::max(speed_floor, point.v()) << '|'
        << point.relative_time();
    if (i + 1 < points.size()) {
      oss << ';';
    }
  }
  return oss.str();
}

double ComputeArcLengthFromTrajectoryPoints(
    const std::vector<pnc::TrajectoryPoint>& points) {
  if (points.size() < 2) {
    return 0.0;
  }
  double arc_len = 0.0;
  for (size_t i = 1; i < points.size(); ++i) {
    const double dx =
        points[i].path_point().x() - points[i - 1].path_point().x();
    const double dy =
        points[i].path_point().y() - points[i - 1].path_point().y();
    arc_len += std::hypot(dx, dy);
  }
  return arc_len;
}

std::string SerializePredictedXyTrajectory(
    const std::vector<double>& predicted_state,
    const int state_size,
    const int precision = 6) {
  if (state_size <= 0 || predicted_state.empty()) {
    return "";
  }
  const size_t horizon = predicted_state.size() / static_cast<size_t>(state_size);
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  for (size_t i = 0; i < horizon; ++i) {
    const size_t base = i * static_cast<size_t>(state_size);
    const double x = predicted_state[base + 0];
    const double y = predicted_state[base + 1];
    const double v = state_size > 2 ? predicted_state[base + 2] : 0.0;
    const double phi = state_size > 3 ? predicted_state[base + 3] : 0.0;
    oss << x << '|' << y << '|' << phi << '|' << v;
    if (i + 1 < horizon) {
      oss << ';';
    }
  }
  return oss.str();
}

double ComputeArcLengthFromPredictedXyTrajectory(
    const std::vector<double>& predicted_state,
    const int state_size) {
  if (state_size <= 0 ||
      predicted_state.size() < static_cast<size_t>(state_size * 2)) {
    return 0.0;
  }
  const size_t horizon = predicted_state.size() / static_cast<size_t>(state_size);
  double arc_len = 0.0;
  for (size_t i = 1; i < horizon; ++i) {
    const size_t prev_base = (i - 1) * static_cast<size_t>(state_size);
    const size_t curr_base = i * static_cast<size_t>(state_size);
    const double dx = predicted_state[curr_base + 0] - predicted_state[prev_base + 0];
    const double dy = predicted_state[curr_base + 1] - predicted_state[prev_base + 1];
    arc_len += std::hypot(dx, dy);
  }
  return arc_len;
}

std::string SerializeErrorPredictedTrajectory(
    const std::vector<double>& predicted_state,
    const std::vector<pnc::TrajectoryPoint>& reference_trajectory,
    const int state_size,
    const int precision = 6) {
  if (state_size <= 0 || predicted_state.empty() || reference_trajectory.empty()) {
    return "";
  }
  const size_t horizon = std::min(
      predicted_state.size() / static_cast<size_t>(state_size),
      reference_trajectory.size());

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  for (size_t i = 0; i < horizon; ++i) {
    const size_t base = i * static_cast<size_t>(state_size);
    const double e_y = predicted_state[base + 0];
    const double e_theta = state_size > 1 ? predicted_state[base + 1] : 0.0;

    const auto& ref = reference_trajectory[i].path_point();
    const double theta_ref = ref.theta();
    const double x_ref = ref.x();
    const double y_ref = ref.y();
    const double x = x_ref - std::sin(theta_ref) * e_y;
    const double y = y_ref + std::cos(theta_ref) * e_y;
    const double theta = pnc::NormalizeAngle(theta_ref + e_theta);
    const double v = reference_trajectory[i].v();

    oss << x << '|' << y << '|' << theta << '|' << v;
    if (i + 1 < horizon) {
      oss << ';';
    }
  }
  return oss.str();
}

std::string SerializeErrorControlProjectedTrajectory(
    const std::vector<double>& error_control_cmd,
    const std::vector<double>& error_predicted_state,
    const std::vector<pnc::TrajectoryPoint>& error_reference_trajectory,
    const int error_state_size,
    const double wheel_base,
    const double mpc_ts,
    const double steering_tau,
    const double initial_delta,
    const double max_steer_degree,
    const int prediction_horizon,
    double* const arc_length_m,
    const int precision = 6) {
  if (wheel_base <= 1e-6 || mpc_ts <= 1e-6 || steering_tau <= 1e-6 ||
      prediction_horizon < 0) {
    return "";
  }

  const int horizon = std::min(
      prediction_horizon + 1,
      static_cast<int>(error_reference_trajectory.size()));
  if (horizon <= 0) {
    return "";
  }
  std::vector<double> speed_seq(static_cast<size_t>(horizon), 2.0);
  for (int i = 0; i < horizon; ++i) {
    speed_seq[static_cast<size_t>(i)] =
        std::max(2.0, error_reference_trajectory[static_cast<size_t>(i)].v());
  }

  // Align error2xy_pred start with error_pred start in Cartesian.
  // error_pred state is [e_y, e_theta, delta, ...], projected by error_ref[0].
  double x = pnc::TruckStateProvider::tractor_x();
  double y = pnc::TruckStateProvider::tractor_y();
  double phi = pnc::TruckStateProvider::tractor_heading();
  if (error_state_size > 0 &&
      error_predicted_state.size() >= static_cast<size_t>(error_state_size)) {
    const auto& ref0 = error_reference_trajectory.front().path_point();
    const double e_y0 = error_predicted_state[0];
    const double e_theta0 = error_state_size > 1 ? error_predicted_state[1] : 0.0;
    x = ref0.x() - std::sin(ref0.theta()) * e_y0;
    y = ref0.y() + std::cos(ref0.theta()) * e_y0;
    phi = pnc::NormalizeAngle(ref0.theta() + e_theta0);
  }
  double delta = pnc::Clamp(initial_delta, -max_steer_degree, max_steer_degree);
  double v_state = speed_seq[0];

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision);
  double arc_len = 0.0;
  for (int i = 0; i < horizon; ++i) {
    oss << x << '|' << y << '|' << phi << '|' << speed_seq[static_cast<size_t>(i)];
    if (i + 1 < horizon) {
      oss << ';';
    }

    if (i + 1 >= horizon) {
      continue;
    }

    const double v_ref = speed_seq[static_cast<size_t>(i)];
    const double v_ref_next = speed_seq[static_cast<size_t>(i + 1)];
    const double a_ref = (v_ref_next - v_ref) / mpc_ts;
    const auto& ref = error_reference_trajectory[static_cast<size_t>(i)].path_point();
    const double phi_ref = ref.theta();
    const double delta_ref = pnc::Clamp(
        std::atan(wheel_base * ref.kappa()),
        -max_steer_degree,
        max_steer_degree);
    const double cos_delta_ref_sq =
        std::cos(delta_ref) * std::cos(delta_ref);
    const double sec_delta_ref_sq =
        1.0 / std::max(1e-6, cos_delta_ref_sq);
    const double u_cmd = static_cast<size_t>(i) < error_control_cmd.size()
        ? pnc::Clamp(error_control_cmd[static_cast<size_t>(i)],
                     -max_steer_degree, max_steer_degree)
        : delta;

    const double x_next =
        x + mpc_ts * std::cos(phi_ref) * v_state
          + (-mpc_ts * v_ref * std::sin(phi_ref)) * phi
          + mpc_ts * v_ref * std::sin(phi_ref) * phi_ref;
    const double y_next =
        y + mpc_ts * std::sin(phi_ref) * v_state
          + (mpc_ts * v_ref * std::cos(phi_ref)) * phi
          - mpc_ts * v_ref * std::cos(phi_ref) * phi_ref;
    const double v_next = v_state + mpc_ts * a_ref;
    const double phi_next =
        phi + mpc_ts * std::tan(delta_ref) / wheel_base * v_state
            + mpc_ts * v_ref / wheel_base * sec_delta_ref_sq * delta
            - mpc_ts * v_ref / wheel_base * sec_delta_ref_sq * delta_ref;
    const double delta_next = delta + mpc_ts / steering_tau * (u_cmd - delta);

    arc_len += std::hypot(x_next - x, y_next - y);
    x = x_next;
    y = y_next;
    v_state = v_next;
    phi = pnc::NormalizeAngle(phi_next);
    delta = delta_next;
  }
  if (arc_length_m != nullptr) {
    *arc_length_m = arc_len;
  }
  return oss.str();
}
}  // namespace

LatController::LatController(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector) 
    : Task(config, injector) {}

LatController::~LatController() {}

bool LatController::Init(const pnc::TaskConfig& config) {
  config_ = config.lat_controller_config();
  use_configured_wheel_base_xy_ = false;
  cartesian_lateral_error_input_limit_m_ = 0.0;
  enable_steer_heading_compensation_limit_ =
      config_.enable_steer_heading_compensation_limit();
  AINFO << "steer heading compensation limit [deg], enable="
        << enable_steer_heading_compensation_limit_
        << ", formula=max(ref_max_kappa_steer_deg * 0.3, 20.0)";

  loadTruckParameter();

  // mpc solver config
  mpc_ts_ = config_.solver_config().mpc_ts();
  prediction_horizon_ = config_.solver_config().prediction_horizon();
  control_horizon_ = config_.solver_config().control_horizon();
  prediction_horizon_xy_ = prediction_horizon_;
  control_horizon_xy_ = control_horizon_;

  // state:e_d, e_theta, control:delta
  state_size_ = 3;
  control_size_ = 1;
  matrix_ad_ = Eigen::MatrixXd::Identity(state_size_, state_size_);
  matrix_bd_ = Eigen::MatrixXd::Zero(state_size_, control_size_);
  matrix_wd_ = Eigen::VectorXd::Zero(state_size_);

  state_size_xy_ = 5;
  control_size_xy_ = 1;
  matrix_ad_xy_ = Eigen::MatrixXd::Identity(state_size_xy_, state_size_xy_);
  matrix_bd_xy_ = Eigen::MatrixXd::Zero(state_size_xy_, control_size_xy_);
  matrix_cd_xy_ = Eigen::VectorXd::Zero(state_size_xy_);

  // init value
  matrix_state_ = Eigen::VectorXd::Zero(state_size_);
  matrix_state_xy_ = Eigen::VectorXd::Zero(state_size_xy_);

  resample_trajectory_.resize(prediction_horizon_ + 1);
  resample_trajectory_xy_.resize(prediction_horizon_xy_ + 1);
  predicted_trajectory_.resize(prediction_horizon_ + 1);
  matrix_a_vec_.resize(prediction_horizon_ + 1, matrix_ad_);
  matrix_b_vec_.resize(prediction_horizon_ + 1, matrix_bd_);
  matrix_wd_vec_.resize(prediction_horizon_ + 1, matrix_wd_);

  matrix_a_vec_xy_.resize(prediction_horizon_xy_ + 1, matrix_ad_xy_);
  matrix_b_vec_xy_.resize(prediction_horizon_xy_ + 1, matrix_bd_xy_);
  matrix_wd_vec_xy_.resize(prediction_horizon_xy_ + 1, matrix_cd_xy_);

  // load Initial Q R State
  LoadInitialQRState();

  // gainscheduler
  if (!LoadMpcGainScheduler()) {
    return false;
  }

  // mpc solver init, config may change by time
  mpc_solver_ = std::make_shared<MpcLatSolver>();
  mpc_solver_->Init(config_.solver_config(), matrix_q_, matrix_qf_, matrix_r_,
                    matrix_rd_, config_.delta_lat(), config_.delta_heading(),
                    config_.delta_lon(), config_.delta_speed(),
                    config_.delta_steer());

  matrix_q_xy_ = Eigen::MatrixXd::Zero(state_size_xy_, state_size_xy_);
  matrix_qf_xy_ = matrix_q_xy_;
  matrix_r_xy_ = Eigen::MatrixXd::Identity(control_size_xy_, control_size_xy_);
  matrix_rd_xy_ = matrix_r_xy_;

  matrix_q_xy_(0, 0) = config_.weight_lon_error();
  matrix_q_xy_(1, 1) = config_.weight_lat_error();
  matrix_q_xy_(2, 2) = config_.weight_speed_error();
  matrix_q_xy_(3, 3) = config_.weight_heading_error();
  matrix_q_xy_(4, 4) = config_.weight_steer_real();
  matrix_qf_xy_(0, 0) = config_.weight_lon_f();
  matrix_qf_xy_(1, 1) = config_.weight_lat_f();
  matrix_qf_xy_(2, 2) = config_.weight_speed_f();
  matrix_qf_xy_(3, 3) = config_.weight_heading_f();
  matrix_qf_xy_(4, 4) = config_.weight_steer_real_f();

  matrix_r_xy_(0, 0) = config_.weight_steer();
  matrix_rd_xy_(0, 0) = config_.weight_steer_rate();

  const auto& xy_config = config_.lat_controller_xy_config();
  if (config_.has_lat_controller_xy_config()) {
    if (xy_config.has_weight_lon_error()) {
      matrix_q_xy_(0, 0) = xy_config.weight_lon_error();
    }
    if (xy_config.has_weight_lat_error()) {
      matrix_q_xy_(1, 1) = xy_config.weight_lat_error();
    }
    if (xy_config.has_weight_speed_error()) {
      matrix_q_xy_(2, 2) = xy_config.weight_speed_error();
    }
    if (xy_config.has_weight_heading_error()) {
      matrix_q_xy_(3, 3) = xy_config.weight_heading_error();
    }
    if (xy_config.has_weight_lon_f()) {
      matrix_qf_xy_(0, 0) = xy_config.weight_lon_f();
    }
    if (xy_config.has_weight_lat_f()) {
      matrix_qf_xy_(1, 1) = xy_config.weight_lat_f();
    }
    if (xy_config.has_weight_speed_f()) {
      matrix_qf_xy_(2, 2) = xy_config.weight_speed_f();
    }
    if (xy_config.has_weight_heading_f()) {
      matrix_qf_xy_(3, 3) = xy_config.weight_heading_f();
    }
    if (xy_config.has_weight_steer()) {
      matrix_r_xy_(0, 0) = xy_config.weight_steer();
    }
    if (xy_config.has_weight_steer_rate()) {
      matrix_rd_xy_(0, 0) = xy_config.weight_steer_rate();
    }
    if (xy_config.has_prediction_horizon()) {
      prediction_horizon_xy_ = xy_config.prediction_horizon();
    }
    if (xy_config.has_control_horizon()) {
      control_horizon_xy_ = xy_config.control_horizon();
    }
    if (xy_config.has_run_both_mpc()) {
      run_both_mpc_ = xy_config.run_both_mpc();
    }
    if (xy_config.has_enable_steer_reference_cost()) {
      enable_xy_steer_reference_cost_ =
          xy_config.enable_steer_reference_cost();
    }
    if (xy_config.has_wheel_base_m()) {
      if (xy_config.wheel_base_m() > 1e-6) {
        wheel_base_xy_ = xy_config.wheel_base_m();
        // zjc@20260728: Add pointy_tractor parameters switch
        if(FLAGS_use_pointy_tractor_parameters) {
          wheel_base_xy_ += 2.0;
        }
        use_configured_wheel_base_xy_ = true;
      } else {
        AERROR << "Invalid cartesian wheel_base_m: "
               << xy_config.wheel_base_m()
               << ". Use truck wheel base instead.";
      }
    }
    if (xy_config.has_lateral_error_input_limit_m()) {
      cartesian_lateral_error_input_limit_m_ =
          std::max(0.0, xy_config.lateral_error_input_limit_m());
    }

    const auto* desc = xy_config.GetDescriptor();
    const auto* refl = xy_config.GetReflection();
    if (desc != nullptr && refl != nullptr) {
      if (const auto* field =
              desc->FindFieldByName("kCartesianEnterSpeed_mps")) {
        if (refl->HasField(xy_config, field)) {
          cartesian_enter_speed_mps_ =
              std::max(0.0, refl->GetDouble(xy_config, field));
        }
      }
      if (const auto* field =
              desc->FindFieldByName("kCartesianExitSpeed_mps")) {
        if (refl->HasField(xy_config, field)) {
          cartesian_exit_speed_mps_ =
              std::max(0.0, refl->GetDouble(xy_config, field));
        }
      }
    }
  }

  if (cartesian_exit_speed_mps_ < cartesian_enter_speed_mps_) {
    AERROR << "Invalid cartesian speed switch config: enter="
           << cartesian_enter_speed_mps_ << ", exit="
           << cartesian_exit_speed_mps_
           << ". Adjust exit to enter + 0.1 mps.";
    cartesian_exit_speed_mps_ = cartesian_enter_speed_mps_ + 0.1;
  }
  AINFO << "Cartesian speed switch [mps] enter=" << cartesian_enter_speed_mps_
        << ", exit=" << cartesian_exit_speed_mps_
        << ", run_both_mpc=" << run_both_mpc_
        << ", enable_steer_reference_cost="
        << enable_xy_steer_reference_cost_
        << ", wheel_base_m=" << wheel_base_xy_
        << ", wheel_base_override=" << use_configured_wheel_base_xy_
        << ", lateral_error_input_limit_m="
        << cartesian_lateral_error_input_limit_m_;

  if (prediction_horizon_xy_ <= 0) {
    AERROR << "Invalid cartesian prediction_horizon: "
           << prediction_horizon_xy_
           << ". Use error-model prediction_horizon: "
           << prediction_horizon_;
    prediction_horizon_xy_ = prediction_horizon_;
  }
  if (control_horizon_xy_ <= 0) {
    AERROR << "Invalid cartesian control_horizon: " << control_horizon_xy_
           << ". Use error-model control_horizon: "
           << control_horizon_;
    control_horizon_xy_ = control_horizon_;
  }
  if (control_horizon_xy_ > prediction_horizon_xy_) {
    AERROR << "Cartesian control_horizon > prediction_horizon, control="
           << control_horizon_xy_ << ", prediction=" << prediction_horizon_xy_
           << ". Clamp control_horizon to prediction_horizon.";
    control_horizon_xy_ = prediction_horizon_xy_;
  }
  AINFO << "Cartesian MPC horizons (prediction/control): "
        << prediction_horizon_xy_ << "/" << control_horizon_xy_;

  resample_trajectory_xy_.resize(prediction_horizon_xy_ + 1);
  matrix_a_vec_xy_.resize(prediction_horizon_xy_ + 1, matrix_ad_xy_);
  matrix_b_vec_xy_.resize(prediction_horizon_xy_ + 1, matrix_bd_xy_);
  matrix_wd_vec_xy_.resize(prediction_horizon_xy_ + 1, matrix_cd_xy_);

  matrix_q_xy_updated_ = matrix_q_xy_;
  matrix_qf_xy_updated_ = matrix_qf_xy_;
  matrix_r_xy_updated_ = matrix_r_xy_;
  matrix_rd_xy_updated_ = matrix_rd_xy_;

  MpcSolverConfig xy_solver_config = config_.solver_config();
  xy_solver_config.set_prediction_horizon(prediction_horizon_xy_);
  xy_solver_config.set_control_horizon(control_horizon_xy_);

  mpc_xy_solver_ = std::make_shared<MpcXySolver>();
  mpc_xy_solver_->Init(xy_solver_config, matrix_q_xy_, matrix_qf_xy_,
                       matrix_r_xy_, matrix_rd_xy_, config_.delta_lon(),
                       config_.delta_lat(), config_.delta_speed(),
                       config_.delta_heading(), config_.delta_steer());

  InitControlBound();  // bound may change by time
  UpdateControlBound();
  mpc_solver_->SetMpcTs(mpc_ts_);
  mpc_xy_solver_->SetMpcTs(mpc_xy_ts_);

  // Initialize mode once. Runtime switching should only be done in
  // UpdateMpcModeBlendWeight() to preserve hysteresis memory.
  use_cartesian_mpc_ =
      pnc::TruckStateProvider::speed() < cartesian_enter_speed_mps_;
  cartesian_blend_weight_ = use_cartesian_mpc_ ? 1.0 : 0.0;

  InitKalmanFilter();

  yaw_rate_error_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, 10.0);
  
  yaw_rate_error_mean_filter_ = pnc::MeanFilter(static_cast<std::uint_fast8_t>(10));

  PidConf yaw_rate_pid_conf;
  yaw_rate_pid_conf.set_integrator_enable(true);
  yaw_rate_pid_conf.set_integrator_saturation_level(0.006);
  yaw_rate_pid_conf.set_kp(0.7);
  yaw_rate_pid_conf.set_ki(0.3);
  yaw_rate_pid_conf.set_kd(0.0);

  yaw_rate_pid_controller_.Init(yaw_rate_pid_conf);


  // zjc@20260804 Add lateral error PID compensation
  lat_err_pid_conf_.set_integrator_enable(true);
  lat_err_pid_conf_.set_integrator_saturation_level(0.1);
  lat_err_pid_conf_.set_output_saturation_level(0.1);
  lat_err_pid_conf_.set_integral_decay(0.99);
  lat_err_pid_conf_.set_kp(0.1);
  lat_err_pid_conf_.set_ki(0.005);
  lat_err_pid_conf_.set_kd(0.0);
  lat_err_pid_controller_.Init(lat_err_pid_conf_);
  lat_err_pid_comp_limit_deg_ = 10.0;

  std::vector<double> den(3, 0.0);
  std::vector<double> num(3, 0.0);
  pnc::LpfCoefficients(FLAGS_control_period, 10.0, &den, &num);
  steer_digital_filter_.set_coefficients(den, num);
  ADEBUG << "den, num: " << den << ", " << num;
  // 创建方向盘转角滤波器对象
  steer_adaptive_filter_.Init(
      config_.steering_tau(),  // default tau, updated online by speed scheduler
      FLAGS_control_period   // dt
  );
  // csv
  if (FLAGS_enable_csv_log) {
    lat_control_log_file_.close();
    lat_control_log_file_.open("/deepway/log/lat_control_log.csv", std::ios::out);
    lat_control_log_file_ << "frame_id,"
                          << "HNPStatus,"
                          << "e_y(m),"
                          << "e_y_raw(m),"
                          << "e_theta(deg),"
                          << "e_theta_raw(deg),"
                          << "e_theta_before(deg),"
                          << "theta_bias(deg),"
                          << "theta_bias_comp_deg,"
                          << "matched_position_point_kappa,"
                          << "matched_position_point_x,"
                          << "matched_position_point_y,"
                          << "delta_real(deg),"
                          << "delta_cmd(deg),"
                          << "steer_feedforward(deg)," 
                          << "yaw_rate,"
                          << "cal_yaw_rate,"
                          << "e_yaw_rate,"
                          << "e_yaw_rate_diff,"
                          << "delta_yaw_rate(deg),"
                          << "delta_yaw_e2_ss(deg),"
                          << "e_y_diff(m),"
                          << "max_kappa,"
                          << "steer_angle_raw_before_filter(deg),"
                          << "mpc_steer_angle(deg),"
                          << "mpc_steer_cmd_prev_deg,"
                          << "steer_cmd_error_deg,"
                          << "steer_cmd_cartesian_deg,"
                          << "steer_yawrate_cmd_deg,"
                          << "steer_heading_error_compensation(deg),"
                          << "steer_heading_error_deg,"
                          << "heading_comp_blend_weight_,"
                          << "speed_mps,"
                          << "mpc_blend_cartesian,"
                          << "mpc_blend_error,"
                          << "mpc_active_mode,"
                          << "mpc_iteration_number,"
                          << "wall_time_s,"
                          << "mpc_ts_s,"
                          << "solve_status,"
                          << "error_solve_status_raw,"
                          << "error_iteration_raw,"
                          << "error_osqp_obj,"
                          << "error_osqp_run_time_s,"
                          << "error_osqp_rho_estimate,"
                          << "error_warm_start_u0_deg,"
                          << "error_ctrl_lower_deg,"
                          << "error_ctrl_upper_deg,"
                          << "error_ctrl_rate_upper_deg_s,"
                          << "cartesian_solve_status_raw,"
                          << "cartesian_iteration_raw,"
                          << "cartesian_osqp_obj,"
                          << "cartesian_osqp_run_time_s,"
                          << "cartesian_osqp_rho_estimate,"
                          << "cartesian_warm_start_u0_deg,"
                          << "cartesian_first_u_lower_est_deg,"
                          << "cartesian_first_u_upper_est_deg,"
                          << "cartesian_ctrl_lower_deg,"
                          << "cartesian_ctrl_upper_deg,"
                          << "cartesian_ctrl_rate_upper_deg_s,"
                          << "ego_x_m,"
                          << "ego_y_m,"
                          << "ego_heading_rad,"
                          << "veh_x,"
                          << "veh_y,"
                          << "veh_heading,"
                          << "planning_traj_xy,"
                          << "xy_ref_traj_xy,"
                          << "error_ref_traj_xy,"
                          << "xy_pred_traj_xy,"
                          << "error_pred_traj_xy,"
                          << "error2xy_pred_traj_xy,"
                          << "arc_len_xy_ref_m,"
                          << "arc_len_xy_pred_m,"
                          << "arc_len_error2xy_pred_m,"
                          << "final_steer_cmd_deg,"
                          << "error_ctrl_seq_deg,"
                          << "cartesian_ctrl_seq_deg,"
                          << "cartesian_u_ref_seq_deg"
                          << std::endl;
  }

  return true;
}

void LatController::Reset() {
  lateral_error_mean_filter_.Clear();
  heading_error_mean_filter_.Clear();  
  kappa_mean_filter_.Clear();
  InitControlBound();
  is_observer_initialized_ = false;
  prev_steer_angle_raw_ = real_steering_angle_;
  // prev_mpc_steer_cmd_ = real_steering_angle_;
  prev_yaw_rate_error_ = 0.0;
  // prev_lateral_error_ = 0.0;
  yaw_rate_error_mean_filter_.Clear();

  mpc_failure_count_ = 0;
  mpc_xy_failure_count_ = 0;
  pre_predicted_state_.clear();
  pre_control_cmd_.clear();
  pre_predicted_state_xy_.clear();
  pre_control_cmd_xy_.clear();
  previous_xy_ref_arc_len_m_ = -1.0;

  // Keep mode memory across controller reset.
  // Runtime mode switch is handled exclusively by UpdateMpcModeBlendWeight().
  // zjc@20260804 Add lateral error PID compensation
  lat_err_pid_controller_.Reset();
  lat_err_pid_comp_limit_deg_ = 10.0;
}

void LatController::loadTruckParameter() {
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  wheel_base_ = truck_param_.tractor_config().wheel_base();
  // zjc@20260728: Add pointy_tractor parameters switch
  if(FLAGS_use_pointy_tractor_parameters) {
    wheel_base_ += 2.0;
  }
  wheel_base_xy_ = wheel_base_;
  // ADEBUG << "wheel_base: " << wheel_base_;

  steer_ratio_ = truck_param_.tractor_config().steer_ratio();
  // 850 to rads
  steer_single_direction_max_degree_ =
      truck_param_.tractor_config().max_steer_angle() / kRadToDeg;
  max_steer_degree_ = steer_single_direction_max_degree_ / steer_ratio_;

  max_steer_rate_ = truck_param_.tractor_config().max_steer_angle_rate() /
                    steer_ratio_ / kRadToDeg;
  // ADEBUG << "max_steer_degree: " << max_steer_degree_;
}

void LatController::LoadInitialQRState() {
  matrix_r_ = Eigen::MatrixXd::Identity(control_size_, control_size_);
  matrix_rd_ = matrix_r_;
  matrix_q_ = Eigen::MatrixXd::Zero(state_size_, state_size_);
  matrix_qf_ = matrix_q_;

  matrix_q_(0, 0) = config_.weight_lat_error();
  matrix_q_(1, 1) = config_.weight_heading_error();
  matrix_q_(2, 2) = config_.weight_steer_real();

  matrix_qf_(0, 0) = config_.weight_lat_f();
  matrix_qf_(1, 1) = config_.weight_heading_f();
  matrix_qf_(2, 2) = config_.weight_steer_real_f();
  matrix_q_updated_ = matrix_q_;
  matrix_qf_updated_ = matrix_qf_;

  matrix_r_(0, 0) = config_.weight_steer();
  matrix_rd_(0, 0) = config_.weight_steer_rate();
  matrix_r_updated_ = matrix_r_;
  matrix_rd_updated_ = matrix_rd_;
}

bool LatController::LoadMpcGainScheduler() {
  const auto& lat_err_mass_scheduler =
      config_.lat_err_mass_gain_scheduler();
  const auto& heading_scheduler = config_.heading_gain_scheduler();
  const auto& steer_real_scheduler = config_.steer_real_gain_scheduler();
  const auto& station_scheduler = config_.station_gain_scheduler();
  const auto& speed_scheduler = config_.speed_gain_scheduler();
  const auto& steering_scheduler = config_.steer_weight_gain_scheduler();
  const auto& steering_rate_scheduler =
      config_.steer_rate_weight_gain_scheduler();
  const auto& mpc_ts_scheduler = config_.mpc_ts_gain_scheduler();
  const auto& steer_bound_scheduler = config_.steer_bound_gain_scheduler();
  const auto& steer_rate_bound_scheduler =
      config_.steer_rate_bound_gain_scheduler();
  const auto& steer_heading_comp_gain_scheduler =
      config_.steer_heading_comp_gain_scheduler();
  const auto& steer_filter_tau_gain_scheduler =
      config_.steer_filter_tau_gain_scheduler();
  const auto& steer_heading_comp_limit_base_scheduler =
      config_.steer_heading_comp_limit_base_scheduler();
  const auto& yaw_rate_steer_limit_scheduler =
      config_.yaw_rate_steer_limit_scheduler();

  const auto& kappa_lateral_gain_scheduler =
      config_.kappa_lateral_gain_scheduler();
  const auto& kappa_steer_gain_scheduler = config_.kappa_steer_gain_scheduler();

  const auto& acceleration_weight_gain_scheduler =
      config_.acceleration_weight_gain_scheduler();

  pnc::Interpolation1DLinear::DataType xy1, xy2, xy4, xy5, xy6, xy7, xy8,
      xy9, xy10, xy11, xy12, xy13, xy14, xy15, xy16, xy17;

  pnc::Interpolation2D::DataType lat_err_mass_table;
  for (const auto& scheduler : lat_err_mass_scheduler.scheduler()) {
    lat_err_mass_table.emplace_back(std::make_tuple(
        scheduler.speed(), scheduler.mass_kg(), scheduler.ratio()));
  }
  for (const auto& scheduler : heading_scheduler.scheduler()) {
    xy1.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : station_scheduler.scheduler()) {
    xy4.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : speed_scheduler.scheduler()) {
    xy6.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }

  for (const auto& scheduler : steering_scheduler.scheduler()) {
    xy2.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : steering_rate_scheduler.scheduler()) {
    xy5.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }

  for (const auto& scheduler : mpc_ts_scheduler.scheduler()) {
    xy7.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }

  for (const auto& scheduler : steer_bound_scheduler.scheduler()) {
    const double steer_bound =
        scheduler.ratio() / kRadToDeg / steer_ratio_;
    xy8.emplace_back(std::make_pair(scheduler.speed(), steer_bound));
  }

  for (const auto& scheduler : steer_rate_bound_scheduler.scheduler()) {
    const double steer_rate_bound =
        scheduler.ratio() / kRadToDeg / steer_ratio_;
    xy9.emplace_back(std::make_pair(scheduler.speed(), steer_rate_bound));
  }

  for (const auto& scheduler : kappa_lateral_gain_scheduler.scheduler()) {
    xy10.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }

  for (const auto& scheduler : kappa_steer_gain_scheduler.scheduler()) {
    xy11.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : acceleration_weight_gain_scheduler.scheduler()) {
    xy12.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : steer_real_scheduler.scheduler()) {
    xy13.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : steer_heading_comp_gain_scheduler.scheduler()) {
    xy14.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : steer_filter_tau_gain_scheduler.scheduler()) {
    xy15.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  if (xy15.empty()) {
    xy15.emplace_back(std::make_pair(0.0, config_.steering_tau()));
    xy15.emplace_back(std::make_pair(200.0, config_.steering_tau()));
  } else if (xy15.size() == 1) {
    xy15.emplace_back(std::make_pair(xy15.front().first + 1.0,
                                     xy15.front().second));
  }
  for (const auto& scheduler :
       steer_heading_comp_limit_base_scheduler.scheduler()) {
    xy16.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  if (xy16.empty()) {
    xy16.emplace_back(std::make_pair(0.0, 15.0));
    xy16.emplace_back(std::make_pair(200.0, 10.0));
  } else if (xy16.size() == 1) {
    xy16.emplace_back(std::make_pair(xy16.front().first + 1.0,
                                     xy16.front().second));
  }
  for (const auto& scheduler : yaw_rate_steer_limit_scheduler.scheduler()) {
    xy17.emplace_back(std::make_pair(
        scheduler.speed(), scheduler.ratio() / kRadToSteerDeg));
  }
  if (xy17.empty()) {
    xy17.emplace_back(std::make_pair(0.0, 10.0 / kRadToSteerDeg));
    xy17.emplace_back(std::make_pair(200.0, 10.0 / kRadToSteerDeg));
  } else if (xy17.size() == 1) {
    xy17.emplace_back(std::make_pair(xy17.front().first + 1.0,
                                     xy17.front().second));
  }

  if (lat_err_mass_table.empty()) {
    AERROR << "lat_err_mass_gain_scheduler is empty.";
    return false;
  }
  lat_err_mass_interpolation_table_.reset(new pnc::Interpolation2D);
  if (!lat_err_mass_interpolation_table_->Init(lat_err_mass_table)) {
    AERROR << "lat_err_mass_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  heading_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!heading_interpolation_table_->Init(xy1)) {
    AERROR << "heading_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  steer_real_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_real_interpolation_table_->Init(xy13)) {
    AERROR << "heading_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  steer_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_interpolation_table_->Init(xy2)) {
    AERROR << "steer_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  station_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!station_interpolation_table_->Init(xy4)) {
    AERROR << "lon_err_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  steer_rate_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_rate_interpolation_table_->Init(xy5)) {
    AERROR << "steer_rate_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  speed_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!speed_interpolation_table_->Init(xy6)) {
    AERROR << "v_err_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  mpc_ts_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!mpc_ts_interpolation_table_->Init(xy7)) {
    AERROR << "mpc_ts_interpolation_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  steer_bound_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_bound_interpolation_table_->Init(xy8)) {
    AERROR << "steer_bound_interpolation_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  steer_rate_bound_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_rate_bound_table_->Init(xy9)) {
    AERROR << "steer_rate_bound_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  kappa_lateral_table_.reset(new pnc::Interpolation1DLinear);
  if (!kappa_lateral_table_->Init(xy10)) {
    AERROR << "kappa_lateral_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  kappa_steer_table_.reset(new pnc::Interpolation1DLinear);
  if (!kappa_steer_table_->Init(xy11)) {
    AERROR << "kappa_steer_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  acceleration_weight_table_.reset(new pnc::Interpolation1DLinear);
  if (!acceleration_weight_table_->Init(xy12)) {
    AERROR << "acceleration_weight_table_ Fail to load gain "
              "scheduler.";
    return false;
  }
  steer_heading_comp_gain_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_heading_comp_gain_table_->Init(xy14)) {
    AERROR << "steer_heading_comp_gain_table_ Fail to load gain "
              "scheduler.";
    return false;
  }
  steer_filter_tau_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_filter_tau_table_->Init(xy15)) {
    AERROR << "steer_filter_tau_table_ Fail to load gain scheduler.";
    return false;
  }
  steer_heading_comp_limit_base_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_heading_comp_limit_base_table_->Init(xy16)) {
    AERROR << "steer_heading_comp_limit_base_table_ Fail to load gain "
              "scheduler.";
    return false;
  }
  yaw_rate_steer_limit_table_.reset(new pnc::Interpolation1DLinear);
  if (!yaw_rate_steer_limit_table_->Init(xy17)) {
    AERROR << "yaw_rate_steer_limit_table_ Fail to load gain scheduler.";
    return false;
  }

  pnc::Interpolation1DLinear::DataType k_delta_table;
  const auto& k_delta_gain_scheduler = config_.k_delta_gain_scheduler();
  for (const auto& scheduler : k_delta_gain_scheduler.scheduler()) {
    k_delta_table.emplace_back(
        std::make_pair(scheduler.mass_kg(), scheduler.ratio()));
  }
  k_delta_table_.reset(new pnc::Interpolation1DLinear);
  if (!k_delta_table_->Init(k_delta_table)) {
    AERROR << "Fail to load k_delta schedule";
  }

  return true;
}

void LatController::InitControlBound() {
  // control lower and upper bound, need change by model
  lower_control_bound_ = Eigen::VectorXd::Zero(control_size_);
  lower_control_bound_ << -1.0 * max_steer_degree_;
  upper_control_bound_ = Eigen::VectorXd::Zero(control_size_);
  upper_control_bound_ << max_steer_degree_;

  // control rate bound
  lower_control_rate_bound_ = Eigen::VectorXd::Zero(control_size_);
  lower_control_rate_bound_ << -1.0 * max_steer_rate_;
  upper_control_rate_bound_ = Eigen::VectorXd::Zero(control_size_);
  upper_control_rate_bound_ << max_steer_rate_;

  // ADEBUG << "lower_control_rate_bound_: " << lower_control_rate_bound_;
  // ADEBUG << "upper_control_rate_bound_: " << upper_control_rate_bound_;
}

void LatController::InitKalmanFilter() {
  // kalman filter
  int n = 1;  // Number of states
  int m = 1;  // Number of measurements
  double dt = FLAGS_control_period;  // Time step, 0.02s
  double gamma = 1.0; // error covariance value
  double x0 = 0;
  MatrixXd A(n, n);          // System dynamics matrix
  MatrixXd B(n, 1);          // System dynamics matrix
  MatrixXd C(m, n);          // Output matrix
  MatrixXd D(m, 1);          // Output matrix
  MatrixXd Q(n + 1, n + 1);  // Process noise covariance
  MatrixXd R(m, m);          // Measurement noise covariance
  MatrixXd P(n + 1, n + 1);  // Estimate error covariance
  A << 0;
  B << 1;
  C << 1;
  D << 0;
  Q << 5e-2, 0, 0, 2e-2;
  R << 1e-1;
  P << gamma, 0, 0, gamma;
  heading_angle_kalman_filter_.Init(x0, dt, A, B, C, D, Q, R, P);
}

// 调用入口
// Execute() 是 Task 基类的纯虚函数，由 LaneFollowScenario::Process() 中的任务循环调用
bool LatController::Execute(const LocalView& local_view,
                            ControlCommand* const cmd) {
  auto status = ComputeControlCommand(local_view, cmd);
  return status;
}

bool LatController::ComputeControlCommand(const LocalView& local_view,
                                          ControlCommand* const cmd) {
  // time
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  // zjc@20260927 Add log: Analyze localization input
  const double vehicle_x = pnc::TruckStateProvider::localize_pose().x;
  const double vehicle_y = pnc::TruckStateProvider::localize_pose().y;
  const double vehicle_heading = pnc::TruckStateProvider::localize_pose().heading;
  const double vehicle_x_diff = vehicle_x - prev_vehicle_x_;
  const double vehicle_y_diff = vehicle_y - prev_vehicle_y_;
  const double vehicle_heading_diff = vehicle_heading - prev_vehicle_heading_;
  const double position_diff_speed = pnc::TruckStateProvider::speed() * FLAGS_control_period;
  const double position_diff_local = sqrt(vehicle_x_diff * vehicle_x_diff + 
                                          vehicle_y_diff * vehicle_y_diff);
  prev_vehicle_x_ = vehicle_x;
  prev_vehicle_y_ = vehicle_y;
  prev_vehicle_heading_ = vehicle_heading;

  // zjc@20260720: Add debug info 
  // visualization_debug
  auto* vis_debug = cmd->mutable_visualization_debug();
  nv_ptr_ = vis_debug->mutable_name_value1();
  if(nv_ptr_ == nullptr) {
    AERROR << "nv_ptr_ is nullptr!";
  } else {
    // update build time (for test) or commit time (for push) as controller version
    (*nv_ptr_)["lat_controller_version"] = 20261123.123555;
    (*nv_ptr_)["lat_control_task_start_time"] = task_start_time;
    (*nv_ptr_)["vehicle_speed"] = pnc::TruckStateProvider::speed();
    (*nv_ptr_)["vehicle_x"] = vehicle_x;
    (*nv_ptr_)["vehicle_y"] = vehicle_y;
    (*nv_ptr_)["vehicle_heading"] = vehicle_heading;
    (*nv_ptr_)["vehicle_x_diff"] = vehicle_x_diff;
    (*nv_ptr_)["vehicle_y_diff"] = vehicle_y_diff;
    (*nv_ptr_)["vehicle_heading_diff"] = vehicle_heading_diff;
    (*nv_ptr_)["position_diff_local"] = position_diff_local;
    (*nv_ptr_)["position_diff_speed"] = position_diff_speed;
    (*nv_ptr_)["x_diff_speed"] = position_diff_speed * cos(vehicle_heading);
    (*nv_ptr_)["y_diff_speed"] = position_diff_speed * sin(vehicle_heading);
  }
  ADEBUG << "vehicle_speed: " << pnc::TruckStateProvider::speed();
  ADEBUG << "vehicle_x: " << vehicle_x;
  ADEBUG << "vehicle_y: " << vehicle_y;
  ADEBUG << "vehicle_heading: " << vehicle_heading;
  ADEBUG << "vehicle_x_diff: " << vehicle_x_diff;
  ADEBUG << "vehicle_y_diff: " << vehicle_y_diff;
  ADEBUG << "vehicle_heading_diff: " << vehicle_heading_diff;
  ADEBUG << "position_diff_local: " << position_diff_local;
  ADEBUG << "position_diff_speed: " << position_diff_speed;
  ADEBUG << "x_diff_speed: " << position_diff_speed * cos(vehicle_heading);
  ADEBUG << "y_diff_speed: " << position_diff_speed * sin(vehicle_heading);

  // trajectory analyzer
  trajectory_analyzer_.Update(local_view.trajectory.get());
  if (trajectory_analyzer_.trajectory_points().empty()) {
    AERROR << "planning is empty!";
    return false;
  }

  // zjc@20260820 Optimize the overshoot after step excitation
  // 判断变道，滤波1s，后续再判断阶跃
  bool is_lane_change = false;
  if (local_view.trajectory->target_lane_id() != prev_target_lane_id_) {
    lane_change_window_cnt_ = 4;
    if (lane_change_excitation_filt_cnt_ < 50) {
      lane_change_excitation_filt_cnt_ = 50;
    }
    is_lane_change = true;
  }
  prev_target_lane_id_ = local_view.trajectory->target_lane_id();
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["is_lane_change"] = is_lane_change;
    (*nv_ptr_)["lane_change_status"] = local_view.trajectory->lane_change_status().status();
    (*nv_ptr_)["target_lane_id"] = local_view.trajectory->target_lane_id();
  }
  ADEBUG << "is_lane_change: " << is_lane_change;
  ADEBUG << "lane_change_status: " << local_view.trajectory->lane_change_status().status();
  ADEBUG << "target_lane_id: " << local_view.trajectory->target_lane_id();

  // wheel base
  wheel_base_ = truck_param_.tractor_config().wheel_base();
  // zjc@20260728: Add pointy_tractor parameters switch
  if(FLAGS_use_pointy_tractor_parameters) {
    wheel_base_ += 2.0;
  }
  double v_temp = pnc::TruckStateProvider::speed();
  v_temp = pnc::Clamp(v_temp, 1.0, 20.0);
  // k_delta_gain_scheduler
  wheel_base_ *= (1 + k_delta_table_->Interpolate(injector_->vehicle_mass()) *
      v_temp * v_temp);
  if (!use_configured_wheel_base_xy_) {
    wheel_base_xy_ = wheel_base_;
  }
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["wheel_base_used"] = wheel_base_;
    (*nv_ptr_)["wheel_base_xy_used"] = wheel_base_xy_;
    (*nv_ptr_)["use_pointy_tractor_parameters"] = FLAGS_use_pointy_tractor_parameters;
  }
  ADEBUG << "FLAGS_use_pointy_tractor_parameters: " << FLAGS_use_pointy_tractor_parameters;
  ADEBUG << "wheel_base: " << wheel_base_;
  ADEBUG << "wheel_base_xy: " << wheel_base_xy_;

  // yaw_rate control
  double vehicle_mass_curr = injector_->vehicle_mass();
  vehicle_mass_curr = std::min(vehicle_mass_curr, 40000.0);
  double vehicle_mass_diff = vehicle_mass_curr - 17000;
  vehicle_mass_diff = std::max(vehicle_mass_diff, 0.0);
  double vehicle_mass_factor = vehicle_mass_diff / (40000 - 17000);
  vehicle_mass_factor = pnc::Clamp(vehicle_mass_factor, 0.3, 1.0);
  vehicle_mass_factor = std::round(vehicle_mass_factor * 10) / 10;
  yaw_rate_pid_controller_.SetP(vehicle_mass_factor);

  // real steer angle
  real_steering_angle_ =
      local_view.chassis_info->steer_info().steer_angle_actual() / steer_ratio_;
  ADEBUG << "real_steering_angle: " << real_steering_angle_ * kRadToSteerDeg;
  
  // update control bound
  UpdateControlBound();

  // update state
  auto debug = cmd->mutable_debug()->mutable_mpc_sl_debug();
  UpdateState(debug, local_view);
  // UpdateMpcTs();
  UpdateMpcTs(debug,local_view);
  UpdateMpcModeBlendWeight();
  // zjc@20260915 Fallback: using fixed mpc_ts values, mpc_xy_ts_ = 0.1, mpc_ts_ = 0.06
  mpc_solver_->SetMpcTs(mpc_ts_);
  mpc_xy_solver_->SetMpcTs(mpc_xy_ts_);

  // if (enable_first_control_rate_bound_) {
  //   const double first_control_delta_bound =
  //       std::fabs(upper_control_rate_bound_(0)) * FLAGS_control_period;
  //   Eigen::VectorXd lower_first_control_bound =
  //       Eigen::VectorXd::Zero(control_size_);
  //   Eigen::VectorXd upper_first_control_bound =
  //       Eigen::VectorXd::Zero(control_size_);
  //   lower_first_control_bound << prev_mpc_steer_cmd_ -
  //                                    first_control_delta_bound;
  //   upper_first_control_bound << prev_mpc_steer_cmd_ +
  //                                    first_control_delta_bound;
  //   mpc_solver_->SetFirstControlBound(lower_first_control_bound,
  //                                     upper_first_control_bound);
  //   mpc_xy_solver_->SetFirstControlBound(lower_first_control_bound,
  //                                        upper_first_control_bound);
  // } else {
  //   mpc_solver_->ResetFirstControlBound();
  //   mpc_xy_solver_->ResetFirstControlBound();
  // }

  // x = [px, py, v, phi, delta]^T
  if (FLAGS_use_utm_coordinate) {
    matrix_state_xy_(0, 0) = pnc::TruckStateProvider::tractor_x();
    matrix_state_xy_(1, 0) = pnc::TruckStateProvider::tractor_y();
    matrix_state_xy_(3, 0) = pnc::TruckStateProvider::tractor_heading();
  } else {
    matrix_state_xy_(0, 0) = 0.0;
    matrix_state_xy_(1, 0) = 0.0;
    matrix_state_xy_(3, 0) = 0.0;
  }
  matrix_state_xy_(2, 0) = std::max(2.0, pnc::TruckStateProvider::speed());
  matrix_state_xy_(4, 0) = real_steering_angle_;

  // resample reference trajectory with mpc sampling time
  if(!RsampleTrajectory(debug)) {
    AERROR << "resample trajectory failed";
    return false;
  }
  if (!RsampleTrajectoryXy()) {
    AERROR << "resample trajectory for cartesian mpc failed, use time sampling fallback.";
    resample_trajectory_xy_ = resample_trajectory_;
  }
  if (!resample_trajectory_xy_.empty()) {
    matrix_state_xy_(2, 0) = resample_trajectory_xy_.front().v();
  }

  // Add: find max kappa in the first bend
  double max_kappa_first = 0.0;
  int max_kappa_first_index = -1;
  const double kCurveKappaThresh = 1.0 / 60.0;
  bool find_first_curve = false;
  int first_curve_sign = 0;
  for (int i = 0; i < resample_trajectory_.size(); i++) {
    double kappa_val = resample_trajectory_[i].path_point().kappa();
    double abs_kappa = std::fabs(kappa_val);

    if (!find_first_curve) {
      // 尚未找到第一个弯道
      if (abs_kappa >= kCurveKappaThresh) {
        find_first_curve = true;
        max_kappa_first = kappa_val;
        max_kappa_first_index = i;
        first_curve_sign = (kappa_val > 0) ? 1 : -1;
      }
    } else {
      // 已经进入第一个同向弯道区间
      int curr_sign = (kappa_val > 0) ? 1 : -1;
      if (abs_kappa < kCurveKappaThresh || curr_sign != first_curve_sign) {
        break;
      }

      if (std::fabs(kappa_val) >= std::fabs(max_kappa_first)) {
        max_kappa_first = kappa_val;
        max_kappa_first_index = i;
      }
    }
  }

  double mpc_xy_laterr = 0.0;
  if (cartesian_lateral_error_input_limit_m_ > 1e-6 &&
      !resample_trajectory_xy_.empty()) {
    const auto& xy_ref0 = resample_trajectory_xy_.front().path_point();
    const double ref_theta = xy_ref0.theta();
    const double lateral_nx = -std::sin(ref_theta);
    const double lateral_ny = std::cos(ref_theta);
    const double dx_xy = matrix_state_xy_(0, 0) - xy_ref0.x();
    const double dy_xy = matrix_state_xy_(1, 0) - xy_ref0.y();
    const double lateral_error_xy =
        lateral_nx * dx_xy + lateral_ny * dy_xy;

    mpc_xy_laterr = lateral_error_xy;
    // zjc@20260727: Magnify laterr bound at large curvature
    bool magnify_laterr_bound_flag = false;
    const double kMinKappa = 1.0 / 30.0;
    if (((lateral_error_xy > 0.4 && max_kappa_first < -kMinKappa) || 
         (lateral_error_xy < -0.4 && max_kappa_first > kMinKappa)) &&
        (!pre_control_cmd_xy_.empty() && 
          std::fabs(pre_control_cmd_xy_[0]) > 250.0 / kRadToSteerDeg) &&
        (pnc::TruckStateProvider::speed() < 25.0 / 3.6)) {
      magnify_laterr_bound_flag = true;
    } else {
      magnify_laterr_bound_flag = false;
    }
    if (magnify_laterr_bound_flag) {
      if (cartesian_lateral_error_input_limit_m_ <= 1.2) {
        cartesian_lateral_error_input_limit_m_ += 0.01;
      }
    } else if (prev_magnify_laterr_bound_flag_ && std::fabs(lateral_error_xy) > 0.7) {
      magnify_laterr_bound_flag = true;
      const double kLaterrBound = 0.8;
      if (cartesian_lateral_error_input_limit_m_ > kLaterrBound) {
        cartesian_lateral_error_input_limit_m_ -= 0.001;
        cartesian_lateral_error_input_limit_m_ = std::max(
          cartesian_lateral_error_input_limit_m_, kLaterrBound);
      } else if (cartesian_lateral_error_input_limit_m_ < kLaterrBound) {
        cartesian_lateral_error_input_limit_m_ += 0.01;
        cartesian_lateral_error_input_limit_m_ = std::min(
          cartesian_lateral_error_input_limit_m_, kLaterrBound);
      }
    } else {
      if (cartesian_lateral_error_input_limit_m_ > 0.5) {
        cartesian_lateral_error_input_limit_m_ -= 0.001;
      }
    }
    cartesian_lateral_error_input_limit_m_ = pnc::Clamp(
      cartesian_lateral_error_input_limit_m_, 0.5, 1.2);
    prev_magnify_laterr_bound_flag_ = magnify_laterr_bound_flag;

    const double clamped_lateral_error_xy =
        pnc::Clamp(lateral_error_xy,
                   -cartesian_lateral_error_input_limit_m_,
                   cartesian_lateral_error_input_limit_m_);
    if (std::fabs(clamped_lateral_error_xy - lateral_error_xy) > 1e-6) {
      const double lateral_error_delta =
          clamped_lateral_error_xy - lateral_error_xy;
      matrix_state_xy_(0, 0) += lateral_error_delta * lateral_nx;
      matrix_state_xy_(1, 0) += lateral_error_delta * lateral_ny;
      ADEBUG << "Clamp cartesian lateral error input from "
             << lateral_error_xy << " to "
             << clamped_lateral_error_xy << " m";
    }

    ADEBUG << "xy_mpc_laterr_raw: " << lateral_error_xy;
    ADEBUG << "xy_mpc_laterr_used: " << clamped_lateral_error_xy;
    ADEBUG << "magnify_laterr_bound_flag: " << magnify_laterr_bound_flag;
    ADEBUG << "laterr_bound: " << cartesian_lateral_error_input_limit_m_;
    if(nv_ptr_ != nullptr) {
      (*nv_ptr_)["magnify_laterr_bound_flag"] = magnify_laterr_bound_flag;
      (*nv_ptr_)["xy_mpc_laterr_raw"] = lateral_error_xy;
      (*nv_ptr_)["xy_mpc_laterr_used"] = clamped_lateral_error_xy;
    }
  }
  // ADEBUG << "before resample time = "
  //     << pnc::Time::NowInMilliSeconds() - task_start_time << " ms. ";

  // Updata state bound
  UpdateStateBound(resample_trajectory_, debug);
  UpdateStateBoundXy(resample_trajectory_xy_);

  // Reset XY warm start when XY reference arc-length jumps between frames.
  // This avoids dragging previous-frame optimization state into a different
  // planning geometry.
  const double current_xy_ref_arc_len_m =
      ComputeArcLengthFromTrajectoryPoints(resample_trajectory_xy_);
  bool reset_xy_warm_start = false;
  if (previous_xy_ref_arc_len_m_ > 1e-3 && current_xy_ref_arc_len_m > 1e-3) {
    const double ratio = current_xy_ref_arc_len_m / previous_xy_ref_arc_len_m_;
    const double delta =
        std::fabs(current_xy_ref_arc_len_m - previous_xy_ref_arc_len_m_);
    reset_xy_warm_start = (delta > 1.5) && (ratio < 0.65 || ratio > 1.35);
  }
  if (reset_xy_warm_start) {
    pre_predicted_state_xy_.clear();
    pre_control_cmd_xy_.clear();
    mpc_xy_solver_->ResetFirstControlBound();
    AERROR << "Reset cartesian warm start due to xy_ref arc-length jump: prev="
           << previous_xy_ref_arc_len_m_ << "m, curr="
           << current_xy_ref_arc_len_m << "m";
  }
  previous_xy_ref_arc_len_m_ = current_xy_ref_arc_len_m;

  double max_kappa = 0.0;
  int max_kappa_index = -1;
  for (int i = 0; i < resample_trajectory_.size(); i++) {
    if (std::fabs(resample_trajectory_[i].path_point().kappa()) >= std::fabs(max_kappa)) {
      max_kappa = resample_trajectory_[i].path_point().kappa();
      max_kappa_index = i;
    }
  }

  // zjc@20260820 Optimize the overshoot after step excitation
  // 判断曲率有阶跃，则延长滤波
  double KMaxKappaChange = 0.002;
  if (std::fabs(max_kappa) > 0.004) {
    if (std::fabs(max_kappa) < 0.01) {
      KMaxKappaChange = 0.003;
    } else if (std::fabs(max_kappa) < 0.06) {
      KMaxKappaChange = 0.005;
    } else if (std::fabs(max_kappa) < 0.2) {
      KMaxKappaChange = max_kappa * 0.1;
    } else {
      KMaxKappaChange = 0.02;
    }
  }
  double kappa_diff = max_kappa - prev_max_kappa_;
  double prev_kappa_diff = prev_max_kappa_ - prev_max_kappa_2_;
  prev_max_kappa_2_ = prev_max_kappa_;
  prev_max_kappa_ = max_kappa;

  if (lane_change_window_cnt_ > 0) {
    lane_change_window_cnt_--;
    if (std::fabs(kappa_diff) > KMaxKappaChange || 
        std::fabs(prev_kappa_diff) > KMaxKappaChange) {
      lane_change_excitation_filt_cnt_ += 50;
    }
    lane_change_excitation_filt_cnt_ = 
        std::min(lane_change_excitation_filt_cnt_, 120);
  }

  if (lane_change_excitation_filt_cnt_ > 0) {
    lane_change_excitation_filt_cnt_ --;
  }

  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["remaining_path_len"] = current_xy_ref_arc_len_m;
    (*nv_ptr_)["max_kappa"] = max_kappa;
    (*nv_ptr_)["max_kappa_index"] = max_kappa_index;
    (*nv_ptr_)["max_kappa_first"] = max_kappa_first;
    (*nv_ptr_)["max_kappa_first_index"] = max_kappa_first_index;
    (*nv_ptr_)["kappa_diff"] = kappa_diff;
    (*nv_ptr_)["lane_change_excitation_filt_cnt"] = lane_change_excitation_filt_cnt_;
    (*nv_ptr_)["lane_change_window_cnt_"] = lane_change_window_cnt_;
    (*nv_ptr_)["KMaxKappaChange"] = KMaxKappaChange;
  }
  ADEBUG << "max_kappa: " << max_kappa;
  ADEBUG << "max_kappa_index: " << max_kappa_index;
  ADEBUG << "max_kappa_first: " << max_kappa_first;
  ADEBUG << "max_kappa_first_index: " << max_kappa_first_index;
  ADEBUG << "kappa_diff: " << kappa_diff;
  ADEBUG << "lane_change_excitation_filt_cnt: " << lane_change_excitation_filt_cnt_;
  ADEBUG << "KMaxKappaChange: " << KMaxKappaChange;


  // update QR matrix
  UpdateQRMatrix();
  UpdateQRMatrixXy();

  // 双MPC选择开关
  // warm start
  const bool run_both_mpc = run_both_mpc_;
  const bool run_cartesian_only = !run_both_mpc && use_cartesian_mpc_;
  const bool run_error_only = !run_both_mpc && !use_cartesian_mpc_;
  if (run_cartesian_only) {
    // Error-model MPC is not executed in this frame.
    // Clear its warm-start cache so next activation is a cold start.
    pre_predicted_state_.clear();
    pre_control_cmd_.clear();
    mpc_solver_->ResetFirstControlBound();
  } else if (run_error_only) {
    // Cartesian MPC is not executed in this frame.
    // Clear its warm-start cache so next activation is a cold start.
    pre_predicted_state_xy_.clear();
    pre_control_cmd_xy_.clear();
    mpc_xy_solver_->ResetFirstControlBound();
  }

  // 热启动初始化
  bool cartesian_warm_start_applied = false;
  double cartesian_warm_start_u0_input =
      std::numeric_limits<double>::quiet_NaN();
  if ((run_error_only || run_both_mpc) &&
      config_.solver_config().enable_warm_start() &&
      mpc_failure_count_ == 0 && !pre_predicted_state_.empty() &&
      !pre_control_cmd_.empty()) {
    mpc_solver_->SetWarmStart(pre_predicted_state_, pre_control_cmd_);
  }
  if ((run_cartesian_only || run_both_mpc) &&
      config_.solver_config().enable_warm_start() &&
      mpc_xy_failure_count_ == 0 && !pre_predicted_state_xy_.empty() &&
      !pre_control_cmd_xy_.empty()) {
    mpc_xy_solver_->SetWarmStart(pre_predicted_state_xy_, pre_control_cmd_xy_);
    cartesian_warm_start_applied = true;
    cartesian_warm_start_u0_input = pre_control_cmd_xy_.front();
  }

  // solve
  ADEBUG << "------Mpc Update And Solve------";
  auto start_time = pnc::Time::NowInMilliSeconds();

  std::vector<double> predicted_state;
  std::vector<double> control_cmd;

  std::vector<double> predicted_state_error;
  std::vector<double> control_cmd_error;
  bool error_solver_ready = false;      // 误差MPC输出状态
  int error_solve_status = -3;          // 误差MPC求解状态
  double error_iteration_number = 0.0;  // 误差MPC迭代次数

  std::vector<double> predicted_state_xy;
  std::vector<double> control_cmd_xy;
  bool cartesian_solver_ready = false;      // 笛卡尔MPC输出状态
  int cartesian_solve_status = -3;          // 笛卡尔MPC求解状态
  double cartesian_iteration_number = 0.0;  // 笛卡尔MPC迭代次数

  // ==================================    笛卡尔MPC控制器求解    ==================================
  if (run_cartesian_only || run_both_mpc) {
    // 求解器更新输入
    mpc_xy_solver_->Update(matrix_a_vec_xy_, matrix_b_vec_xy_, matrix_wd_vec_xy_,
                           matrix_state_xy_, reference_state_vec_xy_,
                           reference_control_vec_xy_);
    // QP 二次规划求解核心函数
    if (!mpc_xy_solver_->Solve(&predicted_state_xy, &control_cmd_xy)) {
      // QP求解失败
      mpc_xy_failure_count_++;
      AERROR << "MPC cartesian-model solver failed, count: " << mpc_xy_failure_count_;
      cartesian_solve_status = mpc_xy_solver_->SolveStatus();
      cartesian_iteration_number =
          static_cast<double>(mpc_xy_solver_->IterationNumber());

      // 处理求解失败容错：缓存上一周期有效解兜底、连续失败次数超限标记求解器不可用；
      if (!pre_control_cmd_xy_.empty() && !pre_predicted_state_xy_.empty()) {
        predicted_state_xy = pre_predicted_state_xy_;
        control_cmd_xy = pre_control_cmd_xy_;
        cartesian_solver_ready = true;
      }

      // 连续失败次数超过预测时域长度，判定模型 / 轨迹 / 参数严重异常
      if (mpc_xy_failure_count_ > prediction_horizon_xy_) {
        AERROR << "MPC cartesian-model solver failed too many times!";
        cartesian_solver_ready = false;
      }
    } else {
      cartesian_solve_status = mpc_xy_solver_->SolveStatus();
      cartesian_iteration_number =
          static_cast<double>(mpc_xy_solver_->IterationNumber());
      mpc_xy_failure_count_ = 0;
      cartesian_solver_ready = true;
    }

    if (cartesian_solver_ready && control_cmd_xy.size() < 1) {
      AERROR << "Cartesian MPC output dimension is invalid.";
      cartesian_solver_ready = false;
    }
  }

  // ==================================    误差MPC控制器求解    ==================================
  if (run_error_only || run_both_mpc) {
    mpc_solver_->Update(matrix_a_vec_, matrix_b_vec_, matrix_wd_vec_,
                        matrix_state_, reference_state_vec_,
                        reference_control_vec_);
    if (!mpc_solver_->Solve(&predicted_state_error, &control_cmd_error)) {
      mpc_failure_count_++;
      AERROR << "MPC error-model solver failed, count: " << mpc_failure_count_;
      error_solve_status = mpc_solver_->SolveStatus();
      error_iteration_number =
          static_cast<double>(mpc_solver_->IterationNumber());

      if (!pre_control_cmd_.empty() && !pre_predicted_state_.empty()) {
        predicted_state_error = pre_predicted_state_;
        control_cmd_error = pre_control_cmd_;
        error_solver_ready = true;
      }

      if (mpc_failure_count_ > prediction_horizon_) {
        AERROR << "MPC error-model solver failed too many times!";
        error_solver_ready = false;
      }
    } else {
      error_solve_status = mpc_solver_->SolveStatus();
      error_iteration_number =
          static_cast<double>(mpc_solver_->IterationNumber());
      mpc_failure_count_ = 0;
      error_solver_ready = true;
    }
  }

  // 双MPC求解失败时
  if (!error_solver_ready && !cartesian_solver_ready) {
    AERROR << "Both MPC solvers are unavailable.";
    return false;
  }

  // ==================================    双MPC控制器输出选择    ==================================
  // Keep output switching strategy unchanged: still select by use_cartesian_mpc_.
  const double cartesian_blend = use_cartesian_mpc_ ? 1.0 : 0.0;
  const double error_blend = 1.0 - cartesian_blend;

  AINFO << "MPC blend ratio(cartesian/error): "
        << cartesian_blend << "/" << error_blend
        << ", speed_mps: " << pnc::TruckStateProvider::speed()
        << ", run_both_mpc: " << run_both_mpc
        << ", active_mode: "
        << (cartesian_blend >= 0.5 ? "cartesian" : "error_model");

  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double steer_cmd_error =
      error_solver_ready && !control_cmd_error.empty() ? control_cmd_error[0]
                                                       : kNaN;
  const double steer_cmd_cartesian =
      cartesian_solver_ready && !control_cmd_xy.empty() ? control_cmd_xy[0]
                                                        : kNaN;
  double steer_cmd_blended = kNaN;
  bool use_cartesian_output = false;
  if (cartesian_blend >= 0.5 && std::isfinite(steer_cmd_cartesian)) {
    steer_cmd_blended = steer_cmd_cartesian;
    use_cartesian_output = true;
  } else if (std::isfinite(steer_cmd_error)) {
    steer_cmd_blended = steer_cmd_error;
  } else if (std::isfinite(steer_cmd_cartesian)) {
    steer_cmd_blended = steer_cmd_cartesian;
    use_cartesian_output = true;
  } else {
    AERROR << "No valid steer command from active MPC solver.";
    return false;
  }

  // zjc@20260902 Add: Smooth according to the trend of change
  // zjc@20260907 Judge the trend based on 10 historical data
  const int kMaxFrameCount = 10;
  mpc_error_trend_analyzer_.SetMaxFrame(kMaxFrameCount);
  mpc_cartesian_trend_analyzer_.SetMaxFrame(kMaxFrameCount);
  if (std::isfinite(steer_cmd_error) && !use_cartesian_output) {
    mpc_cartesian_trend_analyzer_.Clear();
    mpc_error_trend_analyzer_.Push(steer_cmd_error);
    double slope_error = mpc_error_trend_analyzer_.GetTrendSlope();
    if (slope_error > 1e-5) {
      mpc_error_trend_ = 1;
    } else if (slope_error < -1e-5) {
      mpc_error_trend_ = -1;
    } else {
      mpc_error_trend_ = 0;
    }

    ADEBUG << "slope_error: " << slope_error;
  }
  if (std::isfinite(steer_cmd_cartesian) && use_cartesian_output) {
    mpc_error_trend_analyzer_.Clear();
    mpc_cartesian_trend_analyzer_.Push(steer_cmd_cartesian);
    double slope_xy = mpc_cartesian_trend_analyzer_.GetTrendSlope();
    if (slope_xy > 1e-5) {
      mpc_cartesian_trend_ = 1;
    } else if (slope_xy < -1e-5) {
      mpc_cartesian_trend_ = -1;
    } else {
      mpc_cartesian_trend_ = 0;
    }
    
    ADEBUG << "slope_xy: " << slope_xy;
  }

  // zjc@20260827 Add: Smooth transition for switching between dual MPC
  const double kMpcSmoothTransitionThreshDeg = 10.0;
  const double kMpcSmoothTransitionThreshTime = 2.0;
  const double kMpcSmoothTransitionStep = 3.0;
  const double delta_mpc_desired = std::abs(steer_cmd_blended - prev_mpc_steer_out);

  if ((use_cartesian_output != prev_use_cartesian_output_) && 
      delta_mpc_desired > kMpcSmoothTransitionThreshDeg / kRadToSteerDeg) {
    is_need_to_smooth_transition_ = true;
    mpc_smooth_transition_cnt_ = 0;
  }

  if ((delta_mpc_desired < kMpcSmoothTransitionThreshDeg / kRadToSteerDeg) ||
      (mpc_smooth_transition_cnt_ > kMpcSmoothTransitionThreshTime / FLAGS_control_period)) {
    is_need_to_smooth_transition_ = false;
    mpc_smooth_transition_cnt_ = 0;
  }

  if (is_need_to_smooth_transition_) {
    if (steer_cmd_blended > prev_mpc_steer_out) {
      if (mpc_error_trend_ < 0 && mpc_cartesian_trend_ < 0) {
        steer_cmd_blended = prev_mpc_steer_out;
      } else {
        steer_cmd_blended = std::min(steer_cmd_blended, 
          prev_mpc_steer_out + kMpcSmoothTransitionStep / kRadToSteerDeg);
      }
    } else {
      if (mpc_error_trend_ > 0 && mpc_cartesian_trend_ > 0) {
        steer_cmd_blended = prev_mpc_steer_out;
      } else {
        steer_cmd_blended = std::max(steer_cmd_blended, 
          prev_mpc_steer_out - kMpcSmoothTransitionStep / kRadToSteerDeg);
      }
    }
    mpc_smooth_transition_cnt_ ++;
    mpc_smooth_transition_cnt_ = std::min(mpc_smooth_transition_cnt_, 
      static_cast<int>(kMpcSmoothTransitionThreshTime / FLAGS_control_period) + 10);
  }

  prev_use_cartesian_output_ = use_cartesian_output;
  prev_mpc_steer_out = steer_cmd_blended;

  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["run_both_mpc_flag"] = run_both_mpc;
    (*nv_ptr_)["run_error_only"] = run_error_only;
    (*nv_ptr_)["run_cartesian_only"] = run_cartesian_only;
    (*nv_ptr_)["cartesian_solver_ready"] = cartesian_solver_ready;
    (*nv_ptr_)["cartesian_solve_status"] = cartesian_solve_status;
    (*nv_ptr_)["error_solver_ready"] = error_solver_ready;
    (*nv_ptr_)["error_solve_status"] = error_solve_status;

    (*nv_ptr_)["use_cartesian_mpc_switch"] = use_cartesian_mpc_;
    (*nv_ptr_)["use_cartesian_mpc_output_flag"] = use_cartesian_output;
    (*nv_ptr_)["steer_cmd_cartesian_output"] = steer_cmd_cartesian * kRadToSteerDeg;
    (*nv_ptr_)["steer_cmd_error_output"] = steer_cmd_error * kRadToSteerDeg;
    (*nv_ptr_)["steer_cmd_mpc_output"] = steer_cmd_blended * kRadToSteerDeg;
    (*nv_ptr_)["real_steering_angle"] = real_steering_angle_ * kRadToSteerDeg;
    (*nv_ptr_)["delta_mpc_desired"] = delta_mpc_desired * kRadToSteerDeg;
    (*nv_ptr_)["is_need_to_smooth_transition"] = is_need_to_smooth_transition_;
    (*nv_ptr_)["mpc_smooth_transition_cnt"] = mpc_smooth_transition_cnt_;
    (*nv_ptr_)["mpc_error_trend"] = mpc_error_trend_;
    (*nv_ptr_)["mpc_cartesian_trend"] = mpc_cartesian_trend_;

    (*nv_ptr_)["mpc_cartesian_obj"] = mpc_xy_solver_->OsqpObjectiveValue();
    (*nv_ptr_)["mpc_cartesian_pri_res"] = mpc_xy_solver_->OsqpPriRes();
    (*nv_ptr_)["mpc_cartesian_dua_res"] = mpc_xy_solver_->OsqpDuaRes();
    (*nv_ptr_)["mpc_error_obj"] = mpc_solver_->OsqpObjectiveValue();
    (*nv_ptr_)["mpc_error_pri_res"] = mpc_solver_->OsqpPriRes();
    (*nv_ptr_)["mpc_error_dua_res"] = mpc_solver_->OsqpDuaRes();
  }
  ADEBUG << "run_both_mpc_flag: " << run_both_mpc;
  ADEBUG << "run_error_only: " << run_error_only;
  ADEBUG << "run_cartesian_only: " << run_cartesian_only;
  ADEBUG << "cartesian_solver_ready: " << cartesian_solver_ready;
  ADEBUG << "cartesian_solve_status: " << cartesian_solve_status;
  ADEBUG << "error_solver_ready: " << error_solver_ready;
  ADEBUG << "error_solve_status: " << error_solve_status;
  ADEBUG << "use_cartesian_mpc_switch: " << use_cartesian_mpc_;
  ADEBUG << "use_cartesian_mpc_output_flag: " << use_cartesian_output;
  ADEBUG << "steer_cmd_cartesian_output: " << steer_cmd_cartesian * kRadToSteerDeg;
  ADEBUG << "steer_cmd_error_output: " << steer_cmd_error * kRadToSteerDeg;
  ADEBUG << "steer_cmd_mpc_output: " << steer_cmd_blended * kRadToSteerDeg;
  ADEBUG << "delta_mpc_desired: " << delta_mpc_desired * kRadToSteerDeg;
  ADEBUG << "is_need_to_smooth_transition: " << is_need_to_smooth_transition_;
  ADEBUG << "mpc_smooth_transition_cnt: " << mpc_smooth_transition_cnt_;
  ADEBUG << "is_steer_cmd_error_available: " << std::isfinite(steer_cmd_error);
  ADEBUG << "is_steer_cmd_cartesian_available: " << std::isfinite(steer_cmd_cartesian);
  ADEBUG << "mpc_error_trend: " << mpc_error_trend_;
  ADEBUG << "mpc_cartesian_trend: " << mpc_cartesian_trend_;
  /**
   * OsqpObjectiveValue():
   *  MPC 优化最终代价函数值，MPC 代价 = 跟踪误差权重项 + 控制量权重项 + 控制增量权重项；
   *  数值变大：代价升高，跟踪变差 / 控制动作变大; 数值变小：跟踪更优;
   *  只看 obj 不能判断收敛**，obj 很小但残差大，说明解不可信
   * OsqpPriRes():
   *  OSQP 优化过程中，原残差 (Primal residual)（误差）的值
   *  残差越小，说明解越可信; 残差越大解超出约束，是不可行解
   * OsqpDuaRes():
   *  OSQP 优化过程中，对偶残差 (Dual residual)
   *  对偶残差，衡量**最优性（KKT 条件）
   *  越小越满足最优条件,说明解越可信; 越大虽然约束满足，但解不是最优，MPC 控制效果容易抖动
   */
  ADEBUG << "mpc_cartesian_obj: " << mpc_xy_solver_->OsqpObjectiveValue();
  ADEBUG << "mpc_cartesian_pri_res: " << mpc_xy_solver_->OsqpPriRes();
  ADEBUG << "mpc_cartesian_dua_res: " << mpc_xy_solver_->OsqpDuaRes();
  ADEBUG << "mpc_error_obj: " << mpc_solver_->OsqpObjectiveValue();
  ADEBUG << "mpc_error_pri_res: " << mpc_solver_->OsqpPriRes();
  ADEBUG << "mpc_error_dua_res: " << mpc_solver_->OsqpDuaRes();

  // 限制方向盘转角
  const double current_steer_bound =
      std::max(std::fabs(lower_control_bound_(0)),
               std::fabs(upper_control_bound_(0)));
  steer_cmd_blended = pnc::Clamp(steer_cmd_blended, -current_steer_bound,
                                 current_steer_bound);
  const double mpc_steer_blended = steer_cmd_blended;
  // prev_mpc_steer_cmd_ = mpc_steer_blended;

  if (use_cartesian_output && cartesian_solver_ready) {
    predicted_state = predicted_state_xy;
  } else if (error_solver_ready) {
    predicted_state = predicted_state_error;
  } else if (cartesian_solver_ready) {
    predicted_state = predicted_state_xy;
  }
  // 控制器结果
  control_cmd = std::vector<double>(1, steer_cmd_blended);

  int solve_status_to_debug = error_solve_status;
  double iteration_to_debug = error_iteration_number;
  if (use_cartesian_output && cartesian_solver_ready) {
    solve_status_to_debug = cartesian_solve_status;
    iteration_to_debug = cartesian_iteration_number;
  } else if (!error_solver_ready && cartesian_solver_ready) {
    solve_status_to_debug = cartesian_solve_status;
    iteration_to_debug = cartesian_iteration_number;
  }

  debug->set_solve_status(solve_status_to_debug);
  debug->set_iteration_number(iteration_to_debug);

  /**
   * 分析OSQP 求解器指标：
   * 
   * OsqpObjectiveValue():
   *  QP 优化最终代价函数值，MPC 代价 = 跟踪误差权重项 + 控制量权重项 + 控制增量权重项；
   * OsqpRunTimeSec ()
   *  单次 QP 求解计算耗时
   * OsqpRhoEstimate():
   *  OSQP 算法内部 ADMM 迭代惩罚系数 ρ，ρ 过小：迭代收敛慢，耗时变长；ρ 过大：QP 优化结果偏差大
   */
  const double error_osqp_obj =
      error_solver_ready ? mpc_solver_->OsqpObjectiveValue() : kNaN;
  const double error_osqp_run_time_s =
      error_solver_ready ? mpc_solver_->OsqpRunTimeSec() : kNaN;
  const double error_osqp_rho_estimate =
      error_solver_ready ? mpc_solver_->OsqpRhoEstimate() : kNaN;
  const double cartesian_osqp_obj =
      cartesian_solver_ready ? mpc_xy_solver_->OsqpObjectiveValue() : kNaN;
  const double cartesian_osqp_run_time_s =
      cartesian_solver_ready ? mpc_xy_solver_->OsqpRunTimeSec() : kNaN;
  const double cartesian_osqp_rho_estimate =
      cartesian_solver_ready ? mpc_xy_solver_->OsqpRhoEstimate() : kNaN;

  // 热启动首步控制量
  const double error_warm_start_u0 =
      error_solver_ready ? mpc_solver_->WarmStartFirstControl() : kNaN;
  // 首步控制上下界
  const double error_ctrl_lower =
      error_solver_ready ? mpc_solver_->ControlLowerBound0() : kNaN;
  const double error_ctrl_upper =
      error_solver_ready ? mpc_solver_->ControlUpperBound0() : kNaN;
  // 首步控制增量上限
  const double error_ctrl_rate_upper =
      error_solver_ready ? mpc_solver_->ControlRateUpperBound0() : kNaN;

  // Log the warm-start u0 that is actually passed into SetWarmStart this frame.
  // Internal solver cache can be stale and may not reflect this frame input.
  const double cartesian_warm_start_u0 =
      cartesian_warm_start_applied ? cartesian_warm_start_u0_input
                                   : std::numeric_limits<double>::quiet_NaN();
  // 笛卡尔MPC硬约束：首步控制量上下界、首步控制增量上限
  const double cartesian_ctrl_lower = mpc_xy_solver_->ControlLowerBound0();
  const double cartesian_ctrl_upper = mpc_xy_solver_->ControlUpperBound0();
  const double cartesian_ctrl_rate_upper = mpc_xy_solver_->ControlRateUpperBound0();
  const double kMinFirstStepRad = 2.0 / kRadToSteerDeg;
  const double cartesian_du_limit =
      std::max(kMinFirstStepRad, std::fabs(cartesian_ctrl_rate_upper) * mpc_xy_ts_);
  // 基于热启动值估算当前步控制量软边界
  double cartesian_first_u_lower_est = std::numeric_limits<double>::quiet_NaN();
  double cartesian_first_u_upper_est = std::numeric_limits<double>::quiet_NaN();
  if (std::isfinite(cartesian_warm_start_u0) && std::isfinite(cartesian_ctrl_lower) &&
      std::isfinite(cartesian_ctrl_upper) && std::isfinite(cartesian_du_limit)) {
    cartesian_first_u_lower_est =
        std::max(cartesian_ctrl_lower, cartesian_warm_start_u0 - cartesian_du_limit);
    cartesian_first_u_upper_est =
        std::min(cartesian_ctrl_upper, cartesian_warm_start_u0 + cartesian_du_limit);
  }

  const double max_iteration =
      static_cast<double>(config_.solver_config().max_iteration());
  const bool error_low_quality =
      error_solver_ready &&
      (error_solve_status != 1 || error_iteration_number >= 0.98 * max_iteration);
  const bool cartesian_low_quality =
      cartesian_solver_ready &&
      (cartesian_solve_status != 1 ||
       cartesian_iteration_number >= 0.98 * max_iteration);
  if (error_low_quality || cartesian_low_quality) {
    AERROR << "[MPC_DIAG] speed_mps=" << pnc::TruckStateProvider::speed()
           << ", mpc_ts_s=" << mpc_ts_
           << ", blend_cartesian=" << cartesian_blend
           << ", err(status,iter,obj,run,rho)=("
           << error_solve_status << ", " << error_iteration_number << ", "
           << error_osqp_obj << ", " << error_osqp_run_time_s << ", "
           << error_osqp_rho_estimate << ")"
           << ", xy(status,iter,obj,run,rho)=("
           << cartesian_solve_status << ", " << cartesian_iteration_number << ", "
           << cartesian_osqp_obj << ", " << cartesian_osqp_run_time_s << ", "
           << cartesian_osqp_rho_estimate << ")"
           << ", xy_warm_u0_deg=" << cartesian_warm_start_u0 * kRadToSteerDeg
           << ", xy_first_u_window_deg=["
           << cartesian_first_u_lower_est * kRadToSteerDeg << ", "
           << cartesian_first_u_upper_est * kRadToSteerDeg << "]"
           << ", xy_ctrl_bound_deg=["
           << cartesian_ctrl_lower * kRadToSteerDeg << ", "
           << cartesian_ctrl_upper * kRadToSteerDeg << "]"
           << ", xy_rate_bound_deg_s="
           << cartesian_ctrl_rate_upper * kRadToSteerDeg;
  }

  ADEBUG << "cartesian_blend_weight: " << cartesian_blend
         << ", steer_cmd_error: " << steer_cmd_error * kRadToSteerDeg
         << ", steer_cmd_cartesian: " << steer_cmd_cartesian * kRadToSteerDeg;
  ADEBUG << "control_cmd[0]: " << control_cmd[0] * kRadToSteerDeg;

  auto end_time = pnc::Time::NowInMilliSeconds();
  debug->set_slmpc_cost_time(end_time - start_time);
  ADEBUG << "MPC calculating time = " << end_time - start_time << " ms. ";

  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    mpc_solver_->ResetFirstControlBound();
    mpc_xy_solver_->ResetFirstControlBound();
  }

  // ==================================    横摆角速度偏差补偿项（直接使用）    ==================================
  // yaw_rate i control
  double kappa = debug->matched_position_point().path_point().kappa();
  double yaw_rate = local_view.localization->angular_velocity().z();
  // δ = L / R = L * kappa  => kappa = δ / L
  // ω = v / R = v * kappa = v * δ / L
  // 当前控制指令对应的角速度
  double yaw_rate_ref = control_cmd[0] * pnc::TruckStateProvider::speed() / wheel_base_;
  // 当前轨迹对应的角速度
  double yaw_rate_traj_ref = kappa * pnc::TruckStateProvider::speed();
  // 控制指令角速度与轨迹角速度 的偏差
  double yaw_rate_cmd_error = yaw_rate_ref - yaw_rate_traj_ref;
  // 实际角速度与轨迹角速度 的偏差
  double yaw_rate_traj_error = yaw_rate - yaw_rate_traj_ref;
  // 实际角速度与 控制指令角速度与轨迹角速度的均值 的偏差
  double yaw_rate_error = yaw_rate_traj_error - 0.5 * yaw_rate_cmd_error;

  // 横摆角速度偏差滤波
  // double yaw_rate_error = yaw_rate - yaw_rate_ref;
  // yaw_rate_error = yaw_rate_error_filter_.Filter(yaw_rate_error);
  yaw_rate_error = yaw_rate_error_mean_filter_.Update(yaw_rate_error);
  // double alpha = 0.5;
  // yaw_rate_error = alpha * yaw_rate_error + (1 - alpha) * prev_yaw_rate_error_;
  if (pnc::TruckStateProvider::speed() <= 40 / 3.6) {
    yaw_rate_error = pnc::Clamp(yaw_rate_error, -0.025, 0.025);
  } else {
    yaw_rate_error = pnc::Clamp(yaw_rate_error, -0.05, 0.05);
  }
  // 根据角速度的偏差，使用PID计算控制指令补偿量
  double steer_angle_yaw_rate = 
      -1 * yaw_rate_pid_controller_.Control(yaw_rate_error, FLAGS_control_period);
  steer_angle_yaw_rate = pnc::Clamp(steer_angle_yaw_rate, -5.0, 5.0);

  // 车速相关增益修正, 车速越高，增益越小， 此处增益为 0.3 ~ 1.0，只缩小不增大
  // 由 δ = ω * L / v 知： 横摆角速度误差与前轮转角的理论增益为 L / v
  steer_angle_yaw_rate *= pnc::Clamp(wheel_base_/v_temp, 0.3, 1.0);

  // 大曲率弯道衰减因子
  // 道路最小半径小于100m时，衰减因子为0.0，完全关闭横摆率修正
  // 直道时，衰减因子为1.0，完全使用横摆率修正
  double max_kappa_factor = -100 * std::fabs(max_kappa) + 1;
  max_kappa_factor = pnc::Clamp(max_kappa_factor, 0.0, 1.0);
  steer_angle_yaw_rate = max_kappa_factor * steer_angle_yaw_rate;

  // 通过车速查表得到不同车速下允许的最大横摆率修正转角，限制横摆率修正转角
  const double yaw_rate_steer_limit =
      yaw_rate_steer_limit_table_->Interpolate(                     // yaw_rate_steer_limit_scheduler
          std::max(0.0, pnc::TruckStateProvider::speed()) * 3.6);
  steer_angle_yaw_rate = pnc::Clamp(
      steer_angle_yaw_rate, -yaw_rate_steer_limit, yaw_rate_steer_limit);

  // 横摆角速度偏差补偿项（原始值）
  debug->set_lateral_error_rate(steer_angle_yaw_rate * kRadToSteerDeg);

  // 是否使用yaw_rate控制
  // 换道、大曲率弯道（半径小于250）、低速（10m/s内）时，target_weight = 0.0，不启用横摆角速度偏差修正，steer_blend_weight_ 趋于0
  double target_weight = 1.0;
  if (local_view.trajectory->lane_change_status().status() ==
          deepway::planning::LaneChangeStatus::LANE_CHANGE ||
      std::fabs(max_kappa) >= 1.0 / 250.0 || 
      pnc::TruckStateProvider::speed() < 10) {
    ADEBUG << "lane change";
    target_weight = 0.0;
  // } else {
  //   ADEBUG << "lane follow";
  //   double target_weight = 1.0;
  }

  // 一阶低通滤波平滑过渡
  double dt = FLAGS_control_period;
  double time_constant = 2.0;
  double alpha = dt / (time_constant + dt);
  // alpha = 0.02 / 2.02 = 1/101 ≈ 0.0099
  // 横摆角速度偏差修正增益
  steer_blend_weight_ =
      steer_blend_weight_ + alpha * (target_weight - steer_blend_weight_);
  steer_blend_weight_ = pnc::Clamp(steer_blend_weight_, 0.0, 1.0);

  ADEBUG << "steer_blend_weight: " << steer_blend_weight_;
  ADEBUG << "steer_angle_yaw_rate: "
         << steer_blend_weight_ * steer_angle_yaw_rate * kRadToSteerDeg;
  double steer_yawrate_cmd =
      steer_blend_weight_ * steer_angle_yaw_rate;


  // ==================================    横摆动力学状态耦合补偿项（实际未使用）    ==================================
  // steady heading error
  // 横摆动力学状态耦合补偿项（后轴侧偏 + 质心离心耦合项）
  double Cr = 5e6;
  double lf = wheel_base_ * 0.5;
  double lr = wheel_base_ * 0.5;
  double e2_ss = kappa * lr - lf / (2 * Cr) * injector_->vehicle_mass() * 
      pnc::TruckStateProvider::speed() * pnc::TruckStateProvider::speed() * 
      kappa / wheel_base_;
  double steer_angle_e2_ss = -1 * e2_ss;
  // 大曲率弯道衰减因子
  // 道路最小半径小于100m时，衰减因子为0.0，大于100m时，完全关闭补偿
  double e2_ss_factor = -200 * std::fabs(max_kappa) + 2;
  e2_ss_factor = pnc::Clamp(e2_ss_factor, 0.0, 1.0);
  steer_angle_e2_ss = e2_ss_factor * steer_angle_e2_ss;
  // 横摆动力学状态耦合补偿项
  debug->set_lateral_jerk(steer_angle_e2_ss * kRadToSteerDeg);


  // ==================================    航向角误差补偿项（直接使用）    ==================================
  // heading error compensation
  // 航向角误差补偿
  auto compute_steer_heading_comp = [&](double max_kappa, double heading_error,
                                       double velocity) -> double {
    ADEBUG << "max_kappa, heading_error, velocity: " << max_kappa << ", "
           << heading_error * kRadToDeg << ", " << velocity;

    // 根据车速查表得到不同车速下允许的最大航向角误差补偿增益
    if (velocity < 0.0) velocity = 0.0;
    const double heading_comp_gain =
        steer_heading_comp_gain_table_->Interpolate(velocity);      // steer_heading_comp_gain_scheduler
    double base_comp = -1.0 * heading_comp_gain * heading_error;

    ADEBUG << "heading_comp_gain: " << heading_comp_gain;

    return base_comp;
  };

  double steer_heading_error_compensation = compute_steer_heading_comp(
      max_kappa, debug->heading_error(), pnc::TruckStateProvider::speed());
  double heading_comp_limit_rad = 100.0 / kRadToSteerDeg;

  if (enable_steer_heading_compensation_limit_) {
    // 最大曲率计算的方向盘转角
    const double ref_max_kappa_steer_deg =
        std::atan(wheel_base_ * std::fabs(max_kappa)) * kRadToSteerDeg;

    const double speed_kph =
        std::max(0.0, pnc::TruckStateProvider::speed()) * 3.6;
    const double heading_comp_limit_base_deg =
        steer_heading_comp_limit_base_table_->Interpolate(speed_kph);   // steer_heading_comp_limit_base_scheduler
    // 航向角误差补偿限制
    const double heading_comp_limit_deg =
        ref_max_kappa_steer_deg * 0.3 + heading_comp_limit_base_deg;
    // 航向角误差补偿限制
    heading_comp_limit_rad = heading_comp_limit_deg / kRadToSteerDeg;

    // 航向角误差补偿量
    steer_heading_error_compensation = pnc::Clamp(
        steer_heading_error_compensation,
        -heading_comp_limit_rad,
        heading_comp_limit_rad);
    ADEBUG << "heading_comp_limit_deg(dynamic): " << heading_comp_limit_deg
           << ", heading_comp_limit_base_deg: "
           << heading_comp_limit_base_deg
           << ", speed_kph: " << speed_kph
           << ", ref_max_kappa_steer_deg: " << ref_max_kappa_steer_deg;
  }
  ADEBUG << "steer_heading_error_compensation: "
         << steer_heading_error_compensation * kRadToSteerDeg;

  // 是否使用航向角补偿
  // 换道、非智驾时，target_weight_2 = 0.0，不启用航向偏差修正，target_weight_2 趋于0
  double target_weight_2 = 1.0;
  // zjc@20260810 改为换道时继续使用航向偏差修正，避免其突变影响
  // if (local_view.trajectory->lane_change_status().status() ==
  //     deepway::planning::LaneChangeStatus::LANE_CHANGE || 
  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    target_weight_2 = 0.0;
  // } else {
  //   double target_weight_2 = 1.0;
  }
  // 航向角速度偏差修正增益
  heading_comp_blend_weight_ =
      heading_comp_blend_weight_ +
      alpha * (target_weight_2 - heading_comp_blend_weight_);
  heading_comp_blend_weight_ = pnc::Clamp(heading_comp_blend_weight_, 0.0, 1.0);
  ADEBUG << "heading_comp_blend_weight_: " << heading_comp_blend_weight_;

  // zjc@20260803 Add lookahead for heading error compensation
  if (std::abs(max_kappa_first) > 1.0 / 30.0 && 
      pnc::TruckStateProvider::speed() < 20.0 / 3.6) {
    lookahead_time_ += 0.001;
    lookahead_time_ = std::min(lookahead_time_, 0.4);
  } else {
    lookahead_time_ -= 0.001;
    lookahead_time_ = std::max(lookahead_time_, 0.1);
  }
  lookahead_time_ = pnc::Clamp(lookahead_time_, 0.1, 0.4);
  double lookahead_dis = pnc::TruckStateProvider::speed() * lookahead_time_;
  lookahead_dis = pnc::Clamp(lookahead_dis, 0.2, 3.0);

  // zjc@20260820 Optimize the overshoot after step excitation
  // 减小预瞄距离，减小补偿量
  double lane_change_lookahead_pct = 0.0;
  if (lane_change_excitation_filt_cnt_ > 0) {
    if (lane_change_excitation_filt_cnt_ <= 20) {
      lane_change_lookahead_pct = 1.0 - lane_change_excitation_filt_cnt_ * 0.05;
    }
    lookahead_dis *= lane_change_lookahead_pct;
  } else {
    lane_change_lookahead_pct = 1.0;
  }
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["lane_change_lookahead_pct"] = lane_change_lookahead_pct;
  }
  ADEBUG << "lane_change_lookahead_pct: " << lane_change_lookahead_pct;

  pnc::TrajectoryPoint lookahead_point =
      std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(lookahead_dis, 0.0));
  double lookahead_heading_error_raw = pnc::NormalizeAngle(0.0 - lookahead_point.path_point().theta());
  double lookahead_heading_error_diff = matched_position_point_.path_point().theta() - 
                                                lookahead_point.path_point().theta();
  double lookahead_heading_error = pnc::NormalizeAngle(debug->heading_error() + lookahead_heading_error_diff);
  
  double diff_heading_error_lookahead = 
    (lookahead_heading_error - lookahead_heading_error_before_) / FLAGS_control_period;
  const double KDiffHeadingERROR = 8.0 / kRadToDeg;
  double lookahead_heading_error_used = lookahead_heading_error;
  if (std::fabs(diff_heading_error_lookahead) >= KDiffHeadingERROR) {
    AERROR << "Abnormal lookahead heading error changes !!!";
    const double kAlpha = 0.05;
    lookahead_heading_error_used = kAlpha * lookahead_heading_error + (1 - kAlpha) * lookahead_heading_error_before_;
  } else {
    lookahead_heading_error_used = 0.5 * lookahead_heading_error + 0.5 * lookahead_heading_error_before_;
  }
  lookahead_heading_error_before_ = lookahead_heading_error_used;
  
  double steer_heading_error_comp_lookahead = compute_steer_heading_comp(
    max_kappa, lookahead_heading_error_used, pnc::TruckStateProvider::speed());

  // zjc@20260904: Reduce the heading_error_comp_lookahead output at high speeds
  // compute_steer_heading_comp() 是基于kp=1的航向角误差的P控制器，无ID控制，高速阶段航向角误差补偿量过大导致车辆画龙
  double heading_error_comp_kp = 1.0;
  if (!use_cartesian_output && std::abs(max_kappa) < 1.0 / 100.0) {
    if (pnc::TruckStateProvider::speed() > 75.0 / 3.6) {
      heading_error_comp_kp = 0.15;
    } else if (pnc::TruckStateProvider::speed() > 60.0 / 3.6) {
      heading_error_comp_kp = 0.2;
    } else if (pnc::TruckStateProvider::speed() > 40.0 / 3.6) {
      heading_error_comp_kp = 0.4;
    } else {
      heading_error_comp_kp = 0.6;
    }
  }
  // 一阶平滑渐变系数，取值(0,1]，越小过渡越平缓
  const double smooth_alpha_kp = 0.1;
  heading_error_comp_kp_ += smooth_alpha_kp * (heading_error_comp_kp - heading_error_comp_kp_);
  heading_error_comp_kp_ = pnc::Clamp(heading_error_comp_kp_, 0.2, 1.0);
  steer_heading_error_comp_lookahead = 0.0 - heading_error_comp_kp_ * lookahead_heading_error_used;
  
  steer_heading_error_comp_lookahead = pnc::Clamp(steer_heading_error_comp_lookahead,
    -heading_comp_limit_rad, heading_comp_limit_rad);
  double steer_heading_error_lookahead =
      heading_comp_blend_weight_ * steer_heading_error_comp_lookahead;

  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["lookahead_time"] = lookahead_time_;
    (*nv_ptr_)["lookahead_dis"] = lookahead_dis;
    (*nv_ptr_)["lookahead_heading_error_raw"] = lookahead_heading_error_raw;
    (*nv_ptr_)["lookahead_heading_error_diff"] = lookahead_heading_error_diff;
    (*nv_ptr_)["lookahead_heading_error"] = lookahead_heading_error;
    (*nv_ptr_)["lookahead_heading_error_used"] = lookahead_heading_error_used;
    (*nv_ptr_)["diff_heading_error_lookahead"] = diff_heading_error_lookahead;

    (*nv_ptr_)["heading_error_comp_kp"] = heading_error_comp_kp_;
    (*nv_ptr_)["heading_comp_blend_weight"] = heading_comp_blend_weight_;
    (*nv_ptr_)["steer_heading_error_compensation"] = steer_heading_error_compensation * kRadToSteerDeg;
    (*nv_ptr_)["steer_heading_error_comp_lookahead"] = steer_heading_error_comp_lookahead * kRadToSteerDeg;
    (*nv_ptr_)["steer_heading_error_comp_bound"] = heading_comp_limit_rad * kRadToSteerDeg;
    (*nv_ptr_)["steer_heading_error_lookahead"] = steer_heading_error_lookahead * kRadToSteerDeg;
  }
  ADEBUG << "lookahead_time: " << lookahead_time_;
  ADEBUG << "lookahead_dis: " << lookahead_dis;
  ADEBUG << "lookahead_heading_error_raw: " << lookahead_heading_error_raw;
  ADEBUG << "lookahead_heading_error_diff: " << lookahead_heading_error_diff;
  ADEBUG << "lookahead_heading_error: " << lookahead_heading_error;
  ADEBUG << "lookahead_heading_error_used: " << lookahead_heading_error_used;
  ADEBUG << "diff_heading_error_lookahead: " << diff_heading_error_lookahead;

  ADEBUG << "steer_heading_error_comp_lookahead: " << steer_heading_error_comp_lookahead * kRadToSteerDeg;
  ADEBUG << "steer_heading_error_comp_bound: " << heading_comp_limit_rad * kRadToSteerDeg;
  ADEBUG << "steer_heading_error_lookahead: " << steer_heading_error_lookahead * kRadToSteerDeg;

  const double steer_heading_error =
      heading_comp_blend_weight_ * steer_heading_error_compensation;


  // ==================================    曲率补偿项（部分使用）    ==================================
  // feedforward, not used
  double matched_kappa = matched_position_point_.path_point().kappa();
  double steer_feedforward = wheel_base_ * matched_kappa;
  ADEBUG << "matched_kappa: " << matched_kappa;
  // zjc@20260729: use feedforward at large curvature when larger laterr
  bool use_feedforward_flag = false;
  if (((mpc_xy_laterr > 0.05 && max_kappa_first < -1.0 / 30.0) || 
       (mpc_xy_laterr < -0.05 && max_kappa_first > 1.0 / 30.0)) &&
      ((!pre_control_cmd_xy_.empty()) && 
       ((pre_control_cmd_xy_[0] < -50.0 / kRadToSteerDeg && max_kappa_first < -1.0 / 50.0) ||
        (pre_control_cmd_xy_[0] > 50.0 / kRadToSteerDeg && max_kappa_first > 1.0 / 50.0))) &&
      (pnc::TruckStateProvider::speed() < 25.0 / 3.6)) {
    use_feedforward_flag = true;
  } else {
    use_feedforward_flag = false;
  }
  if (use_feedforward_flag) {
    if (feedforward_factor_ < 0.2) {
      feedforward_factor_ += 0.004;
    }
  } else if (prev_use_feedforward_flag_ && 
    ((mpc_xy_laterr > 0.02 && max_kappa_first < -1.0 / 30.0) || 
     (mpc_xy_laterr < -0.02 && max_kappa_first > 1.0 / 30.0))) {
    use_feedforward_flag = true;
    if (feedforward_factor_ > 0.1) {
      feedforward_factor_ -= 0.002;
      feedforward_factor_ = std::max(feedforward_factor_, 0.1);
    } else if (feedforward_factor_ < 0.1) {
      feedforward_factor_ += 0.002;
      feedforward_factor_ = std::min(feedforward_factor_, 0.1);
    }
  } else {
    if (feedforward_factor_ > 0.0) {
      feedforward_factor_ -= 0.004;
    }
  }
  feedforward_factor_ = pnc::Clamp(feedforward_factor_, 0.0, 0.2);
  prev_use_feedforward_flag_ = use_feedforward_flag;


  // ==================================    横向误差补偿项    ==================================
  // zjc@20260804 Add lateral error PID compensation
  double lat_err_matched = pnc::Clamp(debug->mpc_l_error(), -0.3, 0.3);
  double vehicle_speed = pnc::TruckStateProvider::speed();

  // 根据车速动态调整P参数
  double lat_err_pid_kp = 0.1;
  if (vehicle_speed > 10.0 / 3.6 && vehicle_speed <= 15.0 / 3.6) {
    lat_err_pid_kp = 0.1 + 0.06 * (vehicle_speed * 3.6 - 10.0);
  } else if (vehicle_speed > 15.0 / 3.6 && vehicle_speed <= 25.0 / 3.6) {
    lat_err_pid_kp = 0.4 - 0.035 * (vehicle_speed * 3.6 - 15.0);
  } else if (vehicle_speed > 25.0 / 3.6) {
    lat_err_pid_kp = 0.05;
  }
  lat_err_pid_kp = pnc::Clamp(lat_err_pid_kp, 0.01, 0.4);
  lat_err_pid_controller_.SetP(lat_err_pid_kp);

  // 积分冻结条件：低速 / 大横向误差 / 大曲率弯道
  const bool hold_integral = (vehicle_speed < 0.9) ||
                             (std::abs(debug->mpc_l_error()) > 0.2) ||
                             (std::abs(matched_kappa) > 1.0 / 30.0);
  lat_err_pid_controller_.SetIntegratorHold(hold_integral);
  double lat_err_pid_out = 0.0 - lat_err_pid_controller_.Control(
    lat_err_matched, FLAGS_control_period);
  
  auto get_target_steer_limit = [&](double kappa, double max_kappa_first, 
                                    double lat_err, double velocity) -> double {
    if (velocity < 0.0) velocity = 0.0;
    if (velocity > 70.0 / 3.6) {
      return 5.0;
    } else if (velocity > 60.0 / 3.6) {
      return 8.0;
    } else if (velocity > 50.0 / 3.6) {
      return 12.0;
    } else if (velocity > 40.0 / 3.6) {
      return 18.0;
    } else if (velocity > 25.0 / 3.6) {
      return 25.0;
    } else {
      if (velocity < 8.0 / 3.6 && std::abs(lat_err) < 0.1 &&
          std::abs(kappa) < 1.0 / 500.0) {
        return 5.0;
      } else if ((lat_err > 0.1 && max_kappa_first < -1.0 / 30.0) || 
                (lat_err < -0.1 && max_kappa_first > 1.0 / 30.0)) {
        return 100.0;
      } else {
        return 50.0;
      }
    }
  };
  double target_steer_limit = get_target_steer_limit(matched_kappa, max_kappa_first, 
                                                     debug->mpc_l_error(), vehicle_speed);
  // 一阶平滑渐变系数，取值(0,1]，越小过渡越平缓
  const double smooth_alpha = 0.1;
  lat_err_pid_comp_limit_deg_ += smooth_alpha * (target_steer_limit - lat_err_pid_comp_limit_deg_);
  lat_err_pid_comp_limit_deg_ = pnc::Clamp(lat_err_pid_comp_limit_deg_, 3.0, 150.0);

  double lat_err_pid_comp = pnc::Clamp(lat_err_pid_out, 
                                        -lat_err_pid_comp_limit_deg_ / kRadToSteerDeg, 
                                        lat_err_pid_comp_limit_deg_ / kRadToSteerDeg);

  AINFO << "lat_err_pid_kp: " << lat_err_pid_kp;
  AINFO << "lat_err_pid_hold_integral: " << hold_integral;
  AINFO << "lat_err_pid_comp_target_limit: " << target_steer_limit;
  AINFO << "lat_err_pid_comp_bound: " << lat_err_pid_comp_limit_deg_;
  AINFO << "lat_err_pid_out_raw: " << lat_err_pid_out * kRadToSteerDeg;
  AINFO << "lat_err_pid_comp_used: " << lat_err_pid_comp * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["lat_err_pid_kp"] = lat_err_pid_kp;
    (*nv_ptr_)["lat_err_pid_hold_integral"] = hold_integral;
    (*nv_ptr_)["lat_err_pid_comp_target_limit"] = target_steer_limit;
    (*nv_ptr_)["lat_err_pid_comp_bound"] = lat_err_pid_comp_limit_deg_;
    (*nv_ptr_)["lat_err_pid_out_raw"] = lat_err_pid_out * kRadToSteerDeg;
    (*nv_ptr_)["lat_err_pid_comp_used"] = lat_err_pid_comp * kRadToSteerDeg;
  }


  // zjc@20260907 Limit error-comp when serpentine‑driving at high-speed
  // zjc@20260909 Add steer-slope to the serpentine‑driving judgment conditions
  // zjc@20261026 Add safety_guardian ego_sway_warn to the serpentine‑driving judgment conditions
  // 判断产生画龙
  serpentine_params_.kappa_thresh = 1e-3;
  serpentine_params_.window_frame_cnt = 300U;
  serpentine_params_.min_sample = 20U;
  serpentine_params_.lat_err_cross_zero_thresh = 2;
  serpentine_params_.heading_err_cross_zero_thresh = 3;
  serpentine_params_.steer_req_reverse_thresh = 3;
  serpentine_params_.steer_act_reverse_thresh = 3;
  serpentine_params_.steer_slope_reverse_thresh = 3;
  serpentine_params_.lat_err_peak_thresh = 0.02;
  serpentine_params_.heading_err_peak_thresh = 0.003;
  serpentine_params_.steer_req_peak_thresh = 4.0;
  serpentine_params_.steer_act_peak_thresh = 3.0;
  serpentine_params_.steer_slope_peak_thresh = 0.12;
  serpentine_params_.hold_frame_thresh = 50;
  serpentine_detector_.Update(serpentine_params_);

  bool is_serpentine_driving = false;
  if (std::isfinite(steer_cmd_error) && !use_cartesian_output) {
    is_serpentine_driving = serpentine_detector_.IsSerpentineDrivingDetected(
      matched_kappa, debug->mpc_l_error(), debug->heading_error(), 
      steer_cmd_error * kRadToSteerDeg, real_steering_angle_ * kRadToSteerDeg);
  } else {
    serpentine_detector_.Reset();
  }

  int safety_sway_warn_status = 0;
  if (local_view.safety_guardian.get() != nullptr && local_view.safety_guardian->has_alarms()) {
    safety_sway_warn_status = local_view.safety_guardian->alarms().ego_sway_warn();
  }
  AINFO << "safety_sway_warn_status: " << safety_sway_warn_status;

  // 画龙时减小补偿
  double target_error_comp_factor = 1.0;
  if (is_serpentine_driving || safety_sway_warn_status > 0) {
    if (std::abs(max_kappa) < 5e-4) {
      target_error_comp_factor = 0.2;
      if (std::abs(steer_cmd_error) < std::abs(steer_heading_error_lookahead)) {
        target_error_comp_factor = 0.1;
      }
    } else {
      target_error_comp_factor = 0.4;
    }
  }

  // 补偿系数过渡
  double smooth_alpha_error = 0.02;
  if (target_error_comp_factor > error_comp_factor_) {
    smooth_alpha_error = 0.005;
  }
  error_comp_factor_ += smooth_alpha_error * (target_error_comp_factor - error_comp_factor_);
  error_comp_factor_ = pnc::Clamp(error_comp_factor_, 0.1, 1.0);

  steer_yawrate_cmd *= error_comp_factor_;
  steer_heading_error_lookahead *= error_comp_factor_;
  lat_err_pid_comp *= error_comp_factor_;
  AINFO << "is_serpentine_driving: " << is_serpentine_driving;
  AINFO << "error_comp_factor: " << error_comp_factor_;

  // zjc@20260920 Add the switch for the compensation items
  if (!FLAGS_use_laterr_comp) {
    lat_err_pid_comp = 0.0;
  }
  if (!FLAGS_use_phierr_comp) {
    steer_heading_error_lookahead = 0.0;
  }
  if (!FLAGS_use_yawrate_comp) {
    steer_yawrate_cmd = 0.0;
  }


  AINFO << "steer_yawrate_cmd_final: " << steer_yawrate_cmd * kRadToSteerDeg;
  AINFO << "heading_error_lookahead_cmd_final: " << steer_heading_error_lookahead * kRadToSteerDeg;
  AINFO << "lat_err_pid_comp_final: " << lat_err_pid_comp * kRadToSteerDeg;

  // dead control
  double dead_threshold = 2.5 / kRadToSteerDeg;
  if (!FLAGS_use_mpc_dead) {
    dead_threshold = 0.0;
  }
  if (fabs(control_cmd[0]) <= dead_threshold) {
    control_cmd[0] = 0.0;
  } else {
    if (control_cmd[0] > 0) {
      control_cmd[0] = control_cmd[0] - dead_threshold;
    } else {
      control_cmd[0] = control_cmd[0] + dead_threshold;
    }
  }

  // mpc calculation result
  ADEBUG << "------Command Update------";
  double steer_angle_raw =
      control_cmd[0] + 0 * steer_angle_e2_ss +
      steer_yawrate_cmd + steer_heading_error;

  // zjc@20260803 Add lookahead for heading error compensation
  double steer_angle_raw_lookahead =
      control_cmd[0] + 0 * steer_angle_e2_ss +
      steer_yawrate_cmd + steer_heading_error_lookahead;
  // zjc@20260729: use feedforward at large curvature when larger laterr
  if (FLAGS_use_pointy_tractor_parameters) {
    steer_angle_raw += steer_feedforward * feedforward_factor_;
    steer_angle_raw_lookahead += steer_feedforward * feedforward_factor_;
  }
  AINFO << "steer_angle_sum_old: " << steer_angle_raw * kRadToSteerDeg;
  AINFO << "steer_angle_sum_lookahead: " << steer_angle_raw_lookahead * kRadToSteerDeg;
  AINFO << "steer_angle_sum_lookahead-old_diff: " << 
    (steer_angle_raw_lookahead - steer_angle_raw) * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_angle_sum_old"] = steer_angle_raw * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_sum_lookahead"] = steer_angle_raw_lookahead * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_sum_lookahead_old_diff"] = 
      (steer_angle_raw_lookahead - steer_angle_raw) * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_sum_old_plus_lat_pid"] = 
      (steer_angle_raw + lat_err_pid_comp) * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_sum_lookahead_plus_lat_pid"] = 
      (steer_angle_raw_lookahead + lat_err_pid_comp) * kRadToSteerDeg;
    (*nv_ptr_)["error_comp_factor"] = error_comp_factor_;
    (*nv_ptr_)["is_serpentine_driving"] = is_serpentine_driving;
  }

  steer_angle_raw += lat_err_pid_comp;
  steer_angle_raw_lookahead += lat_err_pid_comp;
  AINFO << "steer_angle_sum_old_plus_lat_pid: " << 
    steer_angle_raw * kRadToSteerDeg;
  AINFO << "steer_angle_sum_lookahead_plus_lat_pid: " << 
    steer_angle_raw_lookahead * kRadToSteerDeg;

  AINFO << "steer_angle_e2_ss: " << steer_angle_e2_ss * kRadToSteerDeg;
  AINFO << "old_steer_heading_error: " << steer_heading_error * kRadToSteerDeg;
  AINFO << "steer_feedforward_raw: " << steer_feedforward * kRadToSteerDeg;
  AINFO << "steer_feedforward_used: " << steer_feedforward * feedforward_factor_ * kRadToSteerDeg;
  ADEBUG << "use_feedforward_flag: " << use_feedforward_flag;
  ADEBUG << "feedforward_factor: " << feedforward_factor_;
  ADEBUG << "current_steer_bound: " << current_steer_bound * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_cmd_mpc_output_blended"] = mpc_steer_blended * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_raw_before_bound"] = steer_angle_raw * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_raw_lookahead_before_bound"] = 
      steer_angle_raw_lookahead * kRadToSteerDeg;
    (*nv_ptr_)["current_steer_bound"] = current_steer_bound * kRadToSteerDeg;
  }
  steer_angle_raw =
      pnc::Clamp(steer_angle_raw, -current_steer_bound, current_steer_bound);
  steer_angle_raw_lookahead =
      pnc::Clamp(steer_angle_raw_lookahead, -current_steer_bound, current_steer_bound);
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_angle_raw_old"] = steer_angle_raw * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_raw_lookahead"] = steer_angle_raw_lookahead * kRadToSteerDeg;
    (*nv_ptr_)["mpc_steering"] = control_cmd[0] * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_e2_ss"] = steer_angle_e2_ss * kRadToSteerDeg;
    (*nv_ptr_)["steer_yawrate_cmd"] = steer_yawrate_cmd * kRadToSteerDeg;
    (*nv_ptr_)["steer_heading_error"] = steer_heading_error * kRadToSteerDeg;
    (*nv_ptr_)["matched_kappa"] = matched_kappa;
    (*nv_ptr_)["use_feedforward_flag"] = use_feedforward_flag;
    (*nv_ptr_)["feedforward_factor"] = feedforward_factor_;
    (*nv_ptr_)["steer_feedforward"] = steer_feedforward * kRadToSteerDeg;
    (*nv_ptr_)["steer_feedforward_used"] = steer_feedforward * feedforward_factor_ * kRadToSteerDeg;
    (*nv_ptr_)["heading_error_lookahead_cmd_final"] = steer_heading_error_lookahead * kRadToSteerDeg;
    (*nv_ptr_)["lat_err_pid_comp_cmd_final"] = lat_err_pid_comp * kRadToSteerDeg;
    (*nv_ptr_)["use_mpc_dead_flag"] = FLAGS_use_mpc_dead;
    (*nv_ptr_)["use_laterr_comp_flag"] = FLAGS_use_laterr_comp;
    (*nv_ptr_)["use_phierr_comp_flag"] = FLAGS_use_phierr_comp;
    (*nv_ptr_)["use_yawrate_comp_flag"] = FLAGS_use_yawrate_comp;
  }

  // Switch to heading error compensation with lookahead
  double steer_angle_raw_filter = 0.0;
  if (config_.enable_steer_adaptive_filter()) {
    const double steer_filter_tau =
        steer_filter_tau_table_->Interpolate(std::fabs(v_temp) * 3.6);      // steer_filter_tau_gain_scheduler
    steer_adaptive_filter_.SetTau(steer_filter_tau);
    steer_angle_raw_filter = steer_adaptive_filter_.Filter(steer_angle_raw_lookahead);
  } else {
    steer_angle_raw_filter = steer_digital_filter_.Filter(steer_angle_raw_lookahead);
  }
  steer_angle_raw_filter = pnc::Clamp(
      steer_angle_raw_filter, -current_steer_bound, current_steer_bound);
  prev_steer_angle_raw_ = steer_angle_raw_filter;
  
  injector_->set_steering(steer_angle_raw_filter);
  debug->set_steering(steer_angle_raw_filter);
  AINFO << "raw steering: " << steer_angle_raw_filter * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_angle_raw_filter"] = steer_angle_raw_filter * kRadToSteerDeg;
  }
  // performance analysis
  // PerformanceAnalysis(predicted_state, control_cmd, debug);
  // CsvAnalysis(&predicted_state, &control_cmd, debug);

  // mpc cost time
  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  ADEBUG << "after cost time = " << pnc::Time::NowInMilliSeconds() - end_time
        << " ms. ";

  // csv
  if (FLAGS_enable_csv_log) {
    static unsigned long long lat_csv_frame_id = 0ULL;
    const std::string planning_traj_xy =
        SerializeTrajectoryPoints(trajectory_analyzer_.trajectory_points());
    const std::string xy_ref_traj_xy =
        SerializeTrajectoryPoints(resample_trajectory_xy_);
    const std::string error_ref_traj_xy =
        SerializeTrajectoryPointsWithSpeedFloor(resample_trajectory_, 2.0);
    const std::string xy_pred_traj_xy =
        SerializePredictedXyTrajectory(predicted_state_xy, state_size_xy_);
    const std::string error_pred_traj_xy = SerializeErrorPredictedTrajectory(
        predicted_state_error, resample_trajectory_, state_size_);
    const double arc_len_xy_ref_m =
        ComputeArcLengthFromTrajectoryPoints(resample_trajectory_xy_);
    const double arc_len_xy_pred_m =
        ComputeArcLengthFromPredictedXyTrajectory(predicted_state_xy, state_size_xy_);
    double arc_len_error2xy_pred_m = 0.0;
    const std::string error2xy_pred_traj_xy = SerializeErrorControlProjectedTrajectory(
        control_cmd_error, predicted_state_error, resample_trajectory_,
        state_size_, wheel_base_, mpc_ts_, config_.steering_tau(),
        real_steering_angle_, max_steer_degree_,
        prediction_horizon_, &arc_len_error2xy_pred_m);

    const double mpc_steer_blended_deg = mpc_steer_blended * kRadToSteerDeg;
    const double final_steer_cmd_deg = steer_angle_raw_filter * kRadToSteerDeg;
    const std::string error_ctrl_seq_deg =
        SerializeDoubleVector(control_cmd_error, kRadToSteerDeg);
    const std::string cartesian_ctrl_seq_deg =
        SerializeDoubleVector(control_cmd_xy, kRadToSteerDeg);
    const std::string cartesian_u_ref_seq_deg =
        SerializeVectorXdComponentVector(reference_control_vec_xy_, 0,
                                         kRadToSteerDeg);
    const double pre_steer_cmd_deg =
        (pre_control_cmd_.empty() ? control_cmd[0] : pre_control_cmd_[0]) *
        kRadToSteerDeg;
    const double wall_time_s = pnc::Time::NowInSeconds();

    lat_control_log_file_ << lat_csv_frame_id++ << ", "
                          << local_view.hnp_status->status() << ", "
                          << debug->mpc_l_error() << ", "
                          << lateral_error_before_ << ", "
                          << debug->heading_error() * kRadToDeg << ", "
                          << pnc::NormalizeAngle(0.0 - matched_position_point_.path_point().theta()) * kRadToDeg << ", "
                          << heading_error_before_ * kRadToDeg << ", "
                          << theta_bias_ * kRadToDeg << ", "
                          << theta_bias_ * theta_blend_weight_ * kRadToDeg << ", "
                          << debug->matched_position_point().path_point().kappa() << ", "
                          << debug->matched_position_point().path_point().x() << ", "
                          << debug->matched_position_point().path_point().y() << ", "
                          << real_steering_angle_ * kRadToSteerDeg << ", "
                          << steer_angle_raw_filter * kRadToSteerDeg << ", "
                          << steer_feedforward * kRadToSteerDeg << ", "
                          << yaw_rate << ", "
                          << yaw_rate_ref << ", "
                          << yaw_rate_error << ", "
                          << (yaw_rate_error - prev_yaw_rate_error_) / 0.01 << ", "
                          << steer_angle_yaw_rate * kRadToSteerDeg << ", "
                          << steer_angle_e2_ss * kRadToSteerDeg << ", "
                          << (debug->mpc_l_error() - lateral_error_before_) / FLAGS_control_period << ", "
                          << max_kappa << ", "
                          << steer_angle_raw * kRadToSteerDeg << ", "
                          << mpc_steer_blended_deg << ", "
                          << pre_steer_cmd_deg << ", "
                          << steer_cmd_error * kRadToSteerDeg << ", "
                          << steer_cmd_cartesian * kRadToSteerDeg << ", "
                          << steer_yawrate_cmd * kRadToSteerDeg << ", "
                          << steer_heading_error_compensation * kRadToSteerDeg << ", "
                          << steer_heading_error * kRadToSteerDeg << ", "
                          << heading_comp_blend_weight_ << ", "
                          << pnc::TruckStateProvider::speed() << ", "
                          << cartesian_blend << ", "
                          << (1.0 - cartesian_blend) << ", "
                          << static_cast<int>(cartesian_blend >= 0.5) << ", "
                          << debug->iteration_number() << ", "
                          << std::fixed << std::setprecision(9) << wall_time_s
                          << std::defaultfloat << ", "
                          << mpc_ts_ << ", "
                          << solve_status_to_debug << ", "
                          << error_solve_status << ", "
                          << error_iteration_number << ", "
                          << error_osqp_obj << ", "
                          << error_osqp_run_time_s << ", "
                          << error_osqp_rho_estimate << ", "
                          << error_warm_start_u0 * kRadToSteerDeg << ", "
                          << error_ctrl_lower * kRadToSteerDeg << ", "
                          << error_ctrl_upper * kRadToSteerDeg << ", "
                          << error_ctrl_rate_upper * kRadToSteerDeg << ", "
                          << cartesian_solve_status << ", "
                          << cartesian_iteration_number << ", "
                          << cartesian_osqp_obj << ", "
                          << cartesian_osqp_run_time_s << ", "
                          << cartesian_osqp_rho_estimate << ", "
                          << cartesian_warm_start_u0 * kRadToSteerDeg << ", "
                          << cartesian_first_u_lower_est * kRadToSteerDeg << ", "
                          << cartesian_first_u_upper_est * kRadToSteerDeg << ", "
                          << cartesian_ctrl_lower * kRadToSteerDeg << ", "
                          << cartesian_ctrl_upper * kRadToSteerDeg << ", "
                          << cartesian_ctrl_rate_upper * kRadToSteerDeg << ", "
                          << pnc::TruckStateProvider::tractor_x() << ", "
                          << pnc::TruckStateProvider::tractor_y() << ", "
                          << pnc::TruckStateProvider::tractor_heading() << ", "
                          << pnc::TruckStateProvider::localize_pose().x << ", "
                          << pnc::TruckStateProvider::localize_pose().y << ", "
                          << pnc::TruckStateProvider::localize_pose().heading << ", "
                          << planning_traj_xy << ", "
                          << xy_ref_traj_xy << ", "
                          << error_ref_traj_xy << ", "
                          << xy_pred_traj_xy << ", "
                          << error_pred_traj_xy << ", "
                          << error2xy_pred_traj_xy << ", "
                          << arc_len_xy_ref_m << ", "
                          << arc_len_xy_pred_m << ", "
                          << arc_len_error2xy_pred_m << ", "
                          << final_steer_cmd_deg << ", "
                          << error_ctrl_seq_deg << ", "
                          << cartesian_ctrl_seq_deg << ", "
                          << cartesian_u_ref_seq_deg
                          << std::endl;
  }

  // update previous result
  if (error_solver_ready) {
    pre_predicted_state_ = std::move(predicted_state_error);
    pre_control_cmd_ = std::move(control_cmd_error);
  }
  if (cartesian_solver_ready) {
    pre_predicted_state_xy_ = std::move(predicted_state_xy);
    pre_control_cmd_xy_ = std::move(control_cmd_xy);
  }

  prev_yaw_rate_error_ = yaw_rate_error;
  // zjc@20261020 Fix L4-39640
  // prev_lateral_error_ = debug->mpc_l_error();

  return true;
}

void LatController::UpdateControlBound() {
  ADEBUG << "------Update Control Bound------";
  // control lower and upper bound, need change by model
  const double current_steer_bound =
      steer_bound_interpolation_table_->Interpolate(                      // steer_bound_gain_scheduler
          pnc::TruckStateProvider::speed() * 3.6);
  const double cartesian_steer_bound = std::max(
      current_steer_bound,
      kCartesianMpcSteerWheelBoundDeg / kRadToDeg / steer_ratio_);

  lower_control_bound_ << -1.0 * current_steer_bound;
  upper_control_bound_ << current_steer_bound;

  // control rate bound
  const double current_steer_rate_bound =
      steer_rate_bound_table_->Interpolate(                               //steer_rate_bound_gain_scheduler
          pnc::TruckStateProvider::speed() * 3.6);
  lower_control_rate_bound_ << -1.0 * current_steer_rate_bound;
  upper_control_rate_bound_ << current_steer_rate_bound;

  mpc_solver_->SetControlBound(lower_control_bound_, 
                               upper_control_bound_,
                               lower_control_rate_bound_,
                               upper_control_rate_bound_);

  lower_control_bound_xy_ = Eigen::VectorXd::Zero(control_size_xy_);
  upper_control_bound_xy_ = Eigen::VectorXd::Zero(control_size_xy_);
  lower_control_rate_bound_xy_ = Eigen::VectorXd::Zero(control_size_xy_);
  upper_control_rate_bound_xy_ = Eigen::VectorXd::Zero(control_size_xy_);

  lower_control_bound_xy_ << -1.0 * cartesian_steer_bound;
  upper_control_bound_xy_ << cartesian_steer_bound;
  lower_control_rate_bound_xy_ << lower_control_rate_bound_(0);
  upper_control_rate_bound_xy_ << upper_control_rate_bound_(0);

  if (mpc_xy_solver_) {
    mpc_xy_solver_->SetControlBound(lower_control_bound_xy_,
                                    upper_control_bound_xy_,
                                    lower_control_rate_bound_xy_,
                                    upper_control_rate_bound_xy_);
  }
  if (nv_ptr_ != nullptr) {
    (*nv_ptr_)["mpc_control_bound_error"] = current_steer_bound * kRadToSteerDeg;
    (*nv_ptr_)["mpc_control_bound_xy"] = cartesian_steer_bound * kRadToSteerDeg;
    (*nv_ptr_)["mpc_control_rate_bound"] = current_steer_rate_bound * kRadToSteerDeg;
  }
  ADEBUG << "cartesian_steer_bound: " << cartesian_steer_bound * kRadToSteerDeg;
  ADEBUG << "lower_control_bound_: " << lower_control_bound_.transpose();
  ADEBUG << "upper_control_bound_: " << upper_control_bound_.transpose();
  ADEBUG << "lower_control_rate_bound_: " << lower_control_rate_bound_.transpose();
  ADEBUG << "upper_control_rate_bound_: " << upper_control_rate_bound_.transpose();
}

void LatController::UpdateState(MpcSlDebug* const debug, const LocalView& local_view) {
  // TODO: 这里逻辑混乱
  ComputeLongitudinalLateralErrors(debug, local_view);

  matrix_state_(0, 0) = debug->mpc_l_error();
  matrix_state_(1, 0) = debug->heading_error();
  matrix_state_(2, 0) = real_steering_angle_;

  ADEBUG << "error_mpc_laterr: " << matrix_state_(0, 0);
  ADEBUG << "error_mpc_phierr: " << matrix_state_(1, 0);
  ADEBUG << "error_mpc_input_delta: " << matrix_state_(2, 0);
}

/**
 * 计算横纵向误差
 * 根据时间匹配点主要用于纵向误差的计算
 * 根据位置匹配点主要用于横向误差的计算
 * 
 * 在变道过程中用预瞄，在大曲率弯道不用预瞄
 * 
 * 横向误差变化太大（单帧0.01m, 每秒超过0.5m）时对横向误差做滤波，95%历史数据
 * 车速较高（> 20 km/h）时对航向角误差做修正，基于卡尔曼滤波优化航向角误差
 *                    车速高低速切换时， 对航向角误差的修正做平滑过渡
 */
void LatController::ComputeLongitudinalLateralErrors(MpcSlDebug* const debug, const LocalView& local_view) {
  ADEBUG << "------Compute Longitudinal and Lateral Errors------";
  const double find_matched_point_time = pnc::Time::NowInSeconds();
  // ADEBUG << " matched point time: = " << std::fixed << std::setprecision(10)
  //        << find_matched_point_time << " s. ";

  // 时间匹配点和位置匹配点
  auto result = trajectory_analyzer_.QueryNearestPointByAbsoluteTime(
      find_matched_point_time);
  matched_point_ = result.second;

  debug->mutable_matched_point()->CopyFrom(matched_point_);
  AINFO << "matched_point: " << matched_point_.ShortDebugString();

  double s_matched = 0.0;
  double s_dot_matched = 0.0;
  double d_matched = 0.0;
  double d_dot_matched = 0.0;

  // matched_position_point_ =
  //     std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(0.0, 0.0));
  // if (FLAGS_use_utm_coordinate) {
  //   matched_position_point_ =
  //     std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(
  //       pnc::TruckStateProvider::tractor_x(), 
  //       pnc::TruckStateProvider::tractor_y()));
  // }
  // debug->mutable_matched_position_point()->CopyFrom(matched_position_point_);
  ADEBUG << "config_.kappa_lateral_gain(): " << config_.kappa_lateral_gain();

  // zjc@20261012 debug:L4-37775 Cancel the lookahead based on lane_change_status
  // if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
  //   is_first_lane_change_ = true;
  // }
  // if (pre_lane_change_status_ == planning::LaneChangeStatus::LANE_CHANGE &&
  //     local_view.trajectory->lane_change_status().status() == 
  //         planning::LaneChangeStatus::LANE_FOLLOW) {
  //   // 从变道结束，进入正常车道
  //   is_first_lane_change_ = false;
  // }
  /**
   * QueryMatchedTrajectoryPoint(x, y) 的作用是在参考轨迹上找到距离坐标 (x, y) 最近的点。
   * 在车辆本体坐标系中, x 方向 = 车头朝向（纵向）, y 方向 = 车身左侧（横向）。
   * QueryMatchedTrajectoryPoint(x, 0.0) 的含义是：在车头正前方 x 米处找轨迹上的匹配点
   */
  // if ((local_view.trajectory->lane_change_status().status() == 
  //         planning::LaneChangeStatus::LANE_CHANGE) &&
  //     !is_first_lane_change_) {
  //   // 在变道中
  //   AERROR << "In lane change, ignore lateral gain";
  //   // 变道过程中，逐步增大预瞄距离
  //   kappa_lateral_gain_ += FLAGS_control_period * 0.5;
  //   kappa_lateral_gain_ = std::fmin(kappa_lateral_gain_, 0.8); // 只有变道用预瞄
  //   double lon_diff = matched_point_.path_point().s() - s_matched;
  //   lon_diff = std::fmax(lon_diff, 0.0);
  //   matched_position_point_ =
  //       std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(
  //           kappa_lateral_gain_ - lon_diff, 0.0));
  // } else {
  kappa_lateral_gain_ = config_.kappa_lateral_gain(); // = 0.0
  if (matched_position_point_.path_point().kappa() >= 1.0 / 500.0) {
    // 大曲率不用预瞄
    kappa_lateral_gain_ = 0.0;
  }
  matched_position_point_ =
    std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(
        kappa_lateral_gain_, 0.0));
  // 实际效果：在自车后轴中心(0, 0)处找匹配点
  // }
  // pre_lane_change_status_ = local_view.trajectory->lane_change_status().status();

  if (FLAGS_use_utm_coordinate) {
    double pre_x = pnc::TruckStateProvider::tractor_x() + 
        config_.kappa_lateral_gain() * std::cos(pnc::TruckStateProvider::tractor_heading());
    double pre_y = pnc::TruckStateProvider::tractor_y() + 
        config_.kappa_lateral_gain() * std::sin(pnc::TruckStateProvider::tractor_heading());
    matched_position_point_ =
      std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(pre_x, pre_y));
  }
  debug->mutable_matched_position_point()->CopyFrom(matched_position_point_);

  AINFO << "matched_position_point_: "
        << matched_position_point_.ShortDebugString();

  size_t index = trajectory_analyzer_.IndexStart();
  injector_->set_matched_point_index(index);

  // 纵向匹配点
  trajectory_analyzer_.ToTrajectoryFrame(
      0.0, 0.0, 0.0, 
      pnc::TruckStateProvider::speed(),
      matched_position_point_.path_point(), &s_matched, &s_dot_matched,
      &d_matched, &d_dot_matched);
  if (FLAGS_use_utm_coordinate) {
    trajectory_analyzer_.ToTrajectoryFrame(
      pnc::TruckStateProvider::tractor_x(),
      pnc::TruckStateProvider::tractor_y(),
      pnc::TruckStateProvider::tractor_heading(), 
      pnc::TruckStateProvider::speed(),
      matched_position_point_.path_point(), &s_matched, &s_dot_matched,
      &d_matched, &d_dot_matched);
  }

  injector_->set_s_matched(s_matched);
  injector_->set_s_dot_matched(s_dot_matched);
  debug->set_s_matched(s_matched);
  debug->set_s_dot_matched(s_dot_matched);
  debug->set_mpc_s_error(matched_point_.path_point().s() - s_matched);
  debug->set_speed_error(matched_point_.v() - s_dot_matched);
  ADEBUG << "s_matched: " << s_matched << ", s_dot_matched: " << s_dot_matched;

  const double linear_v = pnc::TruckStateProvider::speed();
  const double linear_a = pnc::TruckStateProvider::acceleration();

  // 计算横向误差
  double dx = 0.0 - matched_position_point_.path_point().x();
  double dy = 0.0 - matched_position_point_.path_point().y();
  if (FLAGS_use_utm_coordinate) {
    dx = pnc::TruckStateProvider::tractor_x() - 
        matched_position_point_.path_point().x();
    dy = pnc::TruckStateProvider::tractor_y() - 
        matched_position_point_.path_point().y();
  }

  if ((dx * dx + dy * dy) > config_.admissible_position_error()) {
    AERROR << "too large postion error between matched position point and real "
              "point, square distance : "
           << dx * dx + dy * dy;
  }

  const double cos_matched_theta =
      std::cos(matched_position_point_.path_point().theta());
  const double sin_matched_theta =
      std::sin(matched_position_point_.path_point().theta());

  double lateral_error = cos_matched_theta * dy - sin_matched_theta * dx;
  // lateral_error = lateral_error_mean_filter_.Update(lateral_error);
 
  // 横向误差变化太大（单帧0.02m, 每秒超过1.0m）时做滤波，95%历史数据
  // zjc@20260922 Fix step_input judgment condition
  // 判断阶跃应该使用原始值的变化率，而不是滤波后的变化率，否则误判阶跃
  double diff_lateral_error = 
    (lateral_error - lateral_error_before_) / FLAGS_control_period;
  lateral_error_before_ = lateral_error;
  const double KDiffLateralERROR = 1.0;
  if (std::fabs(diff_lateral_error) >= KDiffLateralERROR) {
    AERROR << "Abnormal lateral error changes !!!";
    const double kAlpha = 0.05;
    lateral_error = kAlpha * lateral_error + (1 - kAlpha) * prev_lateral_error_;
    ADEBUG << "kAlpha_laterr: " << kAlpha;
  } else {
    // 此处横向误差和航向误差要对齐，航向误差均值滤波有延迟，横向误差也要做滤波才能对齐
    lateral_error = 0.5 * lateral_error + 0.5 * prev_lateral_error_;
    ADEBUG << "kAlpha_laterr: " << 0.5;
  }
  // zjc@20261020 Fix L4-39640
  prev_lateral_error_ = lateral_error;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["lateral_error_raw"] = lateral_error_before_;
    (*nv_ptr_)["diff_lateral_error"] = diff_lateral_error;
    (*nv_ptr_)["lateral_error_used"] = lateral_error;
  }
  debug->set_mpc_l_error(lateral_error);
  ADEBUG << "lateral_error_raw: " << lateral_error_before_;
  ADEBUG << "diff_lateral_error: " << diff_lateral_error;
  ADEBUG << "lateral_error_used: " << lateral_error;
 
  // 航向角误差
  double heading_error = pnc::NormalizeAngle(0.0 - matched_position_point_.path_point().theta());
  if (FLAGS_use_utm_coordinate) {
    heading_error =
      pnc::NormalizeAngle(pnc::TruckStateProvider::tractor_heading() - 
                          matched_position_point_.path_point().theta());
  }
  ADEBUG << "old_heading_error_raw: " << heading_error;

  double theta_bias = 0.0;
  // 卡尔曼滤波
  if (!is_observer_initialized_) {
    heading_angle_kalman_filter_.Reset(lateral_error);
    is_observer_initialized_ = true;
  } else {
    VectorXd in_lat_err(1);
    VectorXd in_v_sin_heading_err(1);
    // 观测量：lateral_error — 实际横向误差
    in_lat_err << lateral_error;
    // 观测输入：v·sin(θ_err) — 横向误差的理论变化率
    in_v_sin_heading_err << pnc::TruckStateProvider::speed() * std::sin(heading_error);
    /**
     * 滤波器的核心思想是：如果横向误差的实际变化与理论预测不一致，说明存在未建模的扰动——即航向角偏差。
     * 
     * 预测: 横向误差_{k+1} = 横向误差_k - 0.02 × 扰动_k + 0.02 × u_k
     *      其中 u = v · sin(θ_err) 是已知的输入（横向误差的理论变化率）
     * 
     * 横向误差变化 = v·sin(θ_err + θ_bias)
     *            ≈ v·sin(θ_err) + v·θ_bias
     *                ─────────    ───────── 
     *                已知输入 u    未知扰动（滤波器要估计的）
     * 所以此处滤波器返回的 out_v_sin_heading_err 是这个未知扰动 = v · sin(θ_bias)。
     */
    // 卡尔曼更新：从横向误差的"预测 vs 实际"差异中反推航向偏差，由航向角偏差引起的横向速度扰动量
    double out_v_sin_heading_err =
        -1 * heading_angle_kalman_filter_.Update(in_lat_err, in_v_sin_heading_err);
    // 将横向速度偏差转换回角度偏差
    /**
     * out_v_sin_heading_err = v · sin(θ_bias)
     * → sin(θ_bias) = out_v_sin_heading_err / v
     * → θ_bias ≈ sin(θ_bias) = out_v_sin_heading_err / v
     */
    theta_bias = out_v_sin_heading_err / (pnc::TruckStateProvider::speed() + 0.5);
    // 偏差估计值限制在 ±0.3° 以内
    double theta_bias_limit = 0.3 / kRadToDeg;
    theta_bias = pnc::Clamp(theta_bias, -theta_bias_limit, theta_bias_limit);
    theta_bias_ = theta_bias;
  }

  // zjc@20260720: Abnormal heading error changes
  // zjc@20260922 Fix step_input judgment condition
  double diff_heading_error = 
    (heading_error - heading_error_before_) / FLAGS_control_period;
  heading_error_before_ = heading_error;
  const double KDiffHeadingERROR = 8.0 / kRadToDeg;
  if (std::fabs(diff_heading_error) >= KDiffHeadingERROR) {
    AERROR << "Abnormal heading error changes !!!";
    const double kAlpha = 0.05;
    heading_error = kAlpha * heading_error + (1 - kAlpha) * prev_heading_error_;
  } else {
    heading_error = 0.5 * heading_error + 0.5 * prev_heading_error_;
  }
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["heading_error_raw"] = heading_error_before_;
    (*nv_ptr_)["diff_heading_error"] = diff_heading_error;
    (*nv_ptr_)["heading_error_filtered"] = heading_error;
    (*nv_ptr_)["theta_bias"] = theta_bias;
  }
  prev_heading_error_ = heading_error;
  ADEBUG << "old_heading_error_filtered: " << heading_error;
  ADEBUG << "diff_heading_error: " << diff_heading_error;
  ADEBUG << "theta_bias: " << theta_bias;
  ADEBUG << "is_observer_initialized_, theta_bias_: " << is_observer_initialized_ << ", " << theta_bias_;

  // 是否使用航向角修正
  // 车速 > 20 km/h → target_weight = 1.0，启用航向修正，theta_blend_weight_逐渐n增大至1
  // 车速 < 20 km/h → target_weight = 0.0，不启用航向修正，theta_blend_weight_逐渐减小至0
  double target_weight = 1.0;
  if (pnc::TruckStateProvider::speed() <= 20.0 / 3.6) {
    target_weight = 0.0;
  // } else {
  //   double target_weight = 1.0;
  }
  // 一阶低通滤波平滑过渡
  double dt = FLAGS_control_period;
  double time_constant = 2.0;
  double alpha = dt / (time_constant + dt);
  // alpha = 0.02 / 2.02 = 1/101 ≈ 0.0099
  theta_blend_weight_ =
      theta_blend_weight_ + alpha * (target_weight - theta_blend_weight_);
  theta_blend_weight_ = pnc::Clamp(theta_blend_weight_, 0.0, 1.0);
  ADEBUG << "theta_blend_weight_: " << theta_blend_weight_;

  // zjc@20261022 Cancel theta_bias_
  // heading_error = heading_error + theta_bias_ * theta_blend_weight_;
  // heading_error = heading_error;
  // heading_error = heading_error_mean_filter_.Update(heading_error);
  debug->set_heading_error(heading_error);
  // debug->set_lateral_error_rate(theta_bias);

  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["theta_blend_weight"] = theta_blend_weight_;
    (*nv_ptr_)["heading_error_used"] = heading_error;
  }
  ADEBUG << "old_heading_error_used: " << heading_error;
  // 计算纵向误差
  double lon_acceleration = linear_a * std::cos(heading_error);
  double one_minus_kappa_lat_error = 1 - matched_point_.path_point().kappa() *
                                             linear_v * std::sin(heading_error);

  debug->set_acceleration_feedback(lon_acceleration);
  debug->set_acceleration_error(matched_point_.a() -
                                lon_acceleration / one_minus_kappa_lat_error);

  // longitudinal performance analysis
  double jerk_reference =
      (matched_point_.a() - previous_acceleration_reference_) /
      FLAGS_control_period;
  previous_acceleration_reference_ = matched_point_.a();
  double lon_jerk =
      (lon_acceleration - previous_lon_acceleration_) / FLAGS_control_period;
  previous_lon_acceleration_ = lon_acceleration;
  double jerk_error = (jerk_reference - lon_jerk / one_minus_kappa_lat_error);
  debug->set_jerk_reference(jerk_reference);
  debug->set_lon_jerk(lon_jerk);
  debug->set_jerk_error(jerk_error);

  // Debug
  ADEBUG << "s, v, l, theta: " 
         << debug->mpc_s_error() << "m, "
         << debug->speed_error() << "m/s, "
         << lateral_error << "m, "
         << heading_error * kRadToDeg << "deg";

  // lateral performance analysis
  double lateral_error_rate =
      pnc::TruckStateProvider::speed() *
      std::sin(heading_error);
  double lateral_acceleration =
      pnc::TruckStateProvider::acceleration() *
      std::sin(heading_error);
  double lateral_jerk =
      (lateral_acceleration - pre_lateral_acceleration_) / FLAGS_control_period;
  pre_lateral_acceleration_ = lateral_acceleration;
  debug->set_lateral_error_rate(lateral_error_rate);
  debug->set_lateral_acceleration(lateral_acceleration);
  debug->set_lateral_jerk(lateral_jerk);
}

void LatController::UpdateMpcModeBlendWeight() {
  constexpr double kCartesianToErrorSteerThreshDeg = 50.0;
  const double speed = pnc::TruckStateProvider::speed();
  if (use_cartesian_mpc_) {
    if (speed > cartesian_exit_speed_mps_) {
      const double steer_abs_deg = std::fabs(real_steering_angle_) * kRadToSteerDeg;
      if (steer_abs_deg < kCartesianToErrorSteerThreshDeg) {
        use_cartesian_mpc_ = false;
      } else {
        ADEBUG << "Keep cartesian MPC: steer_abs_deg=" << steer_abs_deg
               << " >= " << kCartesianToErrorSteerThreshDeg;
      }
    }
  } else if (speed < cartesian_enter_speed_mps_) {
    use_cartesian_mpc_ = true;
  }

  // Hard switch between the two MPCs. No smoothing.
  cartesian_blend_weight_ = use_cartesian_mpc_ ? 1.0 : 0.0;
}

// void LatController::UpdateMpcTs() {

//   ADEBUG << "------Update Mpc Ts------";
//   // increase ts in low speed
//   mpc_ts_ = config_.solver_config().mpc_ts() *
//             mpc_ts_interpolation_table_->Interpolate(
//                 pnc::TruckStateProvider::speed());

//   ADEBUG << "mpc_ts_:" << mpc_ts_;
// }

void LatController::UpdateMpcTs(MpcSlDebug* const debug, const LocalView& local_view) {
  ADEBUG << "------Update Mpc Ts------";
  // increase ts in low speed
  double mpc_ts_rate = 0.05;
  // double lat_rate = std::abs(debug->heading_error() * v_ego);
  // zjc@20260907: Dynamic adjustment of mpc_ts_
  // zjc@20260915 Fallback: using fixed mpc_ts values, mpc_xy_ts_ = 0.1, mpc_ts_ = 0.06
  double mpc_ts_target = config_.solver_config().mpc_ts();                  // 0.1 改成 0.06
  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    mpc_ts_target = config_.solver_config().mpc_ts() * 2.0;
  }else{
    mpc_ts_target = config_.solver_config().mpc_ts() *
              mpc_ts_interpolation_table_->Interpolate(                     // mpc_ts_gain_scheduler
                  pnc::TruckStateProvider::speed());
  }
  double mps_ts_change_lim = mpc_ts_rate * FLAGS_control_period;            // 0.05 * 0.02 = 0.001
  mpc_ts_ += pnc::Clamp(mpc_ts_target - mpc_ts_,-mps_ts_change_lim,mps_ts_change_lim); 
  ADEBUG << "mpc_ts_:" << mpc_ts_;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["mpc_ts_used"] = mpc_ts_;
  }
}


bool LatController::RsampleTrajectory(MpcSlDebug* const debug) {
  double mpc_init_start_time = matched_position_point_.relative_time();
  std::vector<double> mpc_sample_time;
  for (int i = 0; i <= prediction_horizon_; ++i) {
    mpc_sample_time.emplace_back(mpc_init_start_time + i * mpc_ts_);
  }
  
  resample_trajectory_.clear();
  if (!trajectory_analyzer_.ResampleTrajectory(mpc_sample_time,
                                               &resample_trajectory_)) {
    AERROR << "ResampleTrajectory failed. ";
    return false;
  }
  
  debug->mutable_resample_trajectory()->CopyFrom(
    {resample_trajectory_.begin(), resample_trajectory_.end()});
  return true;
}

bool LatController::RsampleTrajectoryXy() {
  // TODO: 可考虑减小 kLowSpeedSamplingThreshold， 1.0？ 0.5？
  constexpr double kLowSpeedSamplingThreshold = 2.0;
  constexpr double kSIntervalEps = 1e-6;

  const double speed = pnc::TruckStateProvider::speed();
  const auto& trajectory_points = trajectory_analyzer_.trajectory_points();
  if (trajectory_points.empty()) {
    AERROR << "trajectory points are empty when resampling xy trajectory.";
    return false;
  }

  if (trajectory_points.size() == 1) {
    resample_trajectory_xy_.assign(prediction_horizon_xy_ + 1,
                                   trajectory_points.front());
    return true;
  }

  const double s_min = trajectory_points.front().path_point().s();
  const double s_max = trajectory_points.back().path_point().s();
  const double start_s =
      pnc::Clamp(matched_position_point_.path_point().s(), s_min, s_max);

  resample_trajectory_xy_.clear();
  resample_trajectory_xy_.reserve(prediction_horizon_xy_ + 1);

  size_t upper_index = 1;
  while (upper_index < trajectory_points.size() &&
         trajectory_points[upper_index].path_point().s() < start_s) {
    ++upper_index;
  }
  upper_index = std::min(upper_index, trajectory_points.size() - 1);

  double next_target_s = start_s;
  double sampling_speed_ref = std::max(
      kLowSpeedSamplingThreshold, trajectory_points[upper_index].v());

  for (int i = 0; i <= prediction_horizon_xy_; ++i) {
    const double query_s = std::min(next_target_s, s_max);
    pnc::TrajectoryPoint sampled;
    double next_sampling_speed_ref = sampling_speed_ref;

    if (next_target_s <= s_max + kSIntervalEps) {
      while (upper_index < trajectory_points.size() &&
             trajectory_points[upper_index].path_point().s() < query_s) {
        ++upper_index;
      }
      upper_index = std::min(upper_index, trajectory_points.size() - 1);
      const size_t lower_index =
          upper_index == 0 ? 0 : upper_index - 1;
      const auto& p0 = trajectory_points[lower_index];
      const auto& p1 = trajectory_points[upper_index];
      const double s0 = p0.path_point().s();
      const double s1 = p1.path_point().s();

      sampled = p0;
      if (std::fabs(s1 - s0) <= kSIntervalEps) {
        sampled = p1;
        next_sampling_speed_ref = std::max(kLowSpeedSamplingThreshold, p1.v());
      } else {
        const double ratio = pnc::Clamp((query_s - s0) / (s1 - s0), 0.0, 1.0);
        sampled.mutable_path_point()->CopyFrom(
            pnc::Interpolate(p0.path_point(), p1.path_point(), query_s));
        sampled.set_relative_time((1.0 - ratio) * p0.relative_time() +
                                  ratio * p1.relative_time());
        next_sampling_speed_ref = std::max(
            kLowSpeedSamplingThreshold, (1.0 - ratio) * p0.v() + ratio * p1.v());
      }
      sampled.set_v(0.0);
      sampled.set_a(0.0);
      if (sampled.has_da()) {
        sampled.set_da(0.0);
      }
    } else {
      // Extend the tail with constant-curvature motion instead of repeating
      // the last planning point. This keeps the XY horizon geometrically valid.
      const auto& base = resample_trajectory_xy_.empty()
                             ? trajectory_points.back()
                             : resample_trajectory_xy_.back();
      sampled = base;
      const double ds = sampling_speed_ref * mpc_xy_ts_;
      const double theta = base.path_point().theta();
      const double kappa = base.path_point().kappa();
      const double dtheta = kappa * ds;
      sampled.mutable_path_point()->set_x(
          base.path_point().x() + ds * std::cos(theta + 0.5 * dtheta));
      sampled.mutable_path_point()->set_y(
          base.path_point().y() + ds * std::sin(theta + 0.5 * dtheta));
      sampled.mutable_path_point()->set_theta(
          pnc::NormalizeAngle(theta + dtheta));
      sampled.mutable_path_point()->set_s(base.path_point().s() + ds);
      sampled.set_relative_time(base.relative_time() + mpc_xy_ts_);
      sampled.set_v(0.0);
      sampled.set_a(0.0);
      if (sampled.has_da()) {
        sampled.set_da(0.0);
      }
    }

    sampling_speed_ref = next_sampling_speed_ref;
    resample_trajectory_xy_.emplace_back(std::move(sampled));
    next_target_s += sampling_speed_ref * mpc_xy_ts_;
  }

  if (resample_trajectory_xy_.empty()) {
    return false;
  }

  if (resample_trajectory_xy_.size() == 1) {
    resample_trajectory_xy_.front().set_v(kLowSpeedSamplingThreshold);
    resample_trajectory_xy_.front().set_a(0.0);
    if (resample_trajectory_xy_.front().has_da()) {
      resample_trajectory_xy_.front().set_da(0.0);
    }
  } else {
    const double dt = std::max(1e-6, mpc_xy_ts_);
    for (size_t i = 0; i + 1 < resample_trajectory_xy_.size(); ++i) {
      const auto& curr = resample_trajectory_xy_[i].path_point();
      const auto& next = resample_trajectory_xy_[i + 1].path_point();
      const double ds =
          std::hypot(next.x() - curr.x(), next.y() - curr.y());
      resample_trajectory_xy_[i].set_v(
          std::max(kLowSpeedSamplingThreshold, ds / dt));
    }
    resample_trajectory_xy_.back().set_v(
        resample_trajectory_xy_[resample_trajectory_xy_.size() - 2].v());

    for (size_t i = 0; i + 1 < resample_trajectory_xy_.size(); ++i) {
      const double accel =
          (resample_trajectory_xy_[i + 1].v() - resample_trajectory_xy_[i].v()) / dt;
      resample_trajectory_xy_[i].set_a(accel);
      if (resample_trajectory_xy_[i].has_da()) {
        resample_trajectory_xy_[i].set_da(0.0);
      }
    }
    resample_trajectory_xy_.back().set_a(0.0);
    if (resample_trajectory_xy_.back().has_da()) {
      resample_trajectory_xy_.back().set_da(0.0);
    }
  }

  AINFO << "Use station-based sampling for cartesian MPC, speed_mps: "
        << speed << ", speed_floor_mps: " << kLowSpeedSamplingThreshold;
  return resample_trajectory_xy_.size() ==
         static_cast<size_t>(prediction_horizon_xy_ + 1);
}

void LatController::UpdateStateBound(
    const std::vector<pnc::TrajectoryPoint>& resample_trajectory,
    MpcSlDebug* const debug) {
  // set reference value
  Eigen::VectorXd reference_state = Eigen::VectorXd::Zero(state_size_);
  reference_state_vec_.resize(prediction_horizon_ + 1, reference_state);

  Eigen::VectorXd control_value = Eigen::VectorXd::Zero(control_size_);
  reference_control_vec_.resize(prediction_horizon_ + 1, control_value);
  reference_acceleration_sum_ = 0;

  // update matrix, A B C. based on reference point
  // double mean_kappa = kappa_mean_filter_.Update(matched_position_point_.path_point().kappa());
  auto compute_delta_r_scale_by_lat_error = [](double kappa,
                                               double lat_error) -> double {
    const double kKappaVelocity = 30 / 3.6;
    if (pnc::TruckStateProvider::speed() > kKappaVelocity) {
      return 1.0;
    }

    const double k_min = 1.0 / 500.0;
    if (std::fabs(kappa) <= k_min) {
      return 1.0;
    }

    double desired_lat = (kappa > 0) ? 0.5 : -0.5;
    double deviation = lat_error - desired_lat;

    // 只有当车辆偏向弯道外侧时才补偿
    if (kappa * deviation <= 0.0) {
      return 1.0;
    }

    const double dev_low = 0.0;
    const double dev_high = 0.4;
    const double scale_low = 1.0;
    const double scale_high = 1.5;

    double abs_dev = std::fabs(deviation);

    if (abs_dev <= dev_low) {
      return scale_low;
    } else if (abs_dev >= dev_high) {
      return scale_high;
    } else {
      double ratio = (abs_dev - dev_low) / (dev_high - dev_low);
      return scale_low + (scale_high - scale_low) * ratio;
    }
  };

  for (int i = 0; i < prediction_horizon_ + 1; ++i) {
    const double velocity =
        std::max(2.0, resample_trajectory[i].v());
    double kappa =
        resample_trajectory[i].path_point().kappa();
    // double kappa = mean_kappa;
    // kappa = pnc::Clamp(kappa, -0.03, 0.03);
    // zjc@20261008 Rollback
    // // zjc@20260921 Straight roads kappa dead zone limitation
    // constexpr double kKappaDeadzone    = 5e-4;
    // constexpr double kKappaTransition  = 1e-3;
    // double kappa_used = kappa;
    // const double abs_k = std::fabs(kappa);
    // if (abs_k < kKappaDeadzone) {
    //   kappa_used = 0.0;
    // } else if (abs_k < kKappaTransition) {
    //   double ratio = (abs_k - kKappaDeadzone) / (kKappaTransition - kKappaDeadzone);
    //   double smooth_t = ratio * ratio * (3.0 - 2.0 * ratio);  // C1 连续的 smoothstep
    //   kappa_used = kappa * smooth_t;
    //   // kappa_used = kappa * ratio;  // = sign(κ)·(|κ|-deadzone)·ratio
    // } else {
    //   kappa_used = kappa;
    // }
    // kappa = pnc::Clamp(kappa_used, -0.1, 0.1);

    reference_acceleration_sum_ += resample_trajectory[i].a();

    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    double delta_r = std::atan(wheel_base_ * kappa);

    // kappa compensation
    delta_r = delta_r *
              compute_delta_r_scale_by_lat_error(kappa, debug->mpc_l_error());
    // ADEBUG << "delta_r :" << delta_r;

    if (std::fabs(delta_r) >= max_steer_degree_) {
      delta_r = max_steer_degree_ * static_cast<double>(sign(delta_r));
    }

    const double cos_delta_r_squared_inv =
        1 / (std::cos(delta_r) * std::cos(delta_r));

    matrix_bd_(2, 0) =
          mpc_ts_ / config_.steering_tau();

    matrix_ad_(0, 1) = velocity * mpc_ts_;
    matrix_ad_(1, 2) = velocity / wheel_base_ * cos_delta_r_squared_inv * mpc_ts_;
    matrix_ad_(2, 2) = 1 - mpc_ts_ / config_.steering_tau();

    matrix_wd_(1) = -1 * velocity / wheel_base_ * delta_r *
                    cos_delta_r_squared_inv * mpc_ts_;

    // for debug
    // ADEBUG << "matrix_ad_: " << matrix_ad_;
    // ADEBUG << "matrix_bd_: " << matrix_bd_;
    // ADEBUG << "matrix_wd_: " << matrix_wd_;

    matrix_a_vec_[i] = matrix_ad_;
    matrix_b_vec_[i] = matrix_bd_;
    matrix_wd_vec_[i] = matrix_wd_;

    reference_state(0) = 0.0;
    reference_state(1) = 0.0;
    reference_state(2) = delta_r;

    size_t resample_station_index = i;
    if (resample_station_index < 0) {
      resample_station_index = 0;
    }
    if (resample_station_index >= resample_trajectory.size()) {
      resample_station_index = resample_trajectory.size() - 1;
    }

    control_value(0) = delta_r;

    reference_state_vec_[i] = reference_state;
    // ADEBUG << "reference_state: " << reference_state;

    if (config_.enable_control_reference()) {
      reference_control_vec_[i] = control_value;
      // ADEBUG << "reference_control: " << control_value;
    }
  }

  // zjc@20260820 Optimize the overshoot after step excitation
  // 对曲率跳变的影响做滤波处理
  double lane_change_alpha_ref = 0.2;
  if (lane_change_excitation_filt_cnt_ > 0) {
    if (lane_change_excitation_filt_cnt_ <= 15) { // 0.5~0.8
      lane_change_alpha_ref = 0.7 - lane_change_excitation_filt_cnt_ * 0.03;
    }
    for (int i = 1; i < prediction_horizon_ + 1; ++i){
        // 1、读取前后时刻参考转角
        const double delta_r_prev = reference_state_vec_[i-1](2);
        const double delta_r_curr = reference_state_vec_[i](2);

        // 2、前向一阶IIR低通滤波
        double delta_r_smooth = lane_change_alpha_ref * delta_r_curr + 
                                (1.0 - lane_change_alpha_ref) * delta_r_prev;

        // 3、回写参考状态、参考控制量
        reference_state_vec_[i](2) = delta_r_smooth;
        reference_control_vec_[i](0) = delta_r_smooth;

        // 4、关键：使用平滑后delta_r重新计算扰动项 matrix_wd_vec_[i]
        const auto& traj_pt = resample_trajectory[i];
        const double velocity = std::max(2.0, traj_pt.v());
        const double cos_delta = std::cos(delta_r_smooth);
        const double cos_delta_sq_inv = 1.0 / (cos_delta * cos_delta);

        matrix_wd_vec_[i](1) = -1.0 * velocity / wheel_base_
                               * delta_r_smooth
                               * cos_delta_sq_inv
                               * mpc_ts_;
    }
  } else {
    lane_change_alpha_ref = 1.0;
  }
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["lane_change_alpha_ref"] = lane_change_alpha_ref;
  }
  ADEBUG << "lane_change_alpha_ref: " << lane_change_alpha_ref;

  // zjc@20260825 Inter-frame smoothing for delta_r sequence
  const double kInterFrameAlpha = 0.6;  // 0.6 * new + 0.4 * previous
  if (!prev_reference_state_vec_.empty() &&
      prev_reference_state_vec_.size() == reference_state_vec_.size()) {
    for (int i = 0; i < prediction_horizon_ + 1; ++i) {
      const double delta_r_new = reference_state_vec_[i](2);
      const double delta_r_old = prev_reference_state_vec_[i](2);
      const double delta_r_blend =
          kInterFrameAlpha * delta_r_new +
          (1.0 - kInterFrameAlpha) * delta_r_old;

      // 1. Update reference state and control
      reference_state_vec_[i](2) = delta_r_blend;
      reference_control_vec_[i](0) = delta_r_blend;

      // 2. Recompute disturbance w_d with blended delta_r
      const double velocity =
          std::max(2.0, resample_trajectory[i].v());
      const double cos_delta = std::cos(delta_r_blend);
      const double cos_delta_sq_inv = 1.0 / (cos_delta * cos_delta);
      matrix_wd_vec_[i](1) = -1.0 * velocity / wheel_base_
                             * delta_r_blend
                             * cos_delta_sq_inv
                             * mpc_ts_;
    }
  }
  // Cache current (post-smoothing) reference for next frame
  prev_reference_state_vec_ = reference_state_vec_;

  if (nv_ptr_ != nullptr) {
    (*nv_ptr_)["delta_ref_0"] = reference_state_vec_[0](2);
    (*nv_ptr_)["delta_ref_1"] = reference_state_vec_[1](2);
    (*nv_ptr_)["delta_ref_N"] = reference_state_vec_.back()(2);
  }
  ADEBUG << "delta_ref_0: " << reference_state_vec_[0](2);
  ADEBUG << "delta_ref_1: " << reference_state_vec_[1](2);
  ADEBUG << "delta_ref_N: " << reference_state_vec_.back()(2);

  // ADEBUG << "matrix_a_vec_: " << matrix_a_vec_.size();
  // ADEBUG << "matrix_b_vec_: " << matrix_b_vec_.size();
  // ADEBUG << "matrix_wd_vec_: " << matrix_wd_vec_.size();
}

void LatController::UpdateStateBoundXy(
    const std::vector<pnc::TrajectoryPoint>& resample_trajectory) {
  Eigen::VectorXd reference_state_xy = Eigen::VectorXd::Zero(state_size_xy_);
  reference_state_vec_xy_.resize(prediction_horizon_xy_ + 1, reference_state_xy);

  Eigen::VectorXd control_value_xy = Eigen::VectorXd::Zero(control_size_xy_);
  reference_control_vec_xy_.resize(prediction_horizon_xy_ + 1, control_value_xy);
  const bool enable_xy_control_reference =
      config_.enable_control_reference() || enable_xy_steer_reference_cost_;        // = (false || true) = true

  for (int i = 0; i < prediction_horizon_xy_ + 1; ++i) {
    const double velocity = std::max(2.0, resample_trajectory[i].v());
    const double acceleration_ref = resample_trajectory[i].a();
    const double phi = resample_trajectory[i].path_point().theta();
    const double kappa = resample_trajectory[i].path_point().kappa();

    double delta = std::atan(wheel_base_xy_ * kappa);
    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    if (std::fabs(delta) >= max_steer_degree_) {
      delta = max_steer_degree_ * static_cast<double>(sign(delta));
    }

    matrix_ad_xy_.setIdentity();
    matrix_bd_xy_.setZero();
    matrix_cd_xy_.setZero();

    matrix_ad_xy_(0, 2) = mpc_xy_ts_ * std::cos(phi);
    matrix_ad_xy_(0, 3) = -mpc_xy_ts_ * velocity * std::sin(phi);
    matrix_ad_xy_(1, 2) = mpc_xy_ts_ * std::sin(phi);
    matrix_ad_xy_(1, 3) = mpc_xy_ts_ * velocity * std::cos(phi);
    matrix_ad_xy_(3, 2) = mpc_xy_ts_ * std::tan(delta) / wheel_base_xy_;
    matrix_ad_xy_(3, 4) =
        mpc_xy_ts_ * velocity / (wheel_base_xy_ * std::cos(delta) * std::cos(delta));
    matrix_ad_xy_(4, 4) = 1.0 - mpc_xy_ts_ / config_.steering_tau();

    matrix_bd_xy_(4, 0) = mpc_xy_ts_ / config_.steering_tau();

    matrix_cd_xy_(0) = mpc_xy_ts_ * velocity * std::sin(phi) * phi;
    matrix_cd_xy_(1) = -mpc_xy_ts_ * velocity * std::cos(phi) * phi;
    // Keep same structure as 2-control XY MPC and inject speed-profile
    // consistent acceleration as known input for the missing a channel.
    matrix_cd_xy_(2) = mpc_xy_ts_ * acceleration_ref;
    matrix_cd_xy_(3) = -mpc_xy_ts_ * velocity * delta /
                       (wheel_base_xy_ * std::cos(delta) * std::cos(delta));

    matrix_a_vec_xy_[i] = matrix_ad_xy_;
    matrix_b_vec_xy_[i] = matrix_bd_xy_;
    matrix_wd_vec_xy_[i] = matrix_cd_xy_;

    reference_state_xy(0) = resample_trajectory[i].path_point().x();
    reference_state_xy(1) = resample_trajectory[i].path_point().y();
    reference_state_xy(2) = velocity;
    reference_state_xy(3) = phi;
    reference_state_xy(4) = delta;
    reference_state_vec_xy_[i] = reference_state_xy;

    control_value_xy(0) = delta;
    if (enable_xy_control_reference) {
      reference_control_vec_xy_[i] = control_value_xy;
    }
  }
}


void LatController::UpdateQRMatrixXy() {
  // Cartesian MPC uses fixed Q/R from config; do not apply speed gain scheduling.
  matrix_q_xy_updated_ = matrix_q_xy_;
  matrix_qf_xy_updated_ = matrix_qf_xy_;
  matrix_r_xy_updated_ = matrix_r_xy_;
  matrix_rd_xy_updated_ = matrix_rd_xy_;

  mpc_xy_solver_->SetQRUpdated(matrix_q_xy_updated_, matrix_qf_xy_updated_,
                               matrix_r_xy_updated_, matrix_rd_xy_updated_);
}


void LatController::UpdateQRMatrix() {
  // [laterr, phierr, steer_real]
  const double lat_err_gain =
      lat_err_mass_interpolation_table_->Interpolate(std::make_pair(              // lat_err_mass_gain_scheduler
          pnc::TruckStateProvider::speed(), injector_->vehicle_mass()));
  matrix_q_updated_(0, 0) = matrix_q_(0, 0) * lat_err_gain;
  matrix_qf_updated_(0, 0) = matrix_qf_(0, 0) * lat_err_gain;
  matrix_q_updated_(1, 1) =
      matrix_q_(1, 1) * heading_interpolation_table_->Interpolate(                // heading_gain_scheduler
                            pnc::TruckStateProvider::speed());
  matrix_qf_updated_(1, 1) =
      matrix_qf_(1, 1) * heading_interpolation_table_->Interpolate(
                             pnc::TruckStateProvider::speed());
  matrix_q_updated_(2, 2) =
      matrix_q_(2, 2) * steer_real_interpolation_table_->Interpolate(             // steer_real_gain_scheduler
                            pnc::TruckStateProvider::speed());
  matrix_qf_updated_(2, 2) =
      matrix_qf_(2, 2) * steer_real_interpolation_table_->Interpolate(
                            pnc::TruckStateProvider::speed());

  matrix_r_updated_(0, 0) =
      matrix_r_(0, 0) *
      steer_interpolation_table_->Interpolate(pnc::TruckStateProvider::speed());  // steer_weight_gain_scheduler
  matrix_rd_updated_(0, 0) =
      matrix_rd_(0, 0) * steer_rate_interpolation_table_->Interpolate(            // steer_rate_weight_gain_scheduler
                             pnc::TruckStateProvider::speed());

  const double reference_acceleration_average =
      reference_acceleration_sum_ / (prediction_horizon_ + 1);
  ADEBUG << "reference_acceleration_average: "
         << reference_acceleration_average;

  // zjc@20260820 Optimize the overshoot after step excitation
  // 减小误差的权重
  double lane_change_matrix_q_gain = 0.25;
  if (lane_change_excitation_filt_cnt_ > 0) {
    if (lane_change_excitation_filt_cnt_ < 20) {
      lane_change_matrix_q_gain = 0.9 - 0.03 * lane_change_excitation_filt_cnt_;
    }
    matrix_q_updated_(0, 0) *= lane_change_matrix_q_gain;
    matrix_qf_updated_(0, 0) *= lane_change_matrix_q_gain;
    matrix_q_updated_(1, 1) *= lane_change_matrix_q_gain;
    matrix_qf_updated_(1, 1) *= lane_change_matrix_q_gain;    
  } else {
    lane_change_matrix_q_gain = 1.0;
  }

  // zjc@20260828 Adaptive Q/Rd adjustment based on lateral error magnitude
  // When lateral error grows large, the default R_d (80000) overwhelms
  // Q(0,0) (25), preventing the MPC from correcting e_y.  This block
  // boosts Q(0,0) and reduces R_d in two stages so that the correction
  // gradient Q(0,0)·e_y² can compete with the rate penalty R_d·Δu².

  // Only activate when heading is roughly aligned (e_θ < 3°) but lateral
  // error is large.  When e_θ is already significant, Q(1,1)·e_θ provides
  // sufficient correction gradient through the e_θ→e_y coupling, and
  // additional Q(0,0) boost would cause double-correction and oscillation.
  const double abs_lat_error = std::fabs(matrix_state_(0, 0));
  const double abs_phi_error = std::fabs(matrix_state_(1, 0));
  const double kHeadingSmallThreshRad = 1.0 / kRadToDeg;
  double lat_err_adaptive_q_scale = 1.0;
  double lat_err_adaptive_rd_scale = 1.0;
  double lat_err_adaptive_r_scale = 1.0;
  double lat_err_adaptive_q22_scale = 1.0;
  if (abs_phi_error < kHeadingSmallThreshRad) {
    if (abs_lat_error > 0.2) {
      // Level 2: large lateral error with small heading error
      lat_err_adaptive_q_scale  = 8.0;    // Q(0,0): 25 → 200
      lat_err_adaptive_rd_scale = 0.1;    // R_d:    80000 → 8000
      lat_err_adaptive_r_scale  = 0.5;    // R:      800 → 400
      lat_err_adaptive_q22_scale = 0.5;   // Q(2,2): 7 → 3.5 (reduce δ_ref tracking)
    } else if (abs_lat_error > 0.1) {
      // Level 1: moderate lateral error with small heading error
      lat_err_adaptive_q_scale  = 4.0;    // Q(0,0): 25 → 100
      lat_err_adaptive_rd_scale = 0.25;   // R_d:    80000 → 20000
      lat_err_adaptive_r_scale  = 0.7;    // R:      800 → 560
      lat_err_adaptive_q22_scale = 0.8;   // Q(2,2): 7 → 5.6
    }
  }
  // TODO: 误差大时增大权重引发画龙不收敛问题，后续可以细调权重，暂时屏蔽调解决画龙问题
  // matrix_q_updated_(0, 0)  *= lat_err_adaptive_q_scale;
  // matrix_qf_updated_(0, 0) *= lat_err_adaptive_q_scale;
  // matrix_q_updated_(2, 2)  *= lat_err_adaptive_q22_scale;
  // matrix_r_updated_(0, 0)  *= lat_err_adaptive_r_scale;
  // matrix_rd_updated_(0, 0) *= lat_err_adaptive_rd_scale;

  if (nv_ptr_ != nullptr) {
    (*nv_ptr_)["lane_change_matrix_q_gain"] = lane_change_matrix_q_gain;
    (*nv_ptr_)["matrix_q_updated_00"] = matrix_q_updated_(0, 0);
    (*nv_ptr_)["matrix_q_updated_11"] = matrix_q_updated_(1, 1);
    (*nv_ptr_)["matrix_q_updated_22"] = matrix_q_updated_(2, 2);
    (*nv_ptr_)["matrix_qf_updated_00"] = matrix_qf_updated_(0, 0);
    (*nv_ptr_)["matrix_qf_updated_11"] = matrix_qf_updated_(1, 1);
    (*nv_ptr_)["matrix_qf_updated_22"] = matrix_qf_updated_(2, 2);
    (*nv_ptr_)["matrix_r_updated"] = matrix_r_updated_(0, 0);
    (*nv_ptr_)["matrix_rd_updated"] = matrix_rd_updated_(0, 0);
    (*nv_ptr_)["lat_err_adaptive_q_scale"] = lat_err_adaptive_q_scale;
    (*nv_ptr_)["lat_err_adaptive_rd_scale"] = lat_err_adaptive_rd_scale;
  }
  ADEBUG << "lane_change_matrix_q_gain: " << lane_change_matrix_q_gain;
  ADEBUG << "matrix_q_updated_00: " << matrix_q_updated_(0, 0);
  ADEBUG << "matrix_q_updated_11: " << matrix_q_updated_(1, 1);
  ADEBUG << "matrix_q_updated_22: " << matrix_q_updated_(2, 2);
  ADEBUG << "matrix_qf_updated_00: " << matrix_qf_updated_(0, 0);
  ADEBUG << "matrix_qf_updated_11: " << matrix_qf_updated_(1, 1);
  ADEBUG << "matrix_qf_updated_22: " << matrix_qf_updated_(2, 2);
  ADEBUG << "matrix_r_updated: " << matrix_r_updated_(0, 0);
  ADEBUG << "matrix_rd_updated: " << matrix_rd_updated_(0, 0);
  ADEBUG << "lat_err_adaptive_q_scale: " << lat_err_adaptive_q_scale;
  ADEBUG << "lat_err_adaptive_rd_scale: " << lat_err_adaptive_rd_scale;
  // matrix_q_updated_(0, 0) *= kappa_lateral_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));
  // matrix_qf_updated_(0, 0) *= kappa_lateral_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));

  // matrix_r_updated_(0, 0) *= kappa_steer_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));
  // matrix_rd_updated_(0, 0) *= kappa_steer_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));

  // 过程状态权重、终端权重、控制权重、控制变化率权重
  mpc_solver_->SetQRUpdated(matrix_q_updated_, matrix_qf_updated_,
                            matrix_r_updated_, matrix_rd_updated_);
}

void LatController::PerformanceAnalysis(
    const std::vector<double>& predicted_state,
    const std::vector<double>& control_cmd, MpcSlDebug* const debug) {
  cost_of_state_lat_ = 0.0;
  cost_of_state_heading_ = 0.0;

  PredictedTrajectoryCalculation(&predicted_state, debug);

  // calculate control cost
  double cost_of_control_acc = 0.0;
  double cost_of_control_steer = 0.0;
  double cost_of_control_rate_acc = 0.0;
  double cost_of_control_rate_steer = 0.0;

  for (size_t i = 0; i < control_horizon_; i++) {
    cost_of_control_steer += matrix_r_updated_(0, 0) * control_cmd[i * 2 + 0] *
                             control_cmd[i * 2 + 0];

    if (i < control_horizon_ - 1) {
      cost_of_control_rate_steer +=
          matrix_rd_updated_(0, 0) *
          (control_cmd[i * 2 + 2] - control_cmd[i * 2 + 0]) *
          (control_cmd[i * 2 + 2] - control_cmd[i * 2 + 0]);
    }
  }

  double total_cost = cost_of_state_lat_ +
                      cost_of_state_heading_ +
                      cost_of_control_steer +
                      cost_of_control_rate_steer;
  if (total_cost < 0.001) {
    total_cost = 0.001;
  }

  cost_of_state_lat_ /= total_cost;
  cost_of_state_heading_ /= total_cost;
  double state_cost_precept = (cost_of_state_lat_ +
                               cost_of_state_heading_) *
                              100.0;
  debug->set_cost_of_lateral(cost_of_state_lat_ * 100.0);
  debug->set_cost_of_heading(cost_of_state_heading_ * 100.0);
  debug->set_state_cost_precept(state_cost_precept);

  ADEBUG << "(cost)lat, heading = " 
         << cost_of_state_lat_ * 100.0 << "%, "
         << cost_of_state_heading_ * 100.0 << "%";

  cost_of_control_steer /= total_cost;
  double control_cost_precept =
      (cost_of_control_steer) * 100.0;

  debug->set_steer_cost_precept(cost_of_control_steer * 100.0);
  debug->set_control_cost_precept(control_cost_precept);

  cost_of_control_rate_steer /= total_cost;
  double control_rate_cost_precept =
      (cost_of_control_rate_steer) * 100.0;
  ADEBUG << "(cost)steer, steer_rate = " 
         << cost_of_control_steer << "%, "
         << cost_of_control_rate_steer << "%";
  debug->set_control_rate_cost_precept(control_rate_cost_precept);
}

// need double confirm
void LatController::PredictedTrajectoryCalculation(
    const std::vector<double>* const predicted_state, MpcSlDebug* const debug) {
  double previous_speed = 0.0;

  double lateral_error_average = 0.0;
  double heading_error_average = 0.0;

  for (int i = 0; i <= prediction_horizon_; i++) {
    size_t resample_station_index = i;
    if (resample_station_index < 0) {
      resample_station_index = 0;
    }
    if (resample_station_index >= resample_trajectory_.size()) {
      resample_station_index = resample_trajectory_.size() - 1;
    }

    predicted_trajectory_[i].mutable_path_point()->set_theta(
        pnc::NormalizeAngle(
            resample_trajectory_[i].path_point().theta() +
            1 * predicted_state->at(i * state_size_ + 1)));
    if (i == 0) {
      predicted_sum_x_ = 0.0;
      predicted_sum_y_ = 0.0;
    } else {
      // predicted_sum_x_ +=
      //     resample_trajectory_[resample_station_index].v() *
      //     std::cos(predicted_trajectory_[i].path_point().theta()) *
      //     mpc_ts_;
      // predicted_sum_y_ +=
      //     resample_trajectory_[resample_station_index].v() *
      //     std::sin(predicted_trajectory_[i].path_point().theta()) *
      //     mpc_ts_;
      predicted_sum_x_ +=
          pnc::TruckStateProvider::speed() *
          std::cos(predicted_trajectory_[i].path_point().theta()) * mpc_ts_;
      predicted_sum_y_ +=
          pnc::TruckStateProvider::speed() *
          std::sin(predicted_trajectory_[i].path_point().theta()) * mpc_ts_;
    }

    predicted_trajectory_[i].mutable_path_point()->set_x(
        0.0 + predicted_sum_x_);
    predicted_trajectory_[i].mutable_path_point()->set_y(
        0.0 + predicted_sum_y_);
    if (FLAGS_use_utm_coordinate) {
      predicted_trajectory_[i].mutable_path_point()->set_x(
        pnc::TruckStateProvider::tractor_x() + predicted_sum_x_);
      predicted_trajectory_[i].mutable_path_point()->set_y(
          pnc::TruckStateProvider::tractor_y() + predicted_sum_y_);
    }
    
    predicted_trajectory_[i].set_relative_time(
        resample_trajectory_[i].relative_time());

    // AINFO << "i: " << i
    //       << ",predicted_state:" <<
    //       predicted_trajectory_[i].ShortDebugString();

    // compare reference and predicted

    lateral_error_average += std::fabs(
        reference_state_vec_[i](0) - predicted_state->at(i * state_size_ + 0));
    heading_error_average += std::fabs(
        reference_state_vec_[i](1) - predicted_state->at(i * state_size_ + 1));

    // calculate state cost
    if (i != predicted_state->size() - 1) {
      cost_of_state_lat_ += matrix_q_updated_(0, 0) *
                            (reference_state_vec_[i](0) -
                             predicted_state->at(i * state_size_ + 0)) *
                            (reference_state_vec_[i](0) -
                             predicted_state->at(i * state_size_ + 0));
      cost_of_state_heading_ += matrix_q_updated_(1, 1) *
                                (reference_state_vec_[i](1) -
                                 predicted_state->at(i * state_size_ + 1)) *
                                (reference_state_vec_[i](1) -
                                 predicted_state->at(i * state_size_ + 1));
    } else {
      cost_of_state_lat_ += matrix_qf_updated_(0, 0) *
                            (reference_state_vec_[i](0) -
                             predicted_state->at(i * state_size_ + 0)) *
                            (reference_state_vec_[i](0) -
                             predicted_state->at(i * state_size_ + 0));
      cost_of_state_heading_ += matrix_qf_updated_(1, 1) *
                                (reference_state_vec_[i](1) -
                                 predicted_state->at(i * state_size_ + 1)) *
                                (reference_state_vec_[i](1) -
                                 predicted_state->at(i * state_size_ + 1));
    }
  }

  lateral_error_average /= (prediction_horizon_ + 1);
  heading_error_average /= (prediction_horizon_ + 1);

  ADEBUG << "(optimization)l, theta: " 
         << lateral_error_average << "m, "
         << heading_error_average * kRadToDeg << "deg";

  debug->set_lateral_error_average(lateral_error_average);
  debug->set_heading_error_average(heading_error_average);

  debug->mutable_predicted_trajectory()->CopyFrom(
      {predicted_trajectory_.begin(), predicted_trajectory_.end()});
}

void LatController::CsvAnalysis(
    const std::vector<double>* predicted_state,
    const std::vector<double>* control_cmd,
    MpcSlDebug* const debug) {
  mpc_log_file_.close();
  mpc_log_file_.open("/deepway/log/mpc_log.csv", std::ios::trunc);
  mpc_log_file_ << "e_y(m),"
                << "e_theta(deg),"
                << "delta_real(deg),"
                << "delta_cmd(deg)," 
                << std::endl;
  for (int i = 0; i <= prediction_horizon_; i++) {
    if (i != prediction_horizon_) {
      mpc_log_file_ << predicted_state->at(i * state_size_ + 0) << ", "
                    << predicted_state->at(i * state_size_ + 1) * kRadToDeg << ", "
                    << predicted_state->at(i * state_size_ + 2) * kRadToSteerDeg << ", "
                    << control_cmd->at(i * control_size_ + 0) * kRadToSteerDeg << ", "
                    << std::endl;
    } else {
      mpc_log_file_ << predicted_state->at(i * state_size_ + 0) << ", "
                    << predicted_state->at(i * state_size_ + 1) * kRadToDeg << ", "
                    << predicted_state->at(i * state_size_ + 2) * kRadToSteerDeg << ", "
                    << control_cmd->at((i - 1) * control_size_ + 0) * kRadToSteerDeg << ", "
                    << std::endl;
    }
  }
}


}  // namespace control
}  // namespace deepway
