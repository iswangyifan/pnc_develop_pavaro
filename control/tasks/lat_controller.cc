/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lat_controller.h"

#include <iostream>

#include "common/control_gflags.h"
#include "common/logger/logger.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace control {

LatController::LatController(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector) 
    : Task(config, injector) {}

LatController::~LatController() {}

bool LatController::Init(const pnc::TaskConfig& config) {
  config_ = config.lat_controller_config();

  loadTruckParameter();

  // mpc solver config
  mpc_ts_ = config_.solver_config().mpc_ts();
  prediction_horizon_ = config_.solver_config().prediction_horizon();
  control_horizon_ = config_.solver_config().control_horizon();

  // state:e_d, e_theta, control:delta
  state_size_ = 3;
  control_size_ = 1;
  matrix_ad_ = Eigen::MatrixXd::Identity(state_size_, state_size_);
  matrix_bd_ = Eigen::MatrixXd::Zero(state_size_, control_size_);
  matrix_wd_ = Eigen::VectorXd::Zero(state_size_);

  // init value
  matrix_state_ = Eigen::VectorXd::Zero(state_size_);

  resample_trajectory_.resize(prediction_horizon_ + 1);
  predicted_trajectory_.resize(prediction_horizon_ + 1);
  matrix_a_vec_.resize(prediction_horizon_ + 1, matrix_ad_);
  matrix_b_vec_.resize(prediction_horizon_ + 1, matrix_bd_);
  matrix_wd_vec_.resize(prediction_horizon_ + 1, matrix_wd_);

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
  
  InitControlBound(); // bound may change by time

  mpc_solver_->SetControlBound(lower_control_bound_, 
                               upper_control_bound_,
                               lower_control_rate_bound_,
                               upper_control_rate_bound_);  
  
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

  PidConf heading_comp_pid_conf;
  heading_comp_pid_conf.set_integrator_enable(true);
  heading_comp_pid_conf.set_integrator_saturation_level(0.006);
  heading_comp_pid_conf.set_kp(1.0);
  heading_comp_pid_conf.set_ki(0.2);
  heading_comp_pid_conf.set_kd(0.0);

  heading_comp_pid_controller_.Init(heading_comp_pid_conf);

  std::vector<double> den(3, 0.0);
  std::vector<double> num(3, 0.0);
  pnc::LpfCoefficients(FLAGS_control_period, 10.0, &den, &num);
  steer_digital_filter_.set_coefficients(den, num);
  ADEBUG << "den, num: " << den << ", " << num;
  // 创建方向盘转角滤波器对象
  steer_adaptive_filter_.Init(
      0.20,  // tau_base
      0.05,  // tau_min
      0.04,  // k_v
      0.10,  // k_delta
      FLAGS_control_period   // dt
  );
  // csv
  if (enable_csv_) {
    lat_control_log_file_.close();
    lat_control_log_file_.open("/deepway/log/lat_control_log.csv", std::ios::out);
    lat_control_log_file_ << "e_y(m),"
                          << "e_theta(deg),"
                          << "e_theta_before(deg),"
                          << "theta_bias(deg),"
                          << "kappa,"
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
                          << "steer_heading_error_compensation(deg)"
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
  prev_yaw_rate_error_ = 0.0;
  prev_lateral_error_ = 0.0;
  yaw_rate_error_mean_filter_.Clear();
}

void LatController::loadTruckParameter() {
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  wheel_base_ = truck_param_.tractor_config().wheel_base();
  // ADEBUG << "wheel_base: " << wheel_base_;

  steer_ratio_ = truck_param_.tractor_config().steer_ratio();
  // 850 to rads
  steer_single_direction_max_degree_ =
      truck_param_.tractor_config().max_steer_angle() / 180.0 * M_PI;
  max_steer_degree_ = steer_single_direction_max_degree_ / steer_ratio_;

  max_steer_rate_ = truck_param_.tractor_config().max_steer_angle_rate() /
                    steer_ratio_ / 180.0 * M_PI;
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
  const auto& lat_err_scheduler = config_.lat_err_gain_scheduler();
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

  const auto& kappa_lateral_gain_scheduler =
      config_.kappa_lateral_gain_scheduler();
  const auto& kappa_steer_gain_scheduler = config_.kappa_steer_gain_scheduler();

  const auto& acceleration_weight_gain_scheduler =
      config_.acceleration_weight_gain_scheduler();

  pnc::Interpolation1DLinear::DataType xy1, xy2, xy3, xy4, xy5, xy6, xy7, xy8,
      xy9, xy10, xy11, xy12, xy13;

  for (const auto& scheduler : lat_err_scheduler.scheduler()) {
    xy3.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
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
    xy8.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }

  for (const auto& scheduler : steer_rate_bound_scheduler.scheduler()) {
    xy9.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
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

  lat_err_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!lat_err_interpolation_table_->Init(xy3)) {
    AERROR << "lat_err_interpolation_table Fail to load gain "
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

  pnc::Interpolation1DLinear::DataType k_delta_table{
      {17000, 0.001},  // empty tailer
      {49000, 0.003}   // fuller tailer
  };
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

bool LatController::Execute(const LocalView& local_view,
                            ControlCommand* const cmd) {
  auto status = ComputeControlCommand(local_view, cmd);
  return status;
}

bool LatController::ComputeControlCommand(const LocalView& local_view,
                                          ControlCommand* const cmd) {
  // time
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  // trajectory analyzer
  trajectory_analyzer_.Update(local_view.trajectory.get());
  if (trajectory_analyzer_.trajectory_points().empty()) {
    AERROR << "planning is empty!";
    return false;
  }

  // wheel base
  wheel_base_ = truck_param_.tractor_config().wheel_base();
  double v_temp = pnc::TruckStateProvider::speed();
  v_temp = pnc::Clamp(v_temp, 1.0, 20.0);
  wheel_base_ *= (1 + k_delta_table_->Interpolate(injector_->vehicle_mass()) *
      v_temp * v_temp);
  ADEBUG << "wheel_base_: " << wheel_base_;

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
  
  // update control bound
  UpdateControlBound();

  // update state
  auto debug = cmd->mutable_debug()->mutable_mpc_sl_debug();
  UpdateState(debug, local_view);
  // UpdateMpcTs();
  UpdateMpcTs(debug,local_view);

  // resample reference trajectory with mpc sampling time
  if(!RsampleTrajectory(debug)) {
    AERROR << "resample trajectory failed";
    return false;
  }
  // ADEBUG << "before resample time = "
  //     << pnc::Time::NowInMilliSeconds() - task_start_time << " ms. ";

  // Updata state bound
  UpdateStateBound(resample_trajectory_, debug);

  double max_kappa = 0.0;
  int max_kappa_index = -1;
  for (int i = 0; i < resample_trajectory_.size(); i++) {
    if (std::fabs(resample_trajectory_[i].path_point().kappa()) >= max_kappa) {
      max_kappa = std::fabs(resample_trajectory_[i].path_point().kappa());
      max_kappa_index = i;
    }
  }

  // update QR matrix
  UpdateQRMatrix();

  // warm start
  if (config_.solver_config().enable_warm_start() && mpc_failure_count_ == 0) {
    mpc_solver_->SetWarmStart(pre_predicted_state_, pre_control_cmd_);
  }

  // solve
  ADEBUG << "------Mpc Update And Solve------";
  auto start_time = pnc::Time::NowInMilliSeconds();
  std::vector<double> predicted_state;
  std::vector<double> control_cmd;
  mpc_solver_->Update(matrix_a_vec_, matrix_b_vec_, matrix_wd_vec_,
                      matrix_state_, reference_state_vec_,
                      reference_control_vec_);
  if (!mpc_solver_->Solve(&predicted_state, &control_cmd)) {
    mpc_failure_count_++;
    AERROR << "MPC solver failed, count: " << mpc_failure_count_;
    debug->set_solve_status(mpc_solver_->SolveStatus());
    debug->set_iteration_number(static_cast<double>(mpc_solver_->IterationNumber()));

    // calculate failure at first time
    if (pre_control_cmd_.empty()) {
      AERROR << "MPC solver failed at first time!";
      return false;
    }

    // use the command of last cycle
    predicted_state = pre_predicted_state_;
    control_cmd = pre_control_cmd_;

    // mpc calculate failure too many times
    if (mpc_failure_count_ > prediction_horizon_) {
      AERROR << "MPC solver failed too many times !";
      return false;
    }
  } else {
    debug->set_solve_status(mpc_solver_->SolveStatus());
    debug->set_iteration_number(static_cast<double>(mpc_solver_->IterationNumber()));
    mpc_failure_count_ = 0;
    ADEBUG << "MPC solver success !";
  }
  ADEBUG << "control_cmd[0]: " << control_cmd[0] * 1421;

  auto end_time = pnc::Time::NowInMilliSeconds();
  debug->set_slmpc_cost_time(end_time - start_time);
  ADEBUG << "MPC calculating time = " << end_time - start_time << " ms. ";

  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    mpc_solver_->ResetFirstControlBound();
  }

  // yaw_rate i control
  double kappa = debug->matched_position_point().path_point().kappa();
  double yaw_rate = local_view.localization->angular_velocity().z();
  double yaw_rate_ref = control_cmd[0] * pnc::TruckStateProvider::speed() / wheel_base_;
  double yaw_rate_traj_ref = kappa * pnc::TruckStateProvider::speed();
  double yaw_rate_cmd_error = yaw_rate_ref - yaw_rate_traj_ref;
  double yaw_rate_traj_error = yaw_rate - yaw_rate_traj_ref;
  double yaw_rate_error = yaw_rate_traj_error - 0.5 * yaw_rate_cmd_error;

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
  double steer_angle_yaw_rate = 
      -1 * yaw_rate_pid_controller_.Control(yaw_rate_error, FLAGS_control_period);
  steer_angle_yaw_rate = pnc::Clamp(steer_angle_yaw_rate, -5.0, 5.0);
  steer_angle_yaw_rate *= pnc::Clamp(wheel_base_/v_temp, 0.3, 1.0);
  double max_kappa_factor = -100 * std::fabs(max_kappa) + 1;
  max_kappa_factor = pnc::Clamp(max_kappa_factor, 0.0, 1.0);
  steer_angle_yaw_rate = max_kappa_factor * steer_angle_yaw_rate;
  steer_angle_yaw_rate = pnc::Clamp(steer_angle_yaw_rate, -0.007, 0.007);

  debug->set_lateral_error_rate(steer_angle_yaw_rate * 57.3 * 24.8);

  // dead control
  double dead_threshold = 2.5 / 57.3 / 24.8;
  if (fabs(control_cmd[0]) <= dead_threshold) {
    control_cmd[0] = 0.0;
  } else {
    if (control_cmd[0] > 0) {
      control_cmd[0] = control_cmd[0] - dead_threshold;
    } else {
      control_cmd[0] = control_cmd[0] + dead_threshold;
    }
  }

  // steady heading error
  double Cr = 5e6;
  double lf = wheel_base_ * 0.5;
  double lr = wheel_base_ * 0.5;
  double e2_ss = kappa * lr - lf / (2 * Cr) * injector_->vehicle_mass() * 
      pnc::TruckStateProvider::speed() * pnc::TruckStateProvider::speed() * 
      kappa / wheel_base_;
  double steer_angle_e2_ss = -1 * e2_ss;
  double e2_ss_factor = -200 * std::fabs(max_kappa) + 2;
  e2_ss_factor = pnc::Clamp(e2_ss_factor, 0.0, 1.0);
  steer_angle_e2_ss = e2_ss_factor * steer_angle_e2_ss;
  debug->set_lateral_jerk(steer_angle_e2_ss * 57.3 * 24.8);

  // heading error compensation
  auto compute_steer_heading_comp = [&](double max_kappa, double heading_error,
                                       double velocity) -> double {
    ADEBUG << "max_kappa, heading_error, velocity: " << max_kappa << ", "
           << heading_error * 57.3 << ", " << velocity;

    const double kappa_low = 1.0 / 500.0;
    const double kappa_high = 1.0 / 250.0;
    const double speed_low = 5.0 / 3.6;
    const double speed_high = 10.0 / 3.6;

    if (velocity < 0.0) velocity = 0.0;
    
    
    // double abs_kappa = std::fabs(max_kappa);
    // double kappa_gain = 0.0;
    // if (abs_kappa >= kappa_high) {
      //   kappa_gain = 1.0;
      // } else if (abs_kappa > kappa_low) {
        //   kappa_gain = (abs_kappa - kappa_low) / (kappa_high - kappa_low);
        // }
        // kappa_gain = pnc::Clamp(kappa_gain, 0.0, 1.0);

    double base_comp = -1 * heading_comp_pid_controller_.Control(
                                heading_error, FLAGS_control_period);

    double speed_factor = (velocity - speed_low) / (speed_high - speed_low);
    speed_factor = pnc::Clamp(speed_factor, 0.0, 1.0);

    base_comp = base_comp * speed_factor;

    return base_comp;
  };

  double steer_heading_error_compensation = compute_steer_heading_comp(
      max_kappa, debug->heading_error(), pnc::TruckStateProvider::speed());
  // steer_heading_error_compensation = pnc::Clamp(steer_heading_error_compensation, -0.01, 0.01);
  ADEBUG << "steer_heading_error_compensation: "
         << steer_heading_error_compensation * 57.3 * 24.8;

  // feedforward, not used
  double matched_kappa = matched_position_point_.path_point().kappa();
  double steer_feedforward = wheel_base_ * matched_kappa;

  // 是否使用yaw_rate控制
  double target_weight = 1.0;
  if (local_view.trajectory->lane_change_status().status() ==
          deepway::planning::LaneChangeStatus::LANE_CHANGE ||
      std::fabs(max_kappa) >= 1.0 / 250.0 || 
      pnc::TruckStateProvider::speed() < 10) {
    ADEBUG << "lane change";
    target_weight = 0.0;
  } else {
    ADEBUG << "lane follow";
    double target_weight = 1.0;
  }
  ADEBUG << "steer_angle_e2_ss: " << steer_angle_e2_ss * 1421;

  double dt = FLAGS_control_period;
  double time_constant = 2.0;
  double alpha = dt / (time_constant + dt);

  steer_blend_weight_ =
      steer_blend_weight_ + alpha * (target_weight - steer_blend_weight_);
  steer_blend_weight_ = pnc::Clamp(steer_blend_weight_, 0.0, 1.0);

  ADEBUG << "steer_blend_weight: " << steer_blend_weight_;
  ADEBUG << "steer_angle_yaw_rate: "
         << steer_blend_weight_ * steer_angle_yaw_rate * 1421;

  // 是否使用航向角补偿
  double target_weight_2 = 1.0;
  if (local_view.trajectory->lane_change_status().status() ==
      deepway::planning::LaneChangeStatus::LANE_CHANGE || 
    local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    target_weight_2 = 0.0;
  } else {
    double target_weight_2 = 1.0;
  }
  heading_comp_blend_weight_ =
      heading_comp_blend_weight_ +
      alpha * (target_weight_2 - heading_comp_blend_weight_);
  heading_comp_blend_weight_ = pnc::Clamp(heading_comp_blend_weight_, 0.0, 1.0);
  ADEBUG << "heading_comp_blend_weight_: " << heading_comp_blend_weight_;

  // mpc calculation result
  ADEBUG << "------Command Update------";
  double steer_angle_raw =
      control_cmd[0] + 0 * steer_angle_e2_ss +
      steer_blend_weight_ * steer_angle_yaw_rate +
      heading_comp_blend_weight_ * steer_heading_error_compensation;

  double steer_angle_raw_filter = steer_digital_filter_.Filter(steer_angle_raw);
  // double steer_angle_raw_filter = steer_adaptive_filter_.Filter(steer_angle_raw,v_temp);
  prev_steer_angle_raw_ = steer_angle_raw_filter;
  
  injector_->set_steering(steer_angle_raw_filter);
  debug->set_steering(steer_angle_raw_filter);
  AINFO << "raw steering: " << steer_angle_raw_filter * 1421;

  // performance analysis
  // PerformanceAnalysis(predicted_state, control_cmd, debug);
  // CsvAnalysis(&predicted_state, &control_cmd, debug);

  // update previous result
  pre_predicted_state_ = std::move(predicted_state);
  pre_control_cmd_ = std::move(control_cmd);

  // mpc cost time
  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  ADEBUG << "after cost time = " << pnc::Time::NowInMilliSeconds() - end_time
        << " ms. ";

  // csv
  if (enable_csv_) {
    lat_control_log_file_ << debug->mpc_l_error() << ", "
                          << debug->heading_error() * 57.3 << ", "
                          << heading_error_before_ * 57.3 << ", "
                          << theta_bias_ * 57.3 << ", "
                          << debug->matched_position_point().path_point().kappa() << ", "
                          << real_steering_angle_ * 57.3 * 24.8 << ", "
                          << steer_angle_raw_filter * 57.3 * 24.8 << ", "
                          << steer_feedforward * 57.3 * 24.8 << ", "
                          << yaw_rate << ", "
                          << yaw_rate_ref << ", "
                          << yaw_rate_error << ", "
                          << (yaw_rate_error - prev_yaw_rate_error_) / 0.01 << ", "
                          << steer_angle_yaw_rate * 57.3 * 24.8 << ", "
                          << steer_angle_e2_ss * 57.3 * 24.8 << ", "
                          << (debug->mpc_l_error() - prev_lateral_error_) / FLAGS_control_period << ", "
                          << max_kappa << ", "
                          << steer_angle_raw * 57.3 * 24.8 << ", "
                          << pre_control_cmd_[0] * 57.3 * 24.8 << ", "
                          << steer_heading_error_compensation * 57.3 * 24.8 << ", "
                          << std::endl;
  }

  prev_yaw_rate_error_ = yaw_rate_error;
  prev_lateral_error_ = debug->mpc_l_error();

  return true;
}

void LatController::UpdateControlBound() {
  ADEBUG << "------Update Control Bound------";
  // control lower and upper bound, need change by model
  lower_control_bound_ << -1.0 * max_steer_degree_ *
                              steer_bound_interpolation_table_->Interpolate(
                                  pnc::TruckStateProvider::speed() * 3.6);
  upper_control_bound_ << max_steer_degree_ *
                              steer_bound_interpolation_table_->Interpolate(
                                  pnc::TruckStateProvider::speed() * 3.6);

  // control rate bound
  lower_control_rate_bound_ << -1.0 * max_steer_rate_ *
                                   steer_rate_bound_table_->Interpolate(
                                       pnc::TruckStateProvider::speed());
  upper_control_rate_bound_
      << max_steer_rate_ * steer_rate_bound_table_->Interpolate(
                               pnc::TruckStateProvider::speed());

  mpc_solver_->SetControlBound(lower_control_bound_, 
                               upper_control_bound_,
                               lower_control_rate_bound_,
                               upper_control_rate_bound_);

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

  ADEBUG << "l, theta, delta_real: " 
         << debug->mpc_l_error() << ", " << debug->heading_error() * 180 / M_PI << ", " << real_steering_angle_;
}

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

  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    is_first_lane_change_ = true;
  }
  if (pre_lane_change_status_ == planning::LaneChangeStatus::LANE_CHANGE &&
      local_view.trajectory->lane_change_status().status() == 
          planning::LaneChangeStatus::LANE_FOLLOW) {
    is_first_lane_change_ = false;
  }
  if ((local_view.trajectory->lane_change_status().status() == 
          planning::LaneChangeStatus::LANE_CHANGE) &&
      !is_first_lane_change_) {
    AERROR << "In lane change, ignore lateral gain";
    kappa_lateral_gain_ += FLAGS_control_period * 0.5;
    kappa_lateral_gain_ = std::fmin(kappa_lateral_gain_, 0.8); // 只有变道用预瞄
    double lon_diff = matched_point_.path_point().s() - s_matched;
    lon_diff = std::fmax(lon_diff, 0.0);
    matched_position_point_ =
        std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(
            kappa_lateral_gain_ - lon_diff, 0.0));
  } else {
    kappa_lateral_gain_ = config_.kappa_lateral_gain();
    if (matched_position_point_.path_point().kappa() >= 1.0 / 500.0) {
      kappa_lateral_gain_ = 0.0;
    }
    matched_position_point_ =
      std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(
          kappa_lateral_gain_, 0.0));
  }
  pre_lane_change_status_ = local_view.trajectory->lane_change_status().status();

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
 
  double diff_lateral_error = 
    (lateral_error - prev_lateral_error_) / FLAGS_control_period;
  const double KDiffLateralERROR = 0.5;
  if (std::fabs(diff_lateral_error) >= KDiffLateralERROR) {
    AERROR << "Abnormal lateral error changes !!!";
    const double kAlpha = 0.05;
    lateral_error = kAlpha * lateral_error + (1 - kAlpha) * prev_lateral_error_;
  }

  debug->set_mpc_l_error(lateral_error);

  // 航向角误差
  double heading_error = pnc::NormalizeAngle(0.0 - matched_position_point_.path_point().theta());
  if (FLAGS_use_utm_coordinate) {
    heading_error =
      pnc::NormalizeAngle(pnc::TruckStateProvider::tractor_heading() - 
                          matched_position_point_.path_point().theta());
  }

  double theta_bias = 0.0;
  if (!is_observer_initialized_) {
    heading_angle_kalman_filter_.Reset(lateral_error);
    is_observer_initialized_ = true;
  } else {
    VectorXd in_lat_err(1);
    VectorXd in_v_sin_heading_err(1);
    in_lat_err << lateral_error;
    in_v_sin_heading_err << pnc::TruckStateProvider::speed() * std::sin(heading_error);
    double out_v_sin_heading_err =
        -1 * heading_angle_kalman_filter_.Update(in_lat_err, in_v_sin_heading_err);
    theta_bias = out_v_sin_heading_err / (pnc::TruckStateProvider::speed() + 0.5);
    double theta_bias_limit = 3.0 / 180 * M_PI;
    theta_bias = pnc::Clamp(theta_bias, -theta_bias_limit, theta_bias_limit);
    theta_bias_ = theta_bias;
  }
  heading_error_before_ = heading_error;
  ADEBUG << "is_observer_initialized_, theta_bias_: " << is_observer_initialized_ << ", " << theta_bias_;

  // 是否使用航向角修正
  double target_weight = 1.0;
  if (pnc::TruckStateProvider::speed() <= 20.0 / 3.6) {
    target_weight = 0.0;
  } else {
    double target_weight = 1.0;
  }
  double dt = FLAGS_control_period;
  double time_constant = 2.0;
  double alpha = dt / (time_constant + dt);
  theta_blend_weight_ =
      theta_blend_weight_ + alpha * (target_weight - theta_blend_weight_);
  theta_blend_weight_ = pnc::Clamp(theta_blend_weight_, 0.0, 1.0);
  ADEBUG << "theta_blend_weight_: " << theta_blend_weight_;

  heading_error = heading_error + theta_bias_ * theta_blend_weight_;
  // heading_error = heading_error;
  // heading_error = heading_error_mean_filter_.Update(heading_error);
  debug->set_heading_error(heading_error);
  // debug->set_lateral_error_rate(theta_bias);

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
         << heading_error * 180 / M_PI << "deg";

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
  double mpc_ts_target = config_.solver_config().mpc_ts();
  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    mpc_ts_target = config_.solver_config().mpc_ts() * 2.0;
  }else{
    mpc_ts_target = config_.solver_config().mpc_ts() *
              mpc_ts_interpolation_table_->Interpolate(
                  pnc::TruckStateProvider::speed());
  }
  double mps_ts_change_lim = mpc_ts_rate * FLAGS_control_period;
  mpc_ts_ += pnc::Clamp(mpc_ts_target - mpc_ts_,-mps_ts_change_lim,mps_ts_change_lim); 
  ADEBUG << "mpc_ts_:" << mpc_ts_;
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

  // ADEBUG << "matrix_a_vec_: " << matrix_a_vec_.size();
  // ADEBUG << "matrix_b_vec_: " << matrix_b_vec_.size();
  // ADEBUG << "matrix_wd_vec_: " << matrix_wd_vec_.size();
}

void LatController::UpdateQRMatrix() {
  matrix_q_updated_(0, 0) =
      matrix_q_(0, 0) * lat_err_interpolation_table_->Interpolate(
                            pnc::TruckStateProvider::speed());
  matrix_qf_updated_(0, 0) =
      matrix_qf_(0, 0) * lat_err_interpolation_table_->Interpolate(
                             pnc::TruckStateProvider::speed());
  matrix_q_updated_(1, 1) =
      matrix_q_(1, 1) * heading_interpolation_table_->Interpolate(
                            pnc::TruckStateProvider::speed());
  matrix_qf_updated_(1, 1) =
      matrix_qf_(1, 1) * heading_interpolation_table_->Interpolate(
                             pnc::TruckStateProvider::speed());
  matrix_q_updated_(2, 2) =
      matrix_q_(2, 2) * steer_real_interpolation_table_->Interpolate(
                            pnc::TruckStateProvider::speed());
  matrix_qf_updated_(2, 2) =
      matrix_qf_(2, 2) * steer_real_interpolation_table_->Interpolate(
                            pnc::TruckStateProvider::speed());

  matrix_r_updated_(0, 0) =
      matrix_r_(0, 0) *
      steer_interpolation_table_->Interpolate(pnc::TruckStateProvider::speed());
  matrix_rd_updated_(0, 0) =
      matrix_rd_(0, 0) * steer_rate_interpolation_table_->Interpolate(
                             pnc::TruckStateProvider::speed());

  const double reference_acceleration_average =
      reference_acceleration_sum_ / (prediction_horizon_ + 1);
  ADEBUG << "reference_acceleration_average: "
         << reference_acceleration_average;


  // matrix_q_updated_(0, 0) *= kappa_lateral_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));
  // matrix_qf_updated_(0, 0) *= kappa_lateral_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));

  // matrix_r_updated_(0, 0) *= kappa_steer_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));
  // matrix_rd_updated_(0, 0) *= kappa_steer_table_->Interpolate(
  //     std::fabs(matched_position_point_.path_point().kappa()));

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
         << heading_error_average * 180 / M_PI << "deg";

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
                    << predicted_state->at(i * state_size_ + 1) * 57.3 << ", "
                    << predicted_state->at(i * state_size_ + 2) * 57.3 * 24.8 << ", "
                    << control_cmd->at(i * control_size_ + 0) * 57.3 * 24.8 << ", "
                    << std::endl;
    } else {
      mpc_log_file_ << predicted_state->at(i * state_size_ + 0) << ", "
                    << predicted_state->at(i * state_size_ + 1) * 57.3 << ", "
                    << predicted_state->at(i * state_size_ + 2) * 57.3 * 24.8 << ", "
                    << control_cmd->at((i - 1) * control_size_ + 0) * 57.3 * 24.8 << ", "
                    << std::endl;
    }
  }
}


}  // namespace control
}  // namespace deepway