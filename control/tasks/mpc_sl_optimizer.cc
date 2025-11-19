
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mpc_sl_optimizer.h"

#include <iostream>

#include "common/control_gflags.h"
#include "common/logger/logger.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace control {

MpcSlOptimizer::MpcSlOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(config, injector) {}

MpcSlOptimizer::~MpcSlOptimizer() {}

bool MpcSlOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config.mpc_sl_optimizer_config();

  loadTruckParameter();

  // mpc solver config
  mpc_ts_ = config_.solver_config().mpc_ts();
  prediction_horizon_ = config_.solver_config().prediction_horizon();
  control_horizon_ = config_.solver_config().control_horizon();

  if (config_.enable_delayed_model()) {
    ADEBUG << "delayed model is used.";
    state_size_ = 5;
    steering_tau_ = config_.steering_tau();
    if (steering_tau_ < 0.001) {
      steering_tau_ = 0.001;
    }

    // init vehicle model matrix
    matrix_ad_ = Eigen::MatrixXd::Identity(state_size_, state_size_);
    matrix_ad_(2, 3) = 1.0 * mpc_ts_;
    matrix_ad_(4, 4) = 1 - 1 / steering_tau_ * mpc_ts_;
    matrix_bd_ = Eigen::MatrixXd::Zero(state_size_, control_size_);
    matrix_bd_(3, 1) = 1 * mpc_ts_;
    matrix_bd_(4, 0) = 1 / steering_tau_ * mpc_ts_;
    matrix_wd_ = Eigen::VectorXd::Zero(state_size_);

  } else {
    ADEBUG << "no delayed model is used.";
    state_size_ = 4;
    matrix_ad_ = Eigen::MatrixXd::Identity(state_size_, state_size_);
    matrix_ad_(2, 3) = 1.0 * mpc_ts_;
    matrix_bd_ = Eigen::MatrixXd::Zero(state_size_, control_size_);
    matrix_bd_(3, 1) = 1.0 * mpc_ts_;
    matrix_wd_ = Eigen::VectorXd::Zero(state_size_);
  }

  // init value
  matrix_state_ = Eigen::VectorXd::Zero(state_size_);

  resample_trajectory_.resize(prediction_horizon_ + 1);
  predicted_trajectory_.resize(prediction_horizon_ + 1);
  matrix_a_vec_.resize(prediction_horizon_ + 1, matrix_ad_);
  matrix_b_vec_.resize(prediction_horizon_ + 1, matrix_bd_);
  matrix_wd_vec_.resize(prediction_horizon_ + 1, matrix_wd_);

  // load Initial Q R State
  if (!LoadInitialQRState()) {
    return false;
  }

  if (!LoadMpcGainScheduler()) {
    return false;
  }

  if (config_.enable_steering_input_delay_compensation()) {
    const size_t delay_step = static_cast<size_t>(
        std::round(config_.steering_input_delay() / FLAGS_control_period));
    control_command_buffer_ = std::deque<double>(delay_step, 0.0);
  }

  if (config_.enable_delayed_model()) {
    mpc_solver_ = std::make_shared<MpcSlSolver>();
  } else {
    mpc_solver_ = std::make_shared<MpcSimpleSolver>();
  }

  // mpc solver init, config may change by time
  mpc_solver_->Init(config_.solver_config(), matrix_q_, matrix_qf_, matrix_r_,
                    matrix_rd_, config_.delta_lat(), config_.delta_heading(),
                    config_.delta_lon(), config_.delta_speed(),
                    config_.delta_steer());

  InitControlBound();  // bound may change by time

  mpc_solver_->SetControlBound(lower_control_bound_, upper_control_bound_,
                               lower_control_rate_bound_,
                               upper_control_rate_bound_);

  if (config_.enable_ref_acc_low_pass()) {
    ref_acc_low_pass_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.ref_acc_low_pass_cutoff_freq());
  }

  if (config_.enable_ref_acc_mean()) {
    ref_acc_mean_filter_ = pnc::MeanFilter(static_cast<std::uint_fast8_t>(
        config_.ref_acc_mean_window()));
  }

  return true;
}

void MpcSlOptimizer::loadTruckParameter() {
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

bool MpcSlOptimizer::LoadInitialQRState() {
  matrix_r_ = Eigen::MatrixXd::Identity(control_size_, control_size_);
  matrix_rd_ = matrix_r_;
  matrix_q_ = Eigen::MatrixXd::Zero(state_size_, state_size_);
  matrix_qf_ = matrix_q_;

  matrix_q_(0, 0) = config_.weight_lat_error();
  matrix_q_(1, 1) = config_.weight_heading_error();
  matrix_q_(2, 2) = config_.weight_lon_error();
  matrix_q_(3, 3) = config_.weight_speed_error();
  matrix_qf_(0, 0) = config_.weight_lat_f();
  matrix_qf_(1, 1) = config_.weight_heading_f();
  matrix_qf_(2, 2) = config_.weight_lon_f();
  matrix_qf_(3, 3) = config_.weight_speed_f();
  matrix_q_updated_ = matrix_q_;
  matrix_qf_updated_ = matrix_qf_;

  matrix_r_(0, 0) = config_.weight_steer();
  matrix_r_(1, 1) = config_.weight_a();
  matrix_rd_(0, 0) = config_.weight_steer_rate();
  matrix_rd_(1, 1) = config_.weight_jerk();
  matrix_r_updated_ = matrix_r_;
  matrix_rd_updated_ = matrix_rd_;

  return true;
}

bool MpcSlOptimizer::LoadMpcGainScheduler() {
  const auto& lat_err_scheduler = config_.lat_err_gain_scheduler();
  const auto& heading_scheduler = config_.heading_gain_scheduler();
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
      xy9, xy10, xy11, xy12;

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

void MpcSlOptimizer::InitControlBound() {
  // control lower and upper bound, need change by model
  lower_control_bound_ = Eigen::VectorXd::Zero(control_size_);
  lower_control_bound_ << -1.0 * max_steer_degree_,
      -1 * truck_param_.tractor_config().max_deceleration();
  upper_control_bound_ = Eigen::VectorXd::Zero(control_size_);
  upper_control_bound_ << max_steer_degree_,
      truck_param_.tractor_config().max_acceleration();

  // control rate bound
  lower_control_rate_bound_ = Eigen::VectorXd::Zero(control_size_);
  lower_control_rate_bound_ << -1.0 * max_steer_rate_,
      -1.0 * config_.vehicle_jerk_limit();
  upper_control_rate_bound_ = Eigen::VectorXd::Zero(control_size_);
  upper_control_rate_bound_ << max_steer_rate_, config_.vehicle_jerk_limit();

  // ADEBUG << "lower_control_rate_bound_: " << lower_control_rate_bound_;
  // ADEBUG << "upper_control_rate_bound_: " << upper_control_rate_bound_;
}

bool MpcSlOptimizer::Execute(const LocalView& local_view,
                             ControlCommand* const cmd) {
  if (!config_.enable_mpc_sl_optimizer_task()) {
    ADEBUG << "skip mpc sl optimizer by config.";
    return true;
  } else {
    if (config_.enable_delayed_model()) {
      real_steering_angle_ =
          local_view.chassis_info->steer_info().steer_angle_actual() /
          steer_ratio_;
    }

    auto status = ComputeControlCommand(local_view, cmd);
    return status;
  }
}

bool MpcSlOptimizer::ComputeControlCommand(const LocalView& local_view,
                                           ControlCommand* const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  trajectory_analyzer_.Update(local_view.trajectory.get());

  // extend terminal points
  // trajectory_analyzer_.ExtendTrajectoryInHeadingDirection();
  wheel_base_ = truck_param_.tractor_config().wheel_base();
  wheel_base_ *= (1 + k_delta_table_->Interpolate(injector_->vehicle_mass()) *
                          pnc::TruckStateProvider::speed() *
                          pnc::TruckStateProvider::speed());
  AINFO << "wheel_base_: " << wheel_base_;
  UpdateControlBound();

  auto debug = cmd->mutable_debug()->mutable_mpc_sl_debug();

  if (trajectory_analyzer_.trajectory_points().empty()) {
    AERROR << "planning is empty!";
    return false;
  }

  // init state
  InitialMatrixState(debug);

  UpdateMpcTs();

  // resample reference trajectory with mpc sampling time
  double mpc_init_start_time = matched_position_point_.relative_time();
  double ref_start_time = matched_point_.relative_time();

  if (config_.enable_steering_input_delay_compensation()) {
    ADEBUG << "apply time delay compensation to the initial state, "
              "steering_input_delay:"
           << config_.steering_input_delay();
    UpdateStateForDelayCompensation();
    mpc_init_start_time += config_.steering_input_delay();
    ref_start_time += config_.steering_input_delay();
  }

  ADEBUG << "matched_position_point_start_time: " << mpc_init_start_time
         << " s, matched_point_start_time: " << ref_start_time << " s.";

  if (mpc_init_start_time < ref_start_time - 0.02) {
    lon_exceed_point_ = static_cast<size_t>(
        std::ceil((ref_start_time - mpc_init_start_time) / mpc_ts_));
    lon_lag_point_ = 0;
  } else if (mpc_init_start_time > ref_start_time + 0.02) {
    lon_exceed_point_ = static_cast<size_t>(
        std::ceil((mpc_init_start_time - ref_start_time) / mpc_ts_));
    lon_lag_point_ = lon_exceed_point_;
  } else {
    lon_lag_point_ = 0.0;
    lon_exceed_point_ = 0.0;
  }
  ADEBUG << "lon_exceed_point_: " << lon_exceed_point_
         << " , lon_lag_point_: " << lon_lag_point_;

  // size_t max_point_threshold = 40;
  // lon_exceed_point_ = std::min(lon_exceed_point_, max_point_threshold);
  // lon_lag_point_ = std::min(lon_lag_point_, max_point_threshold);

  if (lon_exceed_point_ > 20) {
    AWARN << "longitudinal error may be too large !";
  }

  // resample trajectory with mpc sampling time
  std::vector<double> mpc_sample_time;

  for (int i = 0; i <= prediction_horizon_ + lon_exceed_point_; ++i) {
    mpc_sample_time.emplace_back(mpc_init_start_time + i * mpc_ts_ -
                                 static_cast<double>(lon_lag_point_) * mpc_ts_);
  }

  // for (size_t i = 0; i < mpc_sample_time.size(); i++) {
  //   ADEBUG << "mpc_sample_time: " << mpc_sample_time[i];
  // }

  ADEBUG << "before resample time = "
         << pnc::Time::NowInMilliSeconds() - task_start_time << " ms. ";

  const double find_resample_trajectory_time = pnc::Time::NowInMilliSeconds();
  resample_trajectory_.clear();
  if (!trajectory_analyzer_.ResampleTrajectory(mpc_sample_time,
                                               &resample_trajectory_)) {
    AERROR << "ResampleTrajectory failed. ";
    return false;
  }
  ADEBUG << "find_resample_trajectory_time = "
         << pnc::Time::NowInMilliSeconds() - find_resample_trajectory_time
         << " ms. ";

  debug->mutable_resample_trajectory()->CopyFrom(
      {resample_trajectory_.begin(), resample_trajectory_.end()});

  // for (const auto& point : resample_trajectory_) {
  //   AINFO << "resample_point: " << point.ShortDebugString();
  // }

  CalculateHeadingBiasByKappa();

  UpdateMatrixStateBound(resample_trajectory_);

  // update Q R
  UpdateQRMatrix();

  std::vector<double> predicted_state;
  std::vector<double> control_cmd;

  ADEBUG << "before mpc solver time = "
         << pnc::Time::NowInMilliSeconds() - find_resample_trajectory_time
         << " ms. ";
  auto start_time = pnc::Time::NowInMilliSeconds();

  ADEBUG << "------Mpc Update And Solve------";
  mpc_solver_->Update(matrix_a_vec_, matrix_b_vec_, matrix_wd_vec_,
                      matrix_state_, reference_state_vec_,
                      reference_control_vec_);
  if (config_.solver_config().enable_warm_start()) {
    if (mpc_failure_count_ == 0) {
      mpc_solver_->SetWarmStart(pre_predicted_state_, pre_control_cmd_);
    }
  }
  ADEBUG << "MPC construction time = "
         << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  if (!mpc_solver_->Solve(&predicted_state, &control_cmd)) {
    mpc_failure_count_++;
    AERROR << "MPC solver failed, count: " << mpc_failure_count_;
    debug->set_solve_status(mpc_solver_->SolveStatus());
    debug->set_iteration_number(
        static_cast<double>(mpc_solver_->IterationNumber()));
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
    debug->set_iteration_number(
        static_cast<double>(mpc_solver_->IterationNumber()));
    mpc_failure_count_ = 0;
    ADEBUG << "MPC solver success !";
  }

  auto end_time = pnc::Time::NowInMilliSeconds();
  debug->set_slmpc_cost_time(end_time - start_time);
  ADEBUG << "MPC calculating time = " << end_time - start_time << " ms. ";

  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    mpc_solver_->ResetFirstControlBound();
  }

  const double steer_angle_raw = control_cmd[0];
  const double acc_raw = control_cmd[1];

  // mpc calculation result
  ADEBUG << "------Command Update------";
  injector_->set_acceleration(acc_raw);
  injector_->set_steering(steer_angle_raw);
  AINFO << "raw acceleration : " << acc_raw
        << ", raw steering : " << steer_angle_raw;

  if (config_.enable_steering_input_delay_compensation()) {
    control_command_buffer_.push_back(steer_angle_raw);
    control_command_buffer_.pop_front();
  }

  debug->set_acceleration(acc_raw);
  debug->set_steering(steer_angle_raw);

  PerformanceAnalysis(predicted_state, control_cmd, debug);

  pre_predicted_state_ = std::move(predicted_state);
  pre_control_cmd_ = std::move(control_cmd);

  ADEBUG << "after cost time = " << pnc::Time::NowInMilliSeconds() - end_time
         << " ms. ";
  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);

  return true;
}

void MpcSlOptimizer::UpdateControlBound() {
  ADEBUG << "------Update Control Bound------";
  // control lower and upper bound, need change by model
  lower_control_bound_ << -1.0 * max_steer_degree_ *
                              steer_bound_interpolation_table_->Interpolate(
                                  pnc::TruckStateProvider::speed() * 3.6),
      -1 * truck_param_.tractor_config().max_deceleration();
  upper_control_bound_ << max_steer_degree_ *
                              steer_bound_interpolation_table_->Interpolate(
                                  pnc::TruckStateProvider::speed() * 3.6),
      truck_param_.tractor_config().max_acceleration();

  // control rate bound
  lower_control_rate_bound_ << -1.0 * max_steer_rate_ *
                                   steer_rate_bound_table_->Interpolate(
                                       pnc::TruckStateProvider::speed()),
      -1.0 * config_.vehicle_jerk_limit();
  upper_control_rate_bound_
      << max_steer_rate_ * steer_rate_bound_table_->Interpolate(
                               pnc::TruckStateProvider::speed()),
      config_.vehicle_jerk_limit();

  mpc_solver_->SetControlBound(lower_control_bound_, upper_control_bound_,
                               lower_control_rate_bound_,
                               upper_control_rate_bound_);

  ADEBUG << "lower_control_bound_: " << lower_control_bound_.transpose();
  ADEBUG << "upper_control_bound_: " << upper_control_bound_.transpose();
  ADEBUG << "lower_control_rate_bound_: " << lower_control_rate_bound_.transpose();
  ADEBUG << "upper_control_rate_bound_: " << upper_control_rate_bound_.transpose();
}

void MpcSlOptimizer::UpdateMpcTs() {
  ADEBUG << "------Update Mpc Ts------";
  // increase ts in low speed
  mpc_ts_ = config_.solver_config().mpc_ts() *
            mpc_ts_interpolation_table_->Interpolate(
                pnc::TruckStateProvider::speed());
  // decrease ts in larger kappa, need optimize
  size_t average_kappa_start_point = injector_->matched_point_index();
  size_t average_kappa_end_point =
      injector_->matched_point_index() + 50 >
              trajectory_analyzer_.trajectory_points().size()
          ? trajectory_analyzer_.trajectory_points().size()
          : injector_->matched_point_index() + 50;
  double average_kappa_short = 0.0;
  double average_kappa_long = 0.0;
  if ((average_kappa_end_point - average_kappa_start_point) > 45) {
    for (size_t i = average_kappa_start_point; i < average_kappa_end_point;
         i++) {
      if ((i - average_kappa_start_point) < 10) {
        average_kappa_short +=
            trajectory_analyzer_.trajectory_points()[i].path_point().kappa();
      }
      average_kappa_long +=
          trajectory_analyzer_.trajectory_points()[i].path_point().kappa();
    }

    average_kappa_short = average_kappa_short / 10;
    average_kappa_long =
        average_kappa_long / static_cast<double>(average_kappa_end_point -
                                                 average_kappa_start_point);
    ADEBUG << "average_kappa_start_point:" << average_kappa_start_point
           << ", average_kappa_end_point: " << average_kappa_end_point
           << ", average_kappa_short: " << average_kappa_short
           << ", average_kappa_long: " << average_kappa_long;

  } else {
    average_kappa_short = 0.0;
    average_kappa_long = 0.0;
  }

  // if (std::fabs(average_kappa_short) >= 0.01) {
  //   mpc_ts_ = config_.solver_config().mpc_ts() * 0.3;
  //   ADEBUG << " average_kappa_short_mpc_ts_11:" << mpc_ts_;
  // }

  // if (std::fabs(average_kappa_short) >= 0.02) {
  //   mpc_ts_ = config_.solver_config().mpc_ts() * 0.3;
  //   ADEBUG << " average_kappa_short_mpc_ts_11:" << mpc_ts_;
  // }

  // if (std::fabs(average_kappa_long) >= 0.005) {
  //   mpc_ts_ = config_.solver_config().mpc_ts() * 0.3;
  //   ADEBUG << " average_kappa_long_mpc_ts_:" << mpc_ts_;
  // }

  if (config_.enable_delayed_model()) {
    matrix_ad_(2, 3) = 1.0 * mpc_ts_;
    matrix_ad_(4, 4) = 1 - 1 / steering_tau_ * mpc_ts_;
    matrix_bd_(3, 1) = 1 * mpc_ts_;
    matrix_bd_(4, 0) = 1 / steering_tau_ * mpc_ts_;
  } else {
    matrix_ad_(2, 3) = 1.0 * mpc_ts_;
    matrix_bd_(3, 1) = 1.0 * mpc_ts_;
  }
  ADEBUG << "mpc_ts_:" << mpc_ts_;
}

void MpcSlOptimizer::ComputeLongitudinalLateralErrors(MpcSlDebug* const debug) {
  ADEBUG << "------Compute Longitudinal and Lateral Errors------";
  const double find_matched_point_time = pnc::Time::NowInSeconds();
  // ADEBUG << " matched point time: = " << std::fixed << std::setprecision(10)
  //        << find_matched_point_time << " s. ";
  auto result = trajectory_analyzer_.QueryNearestPointByAbsoluteTime(
      find_matched_point_time);
  matched_point_ = result.second;

  if (config_.enable_ref_acc_low_pass()) {
    double acc = ref_acc_low_pass_filter_.Filter(matched_point_.a());
    matched_point_.set_a(acc);
    debug->set_matched_point_acc_after_low_pass(acc);
  }

  if (config_.enable_ref_acc_mean()) {
    double acc = ref_acc_mean_filter_.Update(matched_point_.a());
    matched_point_.set_a(acc);
    debug->set_matched_point_acc_after_mean(acc);
  }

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
  matched_position_point_ =
      std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(
          config_.kappa_lateral_gain(), 0.0));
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
  ADEBUG << "s_matched: " << s_matched << ", s_dot_matched: " << s_dot_matched;

  const double linear_v = pnc::TruckStateProvider::speed();
  const double linear_a = pnc::TruckStateProvider::acceleration();
  double heading_error = pnc::NormalizeAngle(0.0 - matched_position_point_.path_point().theta());
  if (FLAGS_use_utm_coordinate) {
    heading_error =
      pnc::NormalizeAngle(pnc::TruckStateProvider::tractor_heading() - 
                          matched_position_point_.path_point().theta());
  }

  double lon_acceleration = linear_a * std::cos(heading_error);
  double one_minus_kappa_lat_error = 1 - matched_point_.path_point().kappa() *
                                             linear_v * std::sin(heading_error);

  debug->set_mpc_s_error(matched_point_.path_point().s() - s_matched);
  debug->set_speed_error(matched_point_.v() - s_dot_matched);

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

  const double lateral_error = cos_matched_theta * dy - sin_matched_theta * dx;
  debug->set_mpc_l_error(lateral_error);

  ADEBUG << "s, v, l, theta: " 
         << debug->mpc_s_error() << "m, "
         << debug->speed_error() << "m/s, "
         << lateral_error << "m, "
         << -matched_position_point_.path_point().theta() * 180 / M_PI << "deg";

  // lateral performance analysis
  double lateral_error_rate =
      pnc::TruckStateProvider::speed() *
      std::sin(-matched_position_point_.path_point().theta());
  double lateral_acceleration =
      pnc::TruckStateProvider::acceleration() *
      std::sin(-matched_position_point_.path_point().theta());
  double lateral_jerk =
      (lateral_acceleration - pre_lateral_acceleration_) / FLAGS_control_period;
  pre_lateral_acceleration_ = lateral_acceleration;
  debug->set_lateral_error_rate(lateral_error_rate);
  debug->set_lateral_acceleration(lateral_acceleration);
  debug->set_lateral_jerk(lateral_jerk);
}

void MpcSlOptimizer::InitialMatrixState(MpcSlDebug* const debug) {
  ComputeLongitudinalLateralErrors(debug);

  const double delta_theta =
      pnc::NormalizeAngle(pnc::TruckStateProvider::tractor_heading() - 
                          matched_position_point_.path_point().theta());

  if (delta_theta > config_.admissible_yaw_error()) {
    AERROR << "too large postion error between matched position point and real "
              "point, square distance : "
           << delta_theta;
  }

  matrix_state_(0, 0) = debug->mpc_l_error();
  matrix_state_(1, 0) = delta_theta;
  // matrix_state_(1, 0) = delta_theta + heading_bias_;
  matrix_state_(2, 0) = injector_->s_matched();
  // the difference between s_dot_matched and real vehicle speed
  matrix_state_(3, 0) = injector_->s_dot_matched();
  // matrix_state_(3, 0) = pnc::TruckStateProvider::speed();

  if (config_.enable_delayed_model()) {
    matrix_state_(4, 0) = real_steering_angle_;
    ADEBUG << "real_steering_angle_: " << real_steering_angle_;
  }

  debug->set_heading_error(delta_theta);
  // ADEBUG << "init matrix_state_: " << matrix_state_;
}

void MpcSlOptimizer::CalculateHeadingBiasByKappa() {
  if (resample_trajectory_.empty()) {
    heading_bias_ = 0.0;
    return;
  }
  double total_kappa = 0;
  for (auto& point : resample_trajectory_) {
    total_kappa += point.path_point().kappa();
    // ADEBUG << "kappa = " << point.path_point().kappa();
  }
  double average_kappa =
      total_kappa / static_cast<double>(resample_trajectory_.size());
  ADEBUG << "resample_trajectory_, total_kappa = " << total_kappa
         << ", average_kappa = " << average_kappa;
  const double lower_kappa = 0.005;
  const double upper_kappa = 0.05;
  const double max_heading_bias = 0.1;
  if (pnc::TruckStateProvider::speed() < 22.0 &&
      std::fabs(average_kappa) > lower_kappa) {
    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    double ratio =
        (std::fabs(average_kappa) - lower_kappa) / (upper_kappa - lower_kappa);
    heading_bias_ =
        -max_heading_bias * ratio * static_cast<double>(sign(average_kappa));
  } else {
    heading_bias_ = 0.0;
  }
  ADEBUG << "heading_bias_ = " << heading_bias_;
}

void MpcSlOptimizer::UpdateMatrixStateBound(
    const std::vector<pnc::TrajectoryPoint>& resample_trajectory) {
  // set reference value
  Eigen::VectorXd reference_state = Eigen::VectorXd::Zero(state_size_);
  reference_state_vec_.resize(prediction_horizon_ + 1, reference_state);

  Eigen::VectorXd control_value = Eigen::VectorXd::Zero(control_size_);
  reference_control_vec_.resize(prediction_horizon_ + 1, control_value);
  reference_acceleration_sum_ = 0;

  // update matrix, A B C. based on reference point
  for (int i = 0; i < prediction_horizon_ + 1; ++i) {
    const double velocity =
        std::max(2.0, resample_trajectory[i + lon_lag_point_].v());
    double kappa =
        resample_trajectory[i + lon_lag_point_].path_point().kappa();
    // kappa = pnc::Clamp(kappa, -0.03, 0.03);

    reference_acceleration_sum_ += resample_trajectory[i].a();

    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    double delta_r = std::atan(wheel_base_ * kappa);
    // ADEBUG << "delta_r :" << delta_r;

    if (std::fabs(delta_r) >= max_steer_degree_) {
      delta_r = max_steer_degree_ * static_cast<double>(sign(delta_r));
    }

    const double cos_delta_r_squared_inv =
        1 / (std::cos(delta_r) * std::cos(delta_r));

    if (config_.enable_delayed_model()) {
      matrix_ad_(1, 4) =
          velocity / wheel_base_ * cos_delta_r_squared_inv * mpc_ts_;

    } else {
      matrix_bd_(1, 0) =
          velocity / wheel_base_ * cos_delta_r_squared_inv * mpc_ts_;
    }

    matrix_ad_(0, 1) = velocity * mpc_ts_;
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

    size_t resample_station_index = 0;
    if (lon_lag_point_ <= 0) {
      resample_station_index = i + lon_exceed_point_;

    } else {
      resample_station_index = i;
      // ADEBUG << "lon_lag_point_: " << lon_lag_point_;
    }

    if (resample_station_index < 0) {
      resample_station_index = 0;
    }
    if (resample_station_index >= resample_trajectory.size()) {
      resample_station_index = resample_trajectory.size() - 1;
    }

    reference_state(2) =
        resample_trajectory[resample_station_index].path_point().s();
    reference_state(3) = resample_trajectory[resample_station_index].v();

    if (config_.enable_delayed_model()) {
      reference_state(4) = delta_r;
    }

    control_value(0) = delta_r;
    control_value(1) = resample_trajectory[resample_station_index].a();

    reference_state_vec_[i] = reference_state;
    // ADEBUG << "reference_state: " << reference_state;

    if (config_.enable_control_reference()) {
      reference_control_vec_[i] = control_value;
      ADEBUG << "reference_control: " << control_value;
    }
  }

  // ADEBUG << "matrix_a_vec_: " << matrix_a_vec_.size();
  // ADEBUG << "matrix_b_vec_: " << matrix_b_vec_.size();
  // ADEBUG << "matrix_wd_vec_: " << matrix_wd_vec_.size();
}

void MpcSlOptimizer::UpdateQRMatrix() {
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
      matrix_q_(2, 2) * station_interpolation_table_->Interpolate(
                            pnc::TruckStateProvider::speed());
  matrix_qf_updated_(2, 2) =
      matrix_qf_(2, 2) * station_interpolation_table_->Interpolate(
                             pnc::TruckStateProvider::speed());
  matrix_q_updated_(3, 3) =
      matrix_q_(3, 3) *
      speed_interpolation_table_->Interpolate(pnc::TruckStateProvider::speed());
  matrix_qf_updated_(3, 3) =
      matrix_qf_(3, 3) *
      speed_interpolation_table_->Interpolate(pnc::TruckStateProvider::speed());

  matrix_r_updated_(0, 0) =
      matrix_r_(0, 0) *
      steer_interpolation_table_->Interpolate(pnc::TruckStateProvider::speed());
  matrix_rd_updated_(0, 0) =
      matrix_rd_(0, 0) * steer_rate_interpolation_table_->Interpolate(
                             pnc::TruckStateProvider::speed());
  matrix_r_updated_(1, 1) =
      matrix_r_(1, 1) *
      acceleration_weight_table_->Interpolate(pnc::TruckStateProvider::speed());

  const double reference_acceleration_average =
      reference_acceleration_sum_ / (prediction_horizon_ + 1);
  ADEBUG << "reference_acceleration_average: "
         << reference_acceleration_average;

  if (std::fabs(reference_acceleration_average) >
      config_.reference_acc_threshold()) {
    matrix_r_updated_(1, 1) = matrix_r_(1, 1) /
                              std::fabs(reference_acceleration_average) *
                              config_.reference_acc_gain();
    matrix_rd_updated_(1, 1) = matrix_rd_(1, 1) /
                               std::fabs(reference_acceleration_average) *
                               config_.reference_acc_gain();
    ADEBUG << "matrix_r_updated_(1, 1): " << matrix_r_updated_(1, 1);
    ADEBUG << "matrix_rd_updated_(1, 1): " << matrix_rd_updated_(1, 1);
  }

  // if (std::fabs(matched_position_point_.path_point().kappa()) >=
  //     config_.kappa_threshold()) {
  //   matrix_r_updated_(0, 0) /= config_.kappa_steer_gain();
  //   matrix_rd_updated_(0, 0) /= config_.kappa_steer_gain();
  //   AINFO << "matrix_r_updated_(0, 0): " << matrix_r_updated_(0, 0);
  //   AINFO << "matrix_r_updated_(0, 0): " << matrix_rd_updated_(0, 0);
  //   matrix_q_updated_(0, 0) *= config_.kappa_lateral_gain();
  //   matrix_qf_updated_(0, 0) *= config_.kappa_lateral_gain();
  //   AINFO << "matrix_q_updated_(0, 0): " << matrix_q_updated_(0, 0);
  // }

  matrix_q_updated_(0, 0) *= kappa_lateral_table_->Interpolate(
      std::fabs(matched_position_point_.path_point().kappa()));
  matrix_qf_updated_(0, 0) *= kappa_lateral_table_->Interpolate(
      std::fabs(matched_position_point_.path_point().kappa()));

  matrix_r_updated_(0, 0) *= kappa_steer_table_->Interpolate(
      std::fabs(matched_position_point_.path_point().kappa()));
  matrix_rd_updated_(0, 0) *= kappa_steer_table_->Interpolate(
      std::fabs(matched_position_point_.path_point().kappa()));

  if (matched_position_point_.a() < config_.decelerate_threshold()) {
    matrix_q_updated_(2, 2) *= config_.decelerate_station_gain();
    matrix_qf_updated_(2, 2) *= config_.decelerate_station_gain();
    AINFO << "matrix_q_updated_(2, 2): " << matrix_q_updated_(2, 2);
    AINFO << "matrix_qf_updated_(2, 2): " << matrix_qf_updated_(2, 2);
  }

  mpc_solver_->SetQRUpdated(matrix_q_updated_, matrix_qf_updated_,
                            matrix_r_updated_, matrix_rd_updated_);
}

// need double confirm
void MpcSlOptimizer::PredictedTrajectoryCalculation(
    const std::vector<double>* const predicted_state, MpcSlDebug* const debug) {
  double previous_speed = 0.0;

  double lateral_error_average = 0.0;
  double heading_error_average = 0.0;
  double station_error_average = 0.0;
  double speed_error_average = 0.0;

  for (int i = 0; i <= prediction_horizon_; i++) {
    size_t resample_station_index = 0;
    if (lon_lag_point_ <= 0) {
      resample_station_index = i + lon_exceed_point_;
    } else {
      resample_station_index = i;
    }

    if (resample_station_index < 0) {
      resample_station_index = 0;
    }
    if (resample_station_index >= resample_trajectory_.size()) {
      resample_station_index = resample_trajectory_.size() - 1;
    }

    predicted_trajectory_[i].mutable_path_point()->set_theta(
        pnc::NormalizeAngle(
            resample_trajectory_[i + lon_lag_point_].path_point().theta() +
            1 * predicted_state->at(i * state_size_ + 1)));
    predicted_trajectory_[i].mutable_path_point()->set_s(
        predicted_state->at(i * state_size_ + 2));
    predicted_trajectory_[i].set_v(predicted_state->at(i * state_size_ + 3));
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
          predicted_state->at(i * state_size_ + 3) *
          std::cos(predicted_trajectory_[i].path_point().theta()) * mpc_ts_;
      predicted_sum_y_ +=
          predicted_state->at(i * state_size_ + 3) *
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
        resample_trajectory_[i + lon_lag_point_].relative_time());

    if (i == 0) {
      predicted_trajectory_[i].set_a(
          (predicted_state->at(7) - predicted_state->at(3)) / mpc_ts_);
    } else {
      predicted_trajectory_[i].set_a(
          (predicted_trajectory_[i].v() - previous_speed) / mpc_ts_);
    }
    previous_speed = predicted_trajectory_[i].v();

    // AINFO << "i: " << i
    //       << ",predicted_state:" <<
    //       predicted_trajectory_[i].ShortDebugString();

    // compare reference and predicted

    lateral_error_average += std::fabs(
        reference_state_vec_[i](0) - predicted_state->at(i * state_size_ + 0));
    heading_error_average += std::fabs(
        reference_state_vec_[i](1) - predicted_state->at(i * state_size_ + 1));
    station_error_average += std::fabs(
        reference_state_vec_[i](2) - predicted_state->at(i * state_size_ + 2));
    speed_error_average += std::fabs(reference_state_vec_[i](3) -
                                     predicted_state->at(i * state_size_ + 3));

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
      cost_of_state_lon_ += matrix_q_updated_(2, 2) *
                            (reference_state_vec_[i](2) -
                             predicted_state->at(i * state_size_ + 2)) *
                            (reference_state_vec_[i](2) -
                             predicted_state->at(i * state_size_ + 2));
      cost_of_state_speed_ +=
          matrix_q_updated_(3, 3) *
          (reference_state_vec_[i](3) - predicted_trajectory_[i].v()) *
          (reference_state_vec_[i](3) - predicted_trajectory_[i].v());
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
      cost_of_state_lon_ += matrix_qf_updated_(2, 2) *
                            (reference_state_vec_[i](2) -
                             predicted_state->at(i * state_size_ + 2)) *
                            (reference_state_vec_[i](2) -
                             predicted_state->at(i * state_size_ + 2));
      cost_of_state_speed_ +=
          matrix_qf_updated_(3, 3) *
          (reference_state_vec_[i](3) - predicted_trajectory_[i].v()) *
          (reference_state_vec_[i](3) - predicted_trajectory_[i].v());
    }
  }

  lateral_error_average /= (prediction_horizon_ + 1);
  heading_error_average /= (prediction_horizon_ + 1);
  station_error_average /= (prediction_horizon_ + 1);
  speed_error_average /= (prediction_horizon_ + 1);

  ADEBUG << "(optimization)s, v, l, theta: " 
         << station_error_average << "m, "
         << speed_error_average << "m/s, "
         << lateral_error_average << "m, "
         << heading_error_average * 180 / M_PI << "deg";

  debug->set_lateral_error_average(lateral_error_average);
  debug->set_heading_error_average(heading_error_average);
  debug->set_station_error_average(station_error_average);
  debug->set_speed_error_average(speed_error_average);

  debug->mutable_predicted_trajectory()->CopyFrom(
      {predicted_trajectory_.begin(), predicted_trajectory_.end()});
}

void MpcSlOptimizer::UpdateStateForDelayCompensation() {
  auto current_state = matrix_state_;
  double current_time = matched_position_point_.relative_time();

  const double velocity = std::max(2.0, matched_position_point_.v());
  const double delta_r =
      std::atan(wheel_base_ * matched_position_point_.path_point().kappa());
  const double cos_delta_r_squared_inv =
      1 / (std::cos(delta_r) * std::cos(delta_r));

  for (size_t i = 0; i < control_command_buffer_.size(); i++) {
    if (config_.enable_delayed_model()) {
      matrix_ad_(1, 4) =
          velocity / wheel_base_ * cos_delta_r_squared_inv * mpc_ts_;

    } else {
      matrix_bd_(1, 0) =
          velocity / wheel_base_ * cos_delta_r_squared_inv * mpc_ts_;
    }

    matrix_ad_(0, 1) = velocity * mpc_ts_;
    matrix_wd_(1) = -1 * velocity / wheel_base_ * delta_r *
                    cos_delta_r_squared_inv * mpc_ts_;

    Eigen::VectorXd ud = Eigen::VectorXd::Zero(control_size_);
    ud(0, 0) = control_command_buffer_[i];
    current_state = matrix_ad_ * current_state + matrix_bd_ * ud + matrix_wd_;
    current_time += FLAGS_control_period;
  }
  ADEBUG << "compensated init state: " << current_state;
  matrix_state_(0, 0) = current_state(0, 0);
  matrix_state_(0, 1) = current_state(0, 1);
}

void MpcSlOptimizer::PerformanceAnalysis(
    const std::vector<double>& predicted_state,
    const std::vector<double>& control_cmd, MpcSlDebug* const debug) {
  cost_of_state_lon_ = 0.0;
  cost_of_state_lat_ = 0.0;
  cost_of_state_speed_ = 0.0;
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
    cost_of_control_acc += matrix_r_updated_(1, 1) * control_cmd[i * 2 + 1] *
                           control_cmd[i * 2 + 1];

    if (i < control_horizon_ - 1) {
      cost_of_control_rate_steer +=
          matrix_rd_updated_(0, 0) *
          (control_cmd[i * 2 + 2] - control_cmd[i * 2 + 0]) *
          (control_cmd[i * 2 + 2] - control_cmd[i * 2 + 0]);
      cost_of_control_rate_acc +=
          matrix_rd_updated_(1, 1) *
          (control_cmd[i * 2 + 3] - control_cmd[i * 2 + 1]) *
          (control_cmd[i * 2 + 3] - control_cmd[i * 2 + 1]);
    }
  }

  double total_cost = cost_of_state_lon_ + cost_of_state_lat_ +
                      cost_of_state_speed_ + cost_of_state_heading_ +
                      cost_of_control_acc + cost_of_control_steer +
                      cost_of_control_rate_acc + cost_of_control_rate_steer;
  if (total_cost < 0.001) {
    total_cost = 0.001;
  }

  cost_of_state_lon_ /= total_cost;
  cost_of_state_lat_ /= total_cost;
  cost_of_state_speed_ /= total_cost;
  cost_of_state_heading_ /= total_cost;
  double state_cost_precept = (cost_of_state_lon_ + cost_of_state_lat_ +
                               cost_of_state_speed_ + cost_of_state_heading_) *
                              100.0;
  debug->set_cost_of_lateral(cost_of_state_lat_ * 100.0);
  debug->set_cost_of_heading(cost_of_state_heading_ * 100.0);
  debug->set_cost_of_station(cost_of_state_lon_ * 100.0);
  debug->set_cost_of_speed(cost_of_state_speed_ * 100.0);
  debug->set_state_cost_precept(state_cost_precept);

  ADEBUG << "(cost)lon, speed, lat, heading = " 
         << cost_of_state_lon_ * 100.0 << "%, "
         << cost_of_state_speed_ * 100.0 << "%, "
         << cost_of_state_lat_ * 100.0 << "%, "
         << cost_of_state_heading_ * 100.0 << "%";

  cost_of_control_acc /= total_cost;
  cost_of_control_steer /= total_cost;
  double control_cost_precept =
      (cost_of_control_acc + cost_of_control_steer) * 100.0;

  debug->set_steer_cost_precept(cost_of_control_steer * 100.0);
  debug->set_acceleration_cost_precept(cost_of_control_acc * 100.0);
  debug->set_control_cost_precept(control_cost_precept);

  cost_of_control_rate_acc /= total_cost;
  cost_of_control_rate_steer /= total_cost;
  double control_rate_cost_precept =
      (cost_of_control_rate_acc + cost_of_control_rate_steer) * 100.0;
  ADEBUG << "(cost)acc, jerk, steer, steer_rate = " 
         << cost_of_control_acc << "%, "
         << cost_of_control_rate_acc << "%, "
         << cost_of_control_steer << "%, "
         << cost_of_control_rate_steer << "%";
  debug->set_control_rate_cost_precept(control_rate_cost_precept);
}

void MpcSlOptimizer::Reset() {
  InitControlBound();

  ref_acc_low_pass_filter_.Reset();
  if (config_.enable_ref_acc_mean()) {
    ref_acc_mean_filter_.Clear();
  }
}

}  // namespace control
}  // namespace deepway
