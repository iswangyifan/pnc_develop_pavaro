/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/mpc_optimizer.h"

#include <iomanip>

#include "common/logger/logger.h"
#include "control/common/control_gflags.h"

namespace deepway {
namespace control {

MpcOptimizer::MpcOptimizer(const pnc::TaskConfig& config,
                           const std::shared_ptr<DependencyInjector>& injector)
    : Task(config, injector) {}

MpcOptimizer::~MpcOptimizer() {}

bool MpcOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config.mpc_optimizer_config();
  ADEBUG << "MpcOptimizerConfig: " << config_.ShortDebugString();

  loadTruckParameter();

  mpc_ts_ = config_.solver_config().mpc_ts();
  prediction_horizon_ = config_.solver_config().prediction_horizon();
  control_horizon_ = config_.solver_config().control_horizon();

  // init vehicle model matrix
  matrix_ad_ = Eigen::MatrixXd::Identity(state_size_, state_size_);
  matrix_bd_ = Eigen::MatrixXd::Zero(state_size_, control_size_);
  matrix_bd_(2, 0) = mpc_ts_;
  matrix_cd_ = Eigen::MatrixXd::Zero(state_size_, 1);
  // init value
  matrix_state_ = Eigen::VectorXd::Zero(state_size_, 1);

  resample_trajectory_.resize(prediction_horizon_ + 1);
  predicted_trajectory_.resize(prediction_horizon_ + 1);
  matrix_a_vec_.resize(prediction_horizon_ + 1, matrix_ad_);
  matrix_b_vec_.resize(prediction_horizon_ + 1, matrix_bd_);
  matrix_c_vec_.resize(prediction_horizon_ + 1, matrix_cd_);

  if (!LoadPreviewTimeGainScheduler()) {
    return false;
  }

  if (!LoadInitialQRState()) {
    return false;
  }

  if (!LoadMpcGainScheduler()) {
    return false;
  }

  mpc_solver_.Init(config_.solver_config(), matrix_q_, matrix_qf_, matrix_r_,
                   matrix_rd_, config_.delta_x(), config_.delta_y(),
                   config_.delta_speed(), config_.delta_phi());

  ADEBUG << "set boundary parameters";
  UpdateControlBound();

  mpc_solver_.SetControlBound(lower_control_bound_, upper_control_bound_,
                              lower_control_rate_bound_,
                              upper_control_rate_bound_);

  return true;
}

void MpcOptimizer::loadTruckParameter() {
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  wheel_base_ = truck_param_.tractor_config().wheel_base();
  // ADEBUG << "wheel_base: " << wheel_base_;

  steer_ratio_ = truck_param_.tractor_config().steer_ratio();
  // 850 to rads
  steer_single_direction_max_degree_ =
      truck_param_.tractor_config().max_steer_angle() / 180.0 * M_PI;
  max_steer_degree_ = steer_single_direction_max_degree_ / steer_ratio_;
  ADEBUG << "max_steer_degree: " << max_steer_degree_;
}

bool MpcOptimizer::LoadInitialQRState() {
  matrix_r_ = Eigen::MatrixXd::Identity(control_size_, control_size_);
  matrix_rd_ = matrix_r_;
  matrix_q_ = Eigen::MatrixXd::Zero(state_size_, state_size_);
  matrix_qf_ = matrix_q_;

  matrix_q_(0, 0) = config_.weight_x();
  matrix_q_(1, 1) = config_.weight_y();
  matrix_q_(2, 2) = config_.weight_v();
  matrix_q_(3, 3) = config_.weight_phi();
  matrix_qf_(0, 0) = config_.weight_xf();
  matrix_qf_(1, 1) = config_.weight_yf();
  matrix_qf_(2, 2) = config_.weight_vf();
  matrix_qf_(3, 3) = config_.weight_phif();
  matrix_q_updated_ = matrix_q_;
  matrix_qf_updated_ = matrix_qf_;

  matrix_r_(0, 0) = config_.weight_a();
  matrix_r_(1, 1) = config_.weight_steer();
  matrix_rd_(0, 0) = config_.weight_jerk();
  matrix_rd_(1, 1) = config_.weight_steer_rate();
  matrix_r_updated_ = matrix_r_;
  matrix_rd_updated_ = matrix_rd_;

  return true;
}

bool MpcOptimizer::LoadMpcGainScheduler() {
  const auto& lat_err_scheduler = config_.lat_err_gain_scheduler();
  const auto& heading_scheduler = config_.heading_gain_scheduler();
  const auto& steering_scheduler = config_.steer_weight_gain_scheduler();
  const auto& lon_err_scheduler = config_.lon_err_gain_scheduler();
  const auto& steering_rate_scheduler =
      config_.steer_rate_weight_gain_scheduler();
  const auto& v_err_scheduler = config_.v_err_gain_scheduler();
  pnc::Interpolation1DLinear::DataType xy1, xy2, xy3, xy4, xy5, xy6;

  for (const auto& scheduler : lat_err_scheduler.scheduler()) {
    xy3.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : heading_scheduler.scheduler()) {
    xy1.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : steering_scheduler.scheduler()) {
    xy2.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : lon_err_scheduler.scheduler()) {
    xy4.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : steering_rate_scheduler.scheduler()) {
    xy5.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : v_err_scheduler.scheduler()) {
    xy6.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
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
  lon_err_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!lon_err_interpolation_table_->Init(xy4)) {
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
  v_err_interpolation_table_.reset(new pnc::Interpolation1DLinear);
  if (!v_err_interpolation_table_->Init(xy6)) {
    AERROR << "v_err_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }

  return true;
}

bool MpcOptimizer::Execute(const LocalView& local_view,
                           ControlCommand* const cmd) {
  if (config_.enable_mpc_optimizer_task()) {
    auto status = ComputeControlCommand(local_view, cmd);
    return status;
  } else {
    ADEBUG << "skip mass mpc optimizer task by config. ";
    return true;
  }
}

bool MpcOptimizer::ComputeControlCommand(const LocalView& local_view,
                                         ControlCommand* const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  trajectory_analyzer_.Update(local_view.trajectory.get());

  auto debug = cmd->mutable_debug()->mutable_mpc_debug();
  // debug->Clear();

  if (trajectory_analyzer_.trajectory_points().empty()) {
    AERROR << "planning is empty!";
    return false;
  }
  //
  
  return false; // for temp

  const double find_matched_point_time = pnc::Time::NowInMilliSeconds();
  if (config_.find_matched_point_by_position()) {
    // find matched point by nearest position
    matched_point_ =
        std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(0.0, 0.0));
    debug->mutable_matched_point()->CopyFrom(matched_point_);
    ADEBUG << "matched_point: " << matched_point_.ShortDebugString();

  } else {
    // calculated matched point based on time
    double current_control_time = pnc::Time::NowInSeconds();
    // ADEBUG << " matched point time: = " << std::fixed
    //        << std::setprecision(10) << current_control_time << " s. ";
    // if (pnc::TruckStateProvider::speed() >
    //     config_.matched_point_switch_speed_threshold()) {
    //   matched_point_ =
    //       std::move(trajectory_analyzer_.QueryNearestPointByAbsoluteTime(
    //           current_control_time));
    // } else {
    //   matched_point_ =
    //       std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(0.0, 0.0));
    // }

    debug->mutable_matched_point()->CopyFrom(matched_point_);
    ADEBUG << "matched_point: " << matched_point_.ShortDebugString();
  }

  size_t index = trajectory_analyzer_.IndexStart();
  injector_->set_matched_point_index(index);

  ADEBUG << "find_matched_point_time = "
         << pnc::Time::NowInMilliSeconds() - find_matched_point_time << " ms. ";

  double s_matched = 0.0;
  double s_dot_matched = 0.0;
  double d_matched = 0.0;
  double d_dot_matched = 0.0;
  // calculate path remain by position matched point
  if (pnc::TruckStateProvider::speed() <=
      config_.matched_point_switch_speed_threshold()) {
    trajectory_analyzer_.ToTrajectoryFrame(
        0, 0, 0, pnc::TruckStateProvider::speed(), matched_point_.path_point(),
        &s_matched, &s_dot_matched, &d_matched, &d_dot_matched);
  } else {
    auto matched_position_point =
        std::move(trajectory_analyzer_.QueryMatchedTrajectoryPoint(0.0, 0.0));
    trajectory_analyzer_.ToTrajectoryFrame(
        0, 0, 0, pnc::TruckStateProvider::speed(),
        matched_position_point.path_point(), &s_matched, &s_dot_matched,
        &d_matched, &d_dot_matched);
  }

  injector_->set_s_matched(s_matched);
  injector_->set_s_dot_matched(s_dot_matched);

  debug->set_mpc_s_error(s_matched - matched_point_.path_point().s());
  debug->set_mpc_l_error(d_matched);
  ADEBUG << "MPC s error = " << s_matched - matched_point_.path_point().s()
         << " m; "
         << "MPC l error = " << d_matched << " m. ";

  // under some conditions, set enable_log_points_ to true
  if ((std::fabs(s_matched) > 2.0) || (std::fabs(d_matched) > 0.1)) {
    enable_log_points_ = true;
  } else {
    enable_log_points_ = false;
  }

  // enable_endpoint_lat_compensation
  if (config_.enable_endpoint_lat_compensation()) {
    const int stop_index = trajectory_analyzer_.trajectory_points().size() - 1;
    path_remain_ =
        trajectory_analyzer_.trajectory_points()[stop_index].path_point().s() -
        s_matched;
    ADEBUG << "path_remain_for_endpoint: " << path_remain_;
  }

  if (pnc::TruckStateProvider::speed() <= 2.0) {
    mpc_ts_ = 0.4;
    matrix_bd_(2, 0) = mpc_ts_;
  } else {
    mpc_ts_ = 0.2;
    matrix_bd_(2, 0) = mpc_ts_;
  }
  ADEBUG << " mpc_ts_:" << mpc_ts_;

  // set mpc initial time
  const double mpc_init_start_time = matched_point_.relative_time();
  // check trajectory length
  const double mpc_init_end_time =
      mpc_init_start_time + prediction_horizon_ * mpc_ts_;

  if (mpc_init_end_time >
      trajectory_analyzer_.trajectory_points().back().relative_time()) {
    ADEBUG << "MPC Path is too short for prediction";
    // return false;
  }

  UpdateStateMatrix(debug);

  // resample trajectory with mpc sampling time
  std::vector<double> mpc_sample_time;

  // set preview time by vehicle speed
  double preview_time = 0.0;
  preview_time =
      preview_time_table_->Interpolate(pnc::TruckStateProvider::speed());

  for (int i = 0; i <= prediction_horizon_; ++i) {
    mpc_sample_time.emplace_back(mpc_init_start_time + i * mpc_ts_ +
                                 preview_time);
  }

  ADEBUG << "before resample time = "
         << pnc::Time::NowInMilliSeconds() - find_matched_point_time << " ms. ";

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

  CalculateHeadingBiasByKappa();

  // under some conditions, log resample points
  if (enable_log_points_) {
    for (const auto& point : resample_trajectory_) {
      ADEBUG << "resample_point: " << point.ShortDebugString();
    }
  }

  UpdateMatrixStateBound(resample_trajectory_);

  // update Q R
  UpdateQRMatrix(debug);

  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) {
    mpc_solver_.ResetFirstControlBound();
  }

  if (local_view.trajectory->is_replan()) {
    mpc_solver_.ResetFirstControlBound();
  }

  double steer_angle_raw = 0.0;
  double steer_angle_rate_raw = 0.0;
  double acc_raw = 0.0;
  double jerk_raw = 0.0;

  // raw predicted state vec
  std::vector<double> predicted_state;
  // raw control command vec
  std::vector<double> control_cmd;

  ADEBUG << "before mpc solver time = "
         << pnc::Time::NowInMilliSeconds() - find_resample_trajectory_time
         << " ms. ";

  auto start_time = pnc::Time::NowInMilliSeconds();

  mpc_solver_.Update(matrix_a_vec_, matrix_b_vec_, matrix_c_vec_, matrix_state_,
                     reference_state_vec_);

  if (config_.solver_config().enable_warm_start()) {
    if (mpc_failure_count_ == 0) {
      mpc_solver_.SetWarmStart(pre_predicted_state_, pre_control_cmd_);
    }
  }

  ADEBUG << "MPC construction time = "
         << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  if (!mpc_solver_.Solve(&predicted_state, &control_cmd)) {
    mpc_failure_count_++;
    AERROR << "MPC solver failed, count: " << mpc_failure_count_;
    debug->set_solve_status(mpc_solver_.SolveStatus());
    debug->set_iteration_number(mpc_solver_.IterationNumber());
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
    debug->set_solve_status(mpc_solver_.SolveStatus());
    debug->set_iteration_number(mpc_solver_.IterationNumber());
    mpc_failure_count_ = 0;
    // ADEBUG << "MPC solver success !";
  }

  auto end_time = pnc::Time::NowInMilliSeconds();
  debug->set_calculated_cost_time(end_time - start_time);
  ADEBUG << "MPC calculating time = " << end_time - start_time << " ms. ";

  acc_raw = control_cmd[0];
  steer_angle_raw = control_cmd[1];
  jerk_raw = (control_cmd[2] - control_cmd[0]) / mpc_ts_;
  steer_angle_rate_raw = (control_cmd[3] - control_cmd[1]) / mpc_ts_;

  // mpc calculation result
  injector_->set_acceleration(acc_raw);
  injector_->set_steering(steer_angle_raw);
  injector_->set_jerk(jerk_raw);
  injector_->set_steer_angle_rate(steer_angle_rate_raw);
  ADEBUG << "raw acceleration : " << acc_raw
         << ", raw steering : " << steer_angle_raw;

  // under some conditions, log control command
  if (enable_log_points_) {
    for (size_t i = 0; i < control_cmd.size(); i += 2) {
      ADEBUG << "acceleration i: " << i << ",cmd: " << control_cmd[i]
             << ", steering: " << control_cmd[i + 1];
    }
  }

  debug->set_acceleration(acc_raw);
  debug->set_steering(steer_angle_raw);
  debug->set_jerk(jerk_raw);
  debug->set_steer_angle_rate(steer_angle_rate_raw);

  // calculate predicted trajectory and state cost
  cost_of_state_x_ = 0.0;
  cost_of_state_y_ = 0.0;
  cost_of_state_v_ = 0.0;
  cost_of_state_phi_ = 0.0;

  CalculatePredictedTrajectory(&predicted_state, debug);

  // calculate control cost
  cost_of_control_acc_ = 0.0;
  cost_of_control_steer_ = 0.0;
  cost_of_control_rate_acc_ = 0.0;
  cost_of_control_rate_phi_ = 0.0;

  for (size_t i = 0; i < control_horizon_; i++) {
    cost_of_control_acc_ += matrix_r_updated_(0, 0) * control_cmd[i * 2 + 0] *
                            control_cmd[i * 2 + 0];
    cost_of_control_steer_ += matrix_r_updated_(1, 1) * control_cmd[i * 2 + 1] *
                              control_cmd[i * 2 + 1];

    if (i < control_horizon_ - 1) {
      cost_of_control_rate_acc_ +=
          matrix_rd_updated_(0, 0) *
          (control_cmd[i * 2 + 2] - control_cmd[i * 2 + 0]) *
          (control_cmd[i * 2 + 2] - control_cmd[i * 2 + 0]);
      cost_of_control_rate_phi_ +=
          matrix_rd_updated_(1, 1) *
          (control_cmd[i * 2 + 3] - control_cmd[i * 2 + 1]) *
          (control_cmd[i * 2 + 3] - control_cmd[i * 2 + 1]);
    }
  }

  double total_cost = cost_of_state_x_ + cost_of_state_y_ + cost_of_state_v_ +
                      cost_of_state_phi_ + cost_of_control_acc_ +
                      cost_of_control_steer_ + cost_of_control_rate_acc_ +
                      cost_of_control_rate_phi_;
  if (total_cost < 0.001) {
    total_cost = 0.001;
  }

  cost_of_state_x_ /= total_cost;
  cost_of_state_y_ /= total_cost;
  cost_of_state_v_ /= total_cost;
  cost_of_state_phi_ /= total_cost;
  double state_cost_precept = (cost_of_state_x_ + cost_of_state_y_ +
                               cost_of_state_v_ + cost_of_state_phi_) *
                              100.0;
  debug->set_cost_of_state_x(cost_of_state_x_ * 100.0);
  debug->set_cost_of_state_y(cost_of_state_y_ * 100.0);
  debug->set_cost_of_state_v(cost_of_state_v_ * 100.0);
  debug->set_cost_of_state_phi(cost_of_state_phi_ * 100.0);
  debug->set_state_cost_precept(state_cost_precept);

  ADEBUG << "cost_of_state_x_ = " << cost_of_state_x_ * 100.0 << " %%"
         << ", cost_of_state_y_ = " << cost_of_state_y_ * 100.0 << " %%"
         << ", cost_of_state_v_ = " << cost_of_state_v_ * 100.0 << " %%"
         << ", cost_of_state_phi_ = " << cost_of_state_phi_ * 100.0 << " %%"
         << ", state_cost_precept = " << state_cost_precept << " %%.";

  cost_of_control_acc_ /= total_cost;
  cost_of_control_steer_ /= total_cost;
  double control_cost_precept =
      (cost_of_control_acc_ + cost_of_control_steer_) * 100.0;
  debug->set_control_cost_precept(control_cost_precept);

  cost_of_control_rate_acc_ /= total_cost;
  cost_of_control_rate_phi_ /= total_cost;
  double control_rate_cost_precept =
      (cost_of_control_rate_acc_ + cost_of_control_rate_phi_) * 100.0;
  ADEBUG << "control_cost_precept = " << control_cost_precept << " %%"
         << ", control_rate_cost_precept = " << control_rate_cost_precept
         << " %%.";
  debug->set_control_rate_cost_precept(control_rate_cost_precept);

  pre_predicted_state_ = std::move(predicted_state);
  pre_control_cmd_ = std::move(control_cmd);

  ADEBUG << "after cost time = " << pnc::Time::NowInMilliSeconds() - end_time
         << " ms. ";
  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void MpcOptimizer::CalculateHeadingBiasByKappa() {
  if (resample_trajectory_.empty()) {
    heading_bias_ = 0.0;
    return;
  }
  double total_kappa = 0;
  for (auto& point : resample_trajectory_) {
    total_kappa += point.path_point().kappa();
    // ADEBUG << "kappa = " << point.path_point().kappa();
  }
  double average_kappa = total_kappa / resample_trajectory_.size();
  ADEBUG << "resample_trajectory_, total_kappa = " << total_kappa
         << ", average_kappa = " << average_kappa;
  const double lower_kappa = 0.005;
  const double upper_kappa = 0.05;
  const double max_heading_bias = 0.1;
  if (pnc::TruckStateProvider::speed() < 22.0 / 3.6 &&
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

void MpcOptimizer::UpdateStateMatrix(MpcDebug* const debug) {
  matrix_state_(0) = 0.0;
  matrix_state_(1) = 0.0;
  matrix_state_(2) = pnc::TruckStateProvider::speed();
  matrix_state_(3) = 0.0 + heading_bias_;
  ADEBUG << "real_speed: " << matrix_state_(2);

  std::vector<double> temp;
  temp.emplace_back(matrix_state_(0));
  temp.emplace_back(matrix_state_(1));
  temp.emplace_back(matrix_state_(2));
  temp.emplace_back(matrix_state_(3));

  debug->mutable_matrix_state()->CopyFrom({temp.begin(), temp.end()});
}

void MpcOptimizer::UpdateMatrixStateBound(
    const std::vector<pnc::TrajectoryPoint>& resample_trajectory) {
  // set reference value-----------------
  Eigen::VectorXd reference_state = Eigen::VectorXd::Zero(state_size_);

  reference_state_vec_.resize(prediction_horizon_ + 1, reference_state);

  // state lower and upper bound
  Eigen::VectorXd lower_state_bound = Eigen::VectorXd::Zero(state_size_);
  Eigen::VectorXd upper_state_bound = Eigen::VectorXd::Zero(state_size_);
  // lower_state_bound_vec_.resize(prediction_horizon_ + 1, lower_state_bound);
  // upper_state_bound_vec_.resize(prediction_horizon_ + 1, upper_state_bound);

  // update matrix, A B C. based on reference point
  int index = 0;
  // matrix_a_vec_.clear();
  // matrix_b_vec_.clear();
  // matrix_c_vec_.clear();
  reference_acceleration_sum_ = 0;
  for (int i = 0; i < prediction_horizon_ + 1; ++i) {
    const double v = std::max(2.0, resample_trajectory[i].v());
    const double phi = resample_trajectory[i].path_point().theta();
    const double kappa = resample_trajectory[i].path_point().kappa();

    reference_acceleration_sum_ += resample_trajectory[i].a();

    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    double delta = std::atan(wheel_base_ * kappa);

    if (std::fabs(delta) >= max_steer_degree_) {
      delta = max_steer_degree_ * static_cast<double>(sign(delta));
    }

    matrix_ad_(0, 2) = mpc_ts_ * std::cos(phi);
    matrix_ad_(0, 3) = -mpc_ts_ * v * std::sin(phi);
    matrix_ad_(1, 2) = mpc_ts_ * std::sin(phi);
    matrix_ad_(1, 3) = mpc_ts_ * v * std::cos(phi);
    matrix_ad_(3, 2) = mpc_ts_ * std::tan(delta) / wheel_base_;

    matrix_bd_(3, 1) =
        mpc_ts_ * v / (wheel_base_ * std::cos(delta) * std::cos(delta));

    matrix_cd_(0, 0) = mpc_ts_ * v * std::sin(phi) * phi;
    matrix_cd_(1, 0) = -mpc_ts_ * v * std::cos(phi) * phi;
    matrix_cd_(3, 0) = -mpc_ts_ * v * delta /
                       (wheel_base_ * std::cos(delta) * std::cos(delta));

    matrix_a_vec_[i] = matrix_ad_;
    matrix_b_vec_[i] = matrix_bd_;
    matrix_c_vec_[i] = matrix_cd_;

    // reference state
    reference_state(0) = resample_trajectory[i].path_point().x();
    reference_state(1) = resample_trajectory[i].path_point().y();
    reference_state(2) = v;
    reference_state(3) = phi;
    reference_state_vec_[i] = reference_state;
  }
}

void MpcOptimizer::UpdateQRMatrix(MpcDebug* const debug) {
  if (config_.enable_gain_scheduler()) {
    matrix_q_updated_(1, 1) =
        matrix_q_(1, 1) * lat_err_interpolation_table_->Interpolate(
                              pnc::TruckStateProvider::speed());
    matrix_qf_updated_(1, 1) =
        matrix_qf_(1, 1) * lat_err_interpolation_table_->Interpolate(
                               pnc::TruckStateProvider::speed());
    matrix_q_updated_(0, 0) =
        matrix_q_(0, 0) * lon_err_interpolation_table_->Interpolate(
                              pnc::TruckStateProvider::speed());
    matrix_qf_updated_(0, 0) =
        matrix_qf_(0, 0) * lon_err_interpolation_table_->Interpolate(
                               pnc::TruckStateProvider::speed());
    matrix_q_updated_(2, 2) =
        matrix_q_(2, 2) * v_err_interpolation_table_->Interpolate(
                              pnc::TruckStateProvider::speed());
    matrix_qf_updated_(2, 2) =
        matrix_qf_(2, 2) * v_err_interpolation_table_->Interpolate(
                               pnc::TruckStateProvider::speed());
    matrix_q_updated_(3, 3) =
        matrix_q_(3, 3) * heading_interpolation_table_->Interpolate(
                              pnc::TruckStateProvider::speed());
    matrix_qf_updated_(3, 3) =
        matrix_qf_(3, 3) * heading_interpolation_table_->Interpolate(
                               pnc::TruckStateProvider::speed());

    matrix_r_updated_(1, 1) =
        matrix_r_(1, 1) * steer_interpolation_table_->Interpolate(
                              pnc::TruckStateProvider::speed());
    matrix_rd_updated_(1, 1) =
        matrix_rd_(1, 1) * steer_rate_interpolation_table_->Interpolate(
                               pnc::TruckStateProvider::speed());
    const double reference_acceleration_average =
        reference_acceleration_sum_ / (prediction_horizon_ + 1);
    ADEBUG << "reference_acceleration_average: "
           << reference_acceleration_average;

    if (std::fabs(reference_acceleration_average) > 2.0) {
      matrix_r_updated_(0, 0) =
          matrix_r_(0, 0) / std::fabs(reference_acceleration_average);
      matrix_rd_updated_(0, 0) =
          matrix_rd_(0, 0) / std::fabs(reference_acceleration_average);
      ADEBUG << "matrix_r_updated_(0, 0): " << matrix_r_updated_(0, 0);
      ADEBUG << "matrix_rd_updated_(0, 0): " << matrix_rd_updated_(0, 0);
    }

    if (config_.enable_endpoint_lat_compensation())
      if (path_remain_ < config_.enable_endpoint_lat_path_threshold() &&
          pnc::TruckStateProvider::speed() <
              config_.endpoint_lat_speed_threshold()) {
        matrix_q_updated_(1, 1) = matrix_q_(1, 1) * 12.5;
        matrix_qf_updated_(1, 1) = matrix_qf_(1, 1) * 12.5;
        ADEBUG << "endpoint lat compensation.";
        if (pnc::TruckStateProvider::speed() < 1.5) {
          matrix_r_updated_(1, 1) = matrix_r_(1, 1) * 0.5;
          matrix_rd_updated_(1, 1) = matrix_rd_(1, 1) * 0.5;
        }
      }

    mpc_solver_.SetQRUpdated(matrix_q_updated_, matrix_qf_updated_,
                             matrix_r_updated_, matrix_rd_updated_);
  }

  // std::vector<double> temp;
  // temp.emplace_back(matrix_q_updated_(0, 0));
  // temp.emplace_back(matrix_q_updated_(1, 1));
  // temp.emplace_back(matrix_q_updated_(2, 2));
  // temp.emplace_back(matrix_q_updated_(3, 3));
  // debug->mutable_matrix_q_updated()->CopyFrom({temp.begin(), temp.end()});

  // std::vector<double> temp1;
  // temp1.emplace_back(matrix_r_updated_(0, 0));
  // temp1.emplace_back(matrix_r_updated_(1, 1));
  // debug->mutable_matrix_r_updated()->CopyFrom({temp1.begin(), temp1.end()});
}

void MpcOptimizer::UpdateControlBound() {
  // control lower and upper bound, need change by model
  lower_control_bound_ = Eigen::VectorXd::Zero(control_size_);
  lower_control_bound_ << -1 * truck_param_.tractor_config().max_deceleration(),
      -1.0 * max_steer_degree_;
  upper_control_bound_ = Eigen::VectorXd::Zero(control_size_);
  upper_control_bound_ << truck_param_.tractor_config().max_acceleration(),
      max_steer_degree_;

  // ADEBUG << "lower_control_bound_: " << lower_control_bound_;
  // ADEBUG << "upper_control_bound_: " << upper_control_bound_;

  // control rate bound
  lower_control_rate_bound_ = Eigen::VectorXd::Zero(control_size_);
  lower_control_rate_bound_ << -1.0 * config_.vehicle_jerk_limit(),
      -1.0 * truck_param_.tractor_config().max_steer_angle_rate() /
          steer_ratio_ / 180.0 * M_PI;
  upper_control_rate_bound_ = Eigen::VectorXd::Zero(control_size_);
  upper_control_rate_bound_ << config_.vehicle_jerk_limit(),
      truck_param_.tractor_config().max_steer_angle_rate() / steer_ratio_ /
          180.0 * M_PI;
  // ADEBUG << "lower_control_rate_bound_: "
  //        << lower_control_rate_bound_;
  // ADEBUG << "upper_control_rate_bound_ : "
  //        << upper_control_rate_bound_;
}

void MpcOptimizer::CalculatePredictedTrajectory(
    const std::vector<double>* const predicted_state, MpcDebug* const debug) {
  double relative_time_debug = matched_point_.relative_time();
  double previous_speed = 0.0;
  // double mpc_x_error_average = 0.0;
  // double mpc_y_error_average = 0.0;
  // double mpc_v_error_average = 0.0;
  // double mpc_phi_error_average = 0.0;

  for (int i = 0; i <= prediction_horizon_; i++) {
    predicted_trajectory_[i].mutable_path_point()->set_x(
        predicted_state->at(i * 4 + 0));
    predicted_trajectory_[i].mutable_path_point()->set_y(
        predicted_state->at(i * 4 + 1));
    predicted_trajectory_[i].mutable_path_point()->set_theta(
        predicted_state->at(i * 4 + 3));
    predicted_trajectory_[i].set_v(predicted_state->at(i * 4 + 2));
    predicted_trajectory_[i].set_relative_time(relative_time_debug);

    if (i == 0) {
      predicted_trajectory_[i].set_a(0);  // ?
    } else {
      predicted_trajectory_[i].set_a(
          (predicted_trajectory_[i].v() - previous_speed) / mpc_ts_);
    }
    previous_speed = predicted_trajectory_[i].v();

    // under some conditions, log predicted points
    if (enable_log_points_) {
      ADEBUG << "i: " << i << ",predicted_state:"
             << predicted_trajectory_[i].ShortDebugString();
    }

    relative_time_debug += mpc_ts_;

    // compare reference and predicted
    // mpc_x_error_average += std::fabs(reference_state_vec_[i](0) -
    //                                  predicted_trajectory_[i].path_point().x());
    // mpc_y_error_average += std::fabs(reference_state_vec_[i](1) -
    //                                  predicted_trajectory_[i].path_point().y());
    // mpc_v_error_average +=
    //     std::fabs(reference_state_vec_[i](2) - predicted_trajectory_[i].v());
    // mpc_phi_error_average +=
    //     std::fabs(reference_state_vec_[i](3) -
    //               predicted_trajectory_[i].path_point().theta());

    // calculate state cost
    if (i != predicted_state->size() - 1) {
      cost_of_state_x_ += matrix_q_updated_(0, 0) *
                          (reference_state_vec_[i](0) -
                           predicted_trajectory_[i].path_point().x()) *
                          (reference_state_vec_[i](0) -
                           predicted_trajectory_[i].path_point().x());
      cost_of_state_y_ += matrix_q_updated_(1, 1) *
                          (reference_state_vec_[i](1) -
                           predicted_trajectory_[i].path_point().y()) *
                          (reference_state_vec_[i](1) -
                           predicted_trajectory_[i].path_point().y());
      cost_of_state_v_ +=
          matrix_q_updated_(2, 2) *
          (reference_state_vec_[i](2) - predicted_trajectory_[i].v()) *
          (reference_state_vec_[i](2) - predicted_trajectory_[i].v());
      cost_of_state_phi_ += matrix_q_updated_(3, 3) *
                            (reference_state_vec_[i](3) -
                             predicted_trajectory_[i].path_point().theta()) *
                            (reference_state_vec_[i](3) -
                             predicted_trajectory_[i].path_point().theta());
    } else {
      cost_of_state_x_ += matrix_qf_updated_(0, 0) *
                          (reference_state_vec_[i](0) -
                           predicted_trajectory_[i].path_point().x()) *
                          (reference_state_vec_[i](0) -
                           predicted_trajectory_[i].path_point().x());
      cost_of_state_y_ += matrix_qf_updated_(1, 1) *
                          (reference_state_vec_[i](1) -
                           predicted_trajectory_[i].path_point().y()) *
                          (reference_state_vec_[i](1) -
                           predicted_trajectory_[i].path_point().y());
      cost_of_state_v_ +=
          matrix_qf_updated_(2, 2) *
          (reference_state_vec_[i](2) - predicted_trajectory_[i].v()) *
          (reference_state_vec_[i](2) - predicted_trajectory_[i].v());
      cost_of_state_phi_ += matrix_qf_updated_(3, 3) *
                            (reference_state_vec_[i](3) -
                             predicted_trajectory_[i].path_point().theta()) *
                            (reference_state_vec_[i](3) -
                             predicted_trajectory_[i].path_point().theta());
    }
  }

  // mpc_x_error_average /= (prediction_horizon_ + 1);
  // mpc_y_error_average /= (prediction_horizon_ + 1);
  // mpc_v_error_average /= (prediction_horizon_ + 1);
  // mpc_phi_error_average /= (prediction_horizon_ + 1);

  // ADEBUG << "mpc_x_error_average: " << mpc_x_error_average;
  // ADEBUG << "mpc_y_error_average: " << mpc_y_error_average;
  // ADEBUG << "mpc_v_error_average: " << mpc_v_error_average;
  // ADEBUG << "mpc_phi_error_average: " <<
  // mpc_phi_error_average;

  // debug->set_mpc_x_error_average(mpc_x_error_average);
  // debug->set_mpc_y_error_average(mpc_y_error_average);
  // debug->set_mpc_v_error_average(mpc_v_error_average);
  // debug->set_mpc_phi_error_average(mpc_phi_error_average);

  debug->mutable_predicted_trajectory()->CopyFrom(
      {predicted_trajectory_.begin(), predicted_trajectory_.end()});
}

bool MpcOptimizer::LoadPreviewTimeGainScheduler() {
  const auto& preview_time_gain_scheduler =
      config_.preview_time_gain_scheduler();

  pnc::Interpolation1DLinear::DataType xy1;
  for (const auto& scheduler : preview_time_gain_scheduler.scheduler()) {
    xy1.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  preview_time_table_.reset(new pnc::Interpolation1DLinear);
  if (!preview_time_table_->Init(xy1)) {
    AERROR << "preview_time_table Fail to load gain "
              "scheduler.";
    return false;
  }

  return true;
}

void MpcOptimizer::Reset() {}

}  // namespace control
}  // namespace deepway
