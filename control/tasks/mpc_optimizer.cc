/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/mpc_optimizer.h"

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "control/common/control_gflags.h"

namespace deepway {
namespace control {

MpcOptimizer::MpcOptimizer(const pnc::TaskConfig& config,
                           const std::shared_ptr<DependencyInjector>& injector)
    : Task(config, injector) {
  injector_ = injector;
  name_ = "MPC_OPTIMIZER";
}

MpcOptimizer::~MpcOptimizer() {}

bool MpcOptimizer::Init(const pnc::TaskConfig& config) {
  control_config_ = config.mpc_optimizer_config();
  AINFO << "[MpcOptimizer] task config: " << control_config_.ShortDebugString();

  loadTruckParameter();

  // load task config
  ts_ = control_config_.ts();
  prediction_sampling_time_ = control_config_.prediction_sampling_time();
  prediction_horizon_ = control_config_.prediction_horizon();
  control_horizon_ = control_config_.control_horizon();
  constraint_delta_x_ = control_config_.constraint_delta_x();
  constraint_delta_y_ = control_config_.constraint_delta_y();
  constraint_delta_speed_ = control_config_.constraint_delta_speed();
  constraint_delta_phi_ = control_config_.constraint_delta_phi();  // rad
  vehicle_jerk_limit_ = control_config_.vehicle_jerk_limit();
  AINFO << "[MpcOptimizer] load mpc param";

  SetMpcParameters();

  AINFO << "[MpcOptimizer] init vehicle model matrix, need change by different "
           "model";
  matrix_ad_ = Eigen::MatrixXd::Identity(basic_state_size_, basic_state_size_);
  matrix_bd_ = Eigen::MatrixXd::Zero(basic_state_size_, control_state_size_);
  matrix_bd_(2, 0) = prediction_sampling_time_;
  matrix_cd_ = Eigen::MatrixXd::Zero(basic_state_size_, 1);
  // init value
  matrix_state_ = Eigen::MatrixXd::Zero(basic_state_size_, 1);

  AINFO << "[MpcOptimizer] optimal object related matrix Qf Q R Rd";
  if (!LoadInitalQRState()) {
    return false;
  }

  AINFO << "[MpcOptimizer] LoadMpcGainScheduler()";
  if (!LoadMpcGainScheduler()) {
    return false;
  }

  return true;
}

void MpcOptimizer::loadTruckParameter() {
  AINFO << "[MpcOptimizer] load vehicle config";
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  wheel_base_ = truck_param_.tractor_config().wheel_base();
  AINFO << "[MpcOptimizer] wheel_base: " << wheel_base_;  // 5.5

  steer_ratio_ = truck_param_.tractor_config().steer_ratio();
  steer_single_direction_max_degree_ =
      truck_param_.tractor_config().max_steer_angle() / 180.0 *
      M_PI;  // 850 to rads
  max_steer_degree_ = steer_single_direction_max_degree_ / steer_ratio_;
  AINFO << "[MpcOptimizer] max_steer_degree: " << max_steer_degree_;  // 5.5

  min_vehicle_speed_ = truck_param_.min_vehicle_speed() / 3.6;
  max_vehicle_speed_ = truck_param_.max_vehicle_speed() / 3.6;
  max_acceleration_ =
      truck_param_.tractor_config().max_acceleration();  // 5m/s^2 value
  max_deceleration_ = truck_param_.tractor_config()
                          .max_deceleration();  // 5m/s^2 value is negative
  max_steer_rate_ = truck_param_.tractor_config().max_steer_angle_rate() /
                    steer_ratio_ / 180.0 * M_PI;
  AINFO << "[MpcOptimizer] max_steer_rate: " << max_steer_rate_;  // 5.5
}

void MpcOptimizer::SetMpcParameters() {
  mpc_solver_data_.prediction_horizon = prediction_horizon_;
  mpc_solver_data_.control_horizon = control_horizon_;
  mpc_solver_data_.prediction_sampling_time = prediction_sampling_time_;
  mpc_solver_data_.eps_abs = control_config_.eps_abs();
  mpc_solver_data_.eps_rel = control_config_.eps_rel();
  mpc_solver_data_.max_iteration = control_config_.max_iteration();
  mpc_solver_data_.time_limit = control_config_.time_limit();
  mpc_solver_data_.polish = control_config_.polish();
  mpc_solver_data_.enable_osqp_print_log =
      control_config_.enable_osqp_print_log();
}

bool MpcOptimizer::LoadInitalQRState() {
  matrix_r_ =
      Eigen::MatrixXd::Identity(control_state_size_, control_state_size_);
  matrix_rd_ = matrix_r_;
  matrix_q_ = Eigen::MatrixXd::Zero(basic_state_size_, basic_state_size_);
  matrix_q_final_point_ = matrix_q_;

  int r_param_size = control_config_.matrix_r_size();
  int rd_param_size = control_config_.matrix_rd_size();
  AINFO << "[MpcOptimizer] r_param_size(): " << r_param_size;
  AINFO << "[MpcOptimizer] rd_param_size(): " << rd_param_size;

  if (r_param_size != control_state_size_ ||
      rd_param_size != control_state_size_) {
    AERROR << "[MpcOptimizer] matrix R size not equal to control state size !";
    return false;
  }

  for (int i = 0; i < r_param_size; ++i) {
    matrix_r_(i, i) = control_config_.matrix_r(i);
    matrix_rd_(i, i) = control_config_.matrix_rd(i);
  }
  int q_param_size = control_config_.matrix_q_size();
  int q_f_param_size = control_config_.matrix_q_f_size();

  if (q_param_size != basic_state_size_ || q_param_size != basic_state_size_) {
    AERROR << "[MpcOptimizer] matrix Q size not equal to basic state size !";
    return false;
  }

  for (int i = 0; i < q_param_size; ++i) {
    matrix_q_(i, i) = control_config_.matrix_q(i);
    matrix_q_final_point_(i, i) = control_config_.matrix_q_f(i);
  }

  matrix_r_updated_ = matrix_r_;
  matrix_q_updated_ = matrix_q_;

  return true;
}

bool MpcOptimizer::LoadMpcGainScheduler() {
  const auto& heading_scheduler = control_config_.heading_gain_scheduler();
  const auto& steering_scheduler =
      control_config_.steer_weight_gain_scheduler();
  pnc::Interpolation1D::DataType xy1, xy2;
  for (const auto& scheduler : heading_scheduler.scheduler()) {
    xy1.push_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  for (const auto& scheduler : steering_scheduler.scheduler()) {
    xy2.push_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  heading_interpolation_table_.reset(new pnc::Interpolation1D);
  if (!heading_interpolation_table_->Init(xy1)) {
    AERROR << "[MpcOptimizer] heading_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }

  steer_interpolation_table_.reset(new pnc::Interpolation1D);
  if (!steer_interpolation_table_->Init(xy2)) {
    AERROR << "[MpcOptimizer] steer_interpolation_table Fail to load gain "
              "scheduler.";
    return false;
  }
  return true;
}

bool MpcOptimizer::Execute(const LocalView& local_view,
                           ControlCommand* const cmd) {
  Task::Execute(local_view, cmd);
  AINFO << "[MpcOptimizer] before ComputeControlCommand";
  auto status = ComputeControlCommand(local_view, cmd);
  AINFO << "[MpcOptimizer] after ComputeControlCommand! ";
  return status;
}

bool MpcOptimizer::ComputeControlCommand(const LocalView& local_view,
                                         ControlCommand* const cmd) {
  auto planning_published_trajectory = local_view.trajectory.get();
  trajectory_analyzer_ =
      std::move(TrajectoryAnalyzer(planning_published_trajectory));
  auto process_info =
      cmd->mutable_control_process_info()->mutable_mpc_process_info();
  process_info->Clear();

  AINFO << "[MpcOptimizer] calculate nearest point on reference "
           "trajectory(used ad initial "
           "state)";

  // // for wheel torque optimizer debug----------------------------------------
  // return true;
  // // for wheel torque optimizer debug----------------------------------------
  if (trajectory_analyzer_.trajectory_points().empty()) {
    AERROR << "[MpcOptimizer] planning is empty!";
    return false;
  }

  // find matched point by nearest position
  const auto matched_point = trajectory_analyzer_.QueryMatchedTrajectoryPoint(
      pnc::TruckStateProvider::tractor_x(),
      pnc::TruckStateProvider::tractor_y());
  process_info->mutable_matched_point()->CopyFrom(matched_point);

  AINFO << "[MpcOptimizer] matched_point: " << matched_point.ShortDebugString();

  double s_matched = 0.0;
  double s_dot_matched = 0.0;
  double d_matched = 0.0;
  double d_dot_matched = 0.0;
  trajectory_analyzer_.ToTrajectoryFrame(
      pnc::TruckStateProvider::tractor_x(),
      pnc::TruckStateProvider::tractor_x(),
      pnc::TruckStateProvider::tractor_heading(),
      pnc::TruckStateProvider::speed(), matched_point.path_point(), &s_matched,
      &s_dot_matched, &d_matched, &d_dot_matched);

  injector_->set_s_matched(s_matched);
  injector_->set_speed_reference(s_dot_matched);

  // set mpc initial time
  double mpc_init_start_time_ = matched_point.relative_time();
  // check trajectory length
  const double mpc_init_end_time =
      mpc_init_start_time_ + prediction_horizon_ * prediction_sampling_time_;

  // trajectory_points is nullptr
  if (mpc_init_end_time >
      trajectory_analyzer_.trajectory_points().back().relative_time()) {
    AERROR << "[MpcOptimizer] MPC Path is too short for prediction";
    return false;
  }

  AINFO << "[MpcOptimizer] update State matrix";
  UpdateStateMatrix(process_info);

  AINFO << "[MpcOptimizer] resample trajectory with mpc sampling time";
  std::vector<double> mpc_time_v;
  for (int i = 0; i <= prediction_horizon_; ++i) {
    mpc_time_v.push_back(mpc_init_start_time_ + i * prediction_sampling_time_);
  }

  std::vector<pnc::TrajectoryPoint> mpc_resample_trajectory;
  if (!trajectory_analyzer_.ResampleTrajectory(mpc_time_v,
                                               mpc_resample_trajectory)) {
    AINFO << "[MpcOptimizer] ResampleTrajectory failed. ";
    return false;
  }
  process_info->mutable_mpc_resample_trajectory()->CopyFrom(
      {mpc_resample_trajectory.begin(), mpc_resample_trajectory.end()});

  UpdateMatrixandStateBound(mpc_resample_trajectory);

  // update Q R
  UpdateQRMatrix(process_info);

  AINFO << "[MpcOptimizer] set boundary parameters";
  UpdateControlBound();

  double steer_angle_raw = 0.0;
  double steer_angle_rate_raw = 0.0;
  double acc_raw = 0.0;
  double jerk_raw = 0.0;

  // raw predicted state vec
  std::vector<std::vector<double>> predicted_state(
      prediction_horizon_, std::vector<double>(basic_state_size_, 0));
  // raw control command vec
  std::vector<std::vector<double>> control_cmd(
      control_horizon_, std::vector<double>(control_state_size_, 0));

  auto start_time = pnc::Time::NowInMilliSeconds();

  MpcSolver solver(
      matrix_a_vec_, matrix_b_vec_, matrix_c_vec_, matrix_q_updated_,
      matrix_q_final_point_, matrix_r_updated_, matrix_rd_, matrix_state_,
      lower_control_bound_, upper_control_bound_, lower_control_rate_bound_,
      upper_control_rate_bound_, lower_state_bound_vec_, upper_state_bound_vec_,
      reference_state_vec_, mpc_solver_data_);

  if (!solver.Solve(&predicted_state, &control_cmd)) {
    AERROR << "[MpcOptimizer] MPC solver failed !";
    return false;
  } else {
    AINFO << "[MpcOptimizer]  MPC solver success !";
  }
  auto end_time = pnc::Time::NowInMilliSeconds();
  process_info->set_mpc_calculated_cost_time(end_time - start_time);
  AINFO << "[MpcOptimizer] MPC calculating time = " << end_time - start_time
        << " ms. ";

  acc_raw = control_cmd[0][0];
  steer_angle_raw = control_cmd[0][1];
  jerk_raw =
      (control_cmd[1][0] - control_cmd[0][0]) / prediction_sampling_time_;
  steer_angle_rate_raw =
      (control_cmd[1][1] - control_cmd[0][1]) / prediction_sampling_time_;

  // mpc calculation result
  cmd->set_raw_acceleration(acc_raw);
  cmd->set_raw_steering(steer_angle_raw);
  cmd->set_jerk_raw(jerk_raw);
  cmd->set_steer_angle_rate_raw(steer_angle_rate_raw);
  AINFO << "[mpc optimizer] raw acceleration : " << acc_raw;
  AINFO << "[mpc optimizer] raw steering : " << steer_angle_raw;

  // calculate predicted trajectory
  CalculatePredictedTrajectory(&predicted_state, process_info);

  return true;
}

void MpcOptimizer::UpdateStateMatrix(MpcProcessInfo* const process_info) {
  matrix_state_(0, 0) = pnc::TruckStateProvider::tractor_x();
  matrix_state_(1, 0) = pnc::TruckStateProvider::tractor_y();
  matrix_state_(2, 0) = pnc::TruckStateProvider::speed();
  matrix_state_(3, 0) = pnc::TruckStateProvider::tractor_heading();

  // AINFO << "[MpcOptimizer] matrix_state:" << matrix_state_;
  process_info->add_matrix_state(matrix_state_(0, 0));
  process_info->add_matrix_state(matrix_state_(1, 0));
  process_info->add_matrix_state(matrix_state_(2, 0));
  process_info->add_matrix_state(matrix_state_(3, 0));
}

void MpcOptimizer::UpdateMatrixandStateBound(
    const std::vector<pnc::TrajectoryPoint>& mpc_resample_trajectory) {
  // set reference value-----------------
  Eigen::MatrixXd reference_state = Eigen::MatrixXd::Zero(basic_state_size_, 1);

  reference_state_vec_.resize(prediction_horizon_ + 1, reference_state);

  // AINFO << "[MpcOptimizer] reference_state_vec size :"
  //       << reference_state_vec_.size();

  // state lower and upper bound
  Eigen::MatrixXd lower_state_bound =
      Eigen::MatrixXd::Zero(basic_state_size_, 1);
  Eigen::MatrixXd upper_state_bound =
      Eigen::MatrixXd::Zero(basic_state_size_, 1);
  lower_state_bound_vec_.resize(prediction_horizon_ + 1, lower_state_bound);
  upper_state_bound_vec_.resize(prediction_horizon_ + 1, upper_state_bound);

  // update matrix, A B C. based on reference point
  int index = 0;
  for (int i = 0; i < prediction_horizon_ + 1; ++i) {
    const double v = mpc_resample_trajectory[i].v();
    const double phi = mpc_resample_trajectory[i].path_point().theta();
    const double kappa = mpc_resample_trajectory[i].path_point().kappa();

    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    double delta = atan(wheel_base_ * kappa);

    if (std::fabs(delta) >= max_steer_degree_) {
      delta = max_steer_degree_ * (double)sign(delta);
    }

    matrix_ad_(0, 2) = prediction_sampling_time_ * cos(phi);
    matrix_ad_(0, 3) = -prediction_sampling_time_ * v * sin(phi);
    matrix_ad_(1, 2) = prediction_sampling_time_ * sin(phi);
    matrix_ad_(1, 3) = -prediction_sampling_time_ * v * cos(phi);
    matrix_ad_(3, 2) = prediction_sampling_time_ * tan(delta) / wheel_base_;

    matrix_bd_(3, 1) =
        prediction_sampling_time_ * v / (wheel_base_ * cos(delta) * cos(delta));

    matrix_cd_(0, 0) = prediction_sampling_time_ * v * sin(phi) * phi;
    matrix_cd_(1, 0) = -prediction_sampling_time_ * v * cos(phi) * phi;
    matrix_cd_(3, 0) = -prediction_sampling_time_ * v * delta /
                       (wheel_base_ * cos(delta) * cos(delta));
    // AINFO << "[MpcOptimizer] index: " << ++index;
    // AINFO << "[MpcOptimizer] matrix_ad_: ";
    // AINFO << matrix_ad_;
    // AINFO << "[MpcOptimizer] matrix_bd_: ";
    // AINFO << matrix_bd_;
    // AINFO << "[MpcOptimizer] matrix_cd_: ";
    // AINFO << matrix_cd_;

    matrix_a_vec_.push_back(matrix_ad_);
    matrix_b_vec_.push_back(matrix_bd_);
    matrix_c_vec_.push_back(matrix_cd_);

    // reference state
    reference_state(0, 0) = mpc_resample_trajectory[i].path_point().x();
    reference_state(1, 0) = mpc_resample_trajectory[i].path_point().y();
    reference_state(2, 0) = v;
    reference_state(3, 0) = phi;
    AINFO << "[MpcOptimizer] reference_state: ";
    AINFO << reference_state;
    reference_state_vec_[i] = reference_state;

    // state bound
    lower_state_bound << reference_state(0, 0) - constraint_delta_x_,
        reference_state(1, 0) - constraint_delta_y_,
        std::fmax(v - constraint_delta_speed_, min_vehicle_speed_),
        std::fmax(phi - constraint_delta_phi_, -2 * M_PI);
    upper_state_bound << reference_state(0, 0) + constraint_delta_x_,
        reference_state(1, 0) + constraint_delta_y_,
        std::fmin(v + constraint_delta_speed_, max_vehicle_speed_),
        std::fmin(phi + constraint_delta_phi_, 2 * M_PI);
    AINFO << "[MpcOptimizer] lower_state_bound: ";
    AINFO << lower_state_bound;
    AINFO << "[MpcOptimizer] upper_state_bound: ";
    AINFO << upper_state_bound;

    lower_state_bound_vec_[i] = lower_state_bound;
    upper_state_bound_vec_[i] = upper_state_bound;
  }

  // AINFO << "[MpcOptimizer] reference_state vec size : "
  //       << reference_state_vec_.size();
  // for (size_t i = 0; i < reference_state_vec_.size(); i++) {
  //   AINFO << "index: " << i;
  //   AINFO << reference_state_vec_[i];
  // }

  // AINFO << "[MpcOptimizer] lower_state_bound_vec_ vec size : "
  //       << lower_state_bound_vec_.size();
  // AINFO << "[MpcOptimizer] upper_state_bound_vec_ vec size : "
  //       << upper_state_bound_vec_.size();
  // AINFO << "[MpcOptimizer] matrix_a_vec_ vec size : " <<
  // matrix_a_vec_.size(); AINFO << "[MpcOptimizer] matrix_b_vec_ vec size : "
  // << matrix_b_vec_.size(); AINFO << "[MpcOptimizer] matrix_c_vec_ vec size :
  // " << matrix_c_vec_.size();
}

void MpcOptimizer::UpdateQRMatrix(MpcProcessInfo* const process_info) {
  if (FLAGS_enable_gain_scheduler) {
    matrix_q_updated_(4, 4) =
        matrix_q_(4, 4) * heading_interpolation_table_->Interpolate_x(
                              pnc::TruckStateProvider::speed());
    matrix_r_updated_(1, 1) =
        matrix_r_(1, 1) * steer_interpolation_table_->Interpolate_x(
                              pnc::TruckStateProvider::speed());
  } else {
    matrix_r_updated_ = matrix_r_;
    matrix_q_updated_ = matrix_q_;
  }

  process_info->add_matrix_q_updated(matrix_q_updated_(0, 0));
  process_info->add_matrix_q_updated(matrix_q_updated_(1, 1));
  process_info->add_matrix_q_updated(matrix_q_updated_(2, 2));
  process_info->add_matrix_q_updated(matrix_q_updated_(3, 3));

  process_info->add_matrix_r_updated(matrix_r_updated_(0, 0));
  process_info->add_matrix_r_updated(matrix_r_updated_(1, 1));
}

void MpcOptimizer::UpdateControlBound() {
  // control lower and upper bound, need change by model
  lower_control_bound_ = Eigen::MatrixXd::Zero(control_state_size_, 1);
  lower_control_bound_ << -1 * max_deceleration_, -1.0 * max_steer_degree_;
  upper_control_bound_ = Eigen::MatrixXd::Zero(control_state_size_, 1);
  upper_control_bound_ << max_acceleration_, max_steer_degree_;
  // AINFO << "[MpcOptimizer] lower_control_bound_: " << lower_control_bound_;
  // AINFO << "[MpcOptimizer] upper_control_bound_: " << upper_control_bound_;

  // control rate bound
  lower_control_rate_bound_ = Eigen::MatrixXd::Zero(control_state_size_, 1);
  lower_control_rate_bound_ << -1.0 * vehicle_jerk_limit_,
      -1.0 * max_steer_rate_;
  upper_control_rate_bound_ = Eigen::MatrixXd::Zero(control_state_size_, 1);
  upper_control_rate_bound_ << vehicle_jerk_limit_, max_steer_rate_;
  // AINFO << "[MpcOptimizer] lower_control_rate_bound_: " <<
  // lower_control_rate_bound_; AINFO << "[MpcOptimizer]
  // upper_control_rate_bound_: " << upper_control_rate_bound_;
}

void MpcOptimizer::CalculatePredictedTrajectory(
    const std::vector<std::vector<double>>* const predicted_state,
    MpcProcessInfo* const process_info) {
  std::vector<pnc::TrajectoryPoint> mpc_predicted_trajectory;
  double relative_time_debug = 0.0;  // double confirm
  double previous_speed = 0.0;
  for (size_t i = 0; i < predicted_state->size(); i++) {
    pnc::TrajectoryPoint tmp;
    tmp.mutable_path_point()->set_x(predicted_state->at(i)[0]);
    tmp.mutable_path_point()->set_y(predicted_state->at(i)[1]);
    tmp.mutable_path_point()->set_theta(predicted_state->at(i)[3]);
    tmp.set_v(predicted_state->at(i)[2]);
    tmp.set_relative_time(relative_time_debug);
    if (i == 0) {
      tmp.set_a(0);
      previous_speed = 0;
    } else {
      tmp.set_a((predicted_state->at(i)[2] - previous_speed) /
                prediction_sampling_time_);
      previous_speed = predicted_state->at(i)[2];
    }
    mpc_predicted_trajectory.push_back(tmp);
    relative_time_debug += prediction_sampling_time_;
  }

  process_info->mutable_mpc_predicted_trajectory()->CopyFrom(
      {mpc_predicted_trajectory.begin(), mpc_predicted_trajectory.end()});
}

void MpcOptimizer::Reset() {}

}  // namespace control
}  // namespace deepway