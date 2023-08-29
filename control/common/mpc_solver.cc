/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "control/common/mpc_solver.h"

#include "common/time/time.h"

namespace deepway {
namespace control {

static constexpr double kEpsilon = 1e-6;

MpcSolver::MpcSolver(const std::vector<Eigen::MatrixXd>& matrix_a,
                     const std::vector<Eigen::MatrixXd>& matrix_b,
                     const std::vector<Eigen::MatrixXd>& matrix_c,
                     const Eigen::MatrixXd& matrix_q,
                     const Eigen::MatrixXd& matrix_q_f,
                     const Eigen::MatrixXd& matrix_r,
                     const Eigen::MatrixXd& matrix_rd,
                     const Eigen::VectorXd& matrix_initial_x,
                     const Eigen::VectorXd& matrix_u_lower,
                     const Eigen::VectorXd& matrix_u_upper,
                     const Eigen::VectorXd& matrix_dot_u_lower,
                     const Eigen::VectorXd& matrix_dot_u_upper,
                     const std::vector<Eigen::VectorXd>& matrix_x_lower,
                     const std::vector<Eigen::VectorXd>& matrix_x_upper,
                     const std::vector<Eigen::VectorXd>& matrix_x_ref,
                     const MpcSolverConfig& config)
    : matrix_a_(std::move(matrix_a)),
      matrix_b_(std::move(matrix_b)),
      matrix_c_(std::move(matrix_c)),
      matrix_q_(std::move(matrix_q)),
      matrix_q_f_(std::move(matrix_q_f)),
      matrix_r_(std::move(matrix_r)),
      matrix_r_d_(std::move(matrix_rd)),
      matrix_initial_x_(std::move(matrix_initial_x)),
      matrix_u_lower_(std::move(matrix_u_lower)),
      matrix_u_upper_(std::move(matrix_u_upper)),
      matrix_dot_u_lower_(std::move(matrix_dot_u_lower)),
      matrix_dot_u_upper_(std::move(matrix_dot_u_upper)),
      matrix_x_lower_(std::move(matrix_x_lower)),
      matrix_x_upper_(std::move(matrix_x_upper)),
      matrix_x_ref_(std::move(matrix_x_ref)),
      config_(std::move(config)) {
  prediction_horizon_ = config_.prediction_horizon();
  control_horizon_ = config_.control_horizon();
  state_dim_ = matrix_b[0].rows();
  control_dim_ = matrix_b[0].cols();

  // ADEBUG << "[MpcSolver] matrix_initial_x: " << matrix_initial_x_;
  // for (auto point : matrix_x_ref_) {
  //   ADEBUG << "reference_state_vec_: " << point;
  // }
  // ADEBUG << "[MpcSolver] matrix_q_: " << matrix_q_;
  // ADEBUG << "[MpcSolver] matrix_q_f_: " << matrix_q_f_;
  // ADEBUG << "[MpcSolver] matrix_r_: " << matrix_r_;
  // ADEBUG << "[MpcSolver] matrix_r_d_: " << matrix_r_d_;

  state_num_ = state_dim_ * (prediction_horizon_ + 1);
  control_num_ = control_dim_ * control_horizon_;
  total_param_num_ = state_num_ + control_num_;
  // ADEBUG << "[MpcSolver] total_param_num: " << total_param_num_;

  constraint_num_ = 2 * total_param_num_ - control_dim_;
  // ADEBUG << "[MpcSolver] constraint_num: " << constraint_num_;
}

void MpcSolver::CalculateKernel(std::vector<c_float>* P_data,
                                std::vector<c_int>* P_indices,
                                std::vector<c_int>* P_indptr) {
  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(total_param_num_);
  size_t value_index = 0;

  // ADEBUG << "[MpcSolver] state:";
  for (size_t i = 0; i <= prediction_horizon_; i++) {
    for (size_t j = 0; j < state_dim_; j++) {
      if (i == prediction_horizon_) {
        columns[i * state_dim_ + j].emplace_back(i * state_dim_ + j,
                                                 matrix_q_f_(j, j));
      } else {
        columns[i * state_dim_ + j].emplace_back(i * state_dim_ + j,
                                                 matrix_q_(j, j));
      }
      value_index++;
    }
  }

  // ADEBUG << "[MpcSolver] control:";
  for (size_t i = 0; i < control_horizon_; i++) {
    for (size_t j = 0; j < control_dim_; j++) {
      if (i == 0) {
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + state_num_,
            matrix_r_(j, j) + matrix_r_d_(j, j));
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
      } else if (i == control_horizon_ - 1) {
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ - control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + state_num_,
            matrix_r_(j, j) + matrix_r_d_(j, j));
      } else {
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ - control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + state_num_,
            matrix_r_(j, j) + 2 * matrix_r_d_(j, j));
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
      }
      value_index++;
    }
  }
  CHECK_EQ(value_index, total_param_num_);

  int ind_p = 0;
  for (size_t i = 0; i < total_param_num_; ++i) {
    P_indptr->emplace_back(ind_p);
    for (const auto& row_data_pair : columns[i]) {
      P_data->emplace_back(row_data_pair.second);    // val
      P_indices->emplace_back(row_data_pair.first);  // row
      ++ind_p;
    }
  }
  P_indptr->emplace_back(ind_p);
}

// matrix f'*x, reference is none zero
void MpcSolver::CalculateGradient() {
  gradient_ = Eigen::VectorXd::Zero(total_param_num_, 1);

  for (size_t i = 0; i < prediction_horizon_ + 1; i++) {
    if (i == prediction_horizon_) {
      gradient_.block(i * state_dim_, 0, state_dim_, 1) =
          -1.0 * matrix_q_f_ * matrix_x_ref_[i];
    } else {
      gradient_.block(i * state_dim_, 0, state_dim_, 1) =
          -1.0 * matrix_q_ * matrix_x_ref_[i];
    }
  }
}

void MpcSolver::CalculateMatrixAc(std::vector<c_float>* A_data,
                                  std::vector<c_int>* A_indices,
                                  std::vector<c_int>* A_indptr) {
  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(total_param_num_);

  size_t value_index = 0;
  Eigen::MatrixXd state_identity_mat =
      Eigen::MatrixXd::Identity(state_dim_, state_dim_);
  Eigen::MatrixXd control_identity_mat =
      Eigen::MatrixXd::Identity(control_dim_, control_dim_);

  // Left Top part
  for (size_t i = 0; i < prediction_horizon_ + 1; ++i) {
    for (size_t j = 0; j < state_dim_; ++j) {
      columns[i * state_dim_ + j].emplace_back(i * state_dim_ + j,
                                               -1 * state_identity_mat(j, j));
      ++value_index;
    }
  }

  // Top Matrix A and B
  for (size_t i = 0; i < prediction_horizon_; ++i) {
    // matrix A
    for (size_t j = 0; j < state_dim_; ++j) {
      columns[i * state_dim_ + j].emplace_back(i * state_dim_ + j + state_dim_,
                                               matrix_a_[i, i](j, j));
      if (j == 2) {
        columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 2, matrix_a_[i, i](j - 2, j));
        columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 1, matrix_a_[i, i](j - 1, j));
        columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ + 1, matrix_a_[i, i](j + 1, j));
      }
      if (j == 3) {
        columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 3, matrix_a_[i, i](j - 3, j));
        columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 2, matrix_a_[i, i](j - 2, j));
      }
    }

    // matrix B
    if (i < control_horizon_) {
      for (size_t j = 0; j < control_dim_; j++) {
        // matrix B Top
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * state_dim_ + j + state_dim_ + 2, matrix_b_[i, i](j + 2, j));
        ++value_index;
      }

    } else {
      // matrix B Bottom
      for (size_t j = 0; j < control_dim_; j++) {
        columns[total_param_num_ - control_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ + 2, matrix_b_[i, i](j + 2, j));
      }
    }
  }

  // State constraints
  for (size_t i = 0; i < prediction_horizon_ + 1; ++i) {
    for (size_t j = 0; j < state_dim_; ++j) {
      columns[i * state_dim_ + j].emplace_back(state_num_ + i * state_dim_ + j,
                                               state_identity_mat(j, j));
    }
  }
  // Control constraints
  for (size_t i = 0; i < control_horizon_; ++i) {
    for (size_t j = 0; j < control_dim_; ++j) {
      columns[i * control_dim_ + j + state_num_].emplace_back(
          i * control_dim_ + j + 2 * state_num_, control_identity_mat(j, j));
    }
  }

  // Control Rate constraints
  const size_t equal_state_num = 2 * state_num_ + control_num_;

  for (size_t i = 0; i < control_horizon_ - 1; ++i) {
    for (size_t j = 0; j < control_dim_; ++j) {
      if (i >= 1) {
        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + equal_state_num - control_dim_,
            control_identity_mat(j, j));
      }
      columns[i * control_dim_ + j + state_num_].emplace_back(
          i * control_dim_ + j + equal_state_num,
          -1 * control_identity_mat(j, j));
      if (i == control_horizon_ - 2) {
        columns[i * control_dim_ + j + state_num_ + control_dim_].emplace_back(
            equal_state_num + i * control_dim_ + j, control_identity_mat(j, j));
      }
    }
  }

  CHECK_EQ(value_index, total_param_num_);

  int ind_p = 0;
  for (size_t i = 0; i < total_param_num_; ++i) {
    A_indptr->emplace_back(ind_p);
    for (const auto& row_data_pair : columns[i]) {
      A_data->emplace_back(row_data_pair.second);    // val
      A_indices->emplace_back(row_data_pair.first);  // row
      ++ind_p;
    }
  }
  A_indptr->emplace_back(ind_p);
}

void MpcSolver::CalculateConstraintVectors(std::vector<c_float>* lower_bounds,
                                           std::vector<c_float>* upper_bounds) {
  // 1. Calculate the lower and the upper inequality vectors
  Eigen::VectorXd lowerInequality = Eigen::MatrixXd::Zero(
      total_param_num_ + control_dim_ * (control_horizon_ - 1), 1);
  Eigen::VectorXd upperInequality = lowerInequality;

  // state constraints
  for (size_t i = 0; i < prediction_horizon_ + 1; i++) {
    lowerInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_lower_[i];
    upperInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_upper_[i];
  }

  // control u constraints
  for (size_t i = 0; i < control_horizon_; i++) {
    lowerInequality.block(control_dim_ * i + state_num_, 0, control_dim_, 1) =
        matrix_u_lower_;
    upperInequality.block(control_dim_ * i + state_num_, 0, control_dim_, 1) =
        matrix_u_upper_;
  }

  // control dot u constraints
  for (size_t i = 0; i < control_horizon_ - 1; i++) {
    lowerInequality.block(control_dim_ * i + total_param_num_, 0, control_dim_,
                          1) = matrix_dot_u_lower_ * config_.mpc_ts();
    upperInequality.block(control_dim_ * i + total_param_num_, 0, control_dim_,
                          1) = matrix_dot_u_upper_ * config_.mpc_ts();
  }

  // 2. Calculate the lower and the upper equality vectors
  Eigen::VectorXd lowerEquality = Eigen::MatrixXd::Zero(state_num_, 1);
  lowerEquality.block(0, 0, state_dim_, 1) = -1 * matrix_initial_x_;
  for (size_t i = 1; i < prediction_horizon_ + 1; i++) {
    lowerEquality.block(state_dim_ * i, 0, state_dim_, 1) = -1 * matrix_c_[i];
  }
  // Eigen::VectorXd upperEquality = lowerEquality;
  // 3. Merge inequality and equality vectors
  // *lower_bounds = Eigen::VectorXd(constraint_num_);
  // *lower_bounds << lowerEquality, lowerInequality;

  // *upper_bounds = Eigen::VectorXd(constraint_num_);
  // *upper_bounds << upperEquality, upperInequality;

  for (size_t i = 0; i < state_num_; i++) {
    lower_bounds->emplace_back(lowerEquality[i]);
    upper_bounds->emplace_back(lowerEquality[i]);
  }
  for (size_t i = 0;
       i < total_param_num_ + control_dim_ * (control_horizon_ - 1); i++) {
    lower_bounds->emplace_back(lowerInequality[i]);
    upper_bounds->emplace_back(upperInequality[i]);
  }
}

OSQPSettings* MpcSolver::MpcProblemSettings() {
  OSQPSettings* settings =
      reinterpret_cast<OSQPSettings*>(c_malloc(sizeof(OSQPSettings)));
  if (settings == nullptr) {
    return nullptr;
  } else {
    osqp_set_default_settings(settings);

    settings->polish = config_.polish();
    settings->scaled_termination = true;
    settings->verbose = config_.enable_print_log();
    settings->max_iter = config_.max_iteration();
    settings->eps_abs = config_.eps_abs();
    settings->warm_start = config_.enable_warm_start();
    settings->eps_rel = config_.eps_rel();
    settings->time_limit = config_.time_limit();

    return settings;
  }
}

OSQPData* MpcSolver::FormulateMpcProblem() {
  OSQPData* data = reinterpret_cast<OSQPData*>(c_malloc(sizeof(OSQPData)));

  if (data == nullptr) {
    return nullptr;
  } else {
    data->n = total_param_num_;
    data->m = constraint_num_;

    std::vector<c_float> P_data;
    std::vector<c_int> P_indices;
    std::vector<c_int> P_indptr;
    CalculateKernel(&P_data, &P_indices, &P_indptr);
    data->P =
        csc_matrix(total_param_num_, total_param_num_, P_data.size(),
                   CopyData(P_data), CopyData(P_indices), CopyData(P_indptr));

    CalculateGradient();
    data->q = gradient_.data();

    // calculate Ac
    std::vector<c_float> A_data;
    std::vector<c_int> A_indices;
    std::vector<c_int> A_indptr;
    const double start_time = pnc::Time::NowInMilliSeconds();

    CalculateMatrixAc(&A_data, &A_indices, &A_indptr);

    data->A =
        csc_matrix(constraint_num_, total_param_num_, A_data.size(),
                   CopyData(A_data), CopyData(A_indices), CopyData(A_indptr));

    // ADEBUG<< "[MpcSolver] CalculateEqualityConstraint time = "
    //       << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

    std::vector<c_float> lower_bounds;
    std::vector<c_float> upper_bounds;
    CalculateConstraintVectors(&lower_bounds, &upper_bounds);
    data->l = CopyData(lower_bounds);
    data->u = CopyData(upper_bounds);

    return data;
  }
}

bool MpcSolver::Solve(std::vector<std::vector<double>>* const predicted_state,
                      std::vector<std::vector<double>>* const control_cmd) {
  const double start_time = pnc::Time::NowInMilliSeconds();
  predicted_state->clear();
  control_cmd->clear();

  OSQPData* data = FormulateMpcProblem();
  // ADEBUG<< "[MpcSolver] FormulateMpcProblem time = "
  //       << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  OSQPSettings* settings = MpcProblemSettings();

  OSQPWorkspace* osqp_workspace = nullptr;
  // ADEBUG<< "[MpcSolver] MpcProblemSettings time = "
  //        << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  osqp_workspace = osqp_setup(data, settings);
  // ADEBUG<< "[MpcSolver] osqp_setup time = "
  //        << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  // warm start
  c_float* start_x = nullptr;
  if (config_.enable_warm_start()) {
    if (start_x_.size() == total_param_num_) {
      start_x = CopyData(start_x_);
      osqp_warm_start_x(osqp_workspace, start_x);
    }
  }

  osqp_solve(osqp_workspace);

  ADEBUG << "[MpcSolver] status:" << osqp_workspace->info->status;
  ADEBUG << "[MpcSolver] number of iterations taken:"
         << osqp_workspace->info->iter;
  ADEBUG << "[MpcSolver] total time (seconds): "
         << osqp_workspace->info->run_time;

  solve_status_ = osqp_workspace->info->status_val;
  iteration_number_ = osqp_workspace->info->iter;

  bool succeed =
      (solve_status_ == 1 || solve_status_ == 2 || solve_status_ == -2);
  if (solve_status_ == -2) {
    AERROR << "[MpcSolver] mpc optimization time out.";
  }

  if (!succeed) {
    AERROR << "[MpcSolver] failed optimization status:\t"
           << osqp_workspace->info->status;
    OsqpCleanUpData(osqp_workspace, data, settings, start_x);
    return false;
  } else if (osqp_workspace->solution == nullptr) {
    AERROR << "[MpcSolver] The solution from OSQP is nullptr";
    OsqpCleanUpData(osqp_workspace, data, settings, start_x);
    return false;
  }

  // take predicted vehicle state and control command
  std::vector<double> tmp;

  for (size_t i = 0; i < state_num_; i += state_dim_) {
    tmp.clear();
    tmp.emplace_back(osqp_workspace->solution->x[i]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 1]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 2]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 3]);

    predicted_state->emplace_back(tmp);
  }

  for (size_t i = 0; i < control_num_; i += control_dim_) {
    tmp.clear();
    tmp.emplace_back(osqp_workspace->solution->x[i + state_num_]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 1 + state_num_]);

    control_cmd->emplace_back(tmp);
  }

  // Cleanup
  OsqpCleanUpData(osqp_workspace, data, settings, start_x);

  return true;
}

void MpcSolver::SetWarmStart(const std::vector<std::vector<double>> start_x,
                             const std::vector<std::vector<double>> start_u) {
  start_x_.clear();
  for (const auto state : start_x) {
    for (const auto x : state) {
      start_x_.emplace_back(x);
    }
  }

  for (const auto state : start_u) {
    for (const auto x : state) {
      start_x_.emplace_back(x);
    }
  }
}

void MpcSolver::OsqpCleanUpData(OSQPWorkspace* osqp_workspace, OSQPData* data,
                                OSQPSettings* settings, c_float* start_x) {
  if (osqp_workspace != nullptr) {
    osqp_cleanup(osqp_workspace);
    osqp_workspace = nullptr;
  }

  if (data->P->i != nullptr) {
    delete[] data->P->i;
    data->P->i = nullptr;
  }
  if (data->P->p != nullptr) {
    delete[] data->P->p;
    data->P->p = nullptr;
  }
  if (data->P->x != nullptr) {
    delete[] data->P->x;
    data->P->x = nullptr;
  }

  if (data->A->i != nullptr) {
    delete[] data->A->i;
    data->A->i = nullptr;
  }
  if (data->A->p != nullptr) {
    delete[] data->A->p;
    data->A->p = nullptr;
  }
  if (data->A->x != nullptr) {
    delete[] data->A->x;
    data->A->x = nullptr;
  }

  if (start_x != nullptr) {
    delete[] start_x;
    start_x = nullptr;
  }

  if (data != nullptr) {
    c_free(data);
    data = nullptr;
  }

  if (settings != nullptr) {
    c_free(settings);
    settings = nullptr;
  }
}

}  // namespace control
}  // namespace deepway