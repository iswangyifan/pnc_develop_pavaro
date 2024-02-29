/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "control/common/mpc_solver.h"

#include "common/time/time.h"

namespace deepway {
namespace control {

static constexpr double kEpsilon = 1e-6;

MpcSolver::~MpcSolver() {
  if (settings_ != nullptr) {
    c_free(settings_);
    settings_ = nullptr;
  }
}

void MpcSolver::Init(const MpcSolverConfig &config,
                     const Eigen::MatrixXd &matrix_q,
                     const Eigen::MatrixXd &matrix_q_f,
                     const Eigen::MatrixXd &matrix_r,
                     const Eigen::MatrixXd &matrix_rd, const double delta_x,
                     const double delta_y, const double delta_v,
                     const double delta_phi) {
  config_ = std::move(config);
  prediction_horizon_ = config_.prediction_horizon();
  control_horizon_ = config_.control_horizon();
  matrix_q_ = matrix_q;
  matrix_q_f_ = matrix_q_f;
  matrix_r_ = matrix_r;
  matrix_r_d_ = matrix_rd;

  state_dim_ = matrix_q.rows();
  control_dim_ = matrix_r.rows();

  delta_state_ = Eigen::VectorXd::Zero(state_dim_);
  delta_state_ << delta_x, delta_y, delta_v, delta_phi;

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

  matrix_first_u_lower_ = Eigen::VectorXd::Zero(control_dim_);
  matrix_first_u_upper_ = Eigen::VectorXd::Zero(control_dim_);

  // settings
  settings_ = reinterpret_cast<OSQPSettings *>(c_malloc(sizeof(OSQPSettings)));
  if (settings_ != nullptr) {
    osqp_set_default_settings(settings_);

    settings_->polish = config_.polish();
    settings_->scaled_termination = true;
    settings_->verbose = config_.enable_print_log();
    settings_->max_iter = config_.max_iteration();
    settings_->eps_abs = config_.eps_abs();
    settings_->warm_start = config_.enable_warm_start();
    settings_->eps_rel = config_.eps_rel();
    settings_->time_limit = config_.time_limit();
  }
}

void MpcSolver::SetControlBound(const Eigen::VectorXd &matrix_u_lower,
                                const Eigen::VectorXd &matrix_u_upper,
                                const Eigen::VectorXd &matrix_dot_u_lower,
                                const Eigen::VectorXd &matrix_dot_u_upper) {
  matrix_u_lower_ = matrix_u_lower;
  matrix_u_upper_ = matrix_u_upper;
  matrix_dot_u_lower_ = matrix_dot_u_lower;
  matrix_dot_u_upper_ = matrix_dot_u_upper;
}

void MpcSolver::Update(const std::vector<Eigen::MatrixXd> &matrix_a,
                       const std::vector<Eigen::MatrixXd> &matrix_b,
                       const std::vector<Eigen::MatrixXd> &matrix_c,
                       const Eigen::VectorXd &matrix_initial_x,
                       const std::vector<Eigen::VectorXd> &matrix_x_ref) {
  const double start_time = pnc::Time::NowInMilliSeconds();
  // ADEBUG << "matrix_first_u_lower_: " << matrix_first_u_lower_;
  // ADEBUG << "matrix_first_u_upper_: " << matrix_first_u_upper_;

  matrix_x_ref_ = std::move(matrix_x_ref);

  // ADEBUG << "[MpcSolver] matrix_initial_x: " << matrix_initial_x;
  // for (auto point : matrix_x_ref_) {
  //   ADEBUG << "reference_state_vec_: " << point;
  // }

  // formulate problem
  work_data_ = reinterpret_cast<OSQPData *>(c_malloc(sizeof(OSQPData)));
  if (work_data_ != nullptr) {
    work_data_->n = total_param_num_;
    work_data_->m = constraint_num_;

    std::vector<c_float> P_data;
    std::vector<c_int> P_indices;
    std::vector<c_int> P_indptr;
    CalculateKernel(&P_data, &P_indices, &P_indptr);
    work_data_->P =
        csc_matrix(total_param_num_, total_param_num_, P_data.size(),
                   CopyData(P_data), CopyData(P_indices), CopyData(P_indptr));

    CalculateGradient();
    work_data_->q = gradient_.data();
    ADEBUG << "Kernel and Gradient time = "
           << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";
    // calculate Ac
    std::vector<c_float> A_data;
    std::vector<c_int> A_indices;
    std::vector<c_int> A_indptr;
    const double start_time11 = pnc::Time::NowInMilliSeconds();

    CalculateMatrixAc(matrix_a, matrix_b, &A_data, &A_indices, &A_indptr);
    work_data_->A =
        csc_matrix(constraint_num_, total_param_num_, A_data.size(),
                   CopyData(A_data), CopyData(A_indices), CopyData(A_indptr));

    ADEBUG << "CalculateMatrixAc time = "
           << pnc::Time::NowInMilliSeconds() - start_time11 << " ms. ";

    std::vector<c_float> lower_bounds;
    std::vector<c_float> upper_bounds;
    CalculateConstraintVectors(matrix_initial_x, matrix_c, &lower_bounds,
                               &upper_bounds);
    work_data_->l = CopyData(lower_bounds);
    work_data_->u = CopyData(upper_bounds);
  }

  ADEBUG << "FormulateMpcProblem time = "
         << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";
}

void MpcSolver::CalculateKernel(std::vector<c_float> *P_data,
                                std::vector<c_int> *P_indices,
                                std::vector<c_int> *P_indptr) {
  std::vector<std::vector<std::pair<c_int, c_float>>> Kernel_columns;
  Kernel_columns.resize(total_param_num_);
  size_t value_index = 0;

  // ADEBUG << "[MpcSolver] state:";
  for (size_t i = 0; i <= prediction_horizon_; i++) {
    for (size_t j = 0; j < state_dim_; j++) {
      if (i == prediction_horizon_) {
        Kernel_columns[i * state_dim_ + j].emplace_back(i * state_dim_ + j,
                                                        matrix_q_f_(j, j));
      } else {
        Kernel_columns[i * state_dim_ + j].emplace_back(i * state_dim_ + j,
                                                        matrix_q_(j, j));
      }
      value_index++;
    }
  }

  // ADEBUG << "[MpcSolver] control:";
  for (size_t i = 0; i < control_horizon_; i++) {
    for (size_t j = 0; j < control_dim_; j++) {
      if (i == 0) {
        Kernel_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + state_num_,
            matrix_r_(j, j) + matrix_r_d_(j, j));
        Kernel_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
      } else if (i == control_horizon_ - 1) {
        Kernel_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ - control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
        Kernel_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + state_num_,
            matrix_r_(j, j) + matrix_r_d_(j, j));
      } else {
        Kernel_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ - control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
        Kernel_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + state_num_,
            matrix_r_(j, j) + 2 * matrix_r_d_(j, j));
        Kernel_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + control_dim_ + j + state_num_,
            -1 * matrix_r_d_(j, j));
      }
      value_index++;
    }
  }
  // CHECK_EQ(value_index, total_param_num_);

  int ind_p = 0;
  for (size_t i = 0; i < total_param_num_; ++i) {
    P_indptr->emplace_back(ind_p);
    for (const auto &row_data_pair : Kernel_columns[i]) {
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

void MpcSolver::CalculateMatrixAc(const std::vector<Eigen::MatrixXd> &matrix_a,
                                  const std::vector<Eigen::MatrixXd> &matrix_b,
                                  std::vector<c_float> *A_data,
                                  std::vector<c_int> *A_indices,
                                  std::vector<c_int> *A_indptr) {
  std::vector<std::vector<std::pair<c_int, c_float>>> Ac_columns;
  Ac_columns.resize(total_param_num_);

  size_t value_index = 0;
  Eigen::MatrixXd state_identity_mat =
      Eigen::MatrixXd::Identity(state_dim_, state_dim_);
  Eigen::MatrixXd control_identity_mat =
      Eigen::MatrixXd::Identity(control_dim_, control_dim_);

  // Left Top part
  for (size_t i = 0; i < prediction_horizon_ + 1; ++i) {
    for (size_t j = 0; j < state_dim_; ++j) {
      Ac_columns[i * state_dim_ + j].emplace_back(
          i * state_dim_ + j, -1 * state_identity_mat(j, j));
      ++value_index;
    }
  }

  // Top Matrix A and B
  for (size_t i = 0; i < prediction_horizon_; ++i) {
    // matrix A
    for (size_t j = 0; j < state_dim_; ++j) {
      Ac_columns[i * state_dim_ + j].emplace_back(
          i * state_dim_ + j + state_dim_, matrix_a[i, i](j, j));
      if (j == 2) {
        Ac_columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 2, matrix_a[i, i](j - 2, j));
        Ac_columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 1, matrix_a[i, i](j - 1, j));
        Ac_columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ + 1, matrix_a[i, i](j + 1, j));
      }
      if (j == 3) {
        Ac_columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 3, matrix_a[i, i](j - 3, j));
        Ac_columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 2, matrix_a[i, i](j - 2, j));
      }
    }

    // matrix B
    if (i < control_horizon_) {
      for (size_t j = 0; j < control_dim_; j++) {
        // matrix B Top
        Ac_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * state_dim_ + j + state_dim_ + 2, matrix_b[i, i](j + 2, j));
        ++value_index;
      }
    } else {
      // matrix B Bottom
      for (size_t j = 0; j < control_dim_; j++) {
        Ac_columns[total_param_num_ - control_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ + 2, matrix_b[i, i](j + 2, j));
      }
    }
  }

  // State constraints
  for (size_t i = 0; i < prediction_horizon_ + 1; ++i) {
    for (size_t j = 0; j < state_dim_; ++j) {
      Ac_columns[i * state_dim_ + j].emplace_back(
          state_num_ + i * state_dim_ + j, state_identity_mat(j, j));
    }
  }
  // Control constraints
  for (size_t i = 0; i < control_horizon_; ++i) {
    for (size_t j = 0; j < control_dim_; ++j) {
      Ac_columns[i * control_dim_ + j + state_num_].emplace_back(
          i * control_dim_ + j + 2 * state_num_, control_identity_mat(j, j));
    }
  }

  // Control Rate constraints
  const size_t equal_state_num = 2 * state_num_ + control_num_;

  for (size_t i = 0; i < control_horizon_ - 1; ++i) {
    for (size_t j = 0; j < control_dim_; ++j) {
      if (i >= 1) {
        Ac_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * control_dim_ + j + equal_state_num - control_dim_,
            control_identity_mat(j, j));
      }
      Ac_columns[i * control_dim_ + j + state_num_].emplace_back(
          i * control_dim_ + j + equal_state_num,
          -1 * control_identity_mat(j, j));
      if (i == control_horizon_ - 2) {
        Ac_columns[i * control_dim_ + j + state_num_ + control_dim_]
            .emplace_back(equal_state_num + i * control_dim_ + j,
                          control_identity_mat(j, j));
      }
    }
  }

  // CHECK_EQ(value_index, total_param_num_);

  int ind_p = 0;
  for (size_t i = 0; i < total_param_num_; ++i) {
    A_indptr->emplace_back(ind_p);
    for (const auto &row_data_pair : Ac_columns[i]) {
      A_data->emplace_back(row_data_pair.second);    // val
      A_indices->emplace_back(row_data_pair.first);  // row
      ++ind_p;
    }
  }
  A_indptr->emplace_back(ind_p);
}

void MpcSolver::CalculateConstraintVectors(
    const Eigen::VectorXd &matrix_initial_x,
    const std::vector<Eigen::MatrixXd> &matrix_c,
    std::vector<c_float> *lower_bounds, std::vector<c_float> *upper_bounds) {
  // 1. Calculate the lower and the upper inequality vectors
  Eigen::VectorXd lowerInequality = Eigen::MatrixXd::Zero(
      total_param_num_ + control_dim_ * (control_horizon_ - 1), 1);
  Eigen::VectorXd upperInequality = lowerInequality;

  // state constraints
  for (size_t i = 0; i < prediction_horizon_ + 1; i++) {
    lowerInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_ref_[i] - delta_state_;
    upperInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_ref_[i] + delta_state_;
  }

  // control u constraints
  for (size_t i = 0; i < control_horizon_; i++) {
    lowerInequality.block(control_dim_ * i + state_num_, 0, control_dim_, 1) =
        matrix_u_lower_;
    upperInequality.block(control_dim_ * i + state_num_, 0, control_dim_, 1) =
        matrix_u_upper_;
    // add first control value limit
    // if (i == 0) {
    //   lowerInequality.block(control_dim_ * i + state_num_, 0, control_dim_,
    //   1) =
    //       matrix_first_u_lower_;
    //   upperInequality.block(control_dim_ * i + state_num_, 0, control_dim_,
    //   1) =
    //       matrix_first_u_upper_;
    // }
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
  lowerEquality.block(0, 0, state_dim_, 1) = -1 * matrix_initial_x;
  for (size_t i = 1; i < prediction_horizon_ + 1; i++) {
    lowerEquality.block(state_dim_ * i, 0, state_dim_, 1) = -1 * matrix_c[i];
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

bool MpcSolver::Solve(std::vector<double> *const predicted_state,
                      std::vector<double> *const control_cmd) {
  const double start_time = pnc::Time::NowInMilliSeconds();

  OSQPWorkspace *osqp_workspace = nullptr;
  osqp_workspace = osqp_setup(work_data_, settings_);
  ADEBUG << "osqp_setup time = " << pnc::Time::NowInMilliSeconds() - start_time
         << " ms. ";

  // warm start
  c_float *start_x = nullptr;
  if (config_.enable_warm_start()) {
    if (start_x_.size() == total_param_num_) {
      start_x = CopyData(start_x_);
      osqp_warm_start_x(osqp_workspace, start_x);
    }
  }

  osqp_solve(osqp_workspace);

  ADEBUG << "status:" << osqp_workspace->info->status
         << ", number of iterations taken:" << osqp_workspace->info->iter
         << ", total time (seconds): " << osqp_workspace->info->run_time;

  solve_status_ = osqp_workspace->info->status_val;
  iteration_number_ = osqp_workspace->info->iter;

  bool succeed =
      (solve_status_ == 1 || solve_status_ == 2 || solve_status_ == -2);
  if (solve_status_ == -2) {
    AERROR << "mpc optimization time out.";
  }

  if (!succeed) {
    AERROR << "failed optimization status:\t" << osqp_workspace->info->status;
    predicted_state->resize(state_num_);
    control_cmd->resize(control_num_);
    matrix_first_u_lower_ = matrix_u_lower_;
    matrix_first_u_upper_ = matrix_u_upper_;
    OsqpCleanUpData(osqp_workspace, work_data_, start_x);
    return false;
  } else if (osqp_workspace->solution == nullptr) {
    AERROR << "The solution from OSQP is nullptr";
    predicted_state->resize(state_num_);
    control_cmd->resize(control_num_);
    matrix_first_u_lower_ = matrix_u_lower_;
    matrix_first_u_upper_ = matrix_u_upper_;
    OsqpCleanUpData(osqp_workspace, work_data_, start_x);
    return false;
  }

  // take predicted vehicle state and control command
  for (size_t i = 0; i < state_num_; ++i) {
    predicted_state->emplace_back(osqp_workspace->solution->x[i]);
  }
  // may cause solver failed ?
  matrix_first_u_lower_ = Eigen::VectorXd::Zero(control_dim_);
  matrix_first_u_upper_ = Eigen::VectorXd::Zero(control_dim_);
  matrix_first_u_lower_ << osqp_workspace->solution->x[state_num_] -
                               4.0 * 0.02 * 0.5,
      osqp_workspace->solution->x[state_num_ + 1] - 0.14 * 0.02;
  matrix_first_u_upper_ << osqp_workspace->solution->x[state_num_] +
                               2.0 * 0.02 * 0.5,
      osqp_workspace->solution->x[state_num_ + 1] + 0.14 * 0.02;

  for (size_t i = 0; i < control_num_; ++i) {
    control_cmd->emplace_back(osqp_workspace->solution->x[i + state_num_]);
  }

  // Cleanup
  OsqpCleanUpData(osqp_workspace, work_data_, start_x);

  return true;
}

void MpcSolver::SetWarmStart(const std::vector<double> &start_x,
                             const std::vector<double> &start_u) {
  start_x_ = start_x;
  start_x_.insert(start_x_.end(), start_u.begin(), start_u.end());
}

void MpcSolver::SetQRUpdated(const Eigen::MatrixXd &matrix_q_updated,
                             const Eigen::MatrixXd &matrix_q_f_updated,
                             const Eigen::MatrixXd &matrix_r_updated,
                             const Eigen::MatrixXd &matrix_r_d_updated) {
  matrix_q_ = matrix_q_updated;
  matrix_q_f_ = matrix_q_f_updated;
  matrix_r_ = matrix_r_updated;
  matrix_r_d_ = matrix_r_d_updated;

  // ADEBUG << "matrix_q_: " << matrix_q_;
  // ADEBUG << "[MpcSolver] matrix_q_f_: " << matrix_q_f_;
  // ADEBUG << "matrix_r_: " << matrix_r_;
  // ADEBUG << "matrix_q_f_: " << matrix_q_f_;
  // ADEBUG << "matrix_r_d_: " << matrix_r_d_;
}

void MpcSolver::ResetFirstControlBound() {
  matrix_first_u_lower_ = matrix_u_lower_;
  matrix_first_u_upper_ = matrix_u_upper_;
}

void MpcSolver::OsqpCleanUpData(OSQPWorkspace *osqp_workspace, OSQPData *data,
                                c_float *start_x) {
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

  if (data->l != nullptr) {
    delete[] data->l;
    data->l = nullptr;
  }
  if (data->u != nullptr) {
    delete[] data->u;
    data->u = nullptr;
  }

  if (start_x != nullptr) {
    delete[] start_x;
    start_x = nullptr;
  }

  if (data != nullptr) {
    c_free(data);
    data = nullptr;
  }
}

}  // namespace control
}  // namespace deepway