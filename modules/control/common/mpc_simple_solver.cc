/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "common/mpc_simple_solver.h"

namespace deepway {
namespace control {

void MpcSimpleSolver::Init(const MpcSolverConfig &config,
                           const Eigen::MatrixXd &matrix_q,
                           const Eigen::MatrixXd &matrix_q_f,
                           const Eigen::MatrixXd &matrix_r,
                           const Eigen::MatrixXd &matrix_rd,
                           const double delta_lat, const double delta_heading,
                           const double delta_lon, const double delta_speed,
                           const double delta_steer) {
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
  delta_state_ << delta_lat, delta_heading, delta_lon, delta_speed;

  state_num_ = state_dim_ * (prediction_horizon_ + 1);
  control_num_ = control_dim_ * control_horizon_;
  total_param_num_ = state_num_ + control_num_;
  constraint_num_ = 2 * total_param_num_ - control_dim_;

  matrix_first_u_lower_ = Eigen::VectorXd::Zero(control_dim_);
  matrix_first_u_upper_ = Eigen::VectorXd::Zero(control_dim_);
  matrix_u_lower_ = Eigen::VectorXd::Zero(control_dim_);
  matrix_u_upper_ = Eigen::VectorXd::Zero(control_dim_);

  if (delta_steer > 0.0) {
    //--------------
  }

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

void MpcSimpleSolver::Update(const std::vector<Eigen::MatrixXd> &matrix_a,
                             const std::vector<Eigen::MatrixXd> &matrix_b,
                             const std::vector<Eigen::VectorXd> &matrix_w,
                             const Eigen::VectorXd &matrix_initial_x,
                             const std::vector<Eigen::VectorXd> &matrix_x_ref,
                             const std::vector<Eigen::VectorXd> &matrix_u_ref) {
  const double start_time = pnc::Time::NowInMilliSeconds();

  // for (size_t i = 0; i < matrix_a.size(); i++) {
  //   ADEBUG << "i:" << i << ", matrix_a_vec :" << matrix_a[i];
  //   ADEBUG << "i:" << i << ", matrix_b_vec :" << matrix_b[i];
  //   ADEBUG << "i:" << i << ", matrix_w_vec :" << matrix_w[i];
  // }

  matrix_x_ref_ = std::move(matrix_x_ref);
  matrix_u_ref_ = std::move(matrix_u_ref);

  // ADEBUG << "matrix_initial_x: " << matrix_initial_x;

  // size_t i = matrix_x_ref_.size() - 5 < 0 ? 0 : matrix_x_ref_.size() - 6;
  // // for (i; i < matrix_x_ref_.size(); i++) {
  // for (i = 0; i < matrix_x_ref_.size(); i++) {
  //   ADEBUG << "i: " << i << ", reference_state_vec_: " << matrix_x_ref_[i];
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
    CalculateConstraintVectors(matrix_initial_x, matrix_w, &lower_bounds,
                               &upper_bounds);
    work_data_->l = CopyData(lower_bounds);
    work_data_->u = CopyData(upper_bounds);
  } else {
    AERROR << "work data is nullptr !";
  }

  ADEBUG << "FormulateMpcProblem time = "
         << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";
}

void MpcSimpleSolver::CalculateMatrixAc(
    const std::vector<Eigen::MatrixXd> &matrix_a,
    const std::vector<Eigen::MatrixXd> &matrix_b, std::vector<c_float> *A_data,
    std::vector<c_int> *A_indices, std::vector<c_int> *A_indptr) {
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
      if (j == 1) {
        Ac_columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 1, matrix_a[i, i](j - 1, j));
      }
      if (j == 3) {
        Ac_columns[i * state_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ - 1, matrix_a[i, i](j - 1, j));
      }
    }

    // matrix B
    if (i < control_horizon_) {
      for (size_t j = 0; j < control_dim_; j++) {
        // matrix B Top
        if (j == 0) {
          Ac_columns[i * control_dim_ + j + state_num_].emplace_back(
              i * state_dim_ + j + state_dim_ + 1, matrix_b[i, i](j + 1, j));
        }

        Ac_columns[i * control_dim_ + j + state_num_].emplace_back(
            i * state_dim_ + j + state_dim_ + 2, matrix_b[i, i](j + 2, j));
        ++value_index;
      }
    } else {
      // matrix B Bottom

      for (size_t j = 0; j < control_dim_; j++) {
        if (j == 0) {
          Ac_columns[total_param_num_ - control_dim_ + j].emplace_back(
              i * state_dim_ + j + state_dim_ + 1, matrix_b[i, i](j + 1, j));
        }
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

void MpcSimpleSolver::CalculateConstraintVectors(
    const Eigen::VectorXd &matrix_initial_x,
    const std::vector<Eigen::VectorXd> &matrix_w,
    std::vector<c_float> *lower_bounds, std::vector<c_float> *upper_bounds) {
  // 1. Calculate the lower and the upper inequality vectors
  Eigen::VectorXd lowerInequality = Eigen::MatrixXd::Zero(
      total_param_num_ + control_dim_ * (control_horizon_ - 1), 1);
  Eigen::VectorXd upperInequality = lowerInequality;

  // state constraints
  for (size_t i = 0; i < prediction_horizon_ + 1; i++) {
    Eigen::VectorXd delta = matrix_x_ref_[i] - delta_state_;
    if (delta(3) < 0.01) {
      // ADEBUG << "delta(3) before: " << delta(3);
      delta(3) = 0.0;
      // ADEBUG << "delta(3) after: " << delta(3);
    }
    lowerInequality.block(state_dim_ * i, 0, state_dim_, 1) = delta;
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
    // lowerInequality.block(control_dim_ * i + state_num_, 0, control_dim_,
    // 1) = matrix_first_u_lower_;
    // upperInequality.block(control_dim_ * i + state_num_, 0, control_dim_,
    // 1) = matrix_first_u_upper_;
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
    lowerEquality.block(state_dim_ * i, 0, state_dim_, 1) = -1 * matrix_w[i];
  }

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

}  // namespace control
}  // namespace deepway