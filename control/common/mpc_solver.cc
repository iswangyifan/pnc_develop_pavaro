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
  // AINFO << "[MpcSolver] state_dim: " << state_dim_;
  // AINFO << "[MpcSolver] control_dim: " << control_dim_;

  state_num_ = state_dim_ * (prediction_horizon_ + 1);
  control_num_ = control_dim_ * control_horizon_;
  total_param_num_ = state_num_ + control_num_;
  // AINFO << "[MpcSolver] num parameters: " << total_param_num_;

  constraint_num_ = 2 * total_param_num_ - control_dim_;

  // AINFO << "[MpcSolver] matrix A vector size: " << matrix_a_.size();
  // AINFO << "[MpcSolver] matrix B vector size: " << matrix_b_.size();
  // AINFO << "[MpcSolver] matrix A row: " << matrix_a_[0].rows();
  // AINFO << "[MpcSolver] matrix A col: " << matrix_a_[0].cols();
  // AINFO << "[MpcSolver] matrix B row: " << matrix_b_[0].rows();
  // AINFO << "[MpcSolver] matrix B col: " << matrix_b_[0].cols();

  // AINFO << "[MpcSolver] MpcSolver::MpcSolver() finished! ";
}
// object function, matrix x'*H*x
void MpcSolver::CalculateKernel(std::vector<c_float>* P_data,
                                std::vector<c_int>* P_indices,
                                std::vector<c_int>* P_indptr) {
  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(total_param_num_);
  size_t value_index = 0;

  // AINFO << "[MpcSolver] state:";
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

  // AINFO << "[MpcSolver] control:";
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
  // CHECK_EQ(value_index, total_param_num_);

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
  // AINFO << "[MpcSolver] populate the gradient vector";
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
  // AINFO << "[MpcSolver] Gradient_mat";
  // AINFO << gradient_;
}

// Calculate Matrix Ac
void MpcSolver::CalculateEqualityConstraint(std::vector<c_float>* A_data,
                                            std::vector<c_int>* A_indices,
                                            std::vector<c_int>* A_indptr) {
  Eigen::MatrixXd matrix_constraint =
      Eigen::MatrixXd::Zero(constraint_num_, total_param_num_);
  // AINFO << "[MpcSolver] matrix_constraint rows: " << matrix_constraint.rows();
  // AINFO << "[MpcSolver] matrix_constraint cols: " << matrix_constraint.cols();

  Eigen::MatrixXd identity_mat =
      Eigen::MatrixXd::Identity(state_num_, state_num_);
  // AINFO << "[MpcSolver] identity_mat" << identity_mat;

  // Left top, -I matrix
  matrix_constraint.block(0, 0, state_num_, state_num_) = -1 * identity_mat;
  // AINFO << "[MpcSolver] matrix_constraint: ";

  // top matrix a and b
  for (size_t i = 0; i < prediction_horizon_; i++) {
    matrix_constraint.block((i + 1) * state_dim_, i * state_dim_, state_dim_,
                            state_dim_) = matrix_a_[i + 1];
    if (i < control_horizon_) {
      matrix_constraint.block((i + 1) * state_dim_,
                              i * control_dim_ + state_num_, state_dim_,
                              control_dim_) = matrix_b_[i + 1];
    } else {
      matrix_constraint.block((i + 1) * state_dim_,
                              total_param_num_ - control_dim_, state_dim_,
                              control_dim_) = matrix_b_[i + 1];
    }
  }
  // AINFO << "[MpcSolver] matrix_constraint with AB: ";
  // AINFO << matrix_constraint;

  // Middle part
  Eigen::MatrixXd all_identity_mat =
      Eigen::MatrixXd::Identity(total_param_num_, total_param_num_);

  matrix_constraint.block(state_num_, 0, total_param_num_, total_param_num_) =
      all_identity_mat;
  // AINFO << "[MpcSolver] matrix_constraint with I: ";
  // AINFO << matrix_constraint;

  // Bottom, control rate part
  // AINFO << "[MpcSolver] add for control rate constraints: ";
  Eigen::MatrixXd control_identity_mat =
      Eigen::MatrixXd::Identity(control_dim_, control_dim_);
  const size_t state_above = 2 * state_num_ + control_num_;

  for (size_t i = 0; i < control_horizon_ - 1; ++i) {
    matrix_constraint.block(state_above + i * control_dim_,
                            state_num_ + i * control_dim_, control_dim_,
                            control_dim_) = -1 * control_identity_mat;

    matrix_constraint.block(state_above + i * control_dim_,
                            state_num_ + i * control_dim_ + control_dim_,
                            control_dim_, control_dim_) = control_identity_mat;
  }
  // AINFO << "[MpcSolver] matrix_constraint with control Rate: ";
  // AINFO << matrix_constraint;

  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(total_param_num_);
  int value_index = 0;
  // state and terminal state
  for (size_t i = 0; i < total_param_num_; ++i) {  // col
    for (size_t j = 0; j < constraint_num_; ++j)   // row
      if (std::fabs(matrix_constraint(j, i)) > kEpsilon) {
        // (row, val)
        columns[i].emplace_back(j, matrix_constraint(j, i));
        ++value_index;
      }
  }
  // AINFO << "[MpcSolver] value_index:" << value_index;
  int ind_A = 0;
  for (size_t i = 0; i < total_param_num_; ++i) {
    A_indptr->emplace_back(ind_A);
    for (const auto& row_data_pair : columns[i]) {
      A_data->emplace_back(row_data_pair.second);    // value
      A_indices->emplace_back(row_data_pair.first);  // row
      ++ind_A;
    }
  }
  A_indptr->emplace_back(ind_A);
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

  // AINFO << "[MpcSolver] Left Top part.";
  for (size_t i = 0; i < prediction_horizon_ + 1; ++i) {
    for (size_t j = 0; j < state_dim_; ++j) {
      columns[i * state_dim_ + j].emplace_back(i * state_dim_ + j,
                                               -1 * state_identity_mat(j, j));
      ++value_index;
    }
  }

  // AINFO << "[MpcSolver] Top Matrix A and B.";
  for (size_t i = 0; i < prediction_horizon_; ++i) {
    // AINFO << "[MpcSolver] matrix A";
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
      // ++value_index;
    }

    // AINFO << "[MpcSolver] matrix B.";
    if (i < control_horizon_) {
      for (size_t j = 0; j < control_dim_; j++) {
        // AINFO << "[MpcSolver] matrix B Top.";

        columns[i * control_dim_ + j + state_num_].emplace_back(
            i * state_dim_ + j + state_dim_ + 2, matrix_b_[i, i](j + 2, j));
        ++value_index;
      }

    } else {
      // AINFO << "[MpcSolver] matrix B Bottom.";
      for (size_t j = 0; j < control_dim_; j++) {
        columns[total_param_num_ - control_dim_ + j].emplace_back(
            i * state_dim_ + j + state_dim_ + 2, matrix_b_[i, i](j + 2, j));
      }
    }
  }

  // AINFO << "[MpcSolver] State constraints.";
  for (size_t i = 0; i < prediction_horizon_ + 1; ++i) {
    for (size_t j = 0; j < state_dim_; ++j) {
      columns[i * state_dim_ + j].emplace_back(state_num_ + i * state_dim_ + j,
                                               state_identity_mat(j, j));
    }
  }
  // AINFO << "[MpcSolver] Control constraints.";
  for (size_t i = 0; i < control_horizon_; ++i) {
    for (size_t j = 0; j < control_dim_; ++j) {
      columns[i * control_dim_ + j + state_num_].emplace_back(
          i * control_dim_ + j + 2 * state_num_, control_identity_mat(j, j));
    }
  }

  // AINFO << "[MpcSolver] Control Rate constraints.";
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

  // CHECK_EQ(value_index, total_param_num_);
  // AINFO << "[MpcSolver] CalculateEqualityConstraint CalculateMatrixAc done.";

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

void MpcSolver::CalculateConstraintVectors() {
  // 1. Calculate the lower and the upper inequality vectors
  Eigen::VectorXd lowerInequality = Eigen::MatrixXd::Zero(
      total_param_num_ + control_dim_ * (control_horizon_ - 1), 1);
  Eigen::VectorXd upperInequality = lowerInequality;
  // AINFO << "[MpcSolver] lowerInequality rows: " << lowerInequality.rows();
  // AINFO << "[MpcSolver] upperInequality rows: " << upperInequality.rows();

  // AINFO << "[MpcSolver] state constraints:";
  for (size_t i = 0; i < prediction_horizon_ + 1; i++) {
    lowerInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_lower_[i];
    upperInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_upper_[i];
  }

  // AINFO << "[MpcSolver] control u constraints:";
  for (size_t i = 0; i < control_horizon_; i++) {
    lowerInequality.block(control_dim_ * i + state_num_, 0, control_dim_, 1) =
        matrix_u_lower_;
    upperInequality.block(control_dim_ * i + state_num_, 0, control_dim_, 1) =
        matrix_u_upper_;
  }

  // AINFO << "[MpcSolver] control dot u constraints: ";
  for (size_t i = 0; i < control_horizon_ - 1; i++) {
    lowerInequality.block(control_dim_ * i + total_param_num_, 0, control_dim_,
                          1) = matrix_dot_u_lower_ * config_.mpc_ts();
    upperInequality.block(control_dim_ * i + total_param_num_, 0, control_dim_,
                          1) = matrix_dot_u_upper_ * config_.mpc_ts();
  }

  // 2. Calculate the lower and the upper equality vectors
  Eigen::VectorXd lowerEquality = Eigen::MatrixXd::Zero(state_num_, 1);
  // AINFO << "[MpcSolver] matrix_initial_x_";
  lowerEquality.block(0, 0, state_dim_, 1) = -1 * matrix_initial_x_;

  for (size_t i = 1; i < prediction_horizon_ + 1; i++) {
    lowerEquality.block(state_dim_ * i, 0, state_dim_, 1) =
        -1 * matrix_c_[i];
  }
  Eigen::VectorXd upperEquality = lowerEquality;

  // 3. Merge inequality and equality vectors
  lowerBound_ = Eigen::VectorXd(constraint_num_);
  lowerBound_ << lowerEquality, lowerInequality;
  // AINFO << "[MpcSolver] lowerBound_: ";
  // AINFO << lowerBound_;
  upperBound_ = Eigen::VectorXd(constraint_num_);
  upperBound_ << upperEquality, upperInequality;
  // AINFO << "[MpcSolver] upperBound_:";
  // AINFO << upperBound_;
}

OSQPSettings* MpcSolver::MpcProblemSettings() {
  OSQPSettings* settings =
      reinterpret_cast<OSQPSettings*>(c_malloc(sizeof(OSQPSettings)));
  if (settings == nullptr) {
    return nullptr;
  } else {
    // set default settings from constant.h file
    osqp_set_default_settings(settings);

    settings->polish = config_.polish();  // execute smooth
    settings->scaled_termination = true;  // scaled terminate condition
    // settings->verbose = config_.enable_print_log();  // print output
    settings->verbose = true;  // print output
    settings->max_iter = config_.max_iteration();
    settings->eps_abs = config_.eps_abs();
    // settings->eps_rel = config_.eps_rel();
    // settings->time_limit = config_.time_limit();
    // setting->enable_adaptive_rho = ; allow adaptive
    // settings->rho_update_interval = ;
    // settings->scaling = ;
    // osqp_data->warm_start = ;

    return settings;
  }
}

OSQPData* MpcSolver::FormulateMpcProblem() {
  double start_time = pnc::Time::NowInMilliSeconds();
  OSQPData* data = reinterpret_cast<OSQPData*>(c_malloc(sizeof(OSQPData)));

  if (data == nullptr) {
    return nullptr;
  } else {
    data->n = total_param_num_;
    data->m = constraint_num_;

    // AINFO << "[MpcSolver] calculate calculate matrix P.";
    std::vector<c_float> P_data;
    std::vector<c_int> P_indices;
    std::vector<c_int> P_indptr;
    CalculateKernel(&P_data, &P_indices, &P_indptr);
    data->P =
        csc_matrix(total_param_num_, total_param_num_, P_data.size(),
                   CopyData(P_data), CopyData(P_indices), CopyData(P_indptr));
    // AINFO << "[MpcSolver] Calculate P matrix finished! ";
    // AINFO << "[MpcSolver] CalculateKernel time = "
    //       << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

    // AINFO << "[MpcSolver] calculate matrix q";
    CalculateGradient();  // calculate matrix q(qt*x)
    data->q = gradient_.data();
    // AINFO << "[MpcSolver] CalculateGradient time = "
    //       << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

    // calculate Ac(l <= Ac*x <= u)
    // AINFO << "[MpcSolver] calculate offline constraints A.";
    std::vector<c_float> A_data;
    std::vector<c_int> A_indices;
    std::vector<c_int> A_indptr;
    // CalculateMatrixAc(&A_data, &A_indices, &A_indptr);
    // blew fuction for compare
    CalculateEqualityConstraint(&A_data, &A_indices, &A_indptr);
    // AINFO << "[MpcSolver] CalculateEqualityConstraint done.";

    // linear constraints matrix A in csc format, size m*n
    data->A =
        csc_matrix(constraint_num_, total_param_num_, A_data.size(),
                   CopyData(A_data), CopyData(A_indices), CopyData(A_indptr));
    // AINFO << "[MpcSolver] Get A matrix";

    // AINFO << "[MpcSolver] CalculateEqualityConstraint time = "
    //       << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

    // AINFO << "[MpcSolver] calculate matrix  l and u";
    CalculateConstraintVectors();  // calculate l u(l<<Ac*x<<u)
    // a pointer of the data array of this matrix(size m)
    data->l = lowerBound_.data();
    data->u = upperBound_.data();  // size m
    // CHECK_EQ(lowerBound_.size(), upperBound_.size());
    // AINFO << "[MpcSolver] CalculateConstraintVectors time = "
    //       << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

    return data;
  }
}

bool MpcSolver::Solve(std::vector<std::vector<double>>* const predicted_state,
                      std::vector<std::vector<double>>* const control_cmd) {
  double start_time = pnc::Time::NowInMilliSeconds();
  predicted_state->clear();
  control_cmd->clear();
  
  printf("\n");
  std::cout << "1111111111111111111111"<< std::endl;
  printf("222222222222222222222222 \n");

  OSQPData* data = FormulateMpcProblem();
  // AINFO << "[MpcSolver] FormulateMpcProblem time = "
  //       << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  // AINFO << "[MpcSolver] OSQP data n: " << data->n;
  // AINFO << "[MpcSolver] OSQP data m: " << data->m;

  // for (int i = 0; i < data->n; ++i) {
  //   AINFO << "[MpcSolver] OSQP data q" << i << ":" << (data->q)[i];
  // }
  // AINFO << "[MpcSolver] OSQP data l" << data->l;
  // for (int i = 0; i < data->m; ++i) {
  //   AINFO << "[MpcSolver] OSQP data l" << i << ":" << (data->l)[i];
  // }
  // AINFO << "[MpcSolver] OSQP data u" << data->u;
  // for (int i = 0; i < data->m; ++i) {
  //   AINFO << "[MpcSolver] OSQP data u" << i << ":" << (data->u)[i];
  // }

  OSQPSettings* settings = MpcProblemSettings();
  // AINFO << "[MpcSolver] OSQP setting done";
  OSQPWorkspace* osqp_workspace = nullptr;
  // AINFO << "[MpcSolver] MpcProblemSettings time = "
  //        << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  osqp_workspace = osqp_setup(data, settings);
  // AINFO << "[MpcSolver] osqp_setup Finished!";
  // AINFO << "[MpcSolver] osqp_setup time = "
  //        << pnc::Time::NowInMilliSeconds() - start_time << " ms. ";

  double osqp_solve_start_time = pnc::Time::NowInMilliSeconds();


  osqp_solve(osqp_workspace);
  // AINFO << "[MpcSolver] status:" << osqp_workspace->info->status;
  double osqp_solve_end_time = pnc::Time::NowInMilliSeconds();

  // AINFO << "[MpcSolver] osqp_solve(osqp_workspace) take time: "
  //       << osqp_solve_end_time - osqp_solve_start_time << " ms.";

  auto status = osqp_workspace->info->status_val;
  // AINFO << "[MpcSolver] status:" << osqp_workspace->info->status;
  // AINFO << "[MpcSolver] status value:" << status;
  // AINFO << "[MpcSolver] number of iterations taken:"
  //       << osqp_workspace->info->iter;
  // AINFO << "[MpcSolver] polish status: " <<
  // osqp_workspace->info->status_polish; AINFO << "[MpcSolver] time taken for
  // setup phase (seconds): "
  //       << osqp_workspace->info->setup_time;
  // AINFO << "[MpcSolver] time taken for solve phase (seconds): "
  //       << osqp_workspace->info->solve_time;
  // AINFO << "[MpcSolver] time taken for polish phase (seconds): "
  //       << osqp_workspace->info->polish_time;
  // AINFO << "[MpcSolver] total time (seconds): "
  //       << osqp_workspace->info->run_time;

  // check status, exceed max iteration(-2) is success or not ?
  bool succeed = (status == 1 || status == 2 || status == -2);
  if (!succeed) {
    // AERROR << "[MpcSolver] failed optimization status:\t"
    //        << osqp_workspace->info->status;
    OsqpCleanUpData(osqp_workspace, data, settings);
    return false;
  } else if (osqp_workspace->solution == nullptr) {
    // AERROR << "[MpcSolver] The solution from OSQP is nullptr";
    OsqpCleanUpData(osqp_workspace, data, settings);
    return false;
  }
  // AINFO << "[MpcSolver] The solution from OSQP is success!";

  // take predicted vehicle state and control command
  std::vector<double> tmp;

  for (size_t i = 0; i < state_num_; i += state_dim_) {
    tmp.clear();
    tmp.emplace_back(osqp_workspace->solution->x[i]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 1]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 2]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 3]);

    predicted_state->emplace_back(tmp);
    // AINFO << "[MpcSolver] predicted_state size: " <<
    // predicted_state->size(); AINFO << "[MpcSolver] tmp size: " <<
    // tmp.size();
  }

  for (size_t i = 0; i < control_num_; i += control_dim_) {
    tmp.clear();
    tmp.emplace_back(osqp_workspace->solution->x[i + state_num_]);
    tmp.emplace_back(osqp_workspace->solution->x[i + 1 + state_num_]);

    control_cmd->emplace_back(tmp);
    // AINFO << "[MpcSolver] control_cmd size: " << control_cmd->size();
    // AINFO << "[MpcSolver] tmp size: " << tmp.size();
  }

  // AINFO << "[MpcSolver] control_command ac:" << control_cmd->front()[0];
  // AINFO << "[MpcSolver] control_command steer:" << control_cmd->front()[1];

  // for (size_t i = 0; i < state_num_ + control_num_; i++) {
  //   AINFO << "[MpcSolver] solution:" << osqp_workspace->solution->x[i];
  // }
  printf("\n");
  std::cout.flush();

  // Cleanup
  OsqpCleanUpData(osqp_workspace, data, settings);

  return true;
}

void MpcSolver::OsqpCleanUpData(OSQPWorkspace* osqp_workspace, OSQPData* data,
                                OSQPSettings* settings) {
  if (osqp_workspace != nullptr) {
    auto ret = osqp_cleanup(osqp_workspace);
    // AINFO << "[MpcSolver] osqp_cleanup status(zero is no error): " << ret;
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