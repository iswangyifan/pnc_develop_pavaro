/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "control/common/mpc_solver.h"

#include "common/time/time.h"

namespace deepway {
namespace control {
MpcSolver::MpcSolver(const std::vector<Eigen::MatrixXd>& matrix_a,
                     const std::vector<Eigen::MatrixXd>& matrix_b,
                     const std::vector<Eigen::MatrixXd>& matrix_c,
                     const Eigen::MatrixXd& matrix_q,
                     const Eigen::MatrixXd& matrix_q_f,
                     const Eigen::MatrixXd& matrix_r,
                     const Eigen::MatrixXd& matrix_rd,
                     const Eigen::MatrixXd& matrix_initial_x,
                     const Eigen::MatrixXd& matrix_u_lower,
                     const Eigen::MatrixXd& matrix_u_upper,
                     const Eigen::MatrixXd& matrix_dot_u_lower,
                     const Eigen::MatrixXd& matrix_dot_u_upper,
                     const std::vector<Eigen::MatrixXd>& matrix_x_lower,
                     const std::vector<Eigen::MatrixXd>& matrix_x_upper,
                     const std::vector<Eigen::MatrixXd>& matrix_x_ref,
                     const MpcSolverData& mpc_solver_data)
    : matrix_a_(matrix_a),
      matrix_b_(matrix_b),
      matrix_c_(matrix_c),
      matrix_q_(matrix_q),
      matrix_q_f_(matrix_q_f),
      matrix_r_(matrix_r),
      matrix_r_d_(matrix_rd),
      matrix_initial_x_(matrix_initial_x),
      matrix_u_lower_(matrix_u_lower),
      matrix_u_upper_(matrix_u_upper),
      matrix_dot_u_lower_(matrix_dot_u_lower),
      matrix_dot_u_upper_(matrix_dot_u_upper),
      matrix_x_lower_(matrix_x_lower),
      matrix_x_upper_(matrix_x_upper),
      matrix_x_ref_(matrix_x_ref),
      mpc_solver_data_(mpc_solver_data) {
  prediction_horizon_ = mpc_solver_data_.prediction_horizon;
  control_horizon_ = mpc_solver_data_.control_horizon;
  state_dim_ = matrix_b[0].rows();
  control_dim_ = matrix_b[0].cols();
  AINFO << "[MpcSolver] state_dim: " << state_dim_;
  AINFO << "[MpcSolver] control_dim: " << control_dim_;
  num_param_ =
      state_dim_ * (prediction_horizon_ + 1) + control_dim_ * control_horizon_;
  AINFO << "[MpcSolver] num parameters: " << num_param_;

  // AINFO << "[MpcSolver] matrix A vector size: " << matrix_a_.size();
  // AINFO << "[MpcSolver] matrix B vector size: " << matrix_b_.size();

  // AINFO << "[MpcSolver] matrix A row: " << matrix_a_[0].rows();
  // AINFO << "[MpcSolver] matrix A col: " << matrix_a_[0].cols();
  // AINFO << "[MpcSolver] matrix B row: " << matrix_b_[0].rows();
  // AINFO << "[MpcSolver] matrix B col: " << matrix_b_[0].cols();

  AINFO << "[MpcSolver] MpcSolver::MpcSolver() finished! ";
}
// object function, matrix x'*H*x
void MpcSolver::CalculateKernel(std::vector<c_float>* P_data,
                                std::vector<c_int>* P_indices,
                                std::vector<c_int>* P_indptr) {
  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(num_param_);
  size_t value_index = 0;

  static constexpr double kEpsilon = 1e-6;
  Eigen::MatrixXd matrix_kernel = Eigen::MatrixXd::Zero(num_param_, num_param_);

  for (size_t i = 0; i <= prediction_horizon_; ++i) {
    if (i == prediction_horizon_) {
      matrix_kernel.block(i * state_dim_, i * state_dim_, state_dim_,
                          state_dim_) = matrix_q_f_;

    } else {
      matrix_kernel.block(i * state_dim_, i * state_dim_, state_dim_,
                          state_dim_) = matrix_q_;
    }
  }

  for (size_t i = 0; i < control_horizon_; ++i) {
    if (i == 0) {
      matrix_kernel.block(
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          control_dim_, control_dim_) = matrix_r_ + matrix_r_d_;

      matrix_kernel.block(
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1) +
              control_dim_,
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          control_dim_, control_dim_) = -1 * matrix_r_d_;

    } else if (i == control_horizon_ - 1) {
      matrix_kernel.block(
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          control_dim_, control_dim_) = matrix_r_ + matrix_r_d_;

      matrix_kernel.block(
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1) -
              control_dim_,
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          control_dim_, control_dim_) = -1 * matrix_r_d_;
    } else {
      matrix_kernel.block(
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          control_dim_, control_dim_) = matrix_r_ + 2 * matrix_r_d_;

      matrix_kernel.block(
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1) -
              control_dim_,
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          control_dim_, control_dim_) = -1 * matrix_r_d_;

      matrix_kernel.block(
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1) +
              control_dim_,
          i * control_dim_ + state_dim_ * (prediction_horizon_ + 1),
          control_dim_, control_dim_) = -1 * matrix_r_d_;
    }
  }
  AINFO << "[MpcSolver] matrix_kernel:";
  // AINFO << matrix_kernel;

  for (size_t i = 0; i < num_param_; ++i) {    // col
    for (size_t j = 0; j < num_param_; ++j) {  // row
      if (std::fabs(matrix_kernel(j, i)) > kEpsilon) {
        columns[i].emplace_back(j, matrix_kernel(j, i));
        ++value_index;
      }
    }
  }

  // CHECK_EQ(value_index, num_param_);

  int ind_p = 0;
  for (size_t i = 0; i < num_param_; ++i) {
    P_indptr->emplace_back(ind_p);
    for (const auto &row_data_pair : columns[i]) {
      P_data->emplace_back(row_data_pair.second);    // val
      P_indices->emplace_back(row_data_pair.first);  // row
      ++ind_p;
    }
  }
  P_indptr->emplace_back(ind_p);
}

// matrix f'*x, reference is none zero
void MpcSolver::CalculateGradient() {
  AINFO << "populate the gradient vector";
  gradient_ = Eigen::VectorXd::Zero(
      state_dim_ * (prediction_horizon_ + 1) + control_dim_ * control_horizon_,
      1);

  for (size_t i = 0; i < prediction_horizon_ + 1; i++) {
    if (i == prediction_horizon_) {
      gradient_.block(i * state_dim_, 0, state_dim_, 1) =
          -1.0 * matrix_q_f_ * matrix_x_ref_[i];
    } else {
      gradient_.block(i * state_dim_, 0, state_dim_, 1) =
          -1.0 * matrix_q_ * matrix_x_ref_[i];
    }
  }
  AINFO << "[MpcSolver] Gradient_mat";
  // AINFO << gradient_;
}

// equality constraints x(k+1) = A*x(k)
void MpcSolver::CalculateEqualityConstraint(std::vector<c_float>* A_data,
                                            std::vector<c_int>* A_indices,
                                            std::vector<c_int>* A_indptr) {
  static constexpr double kEpsilon = 1e-6;
  // block matrix
  Eigen::MatrixXd matrix_constraint =
      Eigen::MatrixXd::Zero(state_dim_ * (prediction_horizon_ + 1) +
                                state_dim_ * (prediction_horizon_ + 1) +
                                control_dim_ * control_horizon_ +
                                control_dim_ * (control_horizon_ - 1),
                            state_dim_ * (prediction_horizon_ + 1) +
                                control_dim_ * prediction_horizon_);
  AINFO << "[MpcSolver] matrix_constraint rows: " << matrix_constraint.rows();
  AINFO << "[MpcSolver] matrix_constraint cols: " << matrix_constraint.cols();
  Eigen::MatrixXd state_identity_mat =
      Eigen::MatrixXd::Identity(state_dim_ * (prediction_horizon_ + 1),
                                state_dim_ * (prediction_horizon_ + 1));
  // AINFO << "[MpcSolver] state_identity_mat" << state_identity_mat;
  // -I matrix
  matrix_constraint.block(0, 0, state_dim_ * (prediction_horizon_ + 1),
                          state_dim_ * (prediction_horizon_ + 1)) =
      -1 * state_identity_mat;
  AINFO << "[MpcSolver] matrix_constraint: ";
  // AINFO << matrix_constraint;

  for (size_t i = 0; i < prediction_horizon_; i++) {
    matrix_constraint.block((i + 1) * state_dim_, i * state_dim_, state_dim_,
                            state_dim_) = matrix_a_[i];
    matrix_constraint.block(
        (i + 1) * state_dim_,
        i * control_dim_ + (prediction_horizon_ + 1) * state_dim_, state_dim_,
        control_dim_) = matrix_b_[i];
  }
  AINFO << "[MpcSolver] matrix_constraint with AB: ";
  // AINFO << matrix_constraint;

  Eigen::MatrixXd all_identity_mat =
      Eigen::MatrixXd::Identity(num_param_, num_param_);

  matrix_constraint.block(state_dim_ * (prediction_horizon_ + 1), 0, num_param_,
                          num_param_) = all_identity_mat;
  AINFO << "[MpcSolver] matrix_constraint with I: ";
  // AINFO << matrix_constraint;

  AINFO << "[MpcSolver] add for control rate constraints: ";
  Eigen::MatrixXd control_identity_mat =
      Eigen::MatrixXd::Identity(control_dim_, control_dim_);
  int state_above = state_dim_ * (prediction_horizon_ + 1) +
                    state_dim_ * (prediction_horizon_ + 1) +
                    control_dim_ * control_horizon_;
  for (size_t i = 0; i < control_horizon_ - 1; ++i) {
    matrix_constraint.block(
        state_above + i * control_dim_,
        state_dim_ * (prediction_horizon_ + 1) + i * control_dim_, control_dim_,
        control_dim_) = -1 * control_identity_mat;

    matrix_constraint.block(state_above + i * control_dim_,
                            state_dim_ * (prediction_horizon_ + 1) +
                                i * control_dim_ + control_dim_,
                            control_dim_, control_dim_) = control_identity_mat;
  }
  AINFO << "[MpcSolver] matrix_constraint with control Rate: ";
  // AINFO << matrix_constraint;

  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(num_param_ + 1);
  int value_index = 0;
  // state and terminal state
  for (size_t i = 0; i < num_param_; ++i) {  // col
    for (size_t j = 0; j < num_param_ + state_dim_ * (prediction_horizon_ + 1);
         ++j)  // row
      if (std::fabs(matrix_constraint(j, i)) > kEpsilon) {
        // (row, val)
        columns[i].emplace_back(j, matrix_constraint(j, i));
        ++value_index;
      }
  }
  AINFO << "[MpcSolver] value_index:" << value_index;
  int ind_A = 0;
  for (size_t i = 0; i < num_param_; ++i) {
    A_indptr->emplace_back(ind_A);
    for (const auto &row_data_pair : columns[i]) {
      A_data->emplace_back(row_data_pair.second);    // value
      A_indices->emplace_back(row_data_pair.first);  // row
      ++ind_A;
    }
  }
  A_indptr->emplace_back(ind_A);
}

void MpcSolver::CalculateConstraintVectors() {
  // evaluate the lower and the upper inequality vectors
  Eigen::VectorXd lowerInequality = Eigen::MatrixXd::Zero(
      state_dim_ * (prediction_horizon_ + 1) + control_dim_ * control_horizon_ +
          control_dim_ * (control_horizon_ - 1),
      1);
  Eigen::VectorXd upperInequality = Eigen::MatrixXd::Zero(
      state_dim_ * (prediction_horizon_ + 1) + control_dim_ * control_horizon_ +
          control_dim_ * (control_horizon_ - 1),
      1);
  AINFO << "[MpcSolver] lowerInequality rows: " << lowerInequality.rows();
  AINFO << "[MpcSolver] upperInequality rows: " << upperInequality.rows();

  AINFO << "[MpcSolver]  state constraints:";
  for (size_t i = 0; i < prediction_horizon_ + 1; i++) {
    lowerInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_lower_[i];
    upperInequality.block(state_dim_ * i, 0, state_dim_, 1) =
        matrix_x_upper_[i];
  }

  AINFO << "[MpcSolver]  control u constraints:";
  for (size_t i = 0; i < control_horizon_; i++) {
    lowerInequality.block(
        control_dim_ * i + state_dim_ * (prediction_horizon_ + 1), 0,
        control_dim_, 1) = matrix_u_lower_;
    upperInequality.block(
        control_dim_ * i + state_dim_ * (prediction_horizon_ + 1), 0,
        control_dim_, 1) = matrix_u_upper_;
  }

  AINFO << "[MpcSolver] control dot u constraints: ";
  for (size_t i = 0; i < control_horizon_ - 1; i++) {
    lowerInequality.block(control_dim_ * i +
                              state_dim_ * (prediction_horizon_ + 1) +
                              control_dim_ * control_horizon_,
                          0, control_dim_, 1) =
        matrix_dot_u_lower_ * mpc_solver_data_.prediction_sampling_time;
    upperInequality.block(control_dim_ * i +
                              state_dim_ * (prediction_horizon_ + 1) +
                              control_dim_ * control_horizon_,
                          0, control_dim_, 1) =
        matrix_dot_u_upper_ * mpc_solver_data_.prediction_sampling_time;
  }

  // evaluate the lower and the upper equality vectors
  Eigen::VectorXd lowerEquality =
      Eigen::MatrixXd::Zero(state_dim_ * (prediction_horizon_ + 1), 1);
  Eigen::VectorXd upperEquality;
  lowerEquality.block(0, 0, state_dim_, 1) = -1 * matrix_initial_x_;

  for (size_t i = 1; i < prediction_horizon_ + 1; i++) {
    lowerEquality.block(state_dim_ * i, 0, state_dim_, 1) =
        -1 * matrix_c_[i - 1];
  }

  upperEquality = lowerEquality;
  lowerEquality = lowerEquality;
  AINFO << "[MpcSolver]  matrix_initial_x_";

  // merge inequality and equality vectors
  lowerBound_ =
      Eigen::MatrixXd::Zero(2 * state_dim_ * (prediction_horizon_ + 1) +
                                control_dim_ * control_horizon_ +
                                control_dim_ * (control_horizon_ - 1),
                            1);
  lowerBound_ << lowerEquality, lowerInequality;
  AINFO << "[MpcSolver]  lowerBound_: ";
  // AINFO << lowerBound_;

  upperBound_ =
      Eigen::MatrixXd::Zero(2 * state_dim_ * (prediction_horizon_ + 1) +
                                control_dim_ * control_horizon_ +
                                control_dim_ * (control_horizon_ - 1),
                            1);
  upperBound_ << upperEquality, upperInequality;
  AINFO << "[MpcSolver]  upperBound_:";
  // AINFO << upperBound_;
}

OSQPSettings* MpcSolver::MpcProblemSettings() {
  OSQPSettings* settings =
      reinterpret_cast<OSQPSettings *>(c_malloc(sizeof(OSQPSettings)));
  if (settings == nullptr) {
    return nullptr;
  } else {
    // set default settings from constant.h file
    osqp_set_default_settings(settings);

    settings->polish = mpc_solver_data_.polish;  // execute smooth
    settings->scaled_termination = true;         // scaled terminate condition
    settings->verbose = mpc_solver_data_.enable_osqp_print_log;  // print output
    settings->max_iter = mpc_solver_data_.max_iteration;
    settings->eps_abs = mpc_solver_data_.eps_abs;
    settings->eps_rel = mpc_solver_data_.eps_rel;
    settings->time_limit = mpc_solver_data_.time_limit;
    // setting->enable_adaptive_rho = ; allow adaptive
    // settings->rho_update_interval = ;
    // settings->scaling = ;
    // osqp_data->warm_start = ;

    return settings;
  }
}

OSQPData* MpcSolver::FormulateMpcProblem() {
  OSQPData* data = reinterpret_cast<OSQPData *>(c_malloc(sizeof(OSQPData)));
  size_t kernel_dim =
      state_dim_ * (prediction_horizon_ + 1) + control_dim_ * control_horizon_;
  size_t num_affine_constraint = 2 * state_dim_ * (prediction_horizon_ + 1) +
                                 control_dim_ * control_horizon_ +
                                 control_dim_ * (control_horizon_ - 1);
  if (data == nullptr) {
    return nullptr;
  } else {
    data->n = kernel_dim;             // number of variables
    data->m = num_affine_constraint;  // number of constrains

    AINFO << "[MpcSolver] calculate kernel.";
    std::vector<c_float> P_data;
    std::vector<c_int> P_indices;
    std::vector<c_int> P_indptr;
    CalculateKernel(&P_data, &P_indices, &P_indptr);  // calculate matrix P
    // quadratic part of the cost P in csc format(size n*n)
    data->P =
        csc_matrix(kernel_dim, kernel_dim, P_data.size(), CopyData(P_data),
                   CopyData(P_indices), CopyData(P_indptr));
    AINFO << "[MpcSolver]  Calculate P matrix finished! ";

    AINFO << "[MpcSolver] calculate matrix q";
    CalculateGradient();  // calculate matrix q(qt*x)
    data->q =
        gradient_
            .data();  // dense array for linear part of cost function(size n)

    AINFO << "[MpcSolver] calculate offline constraints A.";
    std::vector<c_float> A_data;
    std::vector<c_int> A_indices;
    std::vector<c_int> A_indptr;
    CalculateEqualityConstraint(&A_data, &A_indices,
                                &A_indptr);  // calculate Ac(l <= Ac*x <= u)
    AINFO << "[MpcSolver] CalculateEqualityConstraint done.";
    // linear constraints matrix A in csc format, size m*n
    data->A =
        csc_matrix(num_affine_constraint, kernel_dim, A_data.size(),
                   CopyData(A_data), CopyData(A_indices), CopyData(A_indptr));
    AINFO << "[MpcSolver] Get A matrix";

    AINFO << "[MpcSolver] calculate matrix  l and u";
    CalculateConstraintVectors();  // calculate l u(l<<Ac*x<<u)
    data->l =
        lowerBound_
            .data();  // a pointer of the data array of this matrix(size m)
    data->u = upperBound_.data();  // size m
    CHECK_EQ(lowerBound_.size(), upperBound_.size());

    return data;
  }
}

bool MpcSolver::Solve(std::vector<std::vector<double>>* const predicted_state,
                      std::vector<std::vector<double>>* const control_cmd) {
  predicted_state->clear();
  control_cmd->clear();

  OSQPData* data = FormulateMpcProblem();

  AINFO << "[MpcSolver] OSQP data n: " << data->n;
  AINFO << "[MpcSolver] OSQP data m: " << data->m;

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
  AINFO << "[MpcSolver] OSQP setting done";
  OSQPWorkspace* osqp_workspace = nullptr;

  osqp_workspace = osqp_setup(data, settings);
  AINFO << "[MpcSolver] osqp_setup Finished!";

  double osqp_solve_start_time = pnc::Time::NowInMilliSeconds();
  osqp_solve(osqp_workspace);
  AINFO << "[MpcSolver] status:" << osqp_workspace->info->status;
  double osqp_solve_end_time = pnc::Time::NowInMilliSeconds();

  AINFO << "[MpcSolver] osqp_solve(osqp_workspace) take time: "
        << osqp_solve_end_time - osqp_solve_end_time << " ms.";

  auto status = osqp_workspace->info->status_val;
  AINFO << "[MpcSolver] status:" << osqp_workspace->info->status;
  AINFO << "[MpcSolver] status value:" << status;
  AINFO << "[MpcSolver] number of iterations taken:"
        << osqp_workspace->info->iter;
  AINFO << "[MpcSolver] polish status: " << osqp_workspace->info->status_polish;
  AINFO << "[MpcSolver] time taken for setup phase (seconds): "
        << osqp_workspace->info->setup_time;
  AINFO << "[MpcSolver] time taken for solve phase (seconds): "
        << osqp_workspace->info->solve_time;
  AINFO << "[MpcSolver] time taken for polish phase (seconds): "
        << osqp_workspace->info->polish_time;
  AINFO << "[MpcSolver] total time (seconds): "
        << osqp_workspace->info->run_time;

  // check status, exceed max iteration(-2) is success or not ?
  if (status < 0 || (status != 1 && status != 2 && status != -2)) {
    AERROR << "[MpcSolver] failed optimization status:\t"
           << osqp_workspace->info->status;
    OsqpCleanUpData(osqp_workspace, data, settings);
    return false;
  } else if (osqp_workspace->solution == nullptr) {
    AERROR << "[MpcSolver] The solution from OSQP is nullptr";
    OsqpCleanUpData(osqp_workspace, data, settings);
    return false;
  }
  AINFO << "[MpcSolver] The solution from OSQP is success!";

  // take predicted vehicle state and control command
  std::vector<double> tmp;

  for (size_t i = 0; i <= control_dim_ * prediction_horizon_;
       i += control_dim_) {
    tmp.clear();
    tmp.push_back(osqp_workspace->solution->x[i]);
    tmp.push_back(osqp_workspace->solution->x[i + 1]);
    tmp.push_back(osqp_workspace->solution->x[i + 2]);
    tmp.push_back(osqp_workspace->solution->x[i + 3]);

    predicted_state->push_back(tmp);
    // AINFO << "[MpcSolver] predicted_state size: " << predicted_state->size();
    // AINFO << "[MpcSolver] tmp size: " << tmp.size();
  }

  size_t first_control = state_dim_ * (prediction_horizon_ + 1);

  for (size_t i = 0; i < control_dim_ * control_horizon_; i += control_dim_) {
    tmp.clear();
    tmp.push_back(osqp_workspace->solution->x[i + first_control]);
    tmp.push_back(osqp_workspace->solution->x[i + 1 + first_control]);

    control_cmd->push_back(tmp);
    // AINFO << "[MpcSolver] control_cmd size: " << control_cmd->size();
    // AINFO << "[MpcSolver] tmp size: " << tmp.size();
  }

  AINFO << "[MpcSolver] control_command ac:" << control_cmd->front()[0];
  AINFO << "[MpcSolver] control_command steer:" << control_cmd->front()[1];

  // Cleanup
  OsqpCleanUpData(osqp_workspace, data, settings);

  return true;
}

void MpcSolver::OsqpCleanUpData(OSQPWorkspace* osqp_workspace, OSQPData* data,
                                OSQPSettings* settings) {
  if (osqp_workspace != nullptr) {
    auto ret = osqp_cleanup(osqp_workspace);
    AINFO << "[MpcSolver] osqp_cleanup status(zero is no error): " << ret;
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