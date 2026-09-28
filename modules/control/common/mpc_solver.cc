/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "common/mpc_solver.h"

namespace deepway {
namespace control {

static constexpr double kEpsilon = 1e-6;

void MpcSolver::SetControlBound(const Eigen::VectorXd &matrix_u_lower,
                                const Eigen::VectorXd &matrix_u_upper,
                                const Eigen::VectorXd &matrix_dot_u_lower,
                                const Eigen::VectorXd &matrix_dot_u_upper) {
  matrix_u_lower_ = matrix_u_lower;
  matrix_u_upper_ = matrix_u_upper;
  matrix_dot_u_lower_ = matrix_dot_u_lower;
  matrix_dot_u_upper_ = matrix_dot_u_upper;
//   matrix_first_u_lower_ = matrix_u_lower_;
//   matrix_first_u_upper_ = matrix_u_upper_;
// }

// void MpcSolver::SetFirstControlBound(
//     const Eigen::VectorXd &matrix_first_u_lower,
//     const Eigen::VectorXd &matrix_first_u_upper) {
//   if (matrix_first_u_lower.size() != matrix_u_lower_.size() ||
//       matrix_first_u_upper.size() != matrix_u_upper_.size()) {
//     AERROR << "Invalid first control bound dimension.";
//     matrix_first_u_lower_ = matrix_u_lower_;
//     matrix_first_u_upper_ = matrix_u_upper_;
//     return;
//   }

//   matrix_first_u_lower_ = matrix_first_u_lower.cwiseMax(matrix_u_lower_);
//   matrix_first_u_upper_ = matrix_first_u_upper.cwiseMin(matrix_u_upper_);
//   for (int i = 0; i < matrix_first_u_lower_.size(); ++i) {
//     if (matrix_first_u_lower_(i) <= matrix_first_u_upper_(i)) {
//       continue;
//     }
//     const double first_u_center =
//         0.5 * (matrix_first_u_lower(i) + matrix_first_u_upper(i));
//     const double feasible_first_u = std::min(
//         matrix_u_upper_(i), std::max(matrix_u_lower_(i), first_u_center));
//     matrix_first_u_lower_(i) = feasible_first_u;
//     matrix_first_u_upper_(i) = feasible_first_u;
//   }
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

  // control reference
  for (size_t i = 0; i < control_horizon_; i++) {
    gradient_.block(state_num_ + i * control_dim_, 0, control_dim_, 1) =
        -1.0 * matrix_r_ * matrix_u_ref_[i];
  }
}

bool MpcSolver::Solve(std::vector<double> *const predicted_state,
                      std::vector<double> *const control_cmd) {
  const double start_time = pnc::Time::NowInMilliSeconds();

  osqp_obj_value_ = std::numeric_limits<double>::quiet_NaN();
  osqp_run_time_s_ = std::numeric_limits<double>::quiet_NaN();
  osqp_rho_estimate_ = std::numeric_limits<double>::quiet_NaN();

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

  solve_status_ = static_cast<int>(osqp_workspace->info->status_val);
  iteration_number_ = osqp_workspace->info->iter;
  osqp_obj_value_ = osqp_workspace->info->obj_val;
  osqp_run_time_s_ = osqp_workspace->info->run_time;
  osqp_rho_estimate_ = osqp_workspace->info->rho_estimate;
  osqp_pri_res_ = osqp_workspace->info->pri_res;
  osqp_dua_res_ = osqp_workspace->info->dua_res;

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

  // 11111--------------------
  // matrix_first_u_lower_ = Eigen::VectorXd::Zero(control_dim_);
  // matrix_first_u_upper_ = Eigen::VectorXd::Zero(control_dim_);
  // matrix_first_u_lower_ << osqp_workspace->solution->x[state_num_] - 0.07 * 0.02,
  //                          osqp_workspace->solution->x[state_num_ + 1] -
  //                              4.0 * 0.02 * 0.5;
  // matrix_first_u_upper_ << osqp_workspace->solution->x[state_num_] + 0.07 * 0.02,
  //                          osqp_workspace->solution->x[state_num_ + 1] +
  //                              2.0 * 0.02 * 0.5;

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