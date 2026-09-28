/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_MPC_SOLVER_H_
#define CONTROL_COMMON_MPC_SOLVER_H_

#include <algorithm>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "Eigen/Eigen"
#include "common/logger.h"
#include "common/time/time.h"
#include "mpc_solver_config.pb.h"
#include "osqp/osqp.h"

namespace deepway {
namespace control {

class MpcSolver {
 public:
  MpcSolver() = default;
  virtual ~MpcSolver() = default;
  virtual void Update(const std::vector<Eigen::MatrixXd>& matrix_a,
                      const std::vector<Eigen::MatrixXd>& matrix_b,
                      const std::vector<Eigen::VectorXd>& matrix_w,
                      const Eigen::VectorXd& matrix_initial_x,
                      const std::vector<Eigen::VectorXd>& matrix_x_ref,
                      const std::vector<Eigen::VectorXd>& matrix_u_ref) = 0;

  virtual void Init(const MpcSolverConfig& config,
                    const Eigen::MatrixXd& matrix_q,
                    const Eigen::MatrixXd& matrix_q_f,
                    const Eigen::MatrixXd& matrix_r,
                    const Eigen::MatrixXd& matrix_rd, const double delta_lat,
                    const double delta_heading, const double delta_lon,
                    const double delta_speed, const double delta_steer) = 0;

  void SetControlBound(const Eigen::VectorXd& matrix_u_lower,
                       const Eigen::VectorXd& matrix_u_upper,
                       const Eigen::VectorXd& matrix_dot_u_lower,
                       const Eigen::VectorXd& matrix_dot_u_upper);
  // void SetFirstControlBound(const Eigen::VectorXd& matrix_first_u_lower,
  //                           const Eigen::VectorXd& matrix_first_u_upper);

  void SetQRUpdated(const Eigen::MatrixXd& matrix_q_updated,
                    const Eigen::MatrixXd& matrix_q_f_updated,
                    const Eigen::MatrixXd& matrix_r_updated,
                    const Eigen::MatrixXd& matrix_r_d_updated);

  bool Solve(std::vector<double>* const predicted_state,
             std::vector<double>* const control_cmd);  // cost too much cpu

  void SetWarmStart(const std::vector<double>& start_x,
                    const std::vector<double>& start_u);
  const size_t IterationNumber() { return iteration_number_; };
  const int SolveStatus() { return solve_status_; };
  double OsqpObjectiveValue() const { return osqp_obj_value_; }
  double OsqpRunTimeSec() const { return osqp_run_time_s_; }
  double OsqpRhoEstimate() const { return osqp_rho_estimate_; }
  double OsqpPriRes() const { return osqp_pri_res_; }
  double OsqpDuaRes() const { return osqp_dua_res_; }
  double WarmStartFirstControl() const {
    if (control_dim_ == 0 || start_x_.size() != total_param_num_ ||
        start_x_.size() <= state_num_) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return start_x_[state_num_];
  }
  double ControlLowerBound0() const {
    if (control_dim_ == 0 || matrix_u_lower_.size() == 0) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return matrix_u_lower_(0);
  }
  double ControlUpperBound0() const {
    if (control_dim_ == 0 || matrix_u_upper_.size() == 0) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return matrix_u_upper_(0);
  }
  double ControlRateUpperBound0() const {
    if (control_dim_ == 0 || matrix_dot_u_upper_.size() == 0) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return matrix_dot_u_upper_(0);
  }
  void SetMpcTs(const double mpc_ts) { config_.set_mpc_ts(mpc_ts); }
  void ResetFirstControlBound();

  void set_settings_eps_abs(double value) { settings_->eps_abs = value; }
  void set_settings_eps_rel(double value) { settings_->eps_rel = value; }

 protected:
  void CalculateKernel(std::vector<c_float>* P_data,
                       std::vector<c_int>* P_indices,
                       std::vector<c_int>* P_indptr);
  virtual void CalculateMatrixAc(const std::vector<Eigen::MatrixXd>& matrix_a,
                                 const std::vector<Eigen::MatrixXd>& matrix_b,
                                 std::vector<c_float>* A_data,
                                 std::vector<c_int>* A_indices,
                                 std::vector<c_int>* A_indptr) = 0;

  void CalculateGradient();
  virtual void CalculateConstraintVectors(const Eigen::VectorXd& matrix_initial_x,
                                  const std::vector<Eigen::VectorXd>& matrix_w,
                                  std::vector<c_float>* lower_bounds,
                                  std::vector<c_float>* upper_bounds) = 0;

  void OsqpCleanUpData(OSQPWorkspace* osqp_workspace, OSQPData* data,
                       c_float* start_x);

  template <typename T>
  T* CopyData(const std::vector<T>& vec) {
    T* data = new T[vec.size()];
    memcpy(data, vec.data(), sizeof(T) * vec.size());
    return data;
  }

 protected:
  Eigen::MatrixXd matrix_q_;
  Eigen::MatrixXd matrix_q_f_;
  Eigen::MatrixXd matrix_r_;
  Eigen::MatrixXd matrix_r_d_;

  Eigen::VectorXd matrix_u_lower_;
  Eigen::VectorXd matrix_u_upper_;
  Eigen::VectorXd matrix_dot_u_lower_;
  Eigen::VectorXd matrix_dot_u_upper_;

  std::vector<Eigen::VectorXd> matrix_x_ref_;
  std::vector<Eigen::VectorXd> matrix_u_ref_;

  Eigen::VectorXd delta_state_;

  MpcSolverConfig config_;
  size_t prediction_horizon_;
  size_t control_horizon_;
  size_t state_dim_;
  size_t control_dim_;

  size_t state_num_;
  size_t control_num_;
  size_t total_param_num_;  // number of variables
  size_t constraint_num_;   // number of constrains

  Eigen::VectorXd gradient_;

  // warm start
  std::vector<c_float> start_x_;

  OSQPSettings* settings_;
  OSQPData* work_data_;

  int solve_status_ = -3;
  size_t iteration_number_ = 0;
  double osqp_obj_value_ = std::numeric_limits<double>::quiet_NaN();
  double osqp_run_time_s_ = std::numeric_limits<double>::quiet_NaN();
  double osqp_rho_estimate_ = std::numeric_limits<double>::quiet_NaN();
  double osqp_pri_res_ = std::numeric_limits<double>::quiet_NaN();
  double osqp_dua_res_ = std::numeric_limits<double>::quiet_NaN();

  Eigen::VectorXd matrix_first_u_lower_;
  Eigen::VectorXd matrix_first_u_upper_;

};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_MPC_SOLVER_H_