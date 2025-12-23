/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_KALMAN_FILTER_H_
#define CONTROL_COMMON_KALMAN_FILTER_H_

#include "Eigen/Core"
#include "Eigen/LU"

#include "common/math/math_utils.h"

namespace deepway {
namespace control {

using Eigen::MatrixXd;
using Eigen::VectorXd;

class KalmanFilter {
 public:
  /**
   * create a estimator.
   */
  KalmanFilter();

  /**
   * destruct a estimator.
   */
  virtual ~KalmanFilter();

  /**
   * Create a Kalman filter with initial states and the specified matrices.
   *  x0 - initial states
   *   T - time step
   *   A - System dynamics matrix
   *   C - Output matrix
   *   Q - Process noise covariance
   *   R - Measurement noise covariance
   *   P - Estimate error covariance
   */
  void Init(const double x0, const double dt, const MatrixXd& A, 
            const MatrixXd& B, const MatrixXd& C, const MatrixXd& D, 
            const MatrixXd& Q, const MatrixXd& R, const MatrixXd& P);

  /**
   * Update the estimated state based on measured values,
   * using the discrete-time system matrix.
   */
  double Update(const VectorXd& y, const VectorXd& u);

  /**
   * Reset the filter with initial states.
   */
  void Reset(const double x0);

  /**
   * Return the estimate state.
   */
  VectorXd state() { return x_hat_; };

  /**
   * Return the estimate error covariance.
   */
  MatrixXd error_covariance() { return P_; };

  // bool set_normalize_angle(bool flag = false) { normalize_angle_ = flag; };

 private:
  // Discrete time step
  double dt_;

  // Matrices for computation
  MatrixXd A_, B_, C_, D_, Q_, R_, P_, P0_;

  // System dimensions
  int m_, n_;

  // Initial and current time
  double t0, t;

  // Is the filter initialized?
  bool initialized_ = false;

  // n-size identity
  MatrixXd I_;

  // Estimated states
  VectorXd x_hat_;

  // Matrices for discrete-time system
  MatrixXd Ad_, Bd_, Cd_, Dd_;

  // Matrices for extended discrete-time system
  MatrixXd EAd_, EBd_, ECd_, EDd_;

  // Is the state need to normalize_angle?
  bool normalize_angle_ = false;
};


}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_KALMAN_FILTER_H_