/******************************************************************************
 * Copyright 2025 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/logger/logger.h"
#include "common/kalman_filter.h"


namespace deepway {
namespace control {

KalmanFilter::KalmanFilter(){};

KalmanFilter::~KalmanFilter(){};

void KalmanFilter::Init(const double x0, const double dt, const MatrixXd& A, 
                        const MatrixXd& B, const MatrixXd& C, const MatrixXd& D, 
                        const MatrixXd& Q, const MatrixXd& R, const MatrixXd& P) {
  // initial parameters
  dt_ = dt;
  A_ = A;
  B_ = B;
  C_ = C;
  D_ = D;
  Q_ = Q;
  R_ = R;
  P0_ = P;
  m_ = static_cast<int>(C.rows());
  n_ = static_cast<int>(A.rows());
  I_ = MatrixXd::Identity(n_ + 1, n_ + 1);
  x_hat_ = VectorXd::Zero(n_ + 1);

  // State space model
  // Converting continous-time system to a discrete-time system
  MatrixXd I = MatrixXd::Identity(n_, n_);
  Ad_ = I + A_ * dt_;
  Bd_ = B_ * dt_;
  Cd_ = C_;
  Dd_ = D_;

  // Extended system model
  EAd_.resize(n_ + 1, n_ + 1);
  EBd_.resize(n_ + 1, 1);
  ECd_.resize(m_, n_ + 1);
  EDd_.resize(m_, 1);
  EAd_ << Ad_, -Bd_, 0, 1;
  EBd_ << Bd_, 0;
  ECd_ << Cd_, 0;
  EDd_ << 0;

  // initial states
  x_hat_ << x0, 0;

  // initial covariance matrix
  P_ = P0_;

  initialized_ = true;
}

double KalmanFilter::Update(const VectorXd& y, const VectorXd& u) {
  if (!initialized_) {
    AERROR << "init failed";
    return 0;
  }

  // Priori Estimation
  // Priori State Estimate
  VectorXd x_hat_minus = EAd_ * x_hat_ + EBd_ * u;

  // Priori Covariance Matrix
  MatrixXd P_minus = EAd_ * P_ * EAd_.transpose() + Q_;

  // Kalman Gain Matrix
  MatrixXd G = P_minus * ECd_.transpose() *
               (ECd_ * P_minus * ECd_.transpose() + R_).inverse();

  // Posteriori Estimation
  // State Estimates
  VectorXd error = y - ECd_ * x_hat_minus;
  if (normalize_angle_) {
    error(0) = pnc::NormalizeAngle(error(0));
  }
  x_hat_ = x_hat_minus + G * error;
  if (normalize_angle_) {
    x_hat_(0) = pnc::NormalizeAngle(x_hat_(0));
  }

  // Posterior Covariance Matrix
  P_ = (I_ - G * ECd_) * P_minus;

  // std::cout << "x_hat_: " << x_hat_ << std::endl;
  // std::cout << "P_: " << P_ << std::endl;

  // retrun disturbance
  return x_hat_(1);
}

void KalmanFilter::Reset(const double x0) {
  // initial states
  x_hat_ << x0, 0;

  // initial covariance matrix
  // P_ = P0_;
}

}  // namespace control
}  // namespace deepway
