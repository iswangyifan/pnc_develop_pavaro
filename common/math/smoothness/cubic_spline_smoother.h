/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Sparse>
namespace deepway {
namespace pnc {

class CubicSplineSmoother {
 public:
  CubicSplineSmoother();
  void init(
      const Eigen::VectorXd& x,
      const Eigen::VectorXd& y,
      double smooth,
      const Eigen::VectorXd& constraints = Eigen::VectorXd(),
      const Eigen::VectorXd& weight = Eigen::VectorXd());
  
  const Eigen::MatrixXd& coefs() const {
    return coef_;
  }

  Eigen::Vector3d Evaluate(double x, size_t piece_index);
  double Evaluate(double x);
  size_t CalPieceIndex(double x);

 private:
  void cal_nodes_constraints(Eigen::MatrixXd& R, Eigen::MatrixXd& Q, 
                             Eigen::VectorXd& beta, Eigen::MatrixXd& H);
  size_t FindInterpSecIndex(Eigen::VectorXd& array, size_t idx_begin, 
                            size_t idx_end, double x);

  // polynomials' coefficients
  // i-th section polynomial: coef_(i, 0) * (x - x_i)^3 + coef_(i, 1) * (x - x_i)^2
  // + coef_(i, 2) * (x - x_i) + coef_(i, 3)
  Eigen::MatrixXd coef_;
  Eigen::VectorXd x_;            // interpolation knots
  Eigen::VectorXd y_;            // function value at interpolation knots
  Eigen::VectorXd weight_;       // weight at interpolation knots
  double smooth_;                // smooth parameter[0, 1], 0: smoothest, 1: most accuracy
  Eigen::VectorXd constraints_; // terminal constraints
};

}  // namespace pnc
}  // namespace deepway
