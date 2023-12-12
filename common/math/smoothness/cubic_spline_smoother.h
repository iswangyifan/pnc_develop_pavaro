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
  void Init(
      const Eigen::VectorXd& x,
      const Eigen::VectorXd& y,
      const double smooth,
      const Eigen::VectorXd& constraints = Eigen::VectorXd(),
      const Eigen::VectorXd& weight = Eigen::VectorXd());
  
  const Eigen::MatrixXd& coefs() const {
    return coef_;
  }

  Eigen::Vector3d Evaluate(const double x, const size_t piece_index);
  double Evaluate(const double x);
  size_t CalPieceIndex(const double x);

 private:
  void CalNodesConstraints(Eigen::MatrixXd* const R, Eigen::MatrixXd* const Q, 
                           Eigen::VectorXd* const beta, Eigen::MatrixXd* const H);
  size_t FindInterpSecIndex(const Eigen::VectorXd& array, const size_t idx_begin, 
                            const size_t idx_end, const double x);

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
