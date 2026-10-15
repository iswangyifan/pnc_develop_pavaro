/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "cubic_spline_smoother.h"
#include "common/logger/logger.h"
namespace deepway {
namespace pnc {

CubicSplineSmoother::CubicSplineSmoother() {
  smooth_ = 0.;
}

void CubicSplineSmoother::CalNodesConstraints(
    Eigen::MatrixXd* const R, Eigen::MatrixXd* const Q, 
    Eigen::VectorXd* const beta, Eigen::MatrixXd* const H) {
  size_t n = x_.size() - 1;
  size_t dim_constraints = constraints_.size();
  Eigen::VectorXd dx = x_.bottomRows(n) - x_.topRows(n);
  Eigen::VectorXd reciprocal_dx = dx.cwiseInverse();
  *R = Eigen::MatrixXd::Zero(n - 1 + dim_constraints, n + 1);
  
  for (size_t i = 0; i != n - 1; ++i) {
    (*R)(i, i) = dx(i) / 6.0;
    (*R)(i, i + 1) = (dx(i) + dx(i + 1)) / 3.0;
    (*R)(i, i + 2) = dx(i + 1) / 6.0;
  }

  *Q = Eigen::MatrixXd::Zero(n - 1 + dim_constraints, n + 1);
  for (size_t i = 0; i != n - 1; ++i) {
    (*Q)(i, i) = reciprocal_dx(i);
    (*Q)(i, i + 1) = -reciprocal_dx(i) - reciprocal_dx(i + 1);
    (*Q)(i, i + 2) = reciprocal_dx(i + 1);
  }

  *beta = Eigen::VectorXd::Zero(R->rows());

  // process terminal constraints
  size_t cur_row = n - 1;
  for (size_t i = 0; i < dim_constraints; ++i) {
    (*beta)(cur_row) = constraints_[i];
    switch (i) {
      case 0:
        (*Q)(cur_row, 0) = -1.0;
        break;
      case 1:
        (*R)(cur_row, 0) = -dx(0) / 3.0;
        (*R)(cur_row, 1) = -dx(0) / 6.0;
        (*Q)(cur_row, 0) = reciprocal_dx(0);
        (*Q)(cur_row, 1) = -reciprocal_dx(0);
        break;
      case 2:
        (*R)(cur_row, 0) = 1.0;
        break;
      case 3:
        (*Q)(cur_row, n) = -1.0;
        break;
      case 4:
        (*R)(cur_row, n - 1) = dx(n - 1) / 6.0;
        (*R)(cur_row, n) = dx(n - 1) / 3.0;
        (*Q)(cur_row, n - 1) = reciprocal_dx(n - 1);
        (*Q)(cur_row, n) = -reciprocal_dx(n - 1);
        break;
      case 5:
        (*R)(cur_row, n) = 1.0;
        break;
      default:
        break;
    }
    ++cur_row;
  }

  *H = Eigen::MatrixXd::Zero(n + 1, n + 1);
  for (size_t i = 0; i != n; ++i) {
    (*H)(i, i + 1) = dx(i) / 6.0;
    (*H)(i + 1, i) = dx(i) / 6.0;
    double a_ii = dx(i);
    if (i > 0) {
      a_ii += dx(i - 1);
    }
    (*H)(i, i) = a_ii / 3.0;
  }
  (*H)(n, n) = dx(n - 1) / 3.0;
}

bool CubicSplineSmoother::Init(
    const Eigen::VectorXd& x,
    const Eigen::VectorXd& y,
    const double smooth,
    const Eigen::VectorXd& constraints,
    const Eigen::VectorXd& weight) {
    
  typedef Eigen::SparseMatrix<double> SpaMat;
  x_ = x;
  y_ = y;
  smooth_ = smooth;
  weight_ = weight;

  constraints_ = constraints;
  if (weight_.size() != x_.size()) {
    weight_ = Eigen::VectorXd::Ones(x_.size());
  }
  size_t n = x_.size() - 1;
  Eigen::VectorXd dx = x_.bottomRows(n) - x_.topRows(n);
  Eigen::VectorXd reciprocal_dx = dx.cwiseInverse();
  Eigen::MatrixXd R, Q, H;
  Eigen::VectorXd beta;
  CalNodesConstraints(&R, &Q, &beta, &H);

  size_t dim_lmd = R.rows();
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(2 * n + 2 + dim_lmd, 2 * n + 2 + dim_lmd);
  A.block(0, 0, n + 1, n + 1) = 2.0 * smooth_ * weight_.asDiagonal();
  A.block(0, 2 * n + 2, n + 1, dim_lmd) = -Q.transpose();
  A.block(n + 1, n + 1, n + 1, n + 1) = 2.0 * (1.0 - smooth_) * H;
  A.block(n + 1, 2 * n + 2, n + 1, dim_lmd) = R.transpose();
  A.block(2 * n + 2, 0, dim_lmd, n + 1) = -Q;
  A.block(2 * n + 2, n + 1, dim_lmd, n + 1) = R;
  Eigen::VectorXd b = Eigen::VectorXd::Zero(A.rows());
  b.topRows(n + 1) = 2.0 * smooth_ * weight_.cwiseProduct(y_);
  b.bottomRows(beta.rows()) = beta;

  SpaMat spa_A = A.sparseView();
  Eigen::SparseLU<SpaMat> spa_solver;
  spa_solver.compute(spa_A);
  if (spa_solver.info() != 0) {
    AERROR << "map_mgr:cubic_spline:cubic_spline_decomposition failed";
    return false;
  }
  Eigen::VectorXd params = spa_solver.solve(b);

  Eigen::VectorXd val_vec = params.topRows(n + 1);
  Eigen::VectorXd d2_vec = params.block(n + 1, 0, n + 1, 1);
  Eigen::VectorXd d_vec(n);
  d_vec = (val_vec.bottomRows(n) - val_vec.topRows(n)).cwiseProduct(reciprocal_dx) -
      (d2_vec.bottomRows(n) / 6.0 + d2_vec.topRows(n) / 3.0).cwiseProduct(dx);
  coef_ = Eigen::MatrixXd::Zero(n, 4);
  coef_.col(3) = val_vec.topRows(n);
  coef_.col(2) = d_vec.topRows(n);
  coef_.col(1) = 0.5 * d2_vec.topRows(n);
  coef_.col(0) = (d2_vec.bottomRows(n) - d2_vec.topRows(n)).cwiseProduct(reciprocal_dx) / 6.0;
  return true;
}

size_t CubicSplineSmoother::CalPieceIndex(const double x) {
  return FindInterpSecIndex(x_, 0, x_.size(), x);
}

size_t CubicSplineSmoother::FindInterpSecIndex(
    const Eigen::VectorXd& array, const size_t idx_begin, 
    const size_t idx_end, const double x) {
  size_t idx = 0;
  size_t N = idx_end - idx_begin;
  if (N <= 2 || x < array[idx_begin]) {
    idx = idx_begin;
  } else if (x >= array[idx_end - 1]) {
    idx = idx_end - 2;
  } else {
    size_t idx_middle = idx_begin + (N >> 1);  // floor(N/2);
    if (x >= array[idx_middle]) {
      idx = FindInterpSecIndex(array, idx_middle, idx_end, x);
    } else {
      idx = FindInterpSecIndex(array, idx_begin, idx_middle + 1, x);
    }
  }
  return idx;
}

Eigen::Vector3d CubicSplineSmoother::Evaluate(const double x, const size_t piece_idx) {
  double x_loc = x - x_(piece_idx);
  Eigen::VectorXd coef = coef_.row(piece_idx);
  double y = coef(0);
  for (int i = 1; i != coef.size(); ++i) {
    y = y * x_loc + coef(i);
  }
  double dy = 3.0 * coef(0) * x_loc * x_loc + 2.0 * coef(1) * x_loc + coef(2);
  double d2y = 6.0 * coef(0) * x_loc + 2.0 * coef(1);
  Eigen::Vector3d val_dif1_dif2{y, dy, d2y};
  return val_dif1_dif2;
}

double CubicSplineSmoother::Evaluate(const double x) {
  size_t piece_idx = CalPieceIndex(x);
  Eigen::Vector3d y_dy_d2y = Evaluate(x, piece_idx);
  return y_dy_d2y(0);
}

}  // namespace pnc
}  // namespace deepway
