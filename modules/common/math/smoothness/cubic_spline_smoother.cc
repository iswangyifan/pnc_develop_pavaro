#include "cubic_spline_smoother.h"

namespace deepway {
namespace pnc {

void CubicSplineSmoother::Init(
    const Eigen::VectorXd& x,
    const Eigen::VectorXd& y,
    double smooth,
    const Eigen::VectorXd& constraints,
    const Eigen::VectorXd& weight) {

  x_ = x;
  y_ = y;
  smooth_ = smooth;
  constraints_ = constraints;

  if (weight.size() == x.size())
    weight_ = weight;
  else
    weight_ = Eigen::VectorXd::Ones(x.size());

  const size_t n = x_.size() - 1;

  Eigen::VectorXd dx = x_.tail(n) - x_.head(n);
  Eigen::VectorXd rdx = dx.cwiseInverse();

  const size_t dim_constraints = constraints_.size();
  const size_t dim_lambda = n - 1 + dim_constraints;

  const size_t total_dim = 2 * (n + 1) + dim_lambda;

  std::vector<Eigen::Triplet<double>> triplets;
  triplets.reserve(20 * n);

  Eigen::VectorXd b = Eigen::VectorXd::Zero(total_dim);

  // weight block
  for (size_t i = 0; i <= n; ++i) {

    triplets.emplace_back(
        i, i,
        2.0 * smooth_ * weight_(i));

    b(i) = 2.0 * smooth_ * weight_(i) * y_(i);
  }

  // H block
  for (size_t i = 0; i <= n; ++i) {

    double val = dx(std::min(i, n - 1));

    if (i > 0)
      val += dx(i - 1);

    val /= 3.0;

    triplets.emplace_back(
        n + 1 + i,
        n + 1 + i,
        2.0 * (1.0 - smooth_) * val);

    if (i < n) {

      double v = 2.0 * (1.0 - smooth_) * dx(i) / 6.0;

      triplets.emplace_back(n + 1 + i, n + 1 + i + 1, v);
      triplets.emplace_back(n + 1 + i + 1, n + 1 + i, v);
    }
  }

  size_t row_offset = 2 * (n + 1);

  // spline continuity constraints
  for (size_t i = 0; i < n - 1; ++i) {

    // Q
    triplets.emplace_back(row_offset + i, i, -rdx(i));
    triplets.emplace_back(row_offset + i, i + 1, rdx(i) + rdx(i + 1));
    triplets.emplace_back(row_offset + i, i + 2, -rdx(i + 1));

    triplets.emplace_back(i, row_offset + i, -rdx(i));
    triplets.emplace_back(i + 1, row_offset + i, rdx(i) + rdx(i + 1));
    triplets.emplace_back(i + 2, row_offset + i, -rdx(i + 1));

    // R
    triplets.emplace_back(row_offset + i, n + 1 + i, dx(i) / 6.0);
    triplets.emplace_back(row_offset + i, n + 1 + i + 1, (dx(i) + dx(i + 1)) / 3.0);
    triplets.emplace_back(row_offset + i, n + 1 + i + 2, dx(i + 1) / 6.0);

    triplets.emplace_back(n + 1 + i, row_offset + i, dx(i) / 6.0);
    triplets.emplace_back(n + 1 + i + 1, row_offset + i, (dx(i) + dx(i + 1)) / 3.0);
    triplets.emplace_back(n + 1 + i + 2, row_offset + i, dx(i + 1) / 6.0);
  }

  // terminal constraints
  size_t row = n - 1;

  for (size_t i = 0; i < dim_constraints; ++i) {

    size_t r = row_offset + row;

    b(r) = constraints_(i);

    if (i == 0) {
      triplets.emplace_back(r, 0, -1.0);
      triplets.emplace_back(0, r, -1.0);
    }

    if (i == 3) {
      triplets.emplace_back(r, n, -1.0);
      triplets.emplace_back(n, r, -1.0);
    }

    row++;
  }

  Eigen::SparseMatrix<double> A(total_dim, total_dim);
  A.setFromTriplets(triplets.begin(), triplets.end());

  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;

  solver.compute(A);

  if (solver.info() != Eigen::Success)
    return;

  Eigen::VectorXd params = solver.solve(b);

  Eigen::VectorXd val_vec = params.head(n + 1);
  Eigen::VectorXd d2_vec = params.segment(n + 1, n + 1);

  Eigen::VectorXd d_vec(n);

  d_vec =
      (val_vec.tail(n) - val_vec.head(n)).cwiseProduct(rdx)
      - (d2_vec.tail(n) / 6.0 + d2_vec.head(n) / 3.0).cwiseProduct(dx);

  coef_ = Eigen::MatrixXd::Zero(n, 4);

  coef_.col(3) = val_vec.head(n);
  coef_.col(2) = d_vec;
  coef_.col(1) = 0.5 * d2_vec.head(n);
  coef_.col(0) =
      (d2_vec.tail(n) - d2_vec.head(n)).cwiseProduct(rdx) / 6.0;
}

size_t CubicSplineSmoother::CalPieceIndex(double x) {

  return FindInterpSecIndex(x_, 0, x_.size(), x);
}

size_t CubicSplineSmoother::FindInterpSecIndex(
    const Eigen::VectorXd& array,
    size_t idx_begin,
    size_t idx_end,
    double x) {

  size_t N = idx_end - idx_begin;

  if (N <= 2 || x < array(idx_begin))
    return idx_begin;

  if (x >= array(idx_end - 1))
    return idx_end - 2;

  size_t mid = idx_begin + (N >> 1);

  if (x >= array(mid))
    return FindInterpSecIndex(array, mid, idx_end, x);
  else
    return FindInterpSecIndex(array, idx_begin, mid + 1, x);
}

Eigen::Vector3d CubicSplineSmoother::Evaluate(
    double x,
    size_t piece_idx) {

  double x_loc = x - x_(piece_idx);

  const auto& coef = coef_.row(piece_idx);

  double y =
      ((coef(0) * x_loc + coef(1)) * x_loc + coef(2)) * x_loc + coef(3);

  double dy =
      (3.0 * coef(0) * x_loc + 2.0 * coef(1)) * x_loc + coef(2);

  double d2y =
      6.0 * coef(0) * x_loc + 2.0 * coef(1);

  return {y, dy, d2y};
}

double CubicSplineSmoother::Evaluate(double x) {

  size_t idx = CalPieceIndex(x);

  return Evaluate(x, idx)(0);
}

}
}