#pragma once

#include <Eigen/Dense>
#include <Eigen/Sparse>

namespace deepway {
namespace pnc {

class CubicSplineSmoother {
 public:

  CubicSplineSmoother() = default;

  void Init(
      const Eigen::VectorXd& x,
      const Eigen::VectorXd& y,
      double smooth,
      const Eigen::VectorXd& constraints = Eigen::VectorXd(),
      const Eigen::VectorXd& weight = Eigen::VectorXd());

  double Evaluate(double x);

  Eigen::Vector3d Evaluate(double x, size_t piece_idx);

  size_t CalPieceIndex(double x);

  const Eigen::MatrixXd& coefs() const { return coef_; }

 private:

  size_t FindInterpSecIndex(
      const Eigen::VectorXd& array,
      size_t idx_begin,
      size_t idx_end,
      double x);

  Eigen::MatrixXd coef_;

  Eigen::VectorXd x_;
  Eigen::VectorXd y_;
  Eigen::VectorXd weight_;

  double smooth_{0.0};

  Eigen::VectorXd constraints_;
};

}  
}