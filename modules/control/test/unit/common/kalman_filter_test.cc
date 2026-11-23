/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include "common/kalman_filter.h"

namespace deepway {
namespace control {
namespace test {

TEST(KalmanFilterTest, UpdateBeforeInitReturnsZero) {
  KalmanFilter filter;
  Eigen::VectorXd y(1);
  Eigen::VectorXd u(1);
  y << 1.0;
  u << 0.0;
  EXPECT_DOUBLE_EQ(filter.Update(y, u), 0.0);
  EXPECT_EQ(filter.state().size(), 0);
  EXPECT_EQ(filter.error_covariance().size(), 0);
}

TEST(KalmanFilterTest, InitUpdateAndReset) {
  KalmanFilter filter;
  Eigen::MatrixXd A(1, 1);
  Eigen::MatrixXd B(1, 1);
  Eigen::MatrixXd C(1, 1);
  Eigen::MatrixXd D(1, 1);
  Eigen::MatrixXd Q(2, 2);
  Eigen::MatrixXd R(1, 1);
  Eigen::MatrixXd P(2, 2);
  A << 0.0;
  B << 1.0;
  C << 1.0;
  D << 0.0;
  Q << 0.01, 0.0,
       0.0, 0.01;
  R << 0.1;
  P << 1.0, 0.0,
       0.0, 1.0;

  filter.Init(2.0, 0.1, A, B, C, D, Q, R, P);
  EXPECT_EQ(filter.state().size(), 2);
  EXPECT_EQ(filter.error_covariance().rows(), 2);

  Eigen::VectorXd y(1);
  Eigen::VectorXd u(1);
  y << 2.5;
  u << 0.0;
  const double disturbance = filter.Update(y, u);
  EXPECT_TRUE(std::isfinite(disturbance));
  EXPECT_NEAR(filter.state()(0), 2.5, 0.1);

  filter.Reset(1.0);
  EXPECT_DOUBLE_EQ(filter.state()(0), 1.0);
  EXPECT_DOUBLE_EQ(filter.state()(1), 0.0);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
