/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/trajectory_analyzer.h"

#include "common/logger.h"

#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

// class TrajectoryANalyzerTest : public ::testing::Test {
//  public:
//   virtual void setUp() {}
// };

void SetTrajectory(const std::vector<double>& xs, const std::vector<double>& ys,
                   planning::ADCTrajectory* adc_trajectory) {
  for (size_t i = 0; i < xs.size(); ++i) {
    auto* point = adc_trajectory->add_trajectory_point();
    point->mutable_path_point()->set_x(xs[i]);
    point->mutable_path_point()->set_y(ys[i]);
  }
  adc_trajectory->mutable_header()->set_timestamp_sec(100);
}

void SetTrajectory(const std::vector<double>& xs, const std::vector<double>& ys,
                   const std::vector<double>& ss,
                   planning::ADCTrajectory* adc_trajectory) {
  for (size_t i = 0; i < xs.size(); ++i) {
    auto* point = adc_trajectory->add_trajectory_point();
    point->mutable_path_point()->set_x(xs[i]);
    point->mutable_path_point()->set_y(xs[i]);
    point->mutable_path_point()->set_s(ss[i]);
  }
}

void SetTrajectoryWithTime(const std::vector<double>& xs,
                           const std::vector<double>& ys,
                           const std::vector<double>& ts,
                           planning::ADCTrajectory* adc_trajectory) {
  for (size_t i = 0; i < xs.size(); ++i) {
    auto* point = adc_trajectory->add_trajectory_point();
    point->mutable_path_point()->set_x(xs[i]);
    point->mutable_path_point()->set_y(xs[i]);
    point->set_relative_time(ts[i]);
  }
  // adc_trajectory->mutable_header()->set_timestamp_sec(100);
}

TEST(TrajectoryAnalyzerTest, setADCTrajectory) {
  planning::ADCTrajectory adc_trajectory;
  std::vector<double> xs = {1, 1.1, 1.2, 1.3, 1.4};
  std::vector<double> ys = {1, 1.1, 1.2, 1.3, 1.4};
  SetTrajectory(xs, ys, &adc_trajectory);
  int traj_size = adc_trajectory.trajectory_point_size();
  EXPECT_EQ(traj_size, 5);
  for (int i = 0; i < traj_size; ++i) {
    EXPECT_EQ(adc_trajectory.trajectory_point(i).path_point().x(), xs[i]);
    EXPECT_EQ(adc_trajectory.trajectory_point(i).path_point().y(), ys[i]);
  }
}

TEST(TrajectoryAnalyzerTest, Constructor) {
  planning::ADCTrajectory adc_trajectory;
  std::vector<double> xs = {1, 1.1, 1.2, 1.3, 1.4};
  std::vector<double> ys = {1, 1.1, 1.2, 1.3, 1.4};
  SetTrajectory(xs, ys, &adc_trajectory);

  TrajectoryAnalyzer test;
  test.Update(&adc_trajectory);
  EXPECT_EQ(test.trajectory_points().size(), 5);

  int i = 0;
  for (auto& point : test.trajectory_points()) {
    EXPECT_EQ(xs[i], point.path_point().x());
    EXPECT_EQ(ys[i], point.path_point().y());
    ++i;
  }

  int traj_size = adc_trajectory.trajectory_point_size();
  EXPECT_EQ(traj_size, 5);
  for (int i = 0; i < traj_size; ++i) {
    EXPECT_EQ(adc_trajectory.trajectory_point(i).path_point().x(), xs[i]);
    EXPECT_EQ(adc_trajectory.trajectory_point(i).path_point().y(), ys[i]);
  }

  EXPECT_EQ(adc_trajectory.header().timestamp_sec(), 100);
}

TEST(TrajectoryAnalyzerTest, QueryMatchedTrajectoryPoint) {
  planning::ADCTrajectory adc_trajectory;
  std::vector<double> xs = {1, 1.1, 1.2, 1.3, 1.8};
  std::vector<double> ys = {1, 1.1, 1.2, 1.3, 1.8};
  std::vector<double> ss = {1, 1.1, 1.2, 1.3, 1.8};
  SetTrajectory(xs, ys, ss, &adc_trajectory);

  TrajectoryAnalyzer test;
  test.Update(&adc_trajectory);
  pnc::TrajectoryPoint point = test.QueryMatchedTrajectoryPoint(1.21, 1.21);
  EXPECT_NEAR(point.path_point().x(), 1.21, 1e-3);
  EXPECT_NEAR(point.path_point().y(), 1.21, 1e-3);

  point = test.QueryMatchedTrajectoryPoint(1.56, 1.50);
  EXPECT_NEAR(point.path_point().x(), 1.53, 1e-3);
  EXPECT_NEAR(point.path_point().y(), 1.53, 1e-3);
}

TEST(TrajectoryAnalyzerTest, ToTrajectoryFrame) {
  planning::ADCTrajectory adc_trajectory;
  std::vector<double> xs = {0.8, 0.9, 1.0, 1.1, 1.2};
  std::vector<double> ys = {0.0, 0.0, 0.0, 0, 0};
  SetTrajectory(xs, ys, &adc_trajectory);

  TrajectoryAnalyzer trajectory_analyzer;
  trajectory_analyzer.Update(&adc_trajectory);
  double x = 2.0;
  double y = 1.0;
  double theta = M_PI / 4.0;
  double v = 1.0;
  pnc::PathPoint ref_point;
  ref_point.set_x(1.0);
  ref_point.set_y(0.0);
  ref_point.set_theta(0.0);
  ref_point.set_s(1.0);

  double s = 0.0;
  double s_dot = 0.0;
  double d = 0.0;
  double d_dot = 0.0;
  trajectory_analyzer.ToTrajectoryFrame(x, y, theta, v, ref_point, &s, &s_dot,
                                        &d, &d_dot);

  EXPECT_NEAR(s, 2.0, 1e-6);
  EXPECT_NEAR(s_dot, 0.707, 1e-3);
  EXPECT_NEAR(d, 1, 1e-3);
  EXPECT_NEAR(d_dot, 0.707, 1e-3);
}

TEST(TrajectoryAnalyzerTest, QueryNearestPointByAbsoluteTimeInterpolation) {
  planning::ADCTrajectory adc_trajectory;
  std::vector<double> xs = {1.0, 1.1, 1.2, 1.3, 1.4};
  std::vector<double> ys = {1.0, 1.1, 1.2, 1.3, 1.4};
  std::vector<double> ts = {0.0, 0.1, 0.2, 0.3, 0.4};
  SetTrajectoryWithTime(xs, ys, ts, &adc_trajectory);

  double current_time = 0 - 2.0;
  adc_trajectory.mutable_header()->set_timestamp_sec(current_time);
  TrajectoryAnalyzer test;
  test.Update(&adc_trajectory);

  double time = 0 - 20.0;
  auto point = test.QueryNearestPointByAbsoluteTime(time);
  AINFO << "points1: " << point.second.ShortDebugString();
  EXPECT_NEAR(point.second.path_point().x(), 1.0, 1e-6);

  time = current_time + 50.0;
  point = test.QueryNearestPointByAbsoluteTime(time);
  AINFO << "points2: " << point.second.ShortDebugString();
  EXPECT_NEAR(point.second.path_point().x(), 1.4, 1e-6);

  time = current_time + 0.03;
  point = test.QueryNearestPointByAbsoluteTime(time);
  AINFO << "points3: " << point.second.ShortDebugString();
  EXPECT_NEAR(point.second.path_point().x(), 1.03, 1e-6);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
