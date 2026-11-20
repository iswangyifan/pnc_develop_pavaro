#include "common/trajectory/discretized_trajectory.h"

#include <vector>

#include "common/trajectory/publishable_trajectory.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class TrajectoryTest : public ::testing::Test {
 protected:
  // Straight trajectory along +x at 10 m/s, point i at t = t0 + 0.5 i.
  static std::vector<pnc::TrajectoryPoint> Points(int n, double t0 = 0.0) {
    std::vector<pnc::TrajectoryPoint> points;
    for (int i = 0; i < n; ++i) {
      points.push_back(Point(t0 + 0.5 * i));
    }
    return points;
  }

  static pnc::TrajectoryPoint Point(double t) {
    pnc::TrajectoryPoint tp;
    tp.set_relative_time(t);
    tp.set_v(10.0);
    tp.set_a(0.0);
    tp.mutable_path_point()->set_x(10.0 * t);
    tp.mutable_path_point()->set_y(0.0);
    tp.mutable_path_point()->set_s(10.0 * t);
    return tp;
  }
};

TEST_F(TrajectoryTest, Construct_FromProtoAndVector_CopiesPoints) {
  ADCTrajectory pb;
  for (const auto& p : Points(4)) {
    pb.add_trajectory_point()->CopyFrom(p);
  }
  DiscretizedTrajectory from_pb(pb);
  DiscretizedTrajectory from_vec(Points(4));
  EXPECT_EQ(from_pb.NumOfPoints(), 4u);
  EXPECT_EQ(from_vec.NumOfPoints(), 4u);
  EXPECT_DOUBLE_EQ(from_pb.TrajectoryPointAt(3).relative_time(), 1.5);
  EXPECT_TRUE(DiscretizedTrajectory(ADCTrajectory()).empty());
  EXPECT_TRUE(DiscretizedTrajectory(std::vector<pnc::TrajectoryPoint>()).empty());
}

TEST_F(TrajectoryTest, Lengths_EmptyIsZero_OtherwiseSpan) {
  DiscretizedTrajectory empty;
  EXPECT_DOUBLE_EQ(empty.GetTemporalLength(), 0.0);
  EXPECT_DOUBLE_EQ(empty.GetSptialLength(), 0.0);
  DiscretizedTrajectory traj(Points(5, 1.0));
  EXPECT_NEAR(traj.GetTemporalLength(), 2.0, 1e-9);
  EXPECT_NEAR(traj.GetSptialLength(), 20.0, 1e-9);
}

TEST_F(TrajectoryTest, StartPoint_EmptyGivesDefault_OtherwiseFront) {
  DiscretizedTrajectory empty;
  EXPECT_FALSE(empty.StartPoint().has_path_point());
  DiscretizedTrajectory traj(Points(3, 2.0));
  EXPECT_DOUBLE_EQ(traj.StartPoint().relative_time(), 2.0);
}

TEST_F(TrajectoryTest, Evaluate_ClampsAtEndsAndInterpolatesInside) {
  DiscretizedTrajectory traj(Points(5));
  EXPECT_DOUBLE_EQ(traj.Evaluate(-1.0).relative_time(), 0.0);
  EXPECT_DOUBLE_EQ(traj.Evaluate(9.0).relative_time(), 2.0);
  const auto mid = traj.Evaluate(0.75);
  EXPECT_NEAR(mid.relative_time(), 0.75, 1e-9);
  EXPECT_NEAR(mid.path_point().x(), 7.5, 1e-9);
  EXPECT_NEAR(mid.v(), 10.0, 1e-9);
}

TEST_F(TrajectoryTest, QueryLowerBoundPoint_Cases) {
  DiscretizedTrajectory traj(Points(5));
  size_t index = 99;
  EXPECT_FALSE(DiscretizedTrajectory().QueryLowerBoundPoint(0.0, &index));
  EXPECT_FALSE(traj.QueryLowerBoundPoint(0.0, nullptr));
  ASSERT_TRUE(traj.QueryLowerBoundPoint(0.6, &index));
  EXPECT_EQ(index, 2u);
  ASSERT_TRUE(traj.QueryLowerBoundPoint(1.0, &index));
  EXPECT_EQ(index, 2u);
  // Within epsilon below a sample still picks that sample.
  ASSERT_TRUE(traj.QueryLowerBoundPoint(1.0 + 5e-6, &index));
  EXPECT_EQ(index, 2u);
  ASSERT_TRUE(traj.QueryLowerBoundPoint(50.0, &index));
  EXPECT_EQ(index, 4u);
}

TEST_F(TrajectoryTest, QueryNearestPoint_PicksClosestInXY) {
  DiscretizedTrajectory traj(Points(5));
  EXPECT_EQ(traj.QueryNearestPoint(pnc::Vec2d(14.0, 3.0)), 3u);
  EXPECT_EQ(traj.QueryNearestPoint(pnc::Vec2d(-5.0, 0.0)), 0u);
  EXPECT_EQ(DiscretizedTrajectory().QueryNearestPoint(pnc::Vec2d(0.0, 0.0)), 0u);
}

TEST_F(TrajectoryTest, Append_RequiresStrictlyLaterTime) {
  DiscretizedTrajectory traj;
  EXPECT_TRUE(traj.AppendTrajectoryPoint(Point(0.0)));
  EXPECT_FALSE(traj.AppendTrajectoryPoint(Point(0.0)));
  EXPECT_TRUE(traj.AppendTrajectoryPoint(Point(0.5)));
  EXPECT_FALSE(traj.AppendTrajectoryPoints(Points(2, 0.5)));
  EXPECT_TRUE(traj.AppendTrajectoryPoints(Points(2, 1.0)));
  EXPECT_EQ(traj.NumOfPoints(), 4u);
}

TEST_F(TrajectoryTest, Prepend_RequiresStrictlyEarlierTime) {
  DiscretizedTrajectory traj(Points(3, 1.0));
  EXPECT_FALSE(traj.PrependTrajectoryPoint(Point(1.0)));
  EXPECT_TRUE(traj.PrependTrajectoryPoint(Point(0.5)));
  EXPECT_FALSE(traj.PrependTrajectoryPoints(Points(2, 0.0)));  // ends at 0.5
  EXPECT_TRUE(traj.PrependTrajectoryPoints(Points(2, -0.5)));
  EXPECT_EQ(traj.NumOfPoints(), 6u);
  EXPECT_DOUBLE_EQ(traj.front().relative_time(), -0.5);
  // A single point is not order-checked against the head (as implemented).
  EXPECT_TRUE(DiscretizedTrajectory().PrependTrajectoryPoints(Points(2)));
}

TEST_F(TrajectoryTest, SetPointsClearAndUpdateRelativeTime) {
  DiscretizedTrajectory traj;
  traj.set_trajectory_points(Points(3));
  ASSERT_EQ(traj.NumOfPoints(), 3u);
  traj.UpdateRelativeTime(-0.2);
  EXPECT_NEAR(traj.front().relative_time(), -0.2, 1e-12);
  EXPECT_NEAR(traj.back().relative_time(), 0.8, 1e-12);
  traj.Clear();
  EXPECT_TRUE(traj.empty());
}

TEST_F(TrajectoryTest, Publishable_ProtoRoundTrip) {
  DiscretizedTrajectory traj(Points(5));
  PublishableTrajectory pub(123.5, traj);
  EXPECT_DOUBLE_EQ(pub.header_time(), 123.5);
  ADCTrajectory pb;
  ASSERT_TRUE(pub.PopulateTrajectoryProtobuf(&pb));
  EXPECT_EQ(pb.trajectory_point_size(), 5);
  EXPECT_DOUBLE_EQ(pb.header().timestamp_sec(), 123.5);
  EXPECT_NEAR(pb.total_path_length(), 20.0, 1e-9);
  EXPECT_NEAR(pb.total_path_time(), 2.0, 1e-9);

  PublishableTrajectory back(pb);
  EXPECT_DOUBLE_EQ(back.header_time(), 123.5);
  EXPECT_EQ(back.NumOfPoints(), 5u);
  back.set_header_time(7.0);
  EXPECT_DOUBLE_EQ(back.header_time(), 7.0);
}

TEST_F(TrajectoryTest, Publishable_NullOutputFails_EmptyKeepsTotalsUnset) {
  PublishableTrajectory pub;
  EXPECT_FALSE(pub.PopulateTrajectoryProtobuf(nullptr));
  ADCTrajectory pb;
  ASSERT_TRUE(pub.PopulateTrajectoryProtobuf(&pb));
  EXPECT_EQ(pb.trajectory_point_size(), 0);
  EXPECT_FALSE(pb.has_total_path_length());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
