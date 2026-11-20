#include "common/speed/speed_data.h"

#include <vector>

#include "common/speed/speed_limit.h"
#include "common/speed/st_graph_data.h"
#include "common/speed/st_point.h"
#include "common/util/point_factory.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class SpeedDataTest : public ::testing::Test {
 protected:
  // Constant acceleration profile from v0, sampled every dt for n points.
  static SpeedData Profile(double v0, double a, double dt, int n) {
    SpeedData data;
    for (int i = 0; i < n; ++i) {
      const double t = i * dt;
      EXPECT_TRUE(data.AppendSpeedPoint(t, v0 * t + 0.5 * a * t * t,
                                        v0 + a * t, a, 0.0));
    }
    return data;
  }
};

TEST_F(SpeedDataTest, Ctor_UnsortedPoints_SortedByTime) {
  std::vector<pnc::SpeedPoint> points = {
      pnc::PointFactory::ToSpeedPoint(2.0, 2.0), pnc::PointFactory::ToSpeedPoint(0.0, 0.0),
      pnc::PointFactory::ToSpeedPoint(1.0, 1.0)};
  SpeedData data(points);
  ASSERT_EQ(data.size(), 3u);
  EXPECT_DOUBLE_EQ(data[0].t(), 0.0);
  EXPECT_DOUBLE_EQ(data[2].t(), 2.0);
}

TEST_F(SpeedDataTest, AppendSpeedPoint_NonIncreasingTime_Rejected) {
  SpeedData data;
  EXPECT_TRUE(data.AppendSpeedPoint(0.0, 0.0, 1.0, 0.0, 0.0));
  EXPECT_TRUE(data.AppendSpeedPoint(0.1, 0.1, 1.0, 0.0, 0.0));
  EXPECT_FALSE(data.AppendSpeedPoint(0.1, 0.2, 1.0, 0.0, 0.0));
  EXPECT_FALSE(data.AppendSpeedPoint(0.05, 0.2, 1.0, 0.0, 0.0));
  EXPECT_EQ(data.size(), 2u);
}

TEST_F(SpeedDataTest, TotalTimeAndLength_EmptyIsZero_OtherwiseSpan) {
  SpeedData empty;
  EXPECT_DOUBLE_EQ(empty.TotalTime(), 0.0);
  EXPECT_DOUBLE_EQ(empty.TotalLength(), 0.0);
  SpeedData data = Profile(10.0, 0.0, 0.1, 51);
  EXPECT_NEAR(data.TotalTime(), 5.0, 1e-9);
  EXPECT_NEAR(data.TotalLength(), 50.0, 1e-9);
}

TEST_F(SpeedDataTest, EvaluateByTime_TooFewPointsOrOutOfRange_ReturnsFalse) {
  pnc::SpeedPoint sp;
  SpeedData one;
  one.AppendSpeedPoint(0.0, 0.0, 1.0, 0.0, 0.0);
  EXPECT_FALSE(one.EvaluateByTime(0.0, &sp));
  SpeedData data = Profile(5.0, 0.0, 0.5, 5);
  EXPECT_FALSE(data.EvaluateByTime(-0.1, &sp));
  EXPECT_FALSE(data.EvaluateByTime(2.1, &sp));
}

TEST_F(SpeedDataTest, EvaluateByTime_InsideAndAtEnds) {
  SpeedData data = Profile(0.0, 2.0, 0.5, 5);  // s = t^2
  pnc::SpeedPoint sp;
  ASSERT_TRUE(data.EvaluateByTime(0.0, &sp));
  EXPECT_NEAR(sp.s(), 0.0, 1e-9);
  ASSERT_TRUE(data.EvaluateByTime(2.0, &sp));
  EXPECT_NEAR(sp.s(), 4.0, 1e-9);
  ASSERT_TRUE(data.EvaluateByTime(0.75, &sp));
  EXPECT_NEAR(sp.t(), 0.75, 1e-9);
  EXPECT_NEAR(sp.v(), 1.5, 1e-9);
  EXPECT_NEAR(sp.s(), 0.5 * (0.25 + 1.0), 1e-9);  // lerp between s(0.5) and s(1.0)
  EXPECT_NEAR(sp.a(), 2.0, 1e-9);
}

TEST_F(SpeedDataTest, EvaluateByS_InsideAndOutOfRange) {
  SpeedData data = Profile(10.0, 0.0, 0.1, 21);  // s = 10 t
  pnc::SpeedPoint sp;
  EXPECT_FALSE(data.EvaluateByS(-1.0, &sp));
  EXPECT_FALSE(data.EvaluateByS(21.0, &sp));
  ASSERT_TRUE(data.EvaluateByS(0.0, &sp));
  EXPECT_NEAR(sp.t(), 0.0, 1e-9);
  ASSERT_TRUE(data.EvaluateByS(20.0, &sp));
  EXPECT_NEAR(sp.t(), 2.0, 1e-9);
  ASSERT_TRUE(data.EvaluateByS(5.5, &sp));
  EXPECT_NEAR(sp.s(), 5.5, 1e-9);
  EXPECT_NEAR(sp.t(), 0.55, 1e-9);
  EXPECT_NEAR(sp.v(), 10.0, 1e-9);
  SpeedData single;
  single.AppendSpeedPoint(0.0, 0.0, 1.0, 0.0, 0.0);
  EXPECT_FALSE(single.EvaluateByS(0.0, &sp));
}

TEST_F(SpeedDataTest, DebugString_ReportsSize) {
  SpeedData data = Profile(1.0, 0.0, 0.1, 3);
  EXPECT_NE(data.DebugString().find("speed_data size: 3"), std::string::npos);
}

class SpeedLimitTest : public ::testing::Test {};

TEST_F(SpeedLimitTest, Append_DecreasingS_Ignored) {
  SpeedLimit limit;
  limit.AppendSpeedLimit(0.0, 20.0);
  limit.AppendSpeedLimit(10.0, 15.0);
  limit.AppendSpeedLimit(5.0, 30.0);
  ASSERT_EQ(limit.speed_limit_points().size(), 2u);
  EXPECT_DOUBLE_EQ(limit.speed_limit_points().back().second, 15.0);
}

TEST_F(SpeedLimitTest, Get_NeedsTwoPointsNonNullAndValidS) {
  SpeedLimit limit;
  double v = 0.0;
  limit.AppendSpeedLimit(0.0, 20.0);
  EXPECT_FALSE(limit.GetSpeedLimitByS(1.0, &v));
  limit.AppendSpeedLimit(10.0, 10.0);
  EXPECT_FALSE(limit.GetSpeedLimitByS(1.0, nullptr));
  EXPECT_FALSE(limit.GetSpeedLimitByS(-1.0, &v));
}

TEST_F(SpeedLimitTest, Get_OnPointsAndPastEnd) {
  SpeedLimit limit;
  limit.AppendSpeedLimit(0.0, 20.0);
  limit.AppendSpeedLimit(10.0, 10.0);
  limit.AppendSpeedLimit(20.0, 5.0);
  double v = 0.0;
  ASSERT_TRUE(limit.GetSpeedLimitByS(0.0, &v));
  EXPECT_DOUBLE_EQ(v, 20.0);
  ASSERT_TRUE(limit.GetSpeedLimitByS(10.0, &v));
  EXPECT_DOUBLE_EQ(v, 10.0);
  ASSERT_TRUE(limit.GetSpeedLimitByS(50.0, &v));
  EXPECT_DOUBLE_EQ(v, 5.0);
}

TEST_F(SpeedLimitTest, ClearAndDebugString) {
  SpeedLimit limit;
  limit.AppendSpeedLimit(0.0, 20.0);
  EXPECT_NE(limit.DebugString().find("speed_limit: 20"), std::string::npos);
  limit.Clear();
  EXPECT_TRUE(limit.speed_limit_points().empty());
}

TEST(StPointTest, SAndT_AreSwappedVec2dAxes) {
  STPoint p(12.0, 3.0);
  EXPECT_DOUBLE_EQ(p.s(), 12.0);
  EXPECT_DOUBLE_EQ(p.t(), 3.0);
  p.set_s(1.0);
  p.set_t(2.0);
  EXPECT_DOUBLE_EQ(p.s(), 1.0);
  EXPECT_DOUBLE_EQ(p.t(), 2.0);
  STPoint q{pnc::Vec2d(4.0, 5.0)};
  EXPECT_DOUBLE_EQ(q.t(), 4.0);
  EXPECT_DOUBLE_EQ(q.s(), 5.0);
}

TEST(StGraphDataTest, LoadData_StoresInputsAndMarksInitialized) {
  StGraphData data;
  EXPECT_FALSE(data.is_initialized());
  SpeedLimit limit;
  limit.AppendSpeedLimit(0.0, 20.0);
  limit.AppendSpeedLimit(10.0, 10.0);
  STBoundary boundary;
  pnc::TrajectoryPoint init;
  init.set_v(7.0);
  data.LoadData({&boundary}, init, limit, {"a", "b"}, 15.0, 80.0);
  EXPECT_TRUE(data.is_initialized());
  ASSERT_EQ(data.st_boundaries().size(), 1u);
  EXPECT_EQ(data.st_boundaries()[0], &boundary);
  EXPECT_DOUBLE_EQ(data.init_point().v(), 7.0);
  EXPECT_DOUBLE_EQ(data.cruise_speed(), 15.0);
  EXPECT_DOUBLE_EQ(data.path_length(), 80.0);
  EXPECT_EQ(data.obstacles_id_set().size(), 2u);
  EXPECT_EQ(data.speed_limit().speed_limit_points().size(), 2u);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
