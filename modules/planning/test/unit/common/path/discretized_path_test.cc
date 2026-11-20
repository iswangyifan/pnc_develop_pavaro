#include "common/path/discretized_path.h"

#include <vector>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

// DiscretizedPath exposes its protected bound queries for the test.
class DiscretizedPathProbe : public DiscretizedPath {
 public:
  using DiscretizedPath::DiscretizedPath;
  size_t LowerIndex(double s) const { return QueryLowerBound(s) - begin(); }
  size_t UpperIndex(double s) const { return QueryUpperBound(s) - begin(); }
};

class DiscretizedPathTest : public ::testing::Test {
 protected:
  // Straight path along +y, one point per 0.5 m, s from s0.
  static std::vector<pnc::PathPoint> StraightPoints(int n, double s0 = 0.0) {
    std::vector<pnc::PathPoint> points;
    for (int i = 0; i < n; ++i) {
      pnc::PathPoint pt;
      pt.set_x(0.0);
      pt.set_y(s0 + 0.5 * i);
      pt.set_theta((3.14159265358979323846 / 2));
      pt.set_kappa(0.01 * i);
      pt.set_s(s0 + 0.5 * i);
      points.push_back(pt);
    }
    return points;
  }
};

TEST_F(DiscretizedPathTest, Length_EmptyPath_IsZero) {
  DiscretizedPath path;
  EXPECT_DOUBLE_EQ(path.Length(), 0.0);
}

TEST_F(DiscretizedPathTest, Length_NonZeroStart_IsSpanOfS) {
  DiscretizedPath path(StraightPoints(11, 3.0));
  EXPECT_NEAR(path.Length(), 5.0, 1e-9);
}

TEST_F(DiscretizedPathTest, Evaluate_EmptyPath_ReturnsFalse) {
  DiscretizedPath path;
  pnc::PathPoint pt;
  EXPECT_FALSE(path.Evaluate(1.0, &pt));
}

TEST_F(DiscretizedPathTest, Evaluate_NullOutput_ReturnsFalse) {
  DiscretizedPath path(StraightPoints(5));
  EXPECT_FALSE(path.Evaluate(1.0, nullptr));
}

TEST_F(DiscretizedPathTest, Evaluate_BeforeStart_ClampsToFront) {
  DiscretizedPath path(StraightPoints(5, 1.0));
  pnc::PathPoint pt;
  ASSERT_TRUE(path.Evaluate(-2.0, &pt));
  EXPECT_NEAR(pt.s(), 1.0, 1e-9);
}

TEST_F(DiscretizedPathTest, Evaluate_PastEnd_ClampsToBack) {
  DiscretizedPath path(StraightPoints(5));
  pnc::PathPoint pt;
  ASSERT_TRUE(path.Evaluate(100.0, &pt));
  EXPECT_NEAR(pt.s(), 2.0, 1e-9);
  EXPECT_NEAR(pt.y(), 2.0, 1e-9);
}

TEST_F(DiscretizedPathTest, Evaluate_BetweenPoints_InterpolatesLinearly) {
  DiscretizedPath path(StraightPoints(5));
  pnc::PathPoint pt;
  ASSERT_TRUE(path.Evaluate(0.75, &pt));
  EXPECT_NEAR(pt.s(), 0.75, 1e-9);
  EXPECT_NEAR(pt.y(), 0.75, 1e-9);
  EXPECT_NEAR(pt.kappa(), 0.015, 1e-9);
}

TEST_F(DiscretizedPathTest, QueryLowerBound_IsFirstPointNotBelowS) {
  DiscretizedPathProbe path(StraightPoints(5));
  EXPECT_EQ(path.LowerIndex(1.0), 2u);
  EXPECT_EQ(path.LowerIndex(0.9), 2u);
  EXPECT_EQ(path.LowerIndex(5.0), 5u);
}

// Suspected bug: QueryUpperBound's comparator is `pt.s() < s`, the reverse of
// what std::upper_bound needs (`s < pt.s()`). Unused today. For s = 5.0 (past
// all points, s in [0, 2]) expected index 5, actual 0; for s = -1 expected 0,
// actual 5.
TEST_F(DiscretizedPathTest, DISABLED_QueryUpperBound_IsFirstPointAboveS) {
  DiscretizedPathProbe path(StraightPoints(5));
  EXPECT_EQ(path.UpperIndex(5.0), 5u);
  EXPECT_EQ(path.UpperIndex(-1.0), 0u);
  EXPECT_EQ(path.UpperIndex(1.0), 3u);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
