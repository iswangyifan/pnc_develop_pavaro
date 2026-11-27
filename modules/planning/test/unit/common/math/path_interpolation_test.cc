#include <cmath>
#include <limits>
#include <vector>

#include "common/math/linear_interpolation.h"
#include "common/math/path_matcher.h"
#include "gtest/gtest.h"

namespace deepway {
namespace pnc {
namespace {

PathPoint MakePoint(
    double x, double y, double s, double theta = 0.0, double kappa = 0.0,
    double dkappa = 0.0, double ddkappa = 0.0,
    double theta_sub = std::numeric_limits<double>::quiet_NaN()) {
  PathPoint pt;
  pt.set_x(x);
  pt.set_y(y);
  pt.set_s(s);
  pt.set_theta(theta);
  pt.set_theta_sub(std::isfinite(theta_sub) ? theta_sub : theta);
  pt.set_kappa(kappa);
  pt.set_dkappa(dkappa);
  pt.set_ddkappa(ddkappa);
  return pt;
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();

}  // namespace

TEST(PathInterpolationTest, Interpolate_EndStation_IgnoresNaNFirstPoint) {
  PathPoint p0 = MakePoint(kNaN, kNaN, 20.0, 2.0, 0.01, kNaN, kNaN);
  PathPoint p1 = MakePoint(12.0, 7.0, 22.0, 2.2, 0.012, 0.07, 0.03);

  PathPoint p = Interpolate(p0, p1, 22.0);

  EXPECT_DOUBLE_EQ(p.s(), 22.0);
  EXPECT_DOUBLE_EQ(p.x(), 12.0);
  EXPECT_DOUBLE_EQ(p.y(), 7.0);
  EXPECT_DOUBLE_EQ(p.dkappa(), 0.07);
  EXPECT_DOUBLE_EQ(p.ddkappa(), 0.03);
}

TEST(PathInterpolationTest, Interpolate_StartStation_IgnoresNaNSecondPoint) {
  PathPoint p0 = MakePoint(10.0, 8.0, 20.0, 2.0, 0.01, 0.05, 0.04);
  PathPoint p1 = MakePoint(kNaN, kNaN, 22.0, 2.2, 0.012, kNaN, kNaN);

  PathPoint p = Interpolate(p0, p1, 20.0);

  EXPECT_DOUBLE_EQ(p.s(), 20.0);
  EXPECT_DOUBLE_EQ(p.x(), 10.0);
  EXPECT_DOUBLE_EQ(p.dkappa(), 0.05);
  EXPECT_DOUBLE_EQ(p.ddkappa(), 0.04);
}

TEST(PathInterpolationTest, Interpolate_DuplicateStation_NoNaN) {
  PathPoint p0 = MakePoint(10.0, 8.0, 20.0, 2.0, 0.01, 0.05, 0.04);
  PathPoint p1 = MakePoint(12.0, 7.0, 20.0, 2.2, 0.012, 0.07, 0.03);

  PathPoint p = Interpolate(p0, p1, 20.0);
  EXPECT_DOUBLE_EQ(p.s(), 20.0);
  EXPECT_TRUE(std::isfinite(p.dkappa()));
  EXPECT_TRUE(std::isfinite(p.ddkappa()));

  // A non-finite query keeps a finite station as well.
  PathPoint non_finite = Interpolate(p0, p1, kNaN);
  EXPECT_DOUBLE_EQ(non_finite.s(), 20.0);
  EXPECT_TRUE(std::isfinite(non_finite.dkappa()));
}

TEST(PathInterpolationTest, Interpolate_ExtrapolationPreserved) {
  PathPoint p0 = MakePoint(10.0, 8.0, 20.0, 2.0, 0.01, 0.05, 0.04);
  PathPoint p1 = MakePoint(12.0, 7.0, 22.0, 2.2, 0.012, 0.07, 0.03);

  PathPoint beyond = Interpolate(p0, p1, 23.0);  // r = 1.5
  EXPECT_NEAR(beyond.x(), 13.0, 1e-12);
  EXPECT_NEAR(beyond.dkappa(), 0.08, 1e-12);

  PathPoint before = Interpolate(p0, p1, 18.0);  // r = -1.0
  EXPECT_NEAR(before.x(), 8.0, 1e-12);
  EXPECT_NEAR(before.dkappa(), 0.03, 1e-12);
}

TEST(PathInterpolationTest, PathMatcher_ProjectionBeyondSegment_Extrapolates) {
  std::vector<PathPoint> line = {MakePoint(0.0, 0.0, 0.0),
                                 MakePoint(10.0, 0.0, 10.0)};

  PathPoint beyond = PathMatcher::MatchToPath(line, 12.0, 0.0);
  EXPECT_NEAR(beyond.s(), 12.0, 1e-9);
  EXPECT_NEAR(beyond.x(), 12.0, 1e-9);

  PathPoint before = PathMatcher::MatchToPath(line, -2.0, 0.0);
  EXPECT_NEAR(before.s(), -2.0, 1e-9);
  EXPECT_NEAR(before.x(), -2.0, 1e-9);
}

TEST(PathInterpolationTest, Interpolate_MidStation_Unchanged) {
  PathPoint p0 = MakePoint(10.0, 8.0, 20.0, 2.0, 0.01, 0.05, 0.04, 2.5);
  PathPoint p1 = MakePoint(12.0, 7.0, 22.0, 2.2, 0.012, 0.07, 0.03, 2.7);

  PathPoint p = Interpolate(p0, p1, 21.0);

  EXPECT_NEAR(p.x(), 11.0, 1e-12);
  EXPECT_NEAR(p.y(), 7.5, 1e-12);
  EXPECT_NEAR(p.theta(), 2.1, 1e-12);
  EXPECT_NEAR(p.kappa(), 0.011, 1e-12);
  EXPECT_NEAR(p.dkappa(), 0.06, 1e-12);
  EXPECT_NEAR(p.ddkappa(), 0.035, 1e-12);
  EXPECT_NEAR(p.s(), 21.0, 1e-12);
  EXPECT_NEAR(p.theta_sub(), 2.6, 1e-12);
}

TEST(PathInterpolationTest, Interpolate_EndStation_NormalizesHeading) {
  PathPoint p0 = MakePoint(10.0, 8.0, 20.0, 2.0);
  PathPoint p1 = MakePoint(12.0, 7.0, 22.0, M_PI);

  PathPoint p = Interpolate(p0, p1, 22.0);

  EXPECT_NEAR(p.theta(), -M_PI, 1e-12);
  EXPECT_NEAR(p.theta_sub(), -M_PI, 1e-12);
}

}  // namespace pnc
}  // namespace deepway