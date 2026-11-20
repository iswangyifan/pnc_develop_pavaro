#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "common/math/box2d.h"
#include "gtest/gtest.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

namespace deepway {
namespace planning {
namespace test {

class ForwardSimulationUtilTest : public ::testing::Test {
 protected:
  // Ego: 4 x 2 box at origin heading +x.
  static pnc::Box2d Ego() { return pnc::Box2d(pnc::Vec2d(0.0, 0.0), 0.0, 4.0, 2.0); }
  static pnc::Box2d BoxAt(double x, double y, double heading = 0.0, double length = 4.0, double width = 2.0) {
    return pnc::Box2d(pnc::Vec2d(x, y), heading, length, width);
  }
  // Polyline through the given (x, y), s accumulated.
  static std::vector<pnc::PathPoint> Path(const std::vector<std::pair<double, double>>& xy) {
    std::vector<pnc::PathPoint> path;
    double s = 0.0;
    for (size_t i = 0; i < xy.size(); ++i) {
      if (i > 0) s += std::hypot(xy[i].first - xy[i - 1].first, xy[i].second - xy[i - 1].second);
      pnc::PathPoint p;
      p.set_x(xy[i].first);
      p.set_y(xy[i].second);
      p.set_s(s);
      const size_t j = i + 1 < xy.size() ? i + 1 : i;
      const size_t k = i + 1 < xy.size() ? i : i - 1;
      p.set_theta(std::atan2(xy[j].second - xy[k].second, xy[j].first - xy[k].first));
      path.push_back(p);
    }
    return path;
  }
  static double PolygonArea(const std::vector<pnc::Vec2d>& poly) {
    double a = 0.0;
    for (size_t i = 0; i < poly.size(); ++i) {
      const auto& p = poly[i];
      const auto& q = poly[(i + 1) % poly.size()];
      a += p.x() * q.y() - q.x() * p.y();
    }
    return std::fabs(a) * 0.5;
  }
  static bool InBox(const pnc::Box2d& box, const pnc::Vec2d& p) {
    const double dx = p.x() - box.center_x();
    const double dy = p.y() - box.center_y();
    const double c = std::cos(box.heading()), s = std::sin(box.heading());
    return std::fabs(dx * c + dy * s) <= box.half_length() && std::fabs(-dx * s + dy * c) <= box.half_width();
  }
  // Monte-Carlo overlap area of two boxes as an independent reference.
  static double SampledOverlapArea(const pnc::Box2d& a, const pnc::Box2d& b) {
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> ux(a.min_x(), a.max_x());
    std::uniform_real_distribution<double> uy(a.min_y(), a.max_y());
    const int n = 200000;
    int hit = 0;
    for (int i = 0; i < n; ++i) {
      const pnc::Vec2d p(ux(rng), uy(rng));
      if (InBox(a, p) && InBox(b, p)) ++hit;
    }
    return (a.max_x() - a.min_x()) * (a.max_y() - a.min_y()) * hit / n;
  }
};

TEST_F(ForwardSimulationUtilTest, FrontDistance_DirectlyAhead) {
  EXPECT_NEAR(FrontDistanceAlongHeading(Ego(), BoxAt(10.0, 0.0)), 6.0, 1e-9);
}

TEST_F(ForwardSimulationUtilTest, FrontDistance_LateralOffsetStillMeasured) {
  // Ray misses; corner projection still gives the longitudinal gap.
  EXPECT_NEAR(FrontDistanceAlongHeading(Ego(), BoxAt(10.0, 5.0)), 6.0, 1e-9);
}

TEST_F(ForwardSimulationUtilTest, FrontDistance_BehindIsInfinite) {
  EXPECT_TRUE(std::isinf(FrontDistanceAlongHeading(Ego(), BoxAt(-10.0, 0.0))));
}

TEST_F(ForwardSimulationUtilTest, FrontDistance_RotatedEgo) {
  const double h = M_PI / 3.0;
  const pnc::Box2d ego(pnc::Vec2d(0.0, 0.0), h, 4.0, 2.0);
  const pnc::Box2d obs(pnc::Vec2d(10.0 * std::cos(h), 10.0 * std::sin(h)), h, 4.0, 2.0);
  EXPECT_NEAR(FrontDistanceAlongHeading(ego, obs), 6.0, 1e-9);
}

TEST_F(ForwardSimulationUtilTest, AheadOfEgoRear_Threshold) {
  // Ego rear edge at x = -2; obstacle front at -5 + 2 = -3 -> not ahead.
  EXPECT_FALSE(IsObstacleAheadOfEgoRear(BoxAt(-5.0, 3.5), Ego()));
  // Obstacle front at x = 1 -> 3 m ahead of ego rear.
  EXPECT_TRUE(IsObstacleAheadOfEgoRear(BoxAt(-1.0, 3.5), Ego()));
  EXPECT_FALSE(IsObstacleAheadOfEgoRear(BoxAt(-1.0, 3.5), Ego(), 3.5));
}

TEST_F(ForwardSimulationUtilTest, InFront_SameLaneAhead) {
  EXPECT_TRUE(IsObstacleInFront(Ego(), BoxAt(10.0, 0.5)));
  EXPECT_FALSE(IsObstacleInFront(Ego(), BoxAt(-10.0, 0.0))) << "behind";
  EXPECT_FALSE(IsObstacleInFront(Ego(), BoxAt(10.0, 3.5))) << "next lane";
}

TEST_F(ForwardSimulationUtilTest, InFront_ToleranceWidensLateralBand) {
  // Obstacle inner edge at 2.0 - 0.5 = 1.5 m; ego half width 1.0.
  const auto obs = BoxAt(10.0, 2.0, 0.0, 4.0, 1.0);
  EXPECT_FALSE(IsObstacleInFront(Ego(), obs, 0.0));
  EXPECT_TRUE(IsObstacleInFront(Ego(), obs, 0.6));
}

TEST_F(ForwardSimulationUtilTest, InFront_StraddlingWideObstacle) {
  // Crossing truck wider than ego: no corner within the ego band, but it spans both sides.
  const auto obs = BoxAt(10.0, 0.0, M_PI / 2.0, 8.0, 2.0);
  EXPECT_TRUE(IsObstacleInFront(Ego(), obs));
  EXPECT_TRUE(IsObstacleInFrontOfCenter(Ego(), obs));
}

TEST_F(ForwardSimulationUtilTest, InFront_NeedsPastFrontEdgeButOfCenterOnlyPastCenter) {
  // Obstacle front at x = 1.5: past ego centre (0), not past ego front (2).
  const auto obs = BoxAt(-0.5, 0.3);
  EXPECT_FALSE(IsObstacleInFront(Ego(), obs));
  EXPECT_TRUE(IsObstacleInFrontOfCenter(Ego(), obs));
  EXPECT_FALSE(IsObstacleInFrontOfCenter(Ego(), BoxAt(-5.0, 0.0)));
  EXPECT_FALSE(IsObstacleInFrontOfCenter(Ego(), BoxAt(5.0, 4.0)));
  EXPECT_TRUE(IsObstacleInFrontOfCenter(Ego(), BoxAt(5.0, 2.0, 0.0, 4.0, 1.0), 0.6));
}

TEST_F(ForwardSimulationUtilTest, Ahead_IgnoresLateral) {
  EXPECT_TRUE(IsObstacleAhead(Ego(), BoxAt(10.0, 20.0)));
  EXPECT_FALSE(IsObstacleAhead(Ego(), BoxAt(-3.0, 0.0)));
}

TEST_F(ForwardSimulationUtilTest, OverlapPolygon_DisjointReturnsFalse) {
  std::vector<pnc::Vec2d> poly{pnc::Vec2d(1, 1)};
  EXPECT_FALSE(BoxOverlapPolygon(Ego(), BoxAt(10.0, 0.0), &poly));
  EXPECT_EQ(poly.size(), 1u) << "output untouched when no overlap";
}

TEST_F(ForwardSimulationUtilTest, OverlapPolygon_AxisAlignedArea) {
  std::vector<pnc::Vec2d> poly;
  ASSERT_TRUE(BoxOverlapPolygon(Ego(), BoxAt(3.0, 0.5), &poly));
  // x in [1, 2], y in [-0.5, 1].
  EXPECT_NEAR(PolygonArea(poly), 1.0 * 1.5, 1e-9);
}

TEST_F(ForwardSimulationUtilTest, OverlapPolygon_RandomBoxesMatchSampledArea) {
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> pos(-3.0, 3.0);
  std::uniform_real_distribution<double> ang(-M_PI, M_PI);
  std::uniform_real_distribution<double> len(1.0, 6.0);
  int checked = 0;
  for (int i = 0; i < 40; ++i) {
    const pnc::Box2d a(pnc::Vec2d(pos(rng), pos(rng)), ang(rng), len(rng), len(rng));
    const pnc::Box2d b(pnc::Vec2d(pos(rng), pos(rng)), ang(rng), len(rng), len(rng));
    std::vector<pnc::Vec2d> poly;
    const bool has = BoxOverlapPolygon(a, b, &poly);
    const double ref = SampledOverlapArea(a, b);
    if (!has) {
      EXPECT_LT(ref, 0.05) << i;
      continue;
    }
    ++checked;
    EXPECT_NEAR(PolygonArea(poly), ref, 0.03 * a.length() * a.width() + 0.02) << i;
  }
  EXPECT_GT(checked, 10);
}

TEST_F(ForwardSimulationUtilTest, ProjectPoint_TooShortPath) {
  double s = 0, l = 0, h = 0;
  EXPECT_FALSE(ProjectPointOnPath(Path({{0, 0}}), pnc::Vec2d(1, 1), &s, &l, &h));
}

TEST_F(ForwardSimulationUtilTest, ProjectPoint_LeftPositiveRightNegative) {
  const auto path = Path({{0, 0}, {10, 0}, {10, 10}});
  double s = 0, l = 0, h = 0;
  ASSERT_TRUE(ProjectPointOnPath(path, pnc::Vec2d(4.0, 1.5), &s, &l, &h));
  EXPECT_NEAR(s, 4.0, 1e-9);
  EXPECT_NEAR(l, 1.5, 1e-9);
  EXPECT_NEAR(h, 0.0, 1e-9);
  ASSERT_TRUE(ProjectPointOnPath(path, pnc::Vec2d(11.0, 6.0), &s, &l, &h));
  EXPECT_NEAR(s, 16.0, 1e-9);
  EXPECT_NEAR(l, -1.0, 1e-9);
  EXPECT_NEAR(h, M_PI / 2.0, 1e-9);
}

TEST_F(ForwardSimulationUtilTest, ProjectPoint_ClampedToEnds) {
  const auto path = Path({{0, 0}, {10, 0}});
  double s = 0, l = 0, h = 0;
  ASSERT_TRUE(ProjectPointOnPath(path, pnc::Vec2d(-5.0, 2.0), &s, &l, &h));
  EXPECT_NEAR(s, 0.0, 1e-9);
  ASSERT_TRUE(ProjectPointOnPath(path, pnc::Vec2d(15.0, -2.0), &s, &l, &h));
  EXPECT_NEAR(s, 10.0, 1e-9);
}

TEST_F(ForwardSimulationUtilTest, ProjectPoint_DegenerateSegmentUsesTheta) {
  auto path = Path({{0, 0}, {0, 0}, {10, 0}});
  path[0].set_theta(0.0);
  double s = 0, l = 0, h = 0;
  ASSERT_TRUE(ProjectPointOnPath(path, pnc::Vec2d(0.0, 1.0), &s, &l, &h));
  EXPECT_NEAR(l, 1.0, 1e-9);
  EXPECT_NEAR(h, 0.0, 1e-9);
}

TEST_F(ForwardSimulationUtilTest, BoxSL_OnStraightPath) {
  const auto path = Path({{-20, 0}, {30, 0}});
  SLBoundary sl;
  ASSERT_TRUE(BoxSLBoundaryOnPath(path, BoxAt(10.0, 1.0), &sl));
  EXPECT_NEAR(sl.start_s(), 28.0, 1e-9);
  EXPECT_NEAR(sl.end_s(), 32.0, 1e-9);
  EXPECT_NEAR(sl.start_l(), 0.0, 1e-9);
  EXPECT_NEAR(sl.end_l(), 2.0, 1e-9);
  EXPECT_FALSE(BoxSLBoundaryOnPath(Path({{0, 0}}), BoxAt(0, 0), &sl));
}

TEST_F(ForwardSimulationUtilTest, PathHeadingAtS_SegmentAndPastEnd) {
  const auto path = Path({{0, 0}, {10, 0}, {10, 10}});
  EXPECT_NEAR(PathHeadingAtS(path, 5.0), 0.0, 1e-9);
  EXPECT_NEAR(PathHeadingAtS(path, 15.0), M_PI / 2.0, 1e-9);
  EXPECT_NEAR(PathHeadingAtS(path, 100.0), path.back().theta(), 1e-9);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
