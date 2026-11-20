#include "pnc_map/pure_pursuite_controller.h"

#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "pnc_map_config.pb.h"
#include "support/a_map_geometry.h"

namespace deepway {
namespace planning {
namespace test {

class PurePursuitControllerTest : public ::testing::Test {
 protected:
  static PurePursuiteControllerConfig Config() {
    PurePursuiteControllerConfig config;
    config.set_enable(true);
    config.set_nominal_v(2.5);
    config.set_intergrate_n(5);
    config.set_dt(0.1);
    config.set_max_rollout_time(5.0);
    config.set_lookahead_distance(5.0);
    config.set_mean_filter_window(5);
    return config;
  }

  static std::vector<pnc::PathPoint> StraightPath(int count) {
    return MapGeometry::Straight(count, 1.0);
  }

  static bool FiniteSteer(const std::vector<pnc::PathPoint>& path) {
    if (path.size() < 2) {
      return false;
    }
    for (const auto& pt : path) {
      if (!std::isfinite(pt.x()) || !std::isfinite(pt.y()) ||
          !std::isfinite(pt.theta()) || !std::isfinite(pt.kappa())) {
        return false;
      }
    }
    return true;
  }
};

TEST_F(PurePursuitControllerTest, LookaheadAhead_SteerStaysFinite) {
  PurePursuitController::Instance()->Init(Config());
  auto path = StraightPath(40);
  ASSERT_TRUE(PurePursuitController::Instance()->Track(&path));
  EXPECT_TRUE(FiniteSteer(path));
}

TEST_F(PurePursuitControllerTest, LateralOffset_SteerStaysFinite) {
  PurePursuitController::Instance()->Init(Config());
  std::vector<pnc::PathPoint> path;
  pnc::PathPoint start;
  start.set_x(0.0);
  start.set_y(0.0);
  start.set_theta(0.0);
  path.push_back(start);
  for (int i = 1; i <= 30; ++i) {
    pnc::PathPoint pt;
    pt.set_x(static_cast<double>(i));
    pt.set_y(15.0);
    pt.set_theta(0.0);
    path.push_back(pt);
  }
  ASSERT_TRUE(PurePursuitController::Instance()->Track(&path));
  EXPECT_TRUE(FiniteSteer(path));
}

TEST_F(PurePursuitControllerTest, EmptyOrNullPath_ReturnsFalse) {
  PurePursuitController::Instance()->Init(Config());
  std::vector<pnc::PathPoint> empty;
  EXPECT_FALSE(PurePursuitController::Instance()->Track(&empty));
  EXPECT_FALSE(PurePursuitController::Instance()->Track(nullptr));
}

// Input: three identical points, so the lookahead sits on the vehicle.
// Expected: Track returns false and does not emit a non-finite steer.
// Actual: Track returns true. lookahead distance is 0, atan2(0, 0) feeds
// the steer, and the integrated kappa is NaN.
TEST_F(PurePursuitControllerTest, DISABLED_CoincidentPoint_ReturnsFalse) {
  PurePursuitController::Instance()->Init(Config());
  std::vector<pnc::PathPoint> path(3);
  for (auto& pt : path) {
    pt.set_x(0.0);
    pt.set_y(0.0);
    pt.set_theta(0.0);
  }
  EXPECT_FALSE(PurePursuitController::Instance()->Track(&path));
  EXPECT_TRUE(FiniteSteer(path));
}

TEST_F(PurePursuitControllerTest, Trajectory1d_ClampsAndInterpolates) {
  Trajectory1d flat({0.0, 10.0}, 2.0);
  EXPECT_NEAR(flat.Evaluate(-1.0), 2.0, 1e-9);
  EXPECT_NEAR(flat.Evaluate(4.0), 2.0, 1e-9);
  EXPECT_NEAR(flat.Evaluate(12.0), 2.0, 1e-9);

  Trajectory1d ramp({0.0, 10.0}, {0.0, 10.0});
  EXPECT_NEAR(ramp.Evaluate(2.5), 2.5, 1e-9);
  EXPECT_NEAR(ramp.Evaluate(-3.0), 0.0, 1e-9);
  Trajectory1d sampled = ramp.Interpolate1d({0.0, 5.0, 10.0});
  ASSERT_EQ(sampled.size(), 3u);
  EXPECT_NEAR(sampled.GetY()[1], 5.0, 1e-9);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
