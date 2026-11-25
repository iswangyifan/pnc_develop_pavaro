#ifndef PLANNING_TEST_UNIT_MCTO_MCTO_CASE_FIXTURE_H_
#define PLANNING_TEST_UNIT_MCTO_MCTO_CASE_FIXTURE_H_

#include <cmath>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "unit/mcto/common/mcto_scene.h"

namespace deepway {
namespace planning {
namespace test {

// One replay warmup per test process. Scenarios rebuild the frame in place.
class MctoCaseFixture : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scene_.Init(20)); }

  static MctoScene::Spec Car(const std::string& id, double x, double y,
                             double v, bool is_static) {
    MctoScene::Spec spec;
    spec.id = id;
    spec.start = {x, y, 0.0, v};
    spec.is_static = is_static;
    spec.pred_time = 8.0;
    return spec;
  }

  // Point on a reference line a given arc length ahead of the ego origin.
  static bool AheadOn(const ReferenceLine& line, double ds,
                      pnc::PathPoint* point, double* s_at) {
    pnc::SLPoint sl;
    if (!line.XYToSL(pnc::Vec2d(0.0, 0.0), &sl)) {
      return false;
    }
    *s_at = sl.s() + ds;
    *point = line.GetReferencePoint(*s_at);
    return std::isfinite(point->x()) && std::isfinite(point->y());
  }

  static std::vector<State> ShiftY(const std::vector<State>& seed, double dy) {
    std::vector<State> out = seed;
    for (auto& s : out) {
      s(1) += dy;
    }
    return out;
  }

  // Straight rollout from the planning start, length n+1, used when the
  // solver horizon is shorter than the task default.
  static std::vector<State> Roll(const State& x0, int n, double dt) {
    std::vector<State> x(n + 1);
    const double v = std::max(0.0, x0(3));
    for (int i = 0; i <= n; ++i) {
      x[i] = x0;
      x[i](0) += v * std::cos(x0(2)) * i * dt;
      x[i](1) += v * std::sin(x0(2)) * i * dt;
    }
    return x;
  }

  static State StartOf(const Frame* frame) {
    const auto& p = frame->planning_start_point();
    State x;
    x << p.path_point().x(), p.path_point().y(), p.path_point().theta(), p.v();
    return x;
  }

  MctoScene scene_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_UNIT_MCTO_MCTO_CASE_FIXTURE_H_
