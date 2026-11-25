#ifndef PLANNING_TEST_SUPPORT_A_MAP_GEOMETRY_H_
#define PLANNING_TEST_SUPPORT_A_MAP_GEOMETRY_H_

#include <cmath>
#include <utility>
#include <vector>

#include "pnc_point.pb.h"

namespace deepway {
namespace planning {
namespace test {

// Point lists shared by the pnc_map fixtures. No bag data.
class MapGeometry {
 public:
  // Straight polyline along +x, one point every `step` metres, theta 0.
  static std::vector<pnc::PathPoint> Straight(int count, double step) {
    std::vector<pnc::PathPoint> points;
    points.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
      pnc::PathPoint pt;
      pt.set_x(step * i);
      pt.set_y(0.0);
      pt.set_theta(0.0);
      pt.set_s(step * i);
      points.push_back(pt);
    }
    return points;
  }

  static std::vector<std::pair<double, double>> StraightXy(int count,
                                                           double step) {
    std::vector<std::pair<double, double>> xy;
    xy.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
      xy.emplace_back(step * i, 0.0);
    }
    return xy;
  }

  // Quarter circle, radius `radius`, `count` samples including both ends.
  // `left` is counter-clockwise (positive curvature).
  static std::vector<std::pair<double, double>> QuarterCircle(double radius,
                                                              int count,
                                                              bool left) {
    std::vector<std::pair<double, double>> xy;
    xy.reserve(static_cast<size_t>(count));
    const double sign = left ? 1.0 : -1.0;
    for (int i = 0; i < count; ++i) {
      const double t =
          0.5 * M_PI * static_cast<double>(i) / static_cast<double>(count - 1);
      xy.emplace_back(radius * std::cos(t), sign * radius * std::sin(t));
    }
    return xy;
  }

  // +x then +y. A left kink if y_sign > 0, a right kink otherwise.
  static std::vector<std::pair<double, double>> Kink(double leg, int per_leg,
                                                     double y_sign) {
    std::vector<std::pair<double, double>> xy;
    const double step = leg / static_cast<double>(per_leg);
    for (int i = 0; i <= per_leg; ++i) {
      xy.emplace_back(step * i, 0.0);
    }
    for (int i = 1; i <= per_leg; ++i) {
      xy.emplace_back(leg, y_sign * step * i);
    }
    return xy;
  }
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_A_MAP_GEOMETRY_H_
