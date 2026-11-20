#ifndef PLANNING_TEST_SUPPORT_C_SPEED_HELPER_H_
#define PLANNING_TEST_SUPPORT_C_SPEED_HELPER_H_

#include <string>
#include <tuple>
#include <vector>

#include "common/obstacle/obstacle.h"
#include "common/speed/st_boundary.h"
#include "common/speed/st_point.h"

namespace deepway {
namespace planning {
namespace test {

// Builders for st-graph level inputs (boundaries, obstacles).
class CSpeedHelper {
 public:
  // Rows are {t, lower_s, upper_s}.
  static STBoundary MakeBoundary(
      const std::vector<std::tuple<double, double, double>>& rows,
      const std::string& id,
      STBoundary::BoundaryType type = STBoundary::BoundaryType::FOLLOW) {
    std::vector<std::pair<STPoint, STPoint>> pairs;
    for (const auto& row : rows) {
      pairs.emplace_back(STPoint(std::get<1>(row), std::get<0>(row)),
                         STPoint(std::get<2>(row), std::get<0>(row)));
    }
    STBoundary boundary(pairs);
    boundary.set_id(id);
    boundary.set_boundary_type(type);
    return boundary;
  }

  // Constant [lower_s, upper_s] over [t0, t1].
  static STBoundary MakeBlock(double t0, double t1, double lower_s,
                              double upper_s, const std::string& id,
                              STBoundary::BoundaryType type =
                                  STBoundary::BoundaryType::FOLLOW) {
    return MakeBoundary({{t0, lower_s, upper_s}, {t1, lower_s, upper_s}}, id,
                        type);
  }

  // Real (perception_id > 0) obstacle at (x, y) moving along heading.
  static Obstacle MakeObstacle(const std::string& id, int perception_id,
                               double x, double y, double speed,
                               double heading = 0.0, double length = 4.0,
                               double width = 2.0, bool is_static = false) {
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.mutable_position()->set_x(x);
    perception.mutable_position()->set_y(y);
    perception.set_heading(heading);
    perception.set_length(length);
    perception.set_width(width);
    perception.mutable_velocity()->set_x(speed * std::cos(heading));
    perception.mutable_velocity()->set_y(speed * std::sin(heading));
    const double half_l = length / 2.0;
    const double half_w = width / 2.0;
    const double c = std::cos(heading);
    const double s = std::sin(heading);
    const double dx[4] = {half_l, half_l, -half_l, -half_l};
    const double dy[4] = {half_w, -half_w, -half_w, half_w};
    for (int i = 0; i < 4; ++i) {
      auto* p = perception.add_polygon_point();
      p->set_x(x + dx[i] * c - dy[i] * s);
      p->set_y(y + dx[i] * s + dy[i] * c);
    }
    return Obstacle(id, perception, is_static);
  }
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_C_SPEED_HELPER_H_
