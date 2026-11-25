#include "support/trajectory_metrics.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace deepway {
namespace planning {
namespace test {

double TrajectoryMetrics::LateralAtS(const ADCTrajectory& traj, double s_query) {
  if (traj.trajectory_point_size() == 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  for (const auto& pt : traj.trajectory_point()) {
    if (pt.path_point().s() >= s_query) {
      return pt.path_point().y();
    }
  }
  return traj.trajectory_point().rbegin()->path_point().y();
}

double TrajectoryMetrics::MinAccel(const ADCTrajectory& traj, double horizon) {
  double min_a = std::numeric_limits<double>::infinity();
  for (const auto& pt : traj.trajectory_point()) {
    if (pt.relative_time() <= horizon) {
      min_a = std::min(min_a, pt.a());
    }
  }
  return min_a;
}

double TrajectoryMetrics::MaxAbsKappa(const ADCTrajectory& traj) {
  double max_k = 0.0;
  for (const auto& pt : traj.trajectory_point()) {
    max_k = std::max(max_k, std::fabs(pt.path_point().kappa()));
  }
  return max_k;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
