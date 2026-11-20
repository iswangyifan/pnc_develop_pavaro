#ifndef PLANNING_TEST_SUPPORT_TRAJECTORY_METRICS_H_
#define PLANNING_TEST_SUPPORT_TRAJECTORY_METRICS_H_

#include "planning.pb.h"

namespace deepway {
namespace planning {
namespace test {

// Common checks on a published trajectory (vehicle frame).
class TrajectoryMetrics {
 public:
  // y at the first point with s >= s_query; last point if shorter; NaN if empty.
  static double LateralAtS(const ADCTrajectory& traj, double s_query);
  // Min acceleration within relative_time <= horizon.
  static double MinAccel(const ADCTrajectory& traj, double horizon);
  // Max |kappa| over the trajectory.
  static double MaxAbsKappa(const ADCTrajectory& traj);
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_TRAJECTORY_METRICS_H_
