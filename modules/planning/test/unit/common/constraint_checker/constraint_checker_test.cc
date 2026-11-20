#include "common/constraint_checker/constraint_checker.h"

#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class ConstraintCheckerTest : public ::testing::Test {
 protected:
  static DiscretizedTrajectory Build(int n, double v, double kappa) {
    std::vector<pnc::TrajectoryPoint> points;
    for (int i = 0; i < n; ++i) {
      pnc::TrajectoryPoint tp;
      tp.set_relative_time(0.5 * i);
      tp.set_v(v);
      tp.mutable_path_point()->set_kappa(kappa);
      points.push_back(tp);
    }
    return DiscretizedTrajectory(points);
  }
};

TEST_F(ConstraintCheckerTest, Valid_WithinSpeedAndCurvatureBounds) {
  EXPECT_TRUE(ConstraintChecker::ValidTrajectroy(Build(10, 15.0, 0.05)));
  EXPECT_TRUE(ConstraintChecker::ValidTrajectroy(DiscretizedTrajectory()));
}

TEST_F(ConstraintCheckerTest, Invalid_SpeedAboveUpperOrBelowLowerBound) {
  EXPECT_FALSE(ConstraintChecker::ValidTrajectroy(
      Build(10, FLAGS_speed_upper_bound + 1.0, 0.0)));
  EXPECT_FALSE(ConstraintChecker::ValidTrajectroy(
      Build(10, FLAGS_speed_lower_bound - 1.0, 0.0)));
}

TEST_F(ConstraintCheckerTest, Invalid_CurvatureBeyondBoundEitherSign) {
  EXPECT_FALSE(ConstraintChecker::ValidTrajectroy(
      Build(10, 5.0, FLAGS_kappa_bound + 0.01)));
  EXPECT_FALSE(ConstraintChecker::ValidTrajectroy(
      Build(10, 5.0, -FLAGS_kappa_bound - 0.01)));
}

TEST_F(ConstraintCheckerTest, ViolationBeyondCheckHorizon_IsIgnored) {
  DiscretizedTrajectory traj = Build(40, 5.0, 0.0);  // up to t = 19.5 s
  traj.back().set_v(FLAGS_speed_upper_bound + 10.0);
  ASSERT_GT(traj.back().relative_time(), FLAGS_trajectory_time_length);
  EXPECT_TRUE(ConstraintChecker::ValidTrajectroy(traj));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
