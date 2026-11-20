#include "common/planning_internal/stitching_frenet_l_history.h"

#include <cmath>
#include <limits>
#include <vector>

#include "common/path/path_data.h"
#include "common/trajectory/discretized_trajectory.h"
#include "gtest/gtest.h"
#include "support/a_truck_state_helper.h"

namespace deepway {
namespace planning {
namespace test {

class StitchingFrenetLHistoryTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(ATruckStateHelper::Apply(ATruckStateHelper::Ego()));
    // Reference along +x, 1 m spacing, l = 0.1 * i. The planned path then
    // advances hypot(1, 0.1) per index, see LAtPathS.
    std::vector<pnc::PathPoint> ref;
    std::vector<pnc::FrenetFramePoint> frenet;
    for (int i = 0; i < 40; ++i) {
      pnc::PathPoint pt;
      pt.set_x(i);
      pt.set_s(i);
      ref.push_back(pt);
      pnc::FrenetFramePoint fp;
      fp.set_s(i);
      fp.set_l(0.1 * i);
      frenet.push_back(fp);
    }
    path_data_.set_reference_points(ref);
    ASSERT_TRUE(path_data_.set_frenet_points(frenet));
  }

  // l at planned-path arc length s, for the path built in SetUp.
  static double LAtPathS(double s) { return 0.1 * s / std::hypot(1.0, 0.1); }

  // 10 m/s trajectory, one point per 0.1 s starting at t0.
  static DiscretizedTrajectory Trajectory(double t0, int n, double s0 = 100.0) {
    std::vector<pnc::TrajectoryPoint> points;
    for (int i = 0; i < n; ++i) {
      pnc::TrajectoryPoint tp;
      tp.set_relative_time(t0 + 0.1 * i);
      tp.mutable_path_point()->set_s(s0 + 1.0 * i);
      points.push_back(tp);
    }
    return DiscretizedTrajectory(points);
  }

  PathData path_data_;
  StitchingFrenetLHistory history_;
};

TEST_F(StitchingFrenetLHistoryTest, Update_Valid_QueryInterpolatesPathL) {
  ASSERT_TRUE(history_.UpdateFromTrajectory("1", 50.0, Trajectory(0.0, 20), path_data_));
  EXPECT_TRUE(history_.valid());
  double l = -1.0;
  ASSERT_TRUE(history_.Query("1", 50.0, &l));
  EXPECT_NEAR(l, 0.0, 1e-9);
  // 0.55 s -> local s 5.5 m
  ASSERT_TRUE(history_.Query("1", 50.55, &l));
  EXPECT_NEAR(l, LAtPathS(5.5), 1e-9);
  ASSERT_TRUE(history_.Query("1", 51.0, &l));
  EXPECT_NEAR(l, LAtPathS(10.0), 1e-9);
}

TEST_F(StitchingFrenetLHistoryTest, Update_KeepsOnlyFirstSecond) {
  ASSERT_TRUE(history_.UpdateFromTrajectory("1", 50.0, Trajectory(0.0, 20), path_data_));
  double l = 0.0;
  EXPECT_TRUE(history_.Query("1", 51.0, &l));
  EXPECT_FALSE(history_.Query("1", 51.2, &l));
  EXPECT_FALSE(history_.Query("1", 49.9, &l));
}

TEST_F(StitchingFrenetLHistoryTest, Update_NegativeFirstRelativeTime_UsesAbsoluteTime) {
  ASSERT_TRUE(history_.UpdateFromTrajectory("2", 50.0, Trajectory(-0.3, 20), path_data_));
  double l = 0.0;
  ASSERT_TRUE(history_.Query("2", 49.7, &l));
  EXPECT_NEAR(l, 0.0, 1e-9);
  ASSERT_TRUE(history_.Query("2", 50.0, &l));
  EXPECT_NEAR(l, LAtPathS(3.0), 1e-9);
}

TEST_F(StitchingFrenetLHistoryTest, Query_RejectsWrongLineNullOrNonFinite) {
  ASSERT_TRUE(history_.UpdateFromTrajectory("1", 50.0, Trajectory(0.0, 20), path_data_));
  double l = 0.0;
  EXPECT_FALSE(history_.Query("2", 50.5, &l));
  EXPECT_FALSE(history_.Query("", 50.5, &l));
  EXPECT_FALSE(history_.Query("1", 50.5, nullptr));
  EXPECT_FALSE(history_.Query("1", std::nan(""), &l));
}

TEST_F(StitchingFrenetLHistoryTest, Query_BeforeAnyUpdate_Fails) {
  double l = 0.0;
  EXPECT_FALSE(history_.valid());
  EXPECT_FALSE(history_.Query("1", 0.0, &l));
}

TEST_F(StitchingFrenetLHistoryTest, Update_BadArguments_FailAndClear) {
  ASSERT_TRUE(history_.UpdateFromTrajectory("1", 50.0, Trajectory(0.0, 20), path_data_));
  EXPECT_FALSE(history_.UpdateFromTrajectory("", 50.0, Trajectory(0.0, 20), path_data_));
  EXPECT_FALSE(history_.valid());
  ASSERT_TRUE(history_.UpdateFromTrajectory("1", 50.0, Trajectory(0.0, 20), path_data_));
  EXPECT_FALSE(history_.UpdateFromTrajectory(
      "1", std::numeric_limits<double>::infinity(), Trajectory(0.0, 20), path_data_));
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, DiscretizedTrajectory(), path_data_));
  EXPECT_FALSE(history_.valid());
}

TEST_F(StitchingFrenetLHistoryTest, Update_PointWithoutPathOrNonFinite_Fails) {
  DiscretizedTrajectory no_path = Trajectory(0.0, 5);
  no_path[2].clear_path_point();
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, no_path, path_data_));

  DiscretizedTrajectory no_first = Trajectory(0.0, 5);
  no_first[0].clear_path_point();
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, no_first, path_data_));

  DiscretizedTrajectory bad_time = Trajectory(0.0, 5);
  bad_time[3].set_relative_time(std::nan(""));
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, bad_time, path_data_));

  DiscretizedTrajectory bad_first = Trajectory(0.0, 5);
  bad_first[0].mutable_path_point()->set_s(std::nan(""));
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, bad_first, path_data_));
}

TEST_F(StitchingFrenetLHistoryTest, Update_TimeGoingBackwards_Fails) {
  DiscretizedTrajectory traj = Trajectory(0.0, 5);
  traj[3].set_relative_time(-0.1);
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, traj, path_data_));
}

TEST_F(StitchingFrenetLHistoryTest, Update_NonIncreasingTime_Fails) {
  DiscretizedTrajectory traj = Trajectory(0.0, 5);
  traj[2].set_relative_time(traj[1].relative_time());
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, traj, path_data_));
}

TEST_F(StitchingFrenetLHistoryTest, Update_TrajectoryLongerThanPath_Fails) {
  // 39 m path but the trajectory moves 100 m within the first second.
  DiscretizedTrajectory traj = Trajectory(0.0, 20);
  for (size_t i = 0; i < traj.size(); ++i) {
    traj[i].mutable_path_point()->set_s(100.0 + 10.0 * i);
  }
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, traj, path_data_));
}

TEST_F(StitchingFrenetLHistoryTest, Update_EmptyPathData_Fails) {
  PathData empty;
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, Trajectory(0.0, 5), empty));
}

TEST_F(StitchingFrenetLHistoryTest, Update_PathPastEndOfPlannedPath_Fails) {
  DiscretizedTrajectory traj = Trajectory(0.0, 20);
  for (size_t i = 0; i < traj.size(); ++i) {
    traj[i].mutable_path_point()->set_s(100.0 + 5.0 * i);  // reaches 50 m
  }
  EXPECT_FALSE(history_.UpdateFromTrajectory("1", 50.0, traj, path_data_));
}

TEST_F(StitchingFrenetLHistoryTest, Clear_InvalidatesHistory) {
  ASSERT_TRUE(history_.UpdateFromTrajectory("1", 50.0, Trajectory(0.0, 20), path_data_));
  history_.Clear();
  double l = 0.0;
  EXPECT_FALSE(history_.valid());
  EXPECT_FALSE(history_.Query("1", 50.0, &l));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
