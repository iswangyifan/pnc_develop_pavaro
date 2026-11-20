#include "common/path/path_data.h"

#include <cmath>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"
#include "support/a_truck_state_helper.h"

namespace deepway {
namespace planning {
namespace test {

class PathDataTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(ATruckStateHelper::Apply(ATruckStateHelper::Ego()));
  }
  void TearDown() override { FLAGS_path_plan_ignore_trailer = saved_flag_; }

  // Reference path along +x with 1 m spacing; theta follows a constant arc
  // when curvature != 0.
  static std::vector<pnc::PathPoint> Reference(int n, double curvature = 0.0) {
    std::vector<pnc::PathPoint> points;
    double x = 0.0, y = 0.0, theta = 0.0;
    for (int i = 0; i < n; ++i) {
      pnc::PathPoint pt;
      pt.set_x(x);
      pt.set_y(y);
      pt.set_theta(theta);
      pt.set_kappa(curvature);
      pt.set_s(i);
      pt.set_theta_sub(theta);
      points.push_back(pt);
      x += std::cos(theta + 0.5 * curvature);
      y += std::sin(theta + 0.5 * curvature);
      theta += curvature;
    }
    return points;
  }

  static std::vector<pnc::FrenetFramePoint> Frenet(int n, double l,
                                                   double kappa = 0.0) {
    std::vector<pnc::FrenetFramePoint> points;
    for (int i = 0; i < n; ++i) {
      pnc::FrenetFramePoint pt;
      pt.set_s(i);
      pt.set_l(l);
      pt.set_kappa(kappa);
      points.push_back(pt);
    }
    return points;
  }

  static void JointTrailer() {
    ATruckStateHelper::Ego ego;
    ego.trailer_jointed = true;
    ASSERT_TRUE(ATruckStateHelper::Apply(ego));
    ASSERT_TRUE(pnc::TruckStateProvider::is_trailer_jointed());
  }

  bool saved_flag_ = FLAGS_path_plan_ignore_trailer;
};

TEST_F(PathDataTest, SetFrenetPoints_EmptyReference_Fails) {
  PathData data;
  EXPECT_FALSE(data.set_frenet_points(Frenet(5, 0.0)));
}

TEST_F(PathDataTest, SetFrenetPoints_EmptyFrenet_Fails) {
  PathData data;
  data.set_reference_points(Reference(5));
  EXPECT_FALSE(data.set_frenet_points({}));
}

TEST_F(PathDataTest, SetFrenetPoints_SizeMismatch_Fails) {
  PathData data;
  data.set_reference_points(Reference(5));
  EXPECT_FALSE(data.set_frenet_points(Frenet(4, 0.0)));
}

TEST_F(PathDataTest, SetFrenetPoints_PositiveL_OffsetsToLeftOfReference) {
  PathData data;
  data.set_reference_points(Reference(6));
  ASSERT_TRUE(data.set_frenet_points(Frenet(6, 1.5)));
  const auto& path = data.planned_path();
  ASSERT_EQ(path.size(), 6u);
  for (size_t i = 0; i < path.size(); ++i) {
    EXPECT_NEAR(path[i].x(), static_cast<double>(i), 1e-9);
    EXPECT_NEAR(path[i].y(), 1.5, 1e-9);
    EXPECT_NEAR(path[i].s(), static_cast<double>(i), 1e-9);
  }
  EXPECT_NEAR(data.TotalLength(), 5.0, 1e-9);
}

TEST_F(PathDataTest, SetFrenetPoints_HeadingErrors_AddedToReferenceTheta) {
  PathData data;
  data.set_reference_points(Reference(3));
  auto frenet = Frenet(3, 0.0);
  frenet[1].set_tractor_heading_error(0.1);
  frenet[1].set_trailer_heading_error(-0.04);
  ASSERT_TRUE(data.set_frenet_points(frenet));
  EXPECT_NEAR(data.planned_path()[1].theta(), 0.1, 1e-9);
  EXPECT_NEAR(data.planned_path()[1].theta_sub(), 0.06, 1e-9);
}

TEST_F(PathDataTest, UpdatePlannedPath_ComputesDkappaFromKappaDifference) {
  PathData data;
  data.set_reference_points(Reference(4));
  auto frenet = Frenet(4, 0.0);
  for (int i = 0; i < 4; ++i) {
    frenet[i].set_kappa(0.01 * i);
  }
  ASSERT_TRUE(data.set_frenet_points(frenet));
  const auto& path = data.planned_path();
  EXPECT_NEAR(path[1].dkappa(), 0.01, 1e-9);
  EXPECT_NEAR(path[3].dkappa(), 0.01, 1e-9);
  EXPECT_NEAR(path[0].ddkappa(), 0.0, 1e-12);
  EXPECT_NEAR(path[2].ddkappa(), 0.0, 1e-9);
}

TEST_F(PathDataTest, UpdatePlannedPath_GivenDkappa_IsKept) {
  PathData data;
  auto reference = Reference(3);
  reference[0].set_dkappa(0.002);
  data.set_reference_points(reference);
  auto frenet = Frenet(3, 0.0);
  frenet[1].set_dkappa(0.5);
  ASSERT_TRUE(data.set_frenet_points(frenet));
  EXPECT_NEAR(data.planned_path()[0].dkappa(), 0.002, 1e-12);
  EXPECT_NEAR(data.planned_path()[1].dkappa(), 0.5, 1e-12);
}

TEST_F(PathDataTest, UpdatePlannedPath_EmptyPath_DoesNothing) {
  PathData data;
  data.UpdatePlannedPath();
  EXPECT_TRUE(data.planned_path().empty());
  EXPECT_DOUBLE_EQ(data.TotalLength(), 0.0);
}

TEST_F(PathDataTest, GetPathPointByS_EmptyOrNullOutput_ReturnsFalse) {
  PathData data;
  pnc::PathPoint pt;
  EXPECT_FALSE(data.GetPathPointByS(1.0, &pt));
  data.set_reference_points(Reference(4));
  ASSERT_TRUE(data.set_frenet_points(Frenet(4, 0.0)));
  EXPECT_FALSE(data.GetPathPointByS(1.0, nullptr));
}

TEST_F(PathDataTest, GetPathPointByS_ClampsAndInterpolates) {
  PathData data;
  data.set_reference_points(Reference(4));
  ASSERT_TRUE(data.set_frenet_points(Frenet(4, 0.0)));
  pnc::PathPoint pt;
  ASSERT_TRUE(data.GetPathPointByS(-1.0, &pt));
  EXPECT_NEAR(pt.s(), 0.0, 1e-9);
  ASSERT_TRUE(data.GetPathPointByS(10.0, &pt));
  EXPECT_NEAR(pt.s(), 3.0, 1e-9);
  ASSERT_TRUE(data.GetPathPointByS(1.25, &pt));
  EXPECT_NEAR(pt.s(), 1.25, 1e-9);
  EXPECT_NEAR(pt.x(), 1.25, 1e-9);
}

TEST_F(PathDataTest, DebugString_ListsEveryPoint) {
  PathData data;
  data.set_reference_points(Reference(3));
  ASSERT_TRUE(data.set_frenet_points(Frenet(3, 0.0)));
  const std::string text = data.DebugString();
  EXPECT_NE(text.find("planed_path size: 3"), std::string::npos);
  EXPECT_NE(text.find("[2]"), std::string::npos);
  data.set_label("lc");
  EXPECT_EQ(data.label(), "lc");
}

TEST_F(PathDataTest, Trailer_StraightPath_MisalignedTrailerConvergesToTractor) {
  JointTrailer();
  FLAGS_path_plan_ignore_trailer = true;
  PathData data;
  pnc::PathPoint start;
  start.set_theta_sub(0.3);
  data.set_start_point(start);
  data.set_reference_points(Reference(60));
  ASSERT_TRUE(data.set_frenet_points(Frenet(60, 0.0)));
  const auto& path = data.planned_path();
  EXPECT_NEAR(path.front().theta_sub(), 0.3, 1e-9);
  for (size_t i = 1; i < path.size(); ++i) {
    EXPECT_LE(std::fabs(path[i].theta_sub()), std::fabs(path[i - 1].theta_sub()) + 1e-9);
  }
  EXPECT_LT(std::fabs(path.back().theta_sub()), 0.01);
}

TEST_F(PathDataTest, Trailer_AlignedTrailerOnStraightPath_StaysAligned) {
  JointTrailer();
  FLAGS_path_plan_ignore_trailer = true;
  PathData data;
  data.set_reference_points(Reference(20));
  ASSERT_TRUE(data.set_frenet_points(Frenet(20, 0.0)));
  for (const auto& pt : data.planned_path()) {
    EXPECT_NEAR(pt.theta_sub(), 0.0, 1e-9);
  }
}

TEST_F(PathDataTest, Trailer_LeftTurn_TrailerHeadingLagsTractor) {
  JointTrailer();
  FLAGS_path_plan_ignore_trailer = true;
  PathData data;
  data.set_reference_points(Reference(40, 0.02));
  ASSERT_TRUE(data.set_frenet_points(Frenet(40, 0.0, 0.02)));
  const auto& path = data.planned_path();
  EXPECT_GT(path.back().theta(), 0.5);
  // Trailer follows inside the arc: heading is behind the tractor's.
  EXPECT_LT(path.back().theta_sub(), path.back().theta());
  EXPECT_GT(path.back().theta_sub(), 0.0);
}

TEST_F(PathDataTest, Trailer_FlagOff_KeepsFrenetTrailerHeading) {
  JointTrailer();
  FLAGS_path_plan_ignore_trailer = false;
  PathData data;
  pnc::PathPoint start;
  start.set_theta_sub(0.3);
  data.set_start_point(start);
  data.set_reference_points(Reference(10));
  ASSERT_TRUE(data.set_frenet_points(Frenet(10, 0.0)));
  EXPECT_NEAR(data.planned_path().back().theta_sub(), 0.0, 1e-9);
}

TEST_F(PathDataTest, Trailer_NotJointed_KeepsFrenetTrailerHeading) {
  FLAGS_path_plan_ignore_trailer = true;
  PathData data;
  pnc::PathPoint start;
  start.set_theta_sub(0.3);
  data.set_start_point(start);
  data.set_reference_points(Reference(10));
  ASSERT_TRUE(data.set_frenet_points(Frenet(10, 0.0)));
  EXPECT_NEAR(data.planned_path().front().theta_sub(), 0.0, 1e-9);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
