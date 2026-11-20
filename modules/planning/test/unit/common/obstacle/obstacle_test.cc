#include "common/obstacle/obstacle.h"

#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "common/obstacle/path_decision.h"
#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "support/a_truck_state_helper.h"

namespace deepway {
namespace planning {
namespace test {

class ObstacleTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(ATruckStateHelper::Apply(ATruckStateHelper::Ego()));
    saved_align_ = FLAGS_enable_obstacle_time_alignment;
    saved_poly_ = FLAGS_use_polygon_for_sized_obstacle;
    saved_v2v_acc_ = FLAGS_enable_direct_use_v2v_acceleration;
  }
  void TearDown() override {
    FLAGS_enable_obstacle_time_alignment = saved_align_;
    FLAGS_use_polygon_for_sized_obstacle = saved_poly_;
    FLAGS_enable_direct_use_v2v_acceleration = saved_v2v_acc_;
  }

  // 4 x 2 m vehicle at (x, y) heading theta moving at `speed` along heading.
  static pnc::PerceptionObstacle Vehicle(int id, double x, double y,
                                         double theta, double speed,
                                         double acc = 0.0) {
    pnc::PerceptionObstacle p;
    p.set_id(id);
    p.mutable_position()->set_x(x);
    p.mutable_position()->set_y(y);
    p.set_heading(theta);
    p.mutable_velocity()->set_x(speed * std::cos(theta));
    p.mutable_velocity()->set_y(speed * std::sin(theta));
    p.mutable_acceleration()->set_x(acc * std::cos(theta));
    p.mutable_acceleration()->set_y(acc * std::sin(theta));
    p.set_length(4.0);
    p.set_width(2.0);
    p.set_height(1.5);
    p.set_is_debug_obstacle(1);
    return p;
  }

  // Straight prediction along +x at constant speed, point per 0.5 s.
  static pnc::Trajectory Prediction(double x0, double v, int n,
                                    double t0 = 0.0) {
    pnc::Trajectory traj;
    for (int i = 0; i < n; ++i) {
      auto* pt = traj.add_trajectory_point();
      pt->set_relative_time(t0 + 0.5 * i);
      pt->set_v(v);
      pt->set_a(0.0);
      pt->set_da(0.0);
      pt->mutable_path_point()->set_x(x0 + v * (0.5 * i));
      pt->mutable_path_point()->set_y(0.0);
      pt->mutable_path_point()->set_z(0.0);
      pt->mutable_path_point()->set_theta(0.0);
    }
    return traj;
  }

  static pnc::PredictionObstacles Predictions(
      const std::vector<pnc::PredictionObstacle>& items) {
    pnc::PredictionObstacles msg;
    msg.mutable_localization_pose()->set_x(0.0);
    msg.mutable_localization_pose()->set_y(0.0);
    msg.mutable_localization_pose()->set_theta(0.0);
    for (const auto& item : items) {
      msg.add_prediction_obstacle()->CopyFrom(item);
    }
    return msg;
  }

  static pnc::PredictionObstacle WithTrajectory(
      const pnc::PerceptionObstacle& perception, const pnc::Trajectory& traj,
      bool is_static = false, uint32_t maneuver = 0) {
    pnc::PredictionObstacle po;
    po.mutable_perception_obstacle()->CopyFrom(perception);
    po.set_is_static(is_static);
    auto* pt = po.add_prediction_trajectory();
    pt->set_maneuver_type(maneuver);
    pt->mutable_trajectory()->CopyFrom(traj);
    return po;
  }

  static pnc::PredictionObstacle NoTrajectory(
      const pnc::PerceptionObstacle& perception, bool is_static = true) {
    pnc::PredictionObstacle po;
    po.mutable_perception_obstacle()->CopyFrom(perception);
    po.set_is_static(is_static);
    return po;
  }

  // Polygon-only target (length = width = 0) with the given corner points.
  static pnc::PerceptionObstacle PolygonOnly(
      int id, const std::vector<std::pair<double, double>>& corners,
      double speed = 0.0) {
    pnc::PerceptionObstacle p;
    p.set_id(id);
    p.set_is_debug_obstacle(1);
    p.set_length(0.0);
    p.set_width(0.0);
    p.mutable_velocity()->set_x(speed);
    p.mutable_velocity()->set_y(0.0);
    for (const auto& c : corners) {
      auto* pt = p.add_polygon_point();
      pt->set_x(c.first);
      pt->set_y(c.second);
    }
    return p;
  }

  bool saved_align_ = true;
  bool saved_poly_ = false;
  bool saved_v2v_acc_ = false;
};

TEST_F(ObstacleTest, Ctor_SocialVehicle_SpeedAndAccAlongVelocityDirection) {
  Obstacle obs("7", Vehicle(7, 10.0, 2.0, 0.3, 8.0, -1.5), false);
  EXPECT_EQ(obs.id(), "7");
  EXPECT_EQ(obs.perception_id(), 7);
  EXPECT_NEAR(obs.speed(), 8.0, 1e-9);
  EXPECT_NEAR(obs.acceleration(), -1.5, 1e-9);
  EXPECT_FALSE(obs.is_virtual());
  EXPECT_FALSE(obs.is_static());
  EXPECT_FALSE(obs.is_lead_vehicle());
  EXPECT_NEAR(obs.bounding_box().length(), 4.0, 1e-9);
  EXPECT_FALSE(obs.HasTrajectory());
}

TEST_F(ObstacleTest, Ctor_LeadVehicle_SpeedProjectedOnHeading) {
  // Lead moving opposite to its heading has negative longitudinal speed.
  pnc::PerceptionObstacle p = Vehicle(99990, 0.0, 0.0, 0.0, -2.0, 0.0);
  Obstacle obs("99990", p, false, true);
  EXPECT_TRUE(obs.is_lead_vehicle());
  EXPECT_NEAR(obs.speed(), -2.0, 1e-9);
}

TEST_F(ObstacleTest, Ctor_NegativeId_IsVirtualAndStaticFlagPassedThrough) {
  Obstacle obs("-5", Vehicle(-5, 0, 0, 0, 0), true);
  EXPECT_TRUE(obs.is_virtual());
  EXPECT_TRUE(obs.is_static());
}

TEST_F(ObstacleTest, Ctor_NonConvexPolygon_UsesConvexHull) {
  pnc::PerceptionObstacle p = Vehicle(1, 0, 0, 0, 0);
  // Concave "arrow" polygon: its convex hull is the 4x4 square.
  const std::vector<std::pair<double, double>> pts = {
      {0, 0}, {4, 0}, {2, 1}, {4, 4}, {0, 4}};
  for (const auto& c : pts) {
    auto* pt = p.add_polygon_point();
    pt->set_x(c.first);
    pt->set_y(c.second);
  }
  Obstacle obs("1", p, true);
  EXPECT_TRUE(obs.polygon().is_convex());
  EXPECT_NEAR(obs.polygon().min_x(), 0.0, 1e-9);
  EXPECT_NEAR(obs.polygon().max_x(), 4.0, 1e-9);
  EXPECT_NEAR(obs.polygon().max_y(), 4.0, 1e-9);
}

TEST_F(ObstacleTest, Ctor_FewerThanThreePolygonPoints_GivesEmptyPolygon) {
  pnc::PerceptionObstacle p = Vehicle(1, 0, 0, 0, 0);
  p.add_polygon_point()->set_x(1.0);
  p.add_polygon_point()->set_x(2.0);
  Obstacle obs("1", p, true);
  EXPECT_TRUE(obs.polygon().corners().empty());
}

TEST_F(ObstacleTest, Ctor_WithTrajectory_AccumulatesPathLengthAndKeepsManeuver) {
  Obstacle obs("3", Vehicle(3, 0, 0, 0, 10.0), Prediction(0.0, 10.0, 6), false,
               ManeuverType::LEFT_CHANGE);
  ASSERT_TRUE(obs.HasTrajectory());
  EXPECT_EQ(obs.maneuver_type(), ManeuverType::LEFT_CHANGE);
  const auto pts = obs.trajectory().trajectory_point();
  EXPECT_NEAR(pts[0].path_point().s(), 0.0, 1e-9);
  EXPECT_NEAR(pts[5].path_point().s(), 25.0, 1e-9);
}

TEST_F(ObstacleTest, Ctor_LeadWithTrajectory_AccelerationFromFirstPointUnlessDirectV2v) {
  pnc::Trajectory traj = Prediction(0.0, 10.0, 4);
  traj.mutable_trajectory_point(0)->set_a(-2.5);
  pnc::PerceptionObstacle p = Vehicle(99991, 0, 0, 0, 10.0, 0.0);
  FLAGS_enable_direct_use_v2v_acceleration = false;
  Obstacle from_traj("99991", p, traj, false, 0, true);
  EXPECT_NEAR(from_traj.acceleration(), -2.5, 1e-9);
  FLAGS_enable_direct_use_v2v_acceleration = true;
  Obstacle direct("99991", p, traj, false, 0, true);
  EXPECT_NEAR(direct.acceleration(), 0.0, 1e-9);
}

TEST_F(ObstacleTest, GetPointAtTime_NoTrajectory_ReturnsCurrentStaticPose) {
  Obstacle obs("1", Vehicle(1, 5.0, 6.0, 0.5, 3.0), false);
  const auto pt = obs.GetPointAtTime(2.0);
  EXPECT_NEAR(pt.path_point().x(), 5.0, 1e-9);
  EXPECT_NEAR(pt.path_point().y(), 6.0, 1e-9);
  EXPECT_NEAR(pt.path_point().theta(), 0.5, 1e-9);
  EXPECT_NEAR(pt.v(), 0.0, 1e-9);
}

TEST_F(ObstacleTest, GetPointAtTime_ClampsAndInterpolates) {
  Obstacle obs("1", Vehicle(1, 0, 0, 0, 10.0), Prediction(0.0, 10.0, 5), false, 0);
  EXPECT_NEAR(obs.GetPointAtTime(-1.0).path_point().x(), 0.0, 1e-9);
  EXPECT_NEAR(obs.GetPointAtTime(99.0).path_point().x(), 20.0, 1e-9);
  EXPECT_NEAR(obs.GetPointAtTime(0.75).path_point().x(), 7.5, 1e-9);
}

TEST_F(ObstacleTest, BoundingBox_AtTimeAndAtS_FollowTrajectory) {
  Obstacle obs("1", Vehicle(1, 0, 0, 0, 10.0), Prediction(0.0, 10.0, 5), false, 0);
  const auto at_t = obs.GetBoundingBoxAtTime(1.0);
  EXPECT_NEAR(at_t.center().x(), 10.0, 1e-9);
  EXPECT_NEAR(at_t.length(), 4.0, 1e-9);
  EXPECT_NEAR(obs.GetBoundingBoxAtS(7.5).center().x(), 7.5, 1e-9);
  EXPECT_NEAR(obs.GetBoundingBoxAtS(-3.0).center().x(), 0.0, 1e-9);
  EXPECT_NEAR(obs.GetBoundingBoxAtS(99.0).center().x(), 20.0, 1e-9);
  Obstacle still("2", Vehicle(2, 3.0, 4.0, 0, 0), true);
  EXPECT_NEAR(still.GetBoundingBoxAtS(5.0).center().x(), 3.0, 1e-9);
}

TEST_F(ObstacleTest, GetBoundingBox_FromPathOrTrajectoryPoint) {
  Obstacle obs("1", Vehicle(1, 0, 0, 0, 0), true);
  pnc::PathPoint pp;
  pp.set_x(8.0);
  pp.set_y(-1.0);
  pp.set_theta(1.0);
  const auto box = obs.GetBoundingBox(pp);
  EXPECT_NEAR(box.center().x(), 8.0, 1e-9);
  EXPECT_NEAR(box.heading(), 1.0, 1e-9);
  pnc::TrajectoryPoint tp;
  tp.mutable_path_point()->CopyFrom(pp);
  EXPECT_NEAR(obs.GetBoundingBox(tp).center().y(), -1.0, 1e-9);
}

TEST_F(ObstacleTest, GetPolygon_RigidlyMovedToPoint) {
  pnc::PerceptionObstacle p = Vehicle(1, 0, 0, 0, 0);
  for (const auto& c : std::vector<std::pair<double, double>>{
           {-2, -1}, {2, -1}, {2, 1}, {-2, 1}}) {
    auto* pt = p.add_polygon_point();
    pt->set_x(c.first);
    pt->set_y(c.second);
  }
  Obstacle obs("1", p, true);
  pnc::PathPoint target;
  target.set_x(10.0);
  target.set_y(5.0);
  target.set_theta(M_PI / 2);  // rotate 90 deg
  const pnc::Polygon2d moved = obs.GetPolygon(target);
  EXPECT_NEAR(moved.min_x(), 9.0, 1e-9);
  EXPECT_NEAR(moved.max_x(), 11.0, 1e-9);
  EXPECT_NEAR(moved.min_y(), 3.0, 1e-9);
  EXPECT_NEAR(moved.max_y(), 7.0, 1e-9);
  EXPECT_TRUE(moved.IsPointIn(pnc::Vec2d(10.0, 5.0)));
  EXPECT_TRUE(moved.IsPointIn(pnc::Vec2d(10.0, 6.8)));   // long side now along y
  EXPECT_FALSE(moved.IsPointIn(pnc::Vec2d(11.8, 5.0)));
}

TEST_F(ObstacleTest, GetPolygon_NoValidPolygon_ReturnsItAsIs) {
  Obstacle obs("1", Vehicle(1, 0, 0, 0, 0), true);
  pnc::PathPoint target;
  target.set_x(10.0);
  EXPECT_TRUE(obs.GetPolygon(target).corners().empty());
}

TEST_F(ObstacleTest, IsValidPerceptionObstacle_RejectsEachBadField) {
  pnc::PerceptionObstacle good = Vehicle(1, 0, 0, 0, 1.0);
  EXPECT_TRUE(Obstacle::IsValidPerceptionObstacle(good));

  pnc::PerceptionObstacle p = good;
  p.set_is_debug_obstacle(2);
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
  p = good;
  p.set_whole_ass_status(2);
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
  p = good;
  p.set_length(0.0);
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
  p = good;
  p.set_width(-1.0);
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
  p = good;
  p.set_height(0.0);
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
  p = good;
  p.mutable_velocity()->set_x(std::nan(""));
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
  // Tiny object at > 10 m/s is a perception glitch.
  p = good;
  p.set_length(0.8);
  p.set_width(0.8);
  p.mutable_velocity()->set_x(12.0);
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
  p = good;
  p.add_polygon_point()->set_x(std::nan(""));
  EXPECT_FALSE(Obstacle::IsValidPerceptionObstacle(p));
}

TEST_F(ObstacleTest, IsPolygonOnly_NeedsZeroSizeAndThreePoints) {
  EXPECT_TRUE(Obstacle::IsPolygonOnlyObstacle(
      PolygonOnly(1, {{0, 0}, {1, 0}, {1, 1}})));
  EXPECT_FALSE(Obstacle::IsPolygonOnlyObstacle(PolygonOnly(1, {{0, 0}, {1, 0}})));
  EXPECT_FALSE(Obstacle::IsPolygonOnlyObstacle(Vehicle(1, 0, 0, 0, 0)));
  // A polygon-only target is valid without length/width/height.
  EXPECT_TRUE(Obstacle::IsValidPerceptionObstacle(
      PolygonOnly(1, {{0, 0}, {1, 0}, {1, 1}})));
}

TEST_F(ObstacleTest, ObstacleId_RenamesOnlyPlatoonReservedRange) {
  EXPECT_EQ(Obstacle::ObstacleId(123), "123");
  EXPECT_EQ(Obstacle::ObstacleId(99989), "99989");
  EXPECT_EQ(Obstacle::ObstacleId(99990), "1099990");
  EXPECT_EQ(Obstacle::ObstacleId(99999), "1099999");
  EXPECT_EQ(Obstacle::ObstacleId(100000), "100000");
}

TEST_F(ObstacleTest, IsValidTrajectoryPoint_RejectsMissingPathAndNan) {
  pnc::TrajectoryPoint ok;
  ok.mutable_path_point()->set_x(1.0);
  EXPECT_TRUE(Obstacle::IsValidTrajectoryPoint(ok));
  pnc::TrajectoryPoint no_path;
  EXPECT_FALSE(Obstacle::IsValidTrajectoryPoint(no_path));
  pnc::TrajectoryPoint nan_x = ok;
  nan_x.mutable_path_point()->set_x(std::nan(""));
  EXPECT_FALSE(Obstacle::IsValidTrajectoryPoint(nan_x));
  pnc::TrajectoryPoint nan_v = ok;
  nan_v.set_v(std::nan(""));
  EXPECT_FALSE(Obstacle::IsValidTrajectoryPoint(nan_v));
  pnc::TrajectoryPoint nan_t = ok;
  nan_t.set_relative_time(std::nan(""));
  EXPECT_FALSE(Obstacle::IsValidTrajectoryPoint(nan_t));
}

TEST_F(ObstacleTest, CreateObstacles_NoTrajectory_OneObstaclePerValidTarget) {
  auto msg = Predictions({NoTrajectory(Vehicle(11, 20, 3, 0, 0), true),
                          NoTrajectory(Vehicle(12, 30, -3, 0, 2.0), false)});
  auto obstacles = Obstacle::CreateObstacles(msg);
  ASSERT_EQ(obstacles.size(), 2u);
  EXPECT_EQ(obstacles.front()->id(), "11");
  EXPECT_TRUE(obstacles.front()->is_static());
  EXPECT_FALSE(obstacles.back()->is_static());
  EXPECT_NEAR(obstacles.back()->bounding_box().center().x(), 30.0, 1e-9);
}

TEST_F(ObstacleTest, CreateObstacles_SkipsInvalidTargetsAndInvalidTrajectories) {
  pnc::PerceptionObstacle bad_size = Vehicle(21, 10, 0, 0, 0);
  bad_size.set_length(0.0);
  pnc::Trajectory bad_traj = Prediction(0.0, 5.0, 4);
  bad_traj.mutable_trajectory_point(2)->mutable_path_point()->set_x(std::nan(""));
  auto msg = Predictions({
      NoTrajectory(bad_size),
      WithTrajectory(Vehicle(22, 0, 0, 0, 5.0), bad_traj),
      WithTrajectory(Vehicle(23, 0, 0, 0, 5.0), Prediction(0.0, 5.0, 4)),
  });
  auto obstacles = Obstacle::CreateObstacles(msg);
  ASSERT_EQ(obstacles.size(), 1u);
  EXPECT_EQ(obstacles.front()->id(), "23");
  EXPECT_TRUE(obstacles.front()->HasTrajectory());
}

TEST_F(ObstacleTest, CreateObstacles_PlatoonReservedId_IsRenamed) {
  auto msg = Predictions({NoTrajectory(Vehicle(99992, 20, 0, 0, 0))});
  auto obstacles = Obstacle::CreateObstacles(msg);
  ASSERT_EQ(obstacles.size(), 1u);
  EXPECT_EQ(obstacles.front()->id(), "1099992");
}

TEST_F(ObstacleTest, CreateObstacles_PolygonOnly_GetsOccIdAndSpeedBasedStaticness) {
  const std::vector<std::pair<double, double>> sq = {
      {10, 5}, {12, 5}, {12, 7}, {10, 7}};
  auto msg = Predictions({NoTrajectory(PolygonOnly(-1, sq, 0.2), false),
                          NoTrajectory(PolygonOnly(-1, sq, 3.0), true)});
  auto obstacles = Obstacle::CreateObstacles(msg);
  ASSERT_EQ(obstacles.size(), 2u);
  const auto& first = *obstacles.front();
  const auto& second = *obstacles.back();
  EXPECT_EQ(first.id(), "occ_0");
  EXPECT_EQ(second.id(), "occ_1");
  EXPECT_TRUE(first.is_occ());
  EXPECT_TRUE(first.use_polygon_geometry());
  EXPECT_FALSE(first.is_virtual());
  // Slow polygon is static whatever upstream says; fast one is not.
  EXPECT_TRUE(first.is_static());
  EXPECT_FALSE(second.is_static());
  EXPECT_NEAR(first.polygon().min_x(), 10.0, 1e-9);
  EXPECT_NEAR(first.polygon().max_y(), 7.0, 1e-9);
}

TEST_F(ObstacleTest, CreateObstacles_PolygonOnlyDegenerate_IsDropped) {
  // Three collinear points: no valid convex polygon.
  auto msg = Predictions({NoTrajectory(PolygonOnly(-1, {{0, 0}, {1, 0}, {2, 0}}))});
  EXPECT_TRUE(Obstacle::CreateObstacles(msg).empty());
}

TEST_F(ObstacleTest, CreateObstacles_SizedObstacle_PolygonGeometryFollowsFlag) {
  pnc::PerceptionObstacle p = Vehicle(31, 20, 0, 0, 0);
  for (const auto& c : std::vector<std::pair<double, double>>{
           {18, -1}, {22, -1}, {22, 1}, {18, 1}}) {
    auto* pt = p.add_polygon_point();
    pt->set_x(c.first);
    pt->set_y(c.second);
  }
  auto msg = Predictions({NoTrajectory(p)});
  FLAGS_use_polygon_for_sized_obstacle = false;
  EXPECT_FALSE(Obstacle::CreateObstacles(msg).front()->use_polygon_geometry());
  FLAGS_use_polygon_for_sized_obstacle = true;
  EXPECT_TRUE(Obstacle::CreateObstacles(msg).front()->use_polygon_geometry());
}

TEST_F(ObstacleTest, CreateObstacles_MovesTargetsFromPredictionPoseToCurrentPose) {
  // Ego (the "to" pose) sits at the origin; the prediction was made when ego
  // was elsewhere, so the same map-frame target must appear shifted.
  auto msg = Predictions({NoTrajectory(Vehicle(41, 20, 0, 0, 0))});
  msg.mutable_localization_pose()->set_x(-10.0);
  msg.mutable_localization_pose()->set_theta(0.0);
  auto moved = Obstacle::CreateObstacles(msg);
  ASSERT_EQ(moved.size(), 1u);
  const double dx = moved.front()->bounding_box().center().x() - 20.0;
  EXPECT_NEAR(std::fabs(dx), 10.0, 1e-6);
}

TEST_F(ObstacleTest, CreateObstacles_AlignsMovingTargetToPlanningTimeZeroPoint) {
  FLAGS_enable_obstacle_time_alignment = true;
  // Perception position lags: trajectory point 0 (t = 0) is 1.2 m ahead.
  pnc::PerceptionObstacle p = Vehicle(51, 0.0, 0.0, 0.0, 10.0);
  p.set_message_source(0);
  pnc::Trajectory traj = Prediction(1.2, 10.0, 5);
  auto obstacles = Obstacle::CreateObstacles(
      Predictions({WithTrajectory(p, traj, false)}));
  ASSERT_EQ(obstacles.size(), 1u);
  EXPECT_NEAR(obstacles.front()->bounding_box().center().x(), 1.2, 1e-9);
}

TEST_F(ObstacleTest, CreateObstacles_NoAlignmentForStaticV2vOrFlagOffOrNoZeroPoint) {
  pnc::PerceptionObstacle moving = Vehicle(52, 0.0, 0.0, 0.0, 10.0);
  moving.set_message_source(0);
  const pnc::Trajectory traj = Prediction(1.2, 10.0, 5);

  FLAGS_enable_obstacle_time_alignment = true;
  auto stat = Obstacle::CreateObstacles(Predictions({WithTrajectory(moving, traj, true)}));
  EXPECT_NEAR(stat.front()->bounding_box().center().x(), 0.0, 1e-9);

  pnc::PerceptionObstacle v2v = moving;
  v2v.set_message_source(1);
  auto from_v2v = Obstacle::CreateObstacles(Predictions({WithTrajectory(v2v, traj)}));
  EXPECT_NEAR(from_v2v.front()->bounding_box().center().x(), 0.0, 1e-9);

  pnc::Trajectory late = Prediction(1.2, 10.0, 5, 0.3);  // first point t = 0.3
  auto not_aligned = Obstacle::CreateObstacles(Predictions({WithTrajectory(moving, late)}));
  EXPECT_NEAR(not_aligned.front()->bounding_box().center().x(), 0.0, 1e-9);

  pnc::PerceptionObstacle slow = moving;
  slow.mutable_velocity()->set_x(0.2);
  auto slow_obs = Obstacle::CreateObstacles(Predictions({WithTrajectory(slow, traj)}));
  EXPECT_NEAR(slow_obs.front()->bounding_box().center().x(), 0.0, 1e-9);

  FLAGS_enable_obstacle_time_alignment = false;
  auto off = Obstacle::CreateObstacles(Predictions({WithTrajectory(moving, traj)}));
  EXPECT_NEAR(off.front()->bounding_box().center().x(), 0.0, 1e-9);
}

TEST_F(ObstacleTest, CreateStaticVirtualObstacle_IsVirtualStaticWithBoxGeometry) {
  const pnc::Box2d box({5.0, 1.0}, 0.2, 3.0, 4.0);
  auto obs = Obstacle::CreateStaticVirtualObstacles("stop_wall", box);
  EXPECT_TRUE(obs->is_virtual());
  EXPECT_TRUE(obs->is_static());
  EXPECT_LT(obs->perception_id(), 0);
  EXPECT_NEAR(obs->bounding_box().center().x(), 5.0, 1e-9);
  EXPECT_NEAR(obs->bounding_box().length(), 3.0, 1e-9);
  EXPECT_NEAR(obs->speed(), 0.0, 1e-9);
}

TEST_F(ObstacleTest, CreateObstacle_FromBoxAndTrajectory_IsRealNotVirtual) {
  const pnc::Box2d box({0.0, 0.0}, 0.0, 4.0, 2.0);
  std::vector<pnc::TrajectoryPoint> traj;
  const pnc::Trajectory src = Prediction(0.0, 5.0, 4);
  for (const auto& p : src.trajectory_point()) traj.push_back(p);
  auto obs = Obstacle::CreateObstacle("sim_car", 5.0, -0.5, box, traj,
                                      ManeuverType::STRAIGHT, false);
  EXPECT_FALSE(obs->is_virtual());
  EXPECT_NEAR(obs->speed(), 5.0, 1e-9);
  EXPECT_NEAR(obs->acceleration(), -0.5, 1e-9);
  EXPECT_EQ(obs->maneuver_type(), ManeuverType::STRAIGHT);
  EXPECT_TRUE(obs->HasTrajectory());
}

TEST_F(ObstacleTest, Decisions_AcceptOnlyMatchingKind) {
  Obstacle obs("1", Vehicle(1, 0, 0, 0, 0), true);
  ObjectDecisionType stop, follow, yield, overtake, ignore, nudge;
  stop.mutable_stop();
  follow.mutable_follow();
  yield.mutable_yield();
  overtake.mutable_overtake();
  ignore.mutable_ignore();
  nudge.mutable_nudge();

  EXPECT_FALSE(obs.HasLongitudinalDecision());
  EXPECT_FALSE(obs.HasLateralDecision());
  EXPECT_FALSE(obs.set_longitudinal_decision(nudge));
  EXPECT_FALSE(obs.set_lateral_decision(stop));
  for (const auto* d : {&stop, &follow, &yield, &overtake, &ignore}) {
    EXPECT_TRUE(obs.set_longitudinal_decision(*d));
  }
  EXPECT_TRUE(obs.set_lateral_decision(nudge));
  EXPECT_TRUE(obs.set_lateral_decision(ignore));
  EXPECT_TRUE(obs.HasLongitudinalDecision());
  EXPECT_TRUE(obs.HasLateralDecision());
  EXPECT_TRUE(obs.IsLongitudinalIgnore());
  EXPECT_TRUE(obs.IsLateralIgnore());
  EXPECT_TRUE(obs.IsIgnore());
  EXPECT_TRUE(obs.longitudinal_decision().has_ignore());
  EXPECT_TRUE(obs.lateral_decision().has_ignore());
  obs.set_longitudinal_decision(stop);
  EXPECT_FALSE(obs.IsIgnore());
  EXPECT_FALSE(obs.IsLongitudinalIgnore());
  EXPECT_TRUE(obs.IsLongitudinalDecision(follow));
  EXPECT_FALSE(obs.IsLateralDecision(follow));
  EXPECT_FALSE(obs.DebugString().empty());
}

TEST_F(ObstacleTest, Boundaries_ProjectInfoAndStBoundaryStorage) {
  Obstacle obs("1", Vehicle(1, 0, 0, 0, 0), true);
  SLBoundary sl;
  sl.set_start_s(3.0);
  obs.set_sl_boundary(sl);
  EXPECT_DOUBLE_EQ(obs.sl_boundary().start_s(), 3.0);
  std::vector<std::pair<STPoint, STPoint>> pairs = {
      {STPoint(1, 0), STPoint(2, 0)}, {STPoint(1, 1), STPoint(2, 1)}};
  obs.set_st_boundary(STBoundary(pairs));
  EXPECT_FALSE(obs.st_boundary().IsEmpty());
  obs.EraseStBoundary();
  EXPECT_TRUE(obs.st_boundary().IsEmpty());
  obs.InsertProjectInfo(ProjectInfo("lane_a", 4.0, 0.5));
  obs.set_nearest_project_info(ProjectInfo("lane_b", 1.0, -0.2));
  ASSERT_EQ(obs.project_infos().size(), 1u);
  EXPECT_EQ(obs.project_infos()[0].lane_id, "lane_a");
  EXPECT_EQ(obs.nearest_project_info().lane_id, "lane_b");
  EXPECT_NEAR(obs.length(), 4.0, 1e-9);
  obs.set_id("renamed");
  EXPECT_EQ(obs.id(), "renamed");
  obs.mutable_longitudinal_decision()->mutable_stop();
  EXPECT_TRUE(obs.HasLongitudinalDecision());
}

class PathDecisionTest : public ::testing::Test {
 protected:
  static Obstacle MakeObstacle(const std::string& id) {
    pnc::PerceptionObstacle p;
    p.set_id(5);
    p.set_length(4.0);
    p.set_width(2.0);
    return Obstacle(id, p, true);
  }
};

TEST_F(PathDecisionTest, AddFind_ReplacesSameId) {
  PathDecision decision;
  ASSERT_NE(decision.AddObstacle(MakeObstacle("a")), nullptr);
  decision.AddObstacle(MakeObstacle("b"));
  decision.AddObstacle(MakeObstacle("a"));
  EXPECT_EQ(decision.obstacles().Items().size(), 2u);
  EXPECT_NE(decision.Find("a"), nullptr);
  EXPECT_EQ(decision.Find("zzz"), nullptr);
  const PathDecision& cdecision = decision;
  EXPECT_NE(cdecision.Find("b"), nullptr);
}

TEST_F(PathDecisionTest, SetDecisions_UnknownIdFails_KnownIdChecksKind) {
  PathDecision decision;
  decision.AddObstacle(MakeObstacle("a"));
  ObjectDecisionType stop, nudge;
  stop.mutable_stop();
  nudge.mutable_nudge();
  EXPECT_FALSE(decision.SetLongitudinalDecision("zzz", stop));
  EXPECT_FALSE(decision.SetLateralDecision("zzz", nudge));
  EXPECT_TRUE(decision.SetLongitudinalDecision("a", stop));
  EXPECT_TRUE(decision.SetLateralDecision("a", nudge));
  EXPECT_FALSE(decision.SetLongitudinalDecision("a", nudge));
  EXPECT_TRUE(decision.Find("a")->longitudinal_decision().has_stop());
}

TEST_F(PathDecisionTest, StBoundaries_SetAndErase) {
  PathDecision decision;
  decision.AddObstacle(MakeObstacle("a"));
  decision.AddObstacle(MakeObstacle("b"));
  std::vector<std::pair<STPoint, STPoint>> pairs = {
      {STPoint(1, 0), STPoint(2, 0)}, {STPoint(1, 1), STPoint(2, 1)}};
  decision.SetSTBoundary("a", STBoundary(pairs));
  decision.SetSTBoundary("missing", STBoundary(pairs));
  EXPECT_FALSE(decision.Find("a")->st_boundary().IsEmpty());
  EXPECT_TRUE(decision.Find("b")->st_boundary().IsEmpty());
  decision.EraseStBoundaries();
  EXPECT_TRUE(decision.Find("a")->st_boundary().IsEmpty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
