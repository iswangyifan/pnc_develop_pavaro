/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/collision_query_engine.h"

#include <cmath>
#include <limits>
#include <vector>

#include "common/types/trajectory_point.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

geometry::Polygon2D Box(double x, double y, double length, double width) {
  return {{x - length / 2.0, y - width / 2.0},
          {x + length / 2.0, y - width / 2.0},
          {x + length / 2.0, y + width / 2.0},
          {x - length / 2.0, y + width / 2.0}};
}

std::vector<WorldModelTrajectoryPoint> StraightPath() {
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = 0; i <= 10; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = 1.0 * i;
    point.y = 0.0;
    point.theta = 0.0;
    point.theta_sub = 0.0;
    point.theta_sub_valid = true;
    point.s = 1.0 * i;
    point.relative_time = 0.1 * i;
    point.v = 10.0;
    path.push_back(point);
  }
  return path;
}

CollisionQueryVehicleShape Shape() {
  CollisionQueryVehicleShape shape;
  shape.label = "body";
  shape.body = "TRACTOR";
  shape.ego_half_width_m = 1.0;
  shape.ego_front_offset_m = 2.0;
  shape.ego_rear_offset_m = 1.0;
  shape.lateral_buffer_m = 0.0;
  return shape;
}

CollisionQueryObject Object(double x, double y) {
  CollisionQueryObject object;
  object.id = "obj";
  object.index = 0;
  object.polygon = Box(x, y, 2.0, 2.0);
  return object;
}

TEST(CollisionQueryEngineTest, PointAndHelperFunctions) {
  WorldModelTrajectoryPoint point;
  EXPECT_TRUE(IsUsableCollisionTrajectoryPoint(point));
  point.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(IsUsableCollisionTrajectoryPoint(point));
  point.x = 0.0;
  point.s = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(IsUsableCollisionTrajectoryPoint(point));

  EXPECT_GE(DefaultCollisionQueryShiftRampS(0.0), 0.0);
  EXPECT_GT(DefaultCollisionQueryShiftRampS(2.0), 0.0);

  EXPECT_TRUE(CollisionPolygonCenter({}).x == 0.0);
  const auto center = CollisionPolygonCenter(Box(3.0, 4.0, 2.0, 2.0));
  EXPECT_DOUBLE_EQ(center.x, 3.0);
  EXPECT_DOUBLE_EQ(center.y, 4.0);

  EXPECT_STREQ(CollisionContactRegionToString(CollisionContactRegion::FRONT),
               "FRONT");
  EXPECT_STREQ(CollisionContactRegionToString(CollisionContactRegion::REAR),
               "REAR");
  EXPECT_STREQ(CollisionContactRegionToString(CollisionContactRegion::LEFT),
               "LEFT");
  EXPECT_STREQ(CollisionContactRegionToString(CollisionContactRegion::RIGHT),
               "RIGHT");
  EXPECT_STREQ(
      CollisionContactRegionToString(CollisionContactRegion::FRONT_LEFT),
      "FRONT_LEFT");
  EXPECT_STREQ(
      CollisionContactRegionToString(CollisionContactRegion::FRONT_RIGHT),
      "FRONT_RIGHT");
  EXPECT_STREQ(CollisionContactRegionToString(CollisionContactRegion::UNKNOWN),
               "UNKNOWN");
}

TEST(CollisionQueryEngineTest, TrailerAndSweptPolygon) {
  CollisionQueryTrailerGeometry geometry;
  EXPECT_TRUE(BuildTrailerCollisionTrajectory({}, geometry).empty());
  geometry.enabled = true;
  geometry.hitch_to_trailer_axle_m = 8.0;
  geometry.tractor_rear_axle_to_hitch_m = 0.3;
  const auto trailer =
      BuildTrailerCollisionTrajectory(StraightPath(), geometry);
  EXPECT_EQ(trailer.size(), StraightPath().size());

  const auto path = StraightPath();
  const auto polygon =
      BuildCollisionSweptVehiclePolygon(path.front(), path.back(), Shape(),
                                        CollisionQueryPathOptions{});
  EXPECT_EQ(polygon.size(), 4U);

  CollisionQueryPathOptions shifted;
  shifted.lateral_shift_direction = 1;
  shifted.lateral_shift_m = 2.0;
  shifted.lateral_shift_ramp_s = 1.0;
  EXPECT_EQ(BuildCollisionSweptVehiclePolygon(path.front(), path.back(), Shape(),
                                             shifted)
                .size(),
            4U);
}

TEST(CollisionQueryEngineTest, ProjectObjectPolygon) {
  CollisionQueryObject object = Object(5.0, 0.0);
  EXPECT_EQ(ProjectCollisionObjectPolygon(object, 0.0).size(), 4U);

  WorldModelObstacle::PredictionTrajectory trajectory;
  WorldModelObstacle::TrajectoryPoint a;
  WorldModelObstacle::TrajectoryPoint b;
  b.x = 10.0;
  b.y = 10.0;
  b.relative_time = 1.0;
  trajectory.points = {a, b};
  object.selected_trajectory = &trajectory;
  object.prediction_half_length_m = 2.0;
  object.prediction_half_width_m = 1.0;
  EXPECT_EQ(ProjectCollisionObjectPolygon(object, 0.5).size(), 4U);
  object.prediction_half_length_m = 0.0;
  EXPECT_EQ(ProjectCollisionObjectPolygon(object, 0.5).size(), 4U);
}

TEST(CollisionQueryEngineTest, PathAndSampleQueries) {
  const auto path = StraightPath();
  const std::vector<CollisionQueryVehicleShape> shapes = {Shape()};
  CollisionQueryPathOptions options;
  options.stop_on_first_overlap = true;
  options.max_refine_iterations = 1;

  auto result =
      QueryPathCollision(path, {Object(5.0, 0.0)}, shapes, options);
  EXPECT_TRUE(result.evaluated);
  ASSERT_FALSE(result.shapes.empty());
  EXPECT_TRUE(result.shapes.front().has_overlap);
  ASSERT_NE(result.FindShape("body"), nullptr);
  EXPECT_EQ(result.FindShape("missing"), nullptr);

  auto clear =
      QueryPathCollision(path, {Object(5.0, 100.0)}, shapes, options);
  EXPECT_TRUE(clear.evaluated);
  EXPECT_FALSE(clear.shapes.front().has_overlap);

  options.max_consider_path_s_m = 2.0;
  options.min_consider_time_sec = 0.2;
  options.max_consider_time_sec = 0.8;
  options.lateral_shift_direction = -1;
  options.lateral_shift_m = 1.0;
  options.lateral_shift_ramp_s = 0.5;
  EXPECT_TRUE(
      QueryPathCollision(path, {Object(5.0, 0.0)}, shapes, options).evaluated);

  EXPECT_FALSE(QueryPathCollision({}, {Object(5.0, 0.0)}, shapes, options)
                   .evaluated);
  EXPECT_FALSE(QueryPathCollision(path, {}, shapes, options).evaluated);
  EXPECT_FALSE(QueryPathCollision(path, {Object(5.0, 0.0)}, {}, options)
                   .evaluated);

  CollisionQueryPolygonSample sample;
  sample.polygon = Box(0.0, 0.0, 2.0, 2.0);
  sample.path_s_begin = 0.0;
  sample.path_s_end = 1.0;
  sample.time_begin = 0.0;
  sample.time_end = 0.1;
  auto sample_result = QueryPolygonSamplesCollision(
      {sample}, {Object(1.0, 0.0)}, "body", 0.5, true);
  EXPECT_TRUE(sample_result.evaluated);
  EXPECT_TRUE(QueryPolygonSamplesCollision({}, {}, "body", 0.0, false)
                  .evaluated == false);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway