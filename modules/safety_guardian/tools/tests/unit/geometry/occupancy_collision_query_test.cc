/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/occupancy_collision_query.h"

#include <cmath>
#include <vector>

#include "common/ego/ego_predicted_trajectory.h"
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

EgoPredictedTrajectory StraightPath(int count, bool with_trailer) {
  EgoPredictedTrajectory path;
  path.trajectory_valid = true;
  for (int i = 0; i < count; ++i) {
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.2 * i;
    sample.path_s = 2.0 * i;
    sample.x = 2.0 * i;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.tractor_polygon = Box(sample.x, sample.y, 4.0, 2.0);
    if (with_trailer) {
      sample.trailer_valid = true;
      sample.trailer_axle_x = sample.x - 8.0;
      sample.trailer_axle_y = 0.0;
      sample.trailer_heading = 0.0;
      sample.trailer_polygon = Box(sample.trailer_axle_x, 0.0, 10.0, 2.0);
    }
    path.trajectory_samples.push_back(sample);
  }
  return path;
}

CollisionQueryObject Object(double x, double y) {
  CollisionQueryObject object;
  object.id = "occ";
  object.polygon = Box(x, y, 2.0, 2.0);
  return object;
}

TEST(OccupancyCollisionQueryTest, RejectsInvalidInputs) {
  EgoGeometryConfig geometry;
  EXPECT_FALSE(QueryOccupancyPathCollision(
                   EgoPredictedTrajectory{}, {Object(4.0, 0.0)}, geometry,
                   false, 0.5)
                   .valid);

  const auto path = StraightPath(8, false);
  EXPECT_FALSE(
      QueryOccupancyPathCollision(path, {}, geometry, false, 0.5).valid);
}

TEST(OccupancyCollisionQueryTest, DetectsTractorOverlapAndClearRoad) {
  const auto path = StraightPath(8, false);
  EgoGeometryConfig geometry;
  geometry.ego_front_offset_m = 2.0;
  geometry.ego_rear_offset_m = 1.0;
  geometry.ego_half_width_m = 1.0;

  const auto hit = QueryOccupancyPathCollision(
      path, {Object(6.0, 0.0)}, geometry, false, 0.5);
  EXPECT_TRUE(hit.valid);

  const auto clear = QueryOccupancyPathCollision(
      path, {Object(6.0, 100.0)}, geometry, false, 0.5);
  EXPECT_TRUE(std::isinf(clear.body_clearance_m) ||
              clear.body_clearance_m > 50.0);
}

TEST(OccupancyCollisionQueryTest, TrailerLayerRunsWhenJointed) {
  const auto path = StraightPath(8, true);
  EgoGeometryConfig geometry;
  geometry.ego_front_offset_m = 2.0;
  geometry.ego_rear_offset_m = 1.0;
  geometry.ego_half_width_m = 1.0;
  geometry.trailer.enabled = true;

  const auto hit = QueryOccupancyPathCollision(
      path, {Object(-6.0, 0.0)}, geometry, true, 0.5);
  EXPECT_TRUE(hit.valid);
}

TEST(OccupancyCollisionQueryTest, StaticPredictionQuery) {
  const auto path = StraightPath(8, false);
  EgoGeometryConfig geometry;
  geometry.ego_front_offset_m = 2.0;
  geometry.ego_rear_offset_m = 1.0;
  geometry.ego_half_width_m = 1.0;

  CollisionQueryObject degenerate;
  degenerate.id = "bad";
  degenerate.polygon = {{0.0, 0.0}, {1.0, 1.0}};
  EXPECT_FALSE(QueryStaticPredictionPathCollision(
                   path, {degenerate}, geometry, false, 1.6, 0.5)
                   .valid);

  const auto hit = QueryStaticPredictionPathCollision(
      path, {Object(6.0, 0.0)}, geometry, false, 1.6, 0.5);
  EXPECT_TRUE(hit.valid);

  const auto out_of_horizon = QueryStaticPredictionPathCollision(
      path, {Object(6.0, 0.0)}, geometry, false, -1.0, 0.5);
  EXPECT_FALSE(out_of_horizon.valid);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
namespace deepway {
namespace safety_guardian {
namespace {

TEST(OccupancyCollisionQueryTest, SkipsDegenerateObjectsAndSamples) {
  EgoGeometryConfig geometry;
  geometry.ego_front_offset_m = 2.0;
  geometry.ego_rear_offset_m = 1.0;
  geometry.ego_half_width_m = 1.0;

  auto path = StraightPath(8, false);
  path.trajectory_samples[3].tractor_polygon.clear();

  CollisionQueryObject degenerate;
  degenerate.id = "degenerate";
  degenerate.polygon = {{0.0, 0.0}, {1.0, 0.0}};
  EXPECT_TRUE(QueryOccupancyPathCollision(
                  path, {degenerate, Object(6.0, 100.0)}, geometry, false, 0.5)
                  .valid);

  EXPECT_FALSE(QueryStaticPredictionPathCollision(
                   path, {degenerate}, geometry, false, 1.6, 0.5)
                   .valid);
}

TEST(OccupancyCollisionQueryTest, TrailerDisabledAndMissingTrailerSamples) {
  auto path = StraightPath(8, true);
  EgoGeometryConfig geometry;
  geometry.ego_front_offset_m = 2.0;
  geometry.ego_rear_offset_m = 1.0;
  geometry.ego_half_width_m = 1.0;
  geometry.trailer.enabled = false;

  const auto tractor_hit = QueryOccupancyPathCollision(
      path, {Object(6.0, 0.0)}, geometry, true, 0.5);
  EXPECT_TRUE(tractor_hit.valid);

  geometry.trailer.enabled = true;
  for (auto& sample : path.trajectory_samples) {
    sample.trailer_valid = false;
  }
  const auto no_trailer = QueryOccupancyPathCollision(
      path, {Object(-6.0, 0.0)}, geometry, true, 0.5);
  EXPECT_FALSE(no_trailer.valid);
}

TEST(OccupancyCollisionQueryTest, DynamicObjectsAndExpansion) {
  const auto path = StraightPath(8, false);
  EgoGeometryConfig geometry;
  geometry.ego_front_offset_m = 2.0;
  geometry.ego_rear_offset_m = 1.0;
  geometry.ego_half_width_m = 1.0;

  WorldModelObstacle::PredictionTrajectory trajectory;
  WorldModelObstacle::TrajectoryPoint a;
  WorldModelObstacle::TrajectoryPoint b;
  b.x = 6.0;
  b.relative_time = 1.0;
  trajectory.points = {a, b};

  auto object = Object(6.0, 0.0);
  object.selected_trajectory = &trajectory;
  object.prediction_half_length_m = 2.0;
  object.prediction_half_width_m = 1.0;
  object.has_velocity = true;
  object.vx = 1.0;

  EXPECT_TRUE(QueryOccupancyPathCollision(path, {object}, geometry, false, 0.0)
                  .valid);
  EXPECT_TRUE(QueryOccupancyPathCollision(path, {object}, geometry, false, -1.0)
                  .valid);
  EXPECT_TRUE(QueryOccupancyPathCollision(path, {object}, geometry, false, 100.0)
                  .valid);

  const auto static_hit = QueryStaticPredictionPathCollision(
      path, {object}, geometry, false, 1.6, 0.0);
  EXPECT_TRUE(static_hit.valid);
  const auto static_zero_horizon = QueryStaticPredictionPathCollision(
      path, {object}, geometry, false, 0.0, 0.0);
  EXPECT_FALSE(static_zero_horizon.valid);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
