/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <limits>

#include "common/geometry/geometry2d.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"
#include "gtest/gtest.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"

namespace deepway {
namespace safety_guardian {
namespace prediction_obstacle_enrichment_test_hooks {
geometry::Point2D WorldVectorToEgoForTest(double, double, double);
geometry::Point2D EgoVectorToWorldForTest(double, double, double);
geometry::Point2D WorldPointToEgoForTest(double, double, double, double, double);
geometry::Point2D EgoVelocityWorldForTest(const EgoState&);
geometry::Point2D EgoAccelerationWorldForTest(const EgoState&);
bool IsFiniteObstaclePoseForTest(const WorldModelObstacle&);
geometry::Polygon2D BuildObstaclePolygonForTest(const WorldModelObstacle&);
double SolveClosingTimeForTest(double, double, double, double);
bool PolygonsOverlapForTest(const geometry::Polygon2D&, bool, double, double,
                            double, double, const geometry::Polygon2D&);
bool PassesCrossingVelocityGateForTest(
    bool, double, const PredictionObstacleEnrichmentOptions&);
double AbsHeadingDiffForTest(double, double);
}  // namespace prediction_obstacle_enrichment_test_hooks

namespace {

TEST(PredictionEnrichmentHelpersTest, Transforms) {
  using namespace prediction_obstacle_enrichment_test_hooks;
  auto v = WorldVectorToEgoForTest(1.0, 0.0, 0.0);
  EXPECT_NEAR(v.x, 1.0, 1e-12);
  EXPECT_NEAR(v.y, 0.0, 1e-12);
  v = WorldVectorToEgoForTest(1.0, 0.0, M_PI / 2.0);
  EXPECT_NEAR(v.x, 0.0, 1e-12);
  EXPECT_NEAR(v.y, -1.0, 1e-12);
  auto w = EgoVectorToWorldForTest(1.0, 0.0, M_PI / 2.0);
  EXPECT_NEAR(w.x, 0.0, 1e-12);
  EXPECT_NEAR(w.y, 1.0, 1e-12);
  auto p = WorldPointToEgoForTest(2.0, 3.0, 1.0, 1.0, 0.0);
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 2.0, 1e-12);

  EgoState ego;
  ego.speed_mps = 10.0;
  ego.lateral_speed_mps = 2.0;
  ego.acceleration_mps2 = 1.0;
  ego.lateral_acceleration_mps2 = 0.5;
  const auto vel = EgoVelocityWorldForTest(ego);
  EXPECT_NEAR(vel.x, 10.0, 1e-12);
  EXPECT_NEAR(vel.y, 2.0, 1e-12);
  const auto acc = EgoAccelerationWorldForTest(ego);
  EXPECT_NEAR(acc.x, 1.0, 1e-12);
  EXPECT_NEAR(acc.y, 0.5, 1e-12);
}

TEST(PredictionEnrichmentHelpersTest, ObstaclePoseAndPolygon) {
  using namespace prediction_obstacle_enrichment_test_hooks;
  WorldModelObstacle obstacle;
  EXPECT_TRUE(IsFiniteObstaclePoseForTest(obstacle));
  obstacle.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(IsFiniteObstaclePoseForTest(obstacle));
  obstacle = WorldModelObstacle{};
  obstacle.heading = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(IsFiniteObstaclePoseForTest(obstacle));

  obstacle = WorldModelObstacle{};
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  EXPECT_EQ(BuildObstaclePolygonForTest(obstacle).size(), 4U);
  obstacle.polygon_points = {{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}};
  EXPECT_EQ(BuildObstaclePolygonForTest(obstacle).size(), 4U);
}

TEST(PredictionEnrichmentHelpersTest, ClosingTime) {
  using namespace prediction_obstacle_enrichment_test_hooks;
  EXPECT_DOUBLE_EQ(SolveClosingTimeForTest(0.0, 10.0, 0.0, 5.0), 5.0);
  EXPECT_DOUBLE_EQ(SolveClosingTimeForTest(10.0, 0.0, 0.0, 5.0), 5.0);
  EXPECT_DOUBLE_EQ(SolveClosingTimeForTest(10.0, -1.0, 0.0, 5.0), 5.0);
  EXPECT_NEAR(SolveClosingTimeForTest(10.0, 2.0, 0.0, 5.0), 5.0, 1e-12);
  EXPECT_GT(SolveClosingTimeForTest(10.0, 2.0, 1.0, 5.0), 0.0);
  EXPECT_GE(SolveClosingTimeForTest(10.0, 2.0, -1.0, 5.0), 0.0);
  EXPECT_GE(SolveClosingTimeForTest(10.0, -2.0, 1.0, 5.0), 0.0);
}

TEST(PredictionEnrichmentHelpersTest, PolygonOverlapAndGates) {
  using namespace prediction_obstacle_enrichment_test_hooks;
  const geometry::Polygon2D square = {{-1.0, -1.0}, {1.0, -1.0},
                                      {1.0, 1.0}, {-1.0, 1.0}};
  const geometry::Polygon2D far = {{10.0, 10.0}, {11.0, 10.0},
                                   {11.0, 11.0}, {10.0, 11.0}};
  EXPECT_FALSE(PolygonsOverlapForTest({}, true, -1, 1, -1, 1, square));
  EXPECT_FALSE(PolygonsOverlapForTest(square, false, -1, 1, -1, 1, square));
  EXPECT_FALSE(PolygonsOverlapForTest(square, true, -1, 1, -1, 1, {}));
  EXPECT_TRUE(PolygonsOverlapForTest(square, true, -1, 1, -1, 1, square));
  EXPECT_FALSE(PolygonsOverlapForTest(square, true, -1, 1, -1, 1, far));

  PredictionObstacleEnrichmentOptions options;
  options.crossing_min_lat_closing_mps = 0.5;
  EXPECT_TRUE(PassesCrossingVelocityGateForTest(true, -1.0, options));
  EXPECT_FALSE(PassesCrossingVelocityGateForTest(true, 1.0, options));
  EXPECT_TRUE(PassesCrossingVelocityGateForTest(false, 1.0, options));
  EXPECT_FALSE(PassesCrossingVelocityGateForTest(false, -1.0, options));

  EXPECT_NEAR(AbsHeadingDiffForTest(0.0, 0.0), 0.0, 1e-12);
  EXPECT_NEAR(AbsHeadingDiffForTest(M_PI, -M_PI), 0.0, 1e-12);
  EXPECT_GT(AbsHeadingDiffForTest(0.0, M_PI / 2.0), 1.0);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
namespace deepway {
namespace safety_guardian {
namespace prediction_obstacle_enrichment_test_hooks {
struct ProjectionForTest {
  bool valid = false;
  bool clamped_to_endpoint = false;
  double s = 0.0;
  double l = 0.0;
  double distance_m = 0.0;
  double tangent_x = 1.0;
  double tangent_y = 0.0;
};
bool ProjectPointToPathForTest(double, double,
                               const std::vector<WorldModelTrajectoryPoint>&,
                               double, double, ProjectionForTest*);
EgoFrontProjection EgoFrontProjectionForTest(
    const EgoState&, const std::vector<WorldModelTrajectoryPoint>&,
    const PredictionObstacleEnrichmentOptions&);
std::pair<geometry::Point2D, geometry::Point2D> EgoFrontEdgeForTest(
    const EgoState&, const PredictionObstacleEnrichmentOptions&);
}  // namespace prediction_obstacle_enrichment_test_hooks

namespace {

std::vector<WorldModelTrajectoryPoint> StraightPath() {
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = 0; i <= 10; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.s = 5.0 * i;
    path.push_back(point);
  }
  return path;
}

TEST(PredictionEnrichmentHelpersTest, PointToPathProjection) {
  using namespace prediction_obstacle_enrichment_test_hooks;
  const auto path = StraightPath();
  ProjectionForTest projection;
  EXPECT_FALSE(ProjectPointToPathForTest(0.0, 0.0, {}, 0.0, 100.0,
                                         &projection));
  EXPECT_FALSE(ProjectPointToPathForTest(0.0, 0.0, {path.front()}, 0.0, 100.0,
                                         &projection));
  EXPECT_TRUE(ProjectPointToPathForTest(10.0, 2.0, path, 0.0, 100.0,
                                        &projection));
  EXPECT_TRUE(projection.valid);
  EXPECT_NEAR(projection.s, 10.0, 1e-9);
  EXPECT_NEAR(projection.l, 2.0, 1e-9);
  EXPECT_NEAR(projection.distance_m, 2.0, 1e-9);

  EXPECT_TRUE(ProjectPointToPathForTest(-5.0, 1.0, path, 0.0, 100.0,
                                        &projection));
  EXPECT_TRUE(projection.clamped_to_endpoint);
  EXPECT_TRUE(ProjectPointToPathForTest(100.0, 1.0, path, 0.0, 100.0,
                                        &projection));
  EXPECT_TRUE(projection.clamped_to_endpoint);
  EXPECT_FALSE(ProjectPointToPathForTest(10.0, 0.0, path, 100.0, 200.0,
                                         &projection));
  EXPECT_FALSE(ProjectPointToPathForTest(10.0, 0.0, path, 0.0, 100.0, nullptr));

  auto broken = path;
  broken[0].x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(ProjectPointToPathForTest(10.0, 0.0, broken, 0.0, 100.0,
                                        &projection));
}

TEST(PredictionEnrichmentHelpersTest, FrontEdgeAndProjection) {
  using namespace prediction_obstacle_enrichment_test_hooks;
  EgoState ego;
  ego.loc_x = 0.0;
  ego.loc_y = 0.0;
  ego.loc_heading = 0.0;
  PredictionObstacleEnrichmentOptions options;
  options.ego_front_offset_m = 6.0;
  options.ego_half_width_m = 1.0;
  auto edge = EgoFrontEdgeForTest(ego, options);
  EXPECT_NEAR(edge.first.x, 6.0, 1e-9);
  EXPECT_NEAR(edge.first.y, 1.0, 1e-9);
  EXPECT_NEAR(edge.second.y, -1.0, 1e-9);
  ego.loc_heading = M_PI / 2.0;
  edge = EgoFrontEdgeForTest(ego, options);
  EXPECT_NEAR(edge.first.x, -1.0, 1e-9);
  EXPECT_NEAR(edge.first.y, 6.0, 1e-9);

  const auto path = StraightPath();
  ego.loc_heading = 0.0;
  const auto front = EgoFrontProjectionForTest(ego, path, options);
  EXPECT_TRUE(front.on_path);
  EXPECT_GT(front.s, 0.0);
  EXPECT_FALSE(EgoFrontProjectionForTest(ego, {}, options).on_path);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
