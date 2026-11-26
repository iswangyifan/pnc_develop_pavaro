/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/geometry2d.h"

#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace geometry {
namespace {

Polygon2D Square(double cx, double cy, double half) {
  return {{cx - half, cy - half},
          {cx + half, cy - half},
          {cx + half, cy + half},
          {cx - half, cy + half}};
}

TEST(Geometry2dTest, ScalarHelpers) {
  EXPECT_DOUBLE_EQ(Clamp(-1.0, 0.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(Clamp(2.0, 0.0, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(Clamp(0.5, 0.0, 1.0), 0.5);
  EXPECT_NEAR(NormalizeAngle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(NormalizeAngle(3.0 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(NormalizeAngle(-3.0 * M_PI), -M_PI, 1e-12);
  EXPECT_TRUE(std::isnan(NormalizeAngle(
      std::numeric_limits<double>::quiet_NaN())));
  EXPECT_TRUE(IsFinitePoint({0.0, 0.0}));
  EXPECT_FALSE(IsFinitePoint(
      {std::numeric_limits<double>::quiet_NaN(), 0.0}));
}

TEST(Geometry2dTest, NormalizeAngleRejectsNonFiniteInput) {
  for (double angle : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(),
                       -std::numeric_limits<double>::infinity()}) {
    EXPECT_TRUE(std::isnan(NormalizeAngle(angle)));
  }
}

TEST(Geometry2dTest, NormalizeAngleHandlesLargeFiniteInput) {
  for (double angle : {1e20, -1e20, std::numeric_limits<double>::max(),
                       std::numeric_limits<double>::lowest()}) {
    const double normalized = NormalizeAngle(angle);
    EXPECT_TRUE(std::isfinite(normalized));
    EXPECT_GE(normalized, -M_PI);
    EXPECT_LE(normalized, M_PI);
    EXPECT_DOUBLE_EQ(NormalizeAngle(normalized), normalized);
    EXPECT_DOUBLE_EQ(NormalizeAngle(-angle), -normalized);
  }
}

TEST(Geometry2dTest, NormalizeAnglePreservesBoundaries) {
  for (double angle : {-M_PI, -0.0, 0.0, M_PI}) {
    EXPECT_DOUBLE_EQ(NormalizeAngle(angle), angle);
  }
  EXPECT_NEAR(NormalizeAngle(5.0 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(NormalizeAngle(-5.0 * M_PI), -M_PI, 1e-12);
  EXPECT_LT(NormalizeAngle(M_PI + 1e-6), 0.0);
  EXPECT_GT(NormalizeAngle(-M_PI - 1e-6), 0.0);
}

TEST(Geometry2dTest, PointAndSegmentDistance) {
  const Point2D a{0.0, 0.0};
  const Point2D b{4.0, 0.0};
  EXPECT_DOUBLE_EQ(Cross(a, b, {0.0, 2.0}), 8.0);
  EXPECT_DOUBLE_EQ(SquaredDistance(a, b), 16.0);
  EXPECT_DOUBLE_EQ(Distance(a, b), 4.0);

  EXPECT_TRUE(IsPointOnSegment({2.0, 0.0}, a, b));
  EXPECT_FALSE(IsPointOnSegment({5.0, 0.0}, a, b));
  EXPECT_FALSE(IsPointOnSegment(
      {std::numeric_limits<double>::quiet_NaN(), 0.0}, a, b));
  EXPECT_TRUE(IsPointOnSegment({0.0, 0.0}, a, a));

  EXPECT_TRUE(SegmentsIntersect(a, b, {2.0, -1.0}, {2.0, 1.0}));
  EXPECT_FALSE(SegmentsIntersect(a, b, {0.0, 1.0}, {4.0, 1.0}));
  EXPECT_FALSE(SegmentsIntersect(
      a, b, {std::numeric_limits<double>::quiet_NaN(), 0.0}, {2.0, 1.0}));
  EXPECT_TRUE(SegmentsIntersect(a, b, {1.0, 0.0}, {3.0, 0.0}));

  EXPECT_DOUBLE_EQ(DistancePointToSegment({2.0, 3.0}, a, b), 3.0);
  EXPECT_DOUBLE_EQ(DistancePointToSegment({-1.0, 0.0}, a, b), 1.0);
  EXPECT_DOUBLE_EQ(DistancePointToSegment({1.0, 1.0}, a, a), std::sqrt(2.0));
  EXPECT_DOUBLE_EQ(
      DistanceSegmentToSegment({1.0, -1.0}, {1.0, 1.0}, a, b), 0.0);
  EXPECT_DOUBLE_EQ(
      DistanceSegmentToSegment({1.0, 2.0}, {3.0, 2.0}, a, b), 2.0);
}

TEST(Geometry2dTest, PolygonPredicates) {
  const Polygon2D square = Square(0.0, 0.0, 1.0);
  EXPECT_TRUE(IsPointInsidePolygon({0.0, 0.0}, square));
  EXPECT_TRUE(IsPointInsidePolygon({1.0, 0.0}, square));
  EXPECT_FALSE(IsPointInsidePolygon({2.0, 0.0}, square));
  EXPECT_FALSE(IsPointInsidePolygon({0.0, 0.0}, {}));
  EXPECT_DOUBLE_EQ(DistancePointToPolygon({0.0, 0.0}, square), 0.0);
  EXPECT_DOUBLE_EQ(DistancePointToPolygon({3.0, 0.0}, square), 2.0);
  EXPECT_DOUBLE_EQ(
      DistancePointToPolygon({3.0, 0.0}, {}),
      std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(
      DistanceSegmentToPolygon({3.0, -1.0}, {3.0, 1.0}, square), 2.0);
  EXPECT_DOUBLE_EQ(DistancePolygonToPolygon(square, square), 0.0);
  EXPECT_DOUBLE_EQ(
      DistancePolygonToPolygon(square, Square(5.0, 0.0, 1.0)), 3.0);
}

TEST(Geometry2dTest, AabbHelpers) {
  Aabb2D bounds;
  EXPECT_FALSE(bounds.valid);
  ExpandAabb({1.0, 2.0}, &bounds);
  EXPECT_TRUE(bounds.valid);
  ExpandAabb({-1.0, 4.0}, &bounds);
  EXPECT_DOUBLE_EQ(bounds.min_x, -1.0);
  EXPECT_DOUBLE_EQ(bounds.max_x, 1.0);
  EXPECT_DOUBLE_EQ(bounds.min_y, 2.0);
  EXPECT_DOUBLE_EQ(bounds.max_y, 4.0);

  const Aabb2D square_bounds = ComputeAabb(Square(0.0, 0.0, 1.0));
  EXPECT_DOUBLE_EQ(square_bounds.min_x, -1.0);
  EXPECT_TRUE(AabbOverlap(square_bounds, MakeAabb(-0.5, 0.5, -0.5, 0.5), 0.0));
  EXPECT_FALSE(
      AabbOverlap(square_bounds, MakeAabb(5.0, 6.0, 5.0, 6.0), 0.0));
  EXPECT_TRUE(
      AabbOverlap(square_bounds, MakeAabb(5.0, 6.0, -0.5, 0.5), 5.0));
}

TEST(Geometry2dTest, PolygonConstruction) {
  const Polygon2D box = BuildOrientedBox({0.0, 0.0}, 0.0, 2.0, 1.0);
  EXPECT_EQ(box.size(), 4U);
  EXPECT_EQ(BuildOrientedBox({0.0, 0.0}, 0.0, 2.0, 1.0).size(), 4U);

  const Polygon2D vehicle =
      BuildVehicleBoxFromReference({0.0, 0.0}, 0.0, 2.0, 1.0, 1.0);
  EXPECT_EQ(vehicle.size(), 4U);

  const Polygon2D inflated = InflatePolygon(Square(0.0, 0.0, 1.0), 1.0);
  EXPECT_EQ(inflated.size(), 4U);
  EXPECT_TRUE(InflatePolygon({}, 1.0).empty());

  EXPECT_TRUE(ConvexHull({}).empty());
  EXPECT_EQ(ConvexHull({{0.0, 0.0}}).size(), 1U);
  EXPECT_EQ(ConvexHull({{0.0, 0.0}, {1.0, 0.0}}).size(), 2U);
  EXPECT_EQ(ConvexHull({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}}).size(), 2U);
  EXPECT_EQ(ConvexHull({{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}}).size(),
            4U);

  Point2D direction;
  EXPECT_TRUE(BuildDirectionBetweenPoints({0.0, 0.0}, {1.0, 0.0}, &direction));
  EXPECT_NEAR(direction.x, 1.0, 1e-12);
  EXPECT_NEAR(direction.y, 0.0, 1e-12);
  EXPECT_FALSE(BuildDirectionBetweenPoints({0.0, 0.0}, {0.0, 0.0}, &direction));
  EXPECT_FALSE(BuildDirectionBetweenPoints({0.0, 0.0}, {1.0, 0.0}, nullptr));
}

}  // namespace
}  // namespace geometry
}  // namespace safety_guardian
}  // namespace deepway
