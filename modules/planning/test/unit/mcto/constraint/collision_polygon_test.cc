/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.h"

#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "common/math/box2d.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {

namespace {

std::vector<PolyPoint> ObsCornersFromBox(const pnc::Box2d& box) {
  std::vector<PolyPoint> corners;
  for (const auto& c : box.corners()) {
    corners.emplace_back(c.x(), c.y());
  }
  return corners;
}

// Signed slack: min_j (offset_j - normal_j . p). > 0 strictly inside,
// == 0 on boundary, < 0 outside.
double MinSlack(const ConvexCollisionPoly& poly, const PolyPoint& p) {
  double s = std::numeric_limits<double>::infinity();
  for (size_t j = 0; j < poly.normals.size(); ++j) {
    s = std::min(s, poly.offsets[j] - poly.normals[j].dot(p));
  }
  return s;
}

}  // namespace

// Core identity: p in Minkowski(obs (+) (-ego))  <=>  ego box at p overlaps obs.
// Box2d::IsOverlap is the oracle. Skip a thin band around the boundary where
// exact-boundary floating point may disagree.
TEST(CollisionPolygonTest, MinkowskiMatchesBoxOverlapOracle) {
  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> pos(-8.0, 8.0);
  std::uniform_real_distribution<double> ang(-M_PI, M_PI);
  std::uniform_real_distribution<double> len(1.0, 6.0);
  std::uniform_real_distribution<double> wid(0.8, 3.0);

  constexpr double kTol = 1e-6;
  int checked = 0;

  for (int trial = 0; trial < 300; ++trial) {
    const double e_theta = ang(rng);
    const double e_len = len(rng);
    const double e_wid = wid(rng);
    const double o_x = pos(rng);
    const double o_y = pos(rng);
    const double o_theta = ang(rng);
    const double o_len = len(rng);
    const double o_wid = wid(rng);

    pnc::Box2d obs_box(o_x, o_y, o_theta, o_len, o_wid);
    ConvexCollisionPoly poly = MinkowskiSumConvex(
        ObsCornersFromBox(obs_box),
        BuildReflectedEgoFootprint(e_theta, 0.5 * e_len, 0.5 * e_len,
                                   0.5 * e_wid, 0.0));
    ASSERT_TRUE(poly.valid);

    for (double px = o_x - 8.0; px <= o_x + 8.0; px += 0.5) {
      for (double py = o_y - 8.0; py <= o_y + 8.0; py += 0.5) {
        PolyPoint p(px, py);
        if (std::abs(MinSlack(poly, p)) < kTol) {
          continue;  // ambiguous boundary band
        }
        const bool inside = poly.Contains(p);
        pnc::Box2d ego_box(px, py, e_theta, e_len, e_wid);
        const bool overlap = ego_box.IsOverlap(obs_box);
        ASSERT_EQ(inside, overlap)
            << "trial=" << trial << " p=(" << px << "," << py << ")";
        ++checked;
      }
    }
  }
  EXPECT_GT(checked, 10000);
}

// With a lateral safety margin baked into the ego half-width, the collision
// polygon must equal the overlap of a laterally-extended ego box with the obs.
TEST(CollisionPolygonTest, MarginMatchesExtendedBoxOracle) {
  std::mt19937 rng(999);
  std::uniform_real_distribution<double> pos(-6.0, 6.0);
  std::uniform_real_distribution<double> ang(-M_PI, M_PI);

  constexpr double kTol = 1e-6;
  const double e_len = 5.0;
  const double e_wid = 2.0;
  const double lon_m = 0.6;
  const double lat_m = 0.5;

  for (int trial = 0; trial < 100; ++trial) {
    const double e_theta = ang(rng);
    const double o_x = pos(rng);
    const double o_y = pos(rng);
    const double o_theta = ang(rng);

    pnc::Box2d obs_box(o_x, o_y, o_theta, 4.5, 1.8);
    ConvexCollisionPoly poly = MinkowskiSumConvex(
        ObsCornersFromBox(obs_box),
        BuildReflectedEgoFootprint(e_theta, 0.5 * e_len + lon_m,
                                   0.5 * e_len + lon_m,
                                   0.5 * e_wid + lat_m, 0.0));
    ASSERT_TRUE(poly.valid);

    for (double px = o_x - 8.0; px <= o_x + 8.0; px += 0.5) {
      for (double py = o_y - 8.0; py <= o_y + 8.0; py += 0.5) {
        PolyPoint p(px, py);
        if (std::abs(MinSlack(poly, p)) < kTol) {
          continue;
        }
        const bool inside = poly.Contains(p);
        // Ego box grown by the margins on each side.
        pnc::Box2d ego_box(px, py, e_theta, e_len + 2.0 * lon_m,
                           e_wid + 2.0 * lat_m);
        const bool overlap = ego_box.IsOverlap(obs_box);
        ASSERT_EQ(inside, overlap)
            << "trial=" << trial << " p=(" << px << "," << py << ")";
      }
    }
  }
}

// center_offset shifts the box centre ahead of the reference point; the oracle
// ego box centre is therefore p + offset * heading_dir.
TEST(CollisionPolygonTest, CenterOffsetMatchesShiftedBoxOracle) {
  const double e_theta = 0.7;
  const double e_len = 5.0;
  const double e_wid = 2.0;
  const double offset = 1.3;

  pnc::Box2d obs_box(3.0, 1.0, -0.4, 4.5, 1.8);
  ConvexCollisionPoly poly = MinkowskiSumConvex(
      ObsCornersFromBox(obs_box),
      BuildReflectedEgoFootprint(e_theta, 0.5 * e_len, 0.5 * e_len,
                                 0.5 * e_wid, offset));
  ASSERT_TRUE(poly.valid);

  constexpr double kTol = 1e-6;
  for (double px = -6.0; px <= 10.0; px += 0.3) {
    for (double py = -6.0; py <= 8.0; py += 0.3) {
      PolyPoint p(px, py);
      if (std::abs(MinSlack(poly, p)) < kTol) {
        continue;
      }
      const bool inside = poly.Contains(p);
      const double cx = px + offset * std::cos(e_theta);
      const double cy = py + offset * std::sin(e_theta);
      pnc::Box2d ego_box(cx, cy, e_theta, e_len, e_wid);
      ASSERT_EQ(inside, ego_box.IsOverlap(obs_box))
          << "p=(" << px << "," << py << ")";
    }
  }
}

// RayExitDistance from an interior point lands exactly on the boundary.
TEST(CollisionPolygonTest, RayExitLandsOnBoundary) {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> ang(-M_PI, M_PI);

  pnc::Box2d obs_box(2.0, 0.0, 0.3, 4.5, 1.8);
  ConvexCollisionPoly poly = MinkowskiSumConvex(
      ObsCornersFromBox(obs_box),
      BuildReflectedEgoFootprint(0.1, 2.5, 2.5, 1.0, 0.0));
  ASSERT_TRUE(poly.valid);

  // Interior point: centroid of vertices.
  PolyPoint centroid(0.0, 0.0);
  for (const auto& v : poly.vertices) centroid += v;
  centroid /= static_cast<double>(poly.vertices.size());
  ASSERT_GT(MinSlack(poly, centroid), 1e-3);

  for (int k = 0; k < 200; ++k) {
    const double a = ang(rng);
    PolyPoint n(std::cos(a), std::sin(a));
    const double t = poly.RayExitDistance(centroid, n);
    ASSERT_GT(t, 0.0);
    PolyPoint q = centroid + t * n;
    // On the boundary: min slack ~ 0, and no half-plane strongly violated.
    EXPECT_NEAR(MinSlack(poly, q), 0.0, 1e-6) << "dir angle=" << a;
  }
}

// Aligned headings produce collinear edges (obstacle box axis-parallel to ego);
// the Minkowski merge must still yield a valid convex polygon and match oracle.
TEST(CollisionPolygonTest, DegenerateAlignedHeadings) {
  pnc::Box2d obs_box(3.0, 0.0, 0.0, 4.0, 2.0);
  ConvexCollisionPoly poly = MinkowskiSumConvex(
      ObsCornersFromBox(obs_box),
      BuildReflectedEgoFootprint(0.0, 2.0, 2.0, 1.0, 0.0));
  ASSERT_TRUE(poly.valid);
  // Ego (len 4, wid 2) at centre p overlaps obs (len 4, wid 2 at x=3) iff
  // |p.x - 3| < 4 and |p.y| < 2. Collision poly is an 8x4 axis-aligned box
  // spanning x in [-1, 7], y in [-2, 2].
  EXPECT_TRUE(poly.Contains(PolyPoint(3.0, 0.0)));
  EXPECT_TRUE(poly.Contains(PolyPoint(0.5, 1.5)));
  EXPECT_TRUE(poly.Contains(PolyPoint(-0.5, 0.0)));   // |−0.5−3| = 3.5 < 4
  EXPECT_FALSE(poly.Contains(PolyPoint(-1.5, 0.0)));  // |−1.5−3| = 4.5 > 4
  EXPECT_FALSE(poly.Contains(PolyPoint(3.0, 2.5)));
}

// Tiny obstacle: still valid; collision poly ~ ego footprint sized.
TEST(CollisionPolygonTest, DegenerateTinyObstacle) {
  pnc::Box2d obs_box(5.0, 0.0, 0.0, 0.1, 0.1);
  ConvexCollisionPoly poly = MinkowskiSumConvex(
      ObsCornersFromBox(obs_box),
      BuildReflectedEgoFootprint(0.0, 2.5, 2.5, 1.0, 0.0));
  ASSERT_TRUE(poly.valid);
  EXPECT_TRUE(poly.Contains(PolyPoint(5.0, 0.0)));
  EXPECT_FALSE(poly.Contains(PolyPoint(9.0, 0.0)));
}

// Fewer than 3 distinct vertices => invalid, and all queries are safe no-ops.
TEST(CollisionPolygonTest, DegenerateInvalidInputs) {
  std::vector<PolyPoint> line = {PolyPoint(0, 0), PolyPoint(1, 1),
                                 PolyPoint(2, 2)};
  ConvexCollisionPoly poly = MinkowskiSumConvex(line, line);
  EXPECT_FALSE(poly.valid);
  EXPECT_FALSE(poly.Contains(PolyPoint(0, 0)));
  EXPECT_EQ(poly.RayExitDistance(PolyPoint(0, 0), PolyPoint(1, 0)), 0.0);
}

}  // namespace planning
}  // namespace deepway
