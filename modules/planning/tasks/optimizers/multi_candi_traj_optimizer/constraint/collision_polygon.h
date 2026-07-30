/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COLLISION_POLYGON_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COLLISION_POLYGON_H_

#include <Eigen/Dense>
#include <vector>

namespace deepway {
namespace planning {

// 2D point type, layout-compatible with `Position` in types.h
// (both are Eigen::Matrix<double, 2, 1>). Declared here so this header depends
// only on Eigen and can be included from types.h without a cycle.
using PolyPoint = Eigen::Vector2d;

// Convex "collision polygon" C = O (+) (-E): the Minkowski sum of an obstacle
// footprint O and the reflected ego footprint E. Vertices are stored CCW; the
// half-plane form {x : normals[j].dot(x) <= offsets[j]} and the AABB are
// pre-computed in Finalize() so per-step queries in the ADMM inner loop are
// cheap. Identity: p in C  <=>  ego box centred at p overlaps O.
struct ConvexCollisionPoly {
  std::vector<PolyPoint> vertices;  // CCW boundary
  std::vector<PolyPoint> normals;   // outward unit normal per edge j
  std::vector<double> offsets;      // offsets[j] = normals[j].dot(vertices[j])
  double min_x = 0.0;
  double max_x = 0.0;
  double min_y = 0.0;
  double max_y = 0.0;
  bool valid = false;  // false if degenerate (< 3 vertices or zero area)

  // Fill normals/offsets/AABB from `vertices`. Vertices are re-ordered to CCW
  // internally, so callers may pass either winding.
  void Finalize();

  // AABB quick-reject followed by all-half-plane test. eps admits boundary
  // points as "inside" so a point exactly on C is still projected.
  bool Contains(const PolyPoint& p, double eps = 1e-9) const;

  // Distance from an interior point p to the boundary along unit direction n.
  // Returns min over edges facing the ray of (offset - n_j.dot(p)) / n_j.dot(n).
  // Returns 0.0 (safe, no shift) if p is not strictly interior or no edge faces
  // the ray. Precondition: n is unit length.
  double RayExitDistance(const PolyPoint& p, const PolyPoint& n) const;
};

// Four corners (relative to the state reference point) of the reflected ego
// footprint -E used in the Minkowski sum. `half_len`/`half_wid` already include
// safety margins. `center_offset` is the longitudinal distance from the state
// reference point (rear axle) to the ego box geometric centre, along `theta`; 0
// keeps the reference point at the box centre (legacy behaviour).
std::vector<PolyPoint> BuildReflectedEgoFootprint(double theta, double half_len,
                                                  double half_wid,
                                                  double center_offset);

// Corners of an oriented box (CCW), used for obstacle footprints.
std::vector<PolyPoint> BuildBoxCorners(double cx, double cy, double theta,
                                       double half_len, double half_wid);

// Minkowski sum of two convex polygons via edge-angle merge, O(|A| + |B|).
// Inputs may be either winding (re-ordered to CCW internally). Collinear edges
// are merged. Returns a Finalize()'d ConvexCollisionPoly.
ConvexCollisionPoly MinkowskiSumConvex(const std::vector<PolyPoint>& a,
                                       const std::vector<PolyPoint>& b);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COLLISION_POLYGON_H_
