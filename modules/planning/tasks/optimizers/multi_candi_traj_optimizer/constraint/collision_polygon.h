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
// pre-computed in FinalizeNormalized() so per-step queries in the ADMM inner loop are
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

  // 由 vertices 计算 normals/offsets/AABB，要求 vertices 已经 NormalizeConvex
  void FinalizeNormalized();

  // 清空并保留各 vector 容量以便复用；新增成员需同步此处
  void Reset();

  // AABB quick-reject followed by all-half-plane test. eps admits boundary
  // points as "inside" so a point exactly on C is still projected.
  bool Contains(const PolyPoint& p, double eps = 1e-9) const;

  // Distance from an interior point p to the boundary along unit direction n.
  // Returns min over edges facing the ray of (offset - n_j.dot(p)) / n_j.dot(n).
  // Returns 0.0 (safe, no shift) if p is not strictly interior or no edge faces
  // the ray. Precondition: n is unit length.
  double RayExitDistance(const PolyPoint& p, const PolyPoint& n) const;
};

// 安全半平面 n.dot(x) >= b，n 为指向安全侧的单位向量。C 的补集是各边半平面的
// 并集，决策层选定一个分支（绕行侧或跟随）后即退化为线性约束。
struct HalfPlane {
  PolyPoint n;
  double b = 0.0;
};

// C 沿 n 的支撑值 max_{y in C} n.dot(y)；n.dot(x) >= 支撑值即保证 x 在 C 外
double SupportValue(const ConvexCollisionPoly& poly, const PolyPoint& n);

// p 到 C 的有符号距离：内部为负的穿透深度；外部为正，最近特征为顶点时偏小
double SignedDistance(const ConvexCollisionPoly& poly, const PolyPoint& p);

// C 上离 p 最近的点：p 在外部时为真最近点，在内部时为最近边上的垂足
PolyPoint NearestPointOnConvex(const ConvexCollisionPoly& poly,
                               const PolyPoint& p);

// 用循环投影（POCS）把 p 投到半平面交集上，返回残余违反量，> 0 表示交集为空。
// 结果是交集内某点而非最近点；复合投影仍为 nonexpansive，不影响 ADMM 收敛。
double ProjectOntoHalfPlanes(const std::vector<HalfPlane>& half_planes,
                             int max_sweeps, PolyPoint* const p);

// Four corners (relative to the state reference point) of the reflected ego
// footprint -E used in the Minkowski sum. The half-extents already include
// safety margins, and the longitudinal ones are separate on purpose: the
// forward margin is a following distance, the rearward one only has to keep the
// tail from clipping. They end up on opposite sides of the collision polygon —
// forward sets "how far back must I stay", rearward sets "when am I clear past"
// — so a single symmetric value cannot serve both. `center_offset` is the
// distance from the reference point (rear axle) to the box centre along
// `theta`; 0 keeps the reference point at the box centre.
std::vector<PolyPoint> BuildReflectedEgoFootprint(double theta,
                                                  double half_len_front,
                                                  double half_len_rear,
                                                  double half_wid,
                                                  double center_offset);

// Corners of an oriented box (CCW), used for obstacle footprints.
std::vector<PolyPoint> BuildBoxCorners(double cx, double cy, double theta,
                                       double half_len, double half_wid);

// Place a body-frame outline at pose (cx, cy, theta). Winding is preserved.
std::vector<PolyPoint> PlaceOutline(const std::vector<PolyPoint>& local,
                                    double cx, double cy, double theta);

// Minkowski sum of two convex polygons via edge-angle merge, O(|A| + |B|).
// Inputs may be either winding (re-ordered to CCW internally). Collinear edges
// are merged. Returns a FinalizeNormalized()'d ConvexCollisionPoly.
ConvexCollisionPoly MinkowskiSumConvex(const std::vector<PolyPoint>& a,
                                       const std::vector<PolyPoint>& b);

// 去重、统一为 CCW，并从最低点（y 最小，同 y 取 x 最小）起始，使 Minkowski
// 归并时边序列按极角单调。
void NormalizeConvex(std::vector<PolyPoint>* const pts);

// 仅做 NormalizeConvex 的最后一步，用于刚体摆放后的轮廓（去重和绕向不变）
void RotateToBottomStart(std::vector<PolyPoint>* const pts);

// PlaceOutline 的复用版，写入 out 并复用其容量；out 不能与 local 是同一对象
void PlaceOutlineInto(const std::vector<PolyPoint>& local, double cx, double cy,
                      double theta, std::vector<PolyPoint>* const out);

// MinkowskiSumConvex 的热路径版：a、b 需已 NormalizeConvex，结果写入 out 并复用
// 其容量
void MinkowskiSumConvexInto(const std::vector<PolyPoint>& a,
                            const std::vector<PolyPoint>& b,
                            ConvexCollisionPoly* const out);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COLLISION_POLYGON_H_
