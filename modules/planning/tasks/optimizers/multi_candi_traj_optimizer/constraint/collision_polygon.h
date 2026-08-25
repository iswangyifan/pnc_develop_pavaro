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

  // 同 Finalize，但要求 vertices 已经是 NormalizeConvex 的形式（CCW、无重复点、
  // 从最低点起）。Minkowski 归并的输出天然满足，省掉一遍规范化。
  void FinalizeNormalized();

  // 清空但保留各 vector 的容量，供逐帧复用。新增成员时记得同步这里。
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

// 安全半平面，约束为 n.dot(x) >= b（n 为单位向量，指向安全侧）。
//
// 碰撞约束 x ∉ int(C) 本身非凸，但 C = ∩_j {n_j·x <= b_j}，其补集是各边半平面
// 的并集：非凸性完全体现在这个"并"上。由决策层选定一个分支（从哪侧绕 / 跟在
// 后面），约束就退化成一条线性不等式，剩下的是纯凸问题。
struct HalfPlane {
  PolyPoint n;
  double b = 0.0;
};

// C 沿 n 的支撑值 max_{y in C} n.dot(y)。n.dot(x) >= SupportValue 即保证 x 在 C
// 之外，是把多边形转成半平面约束的唯一入口。
double SupportValue(const ConvexCollisionPoly& poly, const PolyPoint& n);

// p 到 C 的有符号距离：内部为负（等于穿透深度的相反数），外部为正且是真实距离
// 的下界（最近特征是顶点时偏小）。用于判定冲突窗口。
double SignedDistance(const ConvexCollisionPoly& poly, const PolyPoint& p);

// C 上离 p 最近的点，O(m)。p 在外部时是真最近点（含最近特征为顶点的情形），
// 内部时是最近边上的垂足。(p - 返回值) 归一化即分离方向。
PolyPoint NearestPointOnConvex(const ConvexCollisionPoly& poly,
                               const PolyPoint& p);

// 把 p 投到若干半平面的交集上（循环投影 POCS），返回残余违反量：> 0 表示交集为
// 空（例如左右两侧同时无解）。单条半平面投影是 firmly nonexpansive，其复合仍是
// nonexpansive 且不动点集恰为交集，ADMM 的收敛性因此得以保留；代价是收敛到交集
// 内某点而非最近点，这对 ADMM 不影响正确性。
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
// are merged. Returns a Finalize()'d ConvexCollisionPoly.
ConvexCollisionPoly MinkowskiSumConvex(const std::vector<PolyPoint>& a,
                                       const std::vector<PolyPoint>& b);

// 去掉重复点、统一成 CCW、并旋转到最低点（y 最小，同 y 取 x 最小）起始。归并
// Minkowski 要求边序列按极角单调，这个起点保证了这一点。
void NormalizeConvex(std::vector<PolyPoint>* const pts);

// 只做 NormalizeConvex 的最后一步。刚体变换保持去重和绕向，只有最低点会变，
// 所以摆放后的轮廓补这一步就够了。原地旋转，不分配。
void RotateToBottomStart(std::vector<PolyPoint>* const pts);

// PlaceOutline 的复用版：写进调用方的 out，复用其容量。out 不能与 local 同一对象。
void PlaceOutlineInto(const std::vector<PolyPoint>& local, double cx, double cy,
                      double theta, std::vector<PolyPoint>* const out);

// MinkowskiSumConvex 的热路径版：要求 a、b 已 NormalizeConvex，结果写进 out
// 并复用其容量。省掉两次入参拷贝和三遍规范化。
void MinkowskiSumConvexInto(const std::vector<PolyPoint>& a,
                            const std::vector<PolyPoint>& b,
                            ConvexCollisionPoly* const out);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_COLLISION_POLYGON_H_
