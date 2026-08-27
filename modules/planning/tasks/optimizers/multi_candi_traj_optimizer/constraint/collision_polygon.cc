/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace deepway {
namespace planning {

namespace {

constexpr double kDupEps = 1e-9;

}  // namespace

void RotateToBottomStart(std::vector<PolyPoint>* const pts) {
  if (pts->size() < 3) {
    return;
  }
  size_t start = 0;
  for (size_t i = 1; i < pts->size(); ++i) {
    if ((*pts)[i].y() < (*pts)[start].y() ||
        ((*pts)[i].y() == (*pts)[start].y() &&
         (*pts)[i].x() < (*pts)[start].x())) {
      start = i;
    }
  }
  std::rotate(pts->begin(), pts->begin() + start, pts->end());
}

void NormalizeConvex(std::vector<PolyPoint>* const pts) {
  // 去重原地做：写指针永远不超过读指针。
  size_t w = 0;
  for (size_t r = 0; r < pts->size(); ++r) {
    if (w == 0 || ((*pts)[r] - (*pts)[w - 1]).norm() > kDupEps) {
      (*pts)[w++] = (*pts)[r];
    }
  }
  if (w >= 2 && ((*pts)[0] - (*pts)[w - 1]).norm() < kDupEps) {
    --w;
  }
  pts->resize(w);
  if (w < 3) {
    return;
  }

  double area2 = 0.0;
  for (size_t i = 0; i < w; ++i) {
    const auto& a = (*pts)[i];
    const auto& b = (*pts)[(i + 1) % w];
    area2 += a.x() * b.y() - b.x() * a.y();
  }
  if (area2 < 0.0) {
    std::reverse(pts->begin(), pts->end());
  }

  RotateToBottomStart(pts);
}

void ConvexCollisionPoly::Reset() {
  vertices.clear();
  normals.clear();
  offsets.clear();
  min_x = max_x = min_y = max_y = 0.0;
  valid = false;
}

void ConvexCollisionPoly::Finalize() {
  NormalizeConvex(&vertices);
  FinalizeNormalized();
}

void ConvexCollisionPoly::FinalizeNormalized() {
  valid = false;
  normals.clear();
  offsets.clear();

  if (vertices.size() < 3) {
    return;
  }

  // Reject degenerate (collinear / near-zero-area) polygons: they have no
  // interior, so treating them as a collision region is meaningless. Real
  // collision polygons always contain the ego footprint (area >> 1 m^2), so
  // this never rejects a legitimate one.
  double area2 = 0.0;
  for (size_t i = 0; i < vertices.size(); ++i) {
    const auto& a = vertices[i];
    const auto& b = vertices[(i + 1) % vertices.size()];
    area2 += a.x() * b.y() - b.x() * a.y();
  }
  if (std::abs(area2) < 1e-9) {
    return;  // valid stays false
  }
  // 归并的输出应当已是 CCW，这里顺手兜一次底：area2 已经算出来了，用它的符号不
  // 额外花钱。万一绕向反了，下面的 (dy, -dx) 会算成内法向，SignedDistance 整体
  // 反号——远处的点被判成深穿透，压上去的点被判成安全。
  if (area2 < 0.0) {
    std::reverse(vertices.begin(), vertices.end());
    RotateToBottomStart(&vertices);
  }

  const size_t n = vertices.size();
  normals.reserve(n);
  offsets.reserve(n);
  min_x = max_x = vertices[0].x();
  min_y = max_y = vertices[0].y();

  for (size_t i = 0; i < n; ++i) {
    const auto& a = vertices[i];
    const auto& b = vertices[(i + 1) % n];
    PolyPoint edge = b - a;
    // Outward unit normal for CCW winding: (dy, -dx).
    PolyPoint nrm(edge.y(), -edge.x());
    const double len = nrm.norm();
    if (len > 1e-12) {
      nrm /= len;
    }
    normals.push_back(nrm);
    offsets.push_back(nrm.dot(a));

    min_x = std::min(min_x, a.x());
    max_x = std::max(max_x, a.x());
    min_y = std::min(min_y, a.y());
    max_y = std::max(max_y, a.y());
  }
  valid = true;
}

bool ConvexCollisionPoly::Contains(const PolyPoint& p, double eps) const {
  if (!valid) {
    return false;
  }
  if (p.x() < min_x - eps || p.x() > max_x + eps || p.y() < min_y - eps ||
      p.y() > max_y + eps) {
    return false;
  }
  for (size_t j = 0; j < normals.size(); ++j) {
    if (normals[j].dot(p) > offsets[j] + eps) {
      return false;
    }
  }
  return true;
}

double ConvexCollisionPoly::RayExitDistance(const PolyPoint& p,
                                            const PolyPoint& n) const {
  if (!valid) {
    return 0.0;
  }
  double t_min = std::numeric_limits<double>::infinity();
  bool found = false;
  for (size_t j = 0; j < normals.size(); ++j) {
    const double denom = normals[j].dot(n);
    if (denom > 1e-9) {  // edge faces the ray
      const double t = (offsets[j] - normals[j].dot(p)) / denom;
      if (t < t_min) {
        t_min = t;
        found = true;
      }
    }
  }
  if (!found || t_min < 0.0) {
    return 0.0;
  }
  return t_min;
}

double SupportValue(const ConvexCollisionPoly& poly, const PolyPoint& n) {
  double s = -std::numeric_limits<double>::infinity();
  for (const auto& v : poly.vertices) {
    s = std::max(s, n.dot(v));
  }
  return s;
}

double SignedDistance(const ConvexCollisionPoly& poly, const PolyPoint& p) {
  if (!poly.valid) {
    return std::numeric_limits<double>::infinity();
  }
  double d = -std::numeric_limits<double>::infinity();
  for (size_t j = 0; j < poly.normals.size(); ++j) {
    d = std::max(d, poly.normals[j].dot(p) - poly.offsets[j]);
  }
  return d;
}

PolyPoint NearestPointOnConvex(const ConvexCollisionPoly& poly,
                               const PolyPoint& p) {
  if (!poly.valid || poly.vertices.size() < 3) {
    return p;
  }
  const size_t n = poly.vertices.size();
  double best = std::numeric_limits<double>::infinity();
  PolyPoint best_pt = poly.vertices[0];
  for (size_t j = 0; j < n; ++j) {
    const PolyPoint& a = poly.vertices[j];
    const PolyPoint& b = poly.vertices[(j + 1) % n];
    const PolyPoint e = b - a;
    const double len2 = e.squaredNorm();
    double t = len2 > 1e-12 ? (p - a).dot(e) / len2 : 0.0;
    t = std::max(0.0, std::min(1.0, t));
    const PolyPoint c = a + t * e;
    const double d2 = (p - c).squaredNorm();
    if (d2 < best) {
      best = d2;
      best_pt = c;
    }
  }
  return best_pt;
}

double ProjectOntoHalfPlanes(const std::vector<HalfPlane>& half_planes,
                             int max_sweeps, PolyPoint* const p) {
  constexpr double kSweepTol = 1e-4;
  for (int s = 0; s < max_sweeps; ++s) {
    double worst = 0.0;
    for (const auto& h : half_planes) {
      const double v = h.b - h.n.dot(*p);
      if (v > 0.0) {
        *p += v * h.n;  // exact Euclidean projection onto this half-plane
        worst = std::max(worst, v);
      }
    }
    if (worst <= kSweepTol) {
      break;
    }
  }
  // 最后一次位移之后重新核对，才是真正的残余违反量。
  double residual = 0.0;
  for (const auto& h : half_planes) {
    residual = std::max(residual, h.b - h.n.dot(*p));
  }
  return residual;
}

std::vector<PolyPoint> BuildReflectedEgoFootprint(double theta,
                                                  double half_len_front,
                                                  double half_len_rear,
                                                  double half_wid,
                                                  double center_offset) {
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  const int signs[4][2] = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}};
  std::vector<PolyPoint> corners;
  corners.reserve(4);
  for (const auto& sg : signs) {
    // Body-frame corner relative to the state reference point (rear axle):
    // the box centre sits center_offset ahead of the reference along +x_body.
    const double bx =
        center_offset + (sg[0] > 0 ? half_len_front : -half_len_rear);
    const double by = sg[1] * half_wid;
    const double wx = c * bx - s * by;
    const double wy = s * bx + c * by;
    corners.emplace_back(-wx, -wy);  // reflection: -E
  }
  return corners;
}

void PlaceOutlineInto(const std::vector<PolyPoint>& local, const double cx,
                     const double cy, const double theta,
                     std::vector<PolyPoint>* const out) {
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  out->resize(local.size());
  for (size_t i = 0; i < local.size(); ++i) {
    const PolyPoint& p = local[i];
    (*out)[i] << cx + c * p.x() - s * p.y(), cy + s * p.x() + c * p.y();
  }
}

std::vector<PolyPoint> PlaceOutline(const std::vector<PolyPoint>& local,
                                    const double cx, const double cy,
                                    const double theta) {
  std::vector<PolyPoint> out;
  PlaceOutlineInto(local, cx, cy, theta, &out);
  return out;
}

std::vector<PolyPoint> BuildBoxCorners(double cx, double cy, double theta,
                                       double half_len, double half_wid) {
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  const int signs[4][2] = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}};
  std::vector<PolyPoint> corners;
  corners.reserve(4);
  for (const auto& sg : signs) {
    const double bx = sg[0] * half_len;
    const double by = sg[1] * half_wid;
    corners.emplace_back(cx + c * bx - s * by, cy + s * bx + c * by);
  }
  return corners;
}

void MinkowskiSumConvexInto(const std::vector<PolyPoint>& a,
                            const std::vector<PolyPoint>& b,
                            ConvexCollisionPoly* const out) {
  out->Reset();
  const size_t na = a.size();
  const size_t nb = b.size();
  if (na < 3 || nb < 3) {
    return;  // invalid (valid == false)
  }

  out->vertices.reserve(na + nb);
  size_t i = 0;
  size_t j = 0;
  while (i < na || j < nb) {
    out->vertices.push_back(a[i % na] + b[j % nb]);
    const PolyPoint ea = a[(i + 1) % na] - a[i % na];
    const PolyPoint eb = b[(j + 1) % nb] - b[j % nb];
    const double cross = ea.x() * eb.y() - ea.y() * eb.x();
    if (i >= na) {
      ++j;
    } else if (j >= nb) {
      ++i;
    } else if (cross > 0.0) {
      ++i;
    } else if (cross < 0.0) {
      ++j;
    } else {
      ++i;
      ++j;
    }
  }

  // 两个规范化凸多边形按极角归并，输出必然也是 CCW、无重复点、从最低点起始
  // （最低点 = 两者最低点之和），不必再规范化一遍。
  out->FinalizeNormalized();
}

ConvexCollisionPoly MinkowskiSumConvex(const std::vector<PolyPoint>& a,
                                       const std::vector<PolyPoint>& b) {
  std::vector<PolyPoint> pa = a;
  std::vector<PolyPoint> pb = b;
  NormalizeConvex(&pa);
  NormalizeConvex(&pb);
  ConvexCollisionPoly result;
  MinkowskiSumConvexInto(pa, pb, &result);
  return result;
}

}  // namespace planning
}  // namespace deepway
