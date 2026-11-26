/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_GEOMETRY_GEOMETRY2D_H_
#define SAFETY_GUARDIAN_GEOMETRY_GEOMETRY2D_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace deepway {
namespace safety_guardian {
namespace geometry {

constexpr double kEpsilon = 1.0e-9;

struct Point2D {
  double x = 0.0;
  double y = 0.0;
};

struct Pose2D {
  Point2D position;
  double heading = 0.0;
};

struct SweptEnvelopeOptions {
  double max_sample_ds = 0.2;
  double max_sample_dtheta = 3.0 * M_PI / 180.0;
  int max_samples_per_segment = 12;
  double line_box_dtheta_threshold = 1.0 * M_PI / 180.0;
};

using Polygon2D = std::vector<Point2D>;

inline bool IsFinite(double value) { return std::isfinite(value); }

inline bool IsFinitePoint(const Point2D& point) {
  return IsFinite(point.x) && IsFinite(point.y);
}

inline double Clamp(double value, double lower, double upper) {
  return std::max(lower, std::min(value, upper));
}

inline double NormalizeAngle(double angle) {
  if (!IsFinite(angle)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  // Large angles may not change when repeatedly adding or subtracting 2*pi.
  angle = std::fmod(angle, 2.0 * M_PI);
  if (angle > M_PI) {
    angle -= 2.0 * M_PI;
  } else if (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

inline double Cross(const Point2D& a, const Point2D& b,
                    const Point2D& c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

inline double SquaredDistance(const Point2D& a, const Point2D& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return dx * dx + dy * dy;
}

inline double Distance(const Point2D& a, const Point2D& b) {
  return std::sqrt(SquaredDistance(a, b));
}

inline bool IsPointOnSegment(const Point2D& point, const Point2D& start,
                             const Point2D& end) {
  if (std::fabs(Cross(start, end, point)) > kEpsilon) {
    return false;
  }
  return point.x >= std::min(start.x, end.x) - kEpsilon &&
         point.x <= std::max(start.x, end.x) + kEpsilon &&
         point.y >= std::min(start.y, end.y) - kEpsilon &&
         point.y <= std::max(start.y, end.y) + kEpsilon;
}

inline bool SegmentsIntersect(const Point2D& a0, const Point2D& a1,
                              const Point2D& b0, const Point2D& b1) {
  const double c0 = Cross(a0, a1, b0);
  const double c1 = Cross(a0, a1, b1);
  const double c2 = Cross(b0, b1, a0);
  const double c3 = Cross(b0, b1, a1);

  const bool straddles_a =
      (c0 > kEpsilon && c1 < -kEpsilon) ||
      (c0 < -kEpsilon && c1 > kEpsilon);
  const bool straddles_b =
      (c2 > kEpsilon && c3 < -kEpsilon) ||
      (c2 < -kEpsilon && c3 > kEpsilon);
  if (straddles_a && straddles_b) {
    return true;
  }

  return (std::fabs(c0) <= kEpsilon && IsPointOnSegment(b0, a0, a1)) ||
         (std::fabs(c1) <= kEpsilon && IsPointOnSegment(b1, a0, a1)) ||
         (std::fabs(c2) <= kEpsilon && IsPointOnSegment(a0, b0, b1)) ||
         (std::fabs(c3) <= kEpsilon && IsPointOnSegment(a1, b0, b1));
}

inline double DistancePointToSegment(const Point2D& point,
                                     const Point2D& start,
                                     const Point2D& end) {
  const double segment_length_sq = SquaredDistance(start, end);
  if (segment_length_sq <= kEpsilon) {
    return Distance(point, start);
  }
  const double t =
      Clamp(((point.x - start.x) * (end.x - start.x) +
             (point.y - start.y) * (end.y - start.y)) /
                segment_length_sq,
            0.0, 1.0);
  Point2D projection;
  projection.x = start.x + t * (end.x - start.x);
  projection.y = start.y + t * (end.y - start.y);
  return Distance(point, projection);
}

inline double DistanceSegmentToSegment(const Point2D& a0,
                                       const Point2D& a1,
                                       const Point2D& b0,
                                       const Point2D& b1) {
  if (SegmentsIntersect(a0, a1, b0, b1)) {
    return 0.0;
  }
  return std::min(
      std::min(DistancePointToSegment(a0, b0, b1),
               DistancePointToSegment(a1, b0, b1)),
      std::min(DistancePointToSegment(b0, a0, a1),
               DistancePointToSegment(b1, a0, a1)));
}

inline bool IsPointInsidePolygon(const Point2D& point,
                                 const Polygon2D& polygon) {
  if (polygon.size() < 3) {
    return false;
  }

  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size();
       j = i++) {
    const auto& pi = polygon[i];
    const auto& pj = polygon[j];
    if (IsPointOnSegment(point, pj, pi)) {
      return true;
    }

    const bool y_crosses = (pi.y > point.y) != (pj.y > point.y);
    if (!y_crosses) {
      continue;
    }

    const double x_intersection =
        (pj.x - pi.x) * (point.y - pi.y) / (pj.y - pi.y) + pi.x;
    if (point.x < x_intersection) {
      inside = !inside;
    }
  }
  return inside;
}

inline double DistancePointToPolygon(const Point2D& point,
                                     const Polygon2D& polygon) {
  if (polygon.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (polygon.size() == 1) {
    return Distance(point, polygon.front());
  }
  if (polygon.size() >= 3 && IsPointInsidePolygon(point, polygon)) {
    return 0.0;
  }

  double min_distance = std::numeric_limits<double>::infinity();
  const std::size_t edge_count = polygon.size() == 2 ? 1 : polygon.size();
  for (std::size_t i = 0; i < edge_count; ++i) {
    const Point2D& edge_begin = polygon[i];
    const Point2D& edge_end = polygon[(i + 1) % polygon.size()];
    min_distance =
        std::min(min_distance,
                 DistancePointToSegment(point, edge_begin, edge_end));
  }
  return min_distance;
}

inline double DistanceSegmentToPolygon(const Point2D& start,
                                       const Point2D& end,
                                       const Polygon2D& polygon) {
  if (polygon.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (polygon.size() == 1) {
    return DistancePointToSegment(polygon.front(), start, end);
  }
  if (polygon.size() >= 3 &&
      (IsPointInsidePolygon(start, polygon) ||
       IsPointInsidePolygon(end, polygon))) {
    return 0.0;
  }

  double min_distance = std::numeric_limits<double>::infinity();
  const std::size_t edge_count = polygon.size() == 2 ? 1 : polygon.size();
  for (std::size_t i = 0; i < edge_count; ++i) {
    const Point2D& edge_begin = polygon[i];
    const Point2D& edge_end = polygon[(i + 1) % polygon.size()];
    min_distance =
        std::min(min_distance,
                 DistanceSegmentToSegment(start, end, edge_begin, edge_end));
    if (min_distance <= kEpsilon) {
      return 0.0;
    }
  }
  return min_distance;
}

inline double DistancePolygonToPolygon(const Polygon2D& lhs,
                                       const Polygon2D& rhs) {
  if (lhs.empty() || rhs.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (lhs.size() == 1) {
    return DistancePointToPolygon(lhs.front(), rhs);
  }
  if (rhs.size() == 1) {
    return DistancePointToPolygon(rhs.front(), lhs);
  }

  if (lhs.size() >= 3) {
    for (const auto& point : rhs) {
      if (IsPointInsidePolygon(point, lhs)) {
        return 0.0;
      }
    }
  }
  if (rhs.size() >= 3) {
    for (const auto& point : lhs) {
      if (IsPointInsidePolygon(point, rhs)) {
        return 0.0;
      }
    }
  }

  double min_distance = std::numeric_limits<double>::infinity();
  const std::size_t lhs_edge_count = lhs.size() == 2 ? 1 : lhs.size();
  const std::size_t rhs_edge_count = rhs.size() == 2 ? 1 : rhs.size();
  for (std::size_t i = 0; i < lhs_edge_count; ++i) {
    const Point2D& lhs_begin = lhs[i];
    const Point2D& lhs_end = lhs[(i + 1) % lhs.size()];
    for (std::size_t j = 0; j < rhs_edge_count; ++j) {
      const Point2D& rhs_begin = rhs[j];
      const Point2D& rhs_end = rhs[(j + 1) % rhs.size()];
      min_distance =
          std::min(min_distance,
                   DistanceSegmentToSegment(lhs_begin, lhs_end,
                                             rhs_begin, rhs_end));
      if (min_distance <= kEpsilon) {
        return 0.0;
      }
    }
  }
  return min_distance;
}

// Axis-aligned bounding box for broad-phase collision rejection.
struct Aabb2D {
  bool valid = false;
  double min_x = 0.0;
  double max_x = 0.0;
  double min_y = 0.0;
  double max_y = 0.0;
};

inline void ExpandAabb(const Point2D& point, Aabb2D* bounds) {
  if (bounds == nullptr || !IsFinitePoint(point)) {
    return;
  }
  if (!bounds->valid) {
    bounds->min_x = bounds->max_x = point.x;
    bounds->min_y = bounds->max_y = point.y;
    bounds->valid = true;
    return;
  }
  bounds->min_x = std::min(bounds->min_x, point.x);
  bounds->max_x = std::max(bounds->max_x, point.x);
  bounds->min_y = std::min(bounds->min_y, point.y);
  bounds->max_y = std::max(bounds->max_y, point.y);
}

inline void ExpandAabb(const Polygon2D& polygon, Aabb2D* bounds) {
  for (const auto& point : polygon) {
    ExpandAabb(point, bounds);
  }
}

inline Aabb2D ComputeAabb(const Polygon2D& polygon) {
  Aabb2D bounds;
  ExpandAabb(polygon, &bounds);
  return bounds;
}

inline Aabb2D MakeAabb(double min_x, double max_x, double min_y, double max_y) {
  Aabb2D bounds;
  if (!IsFinite(min_x) || !IsFinite(max_x) || !IsFinite(min_y) ||
      !IsFinite(max_y)) {
    return bounds;
  }
  bounds.min_x = min_x;
  bounds.max_x = max_x;
  bounds.min_y = min_y;
  bounds.max_y = max_y;
  bounds.valid = true;
  return bounds;
}

inline bool AabbOverlap(const Aabb2D& lhs, const Aabb2D& rhs,
                        double expansion_m = 0.0) {
  if (!lhs.valid || !rhs.valid) {
    return false;
  }
  const double expand = std::max(0.0, expansion_m);
  return !(lhs.max_x + expand < rhs.min_x - expand ||
           rhs.max_x + expand < lhs.min_x - expand ||
           lhs.max_y + expand < rhs.min_y - expand ||
           rhs.max_y + expand < lhs.min_y - expand);
}

// Exact DistancePolygonToPolygon after AABB rejection. Returns +inf when the
// expanded AABBs do not overlap (same semantic as a broad-phase miss).
inline double DistancePolygonToPolygonWithBroadPhase(
    const Polygon2D& lhs, const Polygon2D& rhs,
    double broad_phase_expansion_m = 0.0) {
  if (lhs.empty() || rhs.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (!AabbOverlap(ComputeAabb(lhs), ComputeAabb(rhs),
                   broad_phase_expansion_m)) {
    return std::numeric_limits<double>::infinity();
  }
  return DistancePolygonToPolygon(lhs, rhs);
}

inline Polygon2D BuildOrientedBox(const Point2D& center, double heading,
                                  double half_length, double half_width) {
  const double cos_heading = std::cos(heading);
  const double sin_heading = std::sin(heading);
  const Point2D direction{cos_heading, sin_heading};
  const Point2D normal{-sin_heading, cos_heading};

  Polygon2D polygon;
  polygon.reserve(4);
  polygon.push_back({center.x + direction.x * half_length +
                         normal.x * half_width,
                     center.y + direction.y * half_length +
                         normal.y * half_width});
  polygon.push_back({center.x + direction.x * half_length -
                         normal.x * half_width,
                     center.y + direction.y * half_length -
                         normal.y * half_width});
  polygon.push_back({center.x - direction.x * half_length -
                         normal.x * half_width,
                     center.y - direction.y * half_length -
                         normal.y * half_width});
  polygon.push_back({center.x - direction.x * half_length +
                         normal.x * half_width,
                     center.y - direction.y * half_length +
                         normal.y * half_width});
  return polygon;
}

inline Polygon2D BuildSweptBox(const Point2D& start_center,
                               const Point2D& end_center,
                               const Point2D& direction,
                               double front_offset,
                               double rear_offset,
                               double half_width) {
  const Point2D normal{-direction.y, direction.x};
  Point2D front_center;
  front_center.x = end_center.x + direction.x * front_offset;
  front_center.y = end_center.y + direction.y * front_offset;

  Point2D rear_center;
  rear_center.x = start_center.x - direction.x * rear_offset;
  rear_center.y = start_center.y - direction.y * rear_offset;

  Polygon2D polygon;
  polygon.reserve(4);
  polygon.push_back({front_center.x + normal.x * half_width,
                     front_center.y + normal.y * half_width});
  polygon.push_back({front_center.x - normal.x * half_width,
                     front_center.y - normal.y * half_width});
  polygon.push_back({rear_center.x - normal.x * half_width,
                     rear_center.y - normal.y * half_width});
  polygon.push_back({rear_center.x + normal.x * half_width,
                     rear_center.y + normal.y * half_width});
  return polygon;
}

inline Polygon2D BuildVehicleBoxFromReference(const Point2D& reference,
                                              double heading,
                                              double front_offset,
                                              double rear_offset,
                                              double half_width) {
  const double cos_heading = std::cos(heading);
  const double sin_heading = std::sin(heading);
  const Point2D direction{cos_heading, sin_heading};
  const Point2D normal{-sin_heading, cos_heading};
  const double front = std::max(0.0, front_offset);
  const double rear = std::max(0.0, rear_offset);
  const double width = std::max(0.0, half_width);

  Polygon2D polygon;
  polygon.reserve(4);
  polygon.push_back({reference.x + direction.x * front + normal.x * width,
                     reference.y + direction.y * front + normal.y * width});
  polygon.push_back({reference.x + direction.x * front - normal.x * width,
                     reference.y + direction.y * front - normal.y * width});
  polygon.push_back({reference.x - direction.x * rear - normal.x * width,
                     reference.y - direction.y * rear - normal.y * width});
  polygon.push_back({reference.x - direction.x * rear + normal.x * width,
                     reference.y - direction.y * rear + normal.y * width});
  return polygon;
}

// Cabin side mirrors as separate boxes (left then right). Does not modify the
// tractor body box. Empty when dims are non-positive.
// Longitudinal: mirror front at (front_offset - rear_of_front), length backward.
// Lateral: flush to tractor side (inner = half_width); outer = half_width +
// protrusion.
inline std::vector<Polygon2D> BuildMirrorPolygon(
    const Point2D& rear_axle, double heading, double front_offset_m,
    double half_width_m, double protrusion_m, double length_m,
    double rear_of_front_m) {
  std::vector<Polygon2D> mirrors;
  if (!(front_offset_m > 0.0) || !(half_width_m > 0.0) ||
      !(protrusion_m > 0.0) || !(length_m > 0.0)) {
    return mirrors;
  }
  const double mirror_front =
      front_offset_m - std::max(0.0, rear_of_front_m);
  const double mirror_rear = mirror_front - length_m;
  if (!(mirror_front > mirror_rear)) {
    return mirrors;
  }
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  const Point2D direction{cos_h, sin_h};
  const Point2D normal{-sin_h, cos_h};

  auto build_one = [&](bool left) {
    const double sign = left ? 1.0 : -1.0;
    const double outer = half_width_m + protrusion_m;
    const double inner = half_width_m;
    Polygon2D box;
    box.reserve(4);
    const auto corner = [&](double lon, double lat) -> Point2D {
      return {rear_axle.x + direction.x * lon + normal.x * lat,
              rear_axle.y + direction.y * lon + normal.y * lat};
    };
    box.push_back(corner(mirror_front, sign * outer));
    box.push_back(corner(mirror_front, sign * inner));
    box.push_back(corner(mirror_rear, sign * inner));
    box.push_back(corner(mirror_rear, sign * outer));
    return box;
  };

  mirrors.push_back(build_one(true));
  mirrors.push_back(build_one(false));
  return mirrors;
}

// Outward offset of a closed polygon by buffer_m on every side. 0 is a no-op.
inline Polygon2D InflatePolygon(const Polygon2D& src, double buffer_m) {
  const double buffer = std::max(0.0, buffer_m);
  if (buffer <= kEpsilon || src.size() < 3U) {
    return src;
  }
  const std::size_t n = src.size();
  double area2 = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const Point2D& a = src[i];
    const Point2D& b = src[(i + 1U) % n];
    area2 += a.x * b.y - b.x * a.y;
  }
  const double sign = area2 >= 0.0 ? 1.0 : -1.0;
  Polygon2D out;
  out.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const Point2D& prev = src[(i + n - 1U) % n];
    const Point2D& cur = src[i];
    const Point2D& next = src[(i + 1U) % n];
    Point2D e0{cur.x - prev.x, cur.y - prev.y};
    Point2D e1{next.x - cur.x, next.y - cur.y};
    const double l0 = std::hypot(e0.x, e0.y);
    const double l1 = std::hypot(e1.x, e1.y);
    if (l0 <= kEpsilon || l1 <= kEpsilon) {
      out.push_back(cur);
      continue;
    }
    e0.x /= l0;
    e0.y /= l0;
    e1.x /= l1;
    e1.y /= l1;
    const Point2D n0{-sign * e0.y, sign * e0.x};
    const Point2D n1{-sign * e1.y, sign * e1.x};
    Point2D bisector{n0.x + n1.x, n0.y + n1.y};
    const double bl = std::hypot(bisector.x, bisector.y);
    if (bl <= kEpsilon) {
      out.push_back({cur.x + n0.x * buffer, cur.y + n0.y * buffer});
      continue;
    }
    bisector.x /= bl;
    bisector.y /= bl;
    const double d = n0.x * bisector.x + n0.y * bisector.y;
    const double miter = std::fabs(d) > 1.0e-3 ? buffer / d : buffer;
    const double scale = std::min(miter, buffer * 4.0);
    out.push_back({cur.x + bisector.x * scale, cur.y + bisector.y * scale});
  }
  return out;
}

inline Polygon2D ConvexHull(std::vector<Point2D> points) {
  points.erase(std::remove_if(points.begin(), points.end(),
                              [](const Point2D& point) {
                                return !IsFinitePoint(point);
                              }),
               points.end());
  if (points.size() <= 1) {
    return points;
  }

  std::sort(points.begin(), points.end(),
            [](const Point2D& lhs, const Point2D& rhs) {
              if (lhs.x == rhs.x) {
                return lhs.y < rhs.y;
              }
              return lhs.x < rhs.x;
            });
  points.erase(std::unique(points.begin(), points.end(),
                           [](const Point2D& lhs, const Point2D& rhs) {
                             return std::fabs(lhs.x - rhs.x) <= kEpsilon &&
                                    std::fabs(lhs.y - rhs.y) <= kEpsilon;
                           }),
               points.end());
  if (points.size() <= 2) {
    return points;
  }

  Polygon2D hull;
  hull.reserve(points.size() * 2);
  for (const auto& point : points) {
    while (hull.size() >= 2 &&
           Cross(hull[hull.size() - 2], hull.back(), point) <= kEpsilon) {
      hull.pop_back();
    }
    hull.push_back(point);
  }

  const std::size_t lower_size = hull.size();
  for (std::size_t i = points.size() - 1; i > 0; --i) {
    const auto& point = points[i - 1];
    while (hull.size() > lower_size &&
           Cross(hull[hull.size() - 2], hull.back(), point) <= kEpsilon) {
      hull.pop_back();
    }
    hull.push_back(point);
  }
  if (!hull.empty()) {
    hull.pop_back();
  }
  return hull;
}

inline bool BuildDirectionBetweenPoints(const Point2D& start,
                                        const Point2D& end,
                                        Point2D* direction) {
  if (direction == nullptr || !IsFinitePoint(start) || !IsFinitePoint(end)) {
    return false;
  }
  const double dx = end.x - start.x;
  const double dy = end.y - start.y;
  const double length = std::hypot(dx, dy);
  if (length <= kEpsilon) {
    return false;
  }
  direction->x = dx / length;
  direction->y = dy / length;
  return true;
}

inline Polygon2D BuildCornerSampledSweptBox(
    const Pose2D& start, const Pose2D& end, double front_offset,
    double rear_offset, double half_width,
    const SweptEnvelopeOptions& options = SweptEnvelopeOptions()) {
  const double start_heading =
      IsFinite(start.heading) ? start.heading : end.heading;
  const double end_heading = IsFinite(end.heading) ? end.heading : start_heading;
  if (!IsFinitePoint(start.position) || !IsFinitePoint(end.position) ||
      !IsFinite(start_heading) || !IsFinite(end_heading)) {
    return Polygon2D{};
  }

  const double dtheta = NormalizeAngle(end_heading - start_heading);
  Point2D line_direction;
  if (std::fabs(dtheta) <= std::max(0.0, options.line_box_dtheta_threshold) &&
      BuildDirectionBetweenPoints(start.position, end.position,
                                  &line_direction)) {
    return BuildSweptBox(start.position, end.position, line_direction,
                         std::max(0.0, front_offset),
                         std::max(0.0, rear_offset),
                         std::max(0.0, half_width));
  }

  const double ds = Distance(start.position, end.position);
  const int by_distance =
      options.max_sample_ds > kEpsilon
          ? static_cast<int>(std::ceil(ds / options.max_sample_ds))
          : 1;
  const int by_heading =
      options.max_sample_dtheta > kEpsilon
          ? static_cast<int>(
                std::ceil(std::fabs(dtheta) / options.max_sample_dtheta))
          : 1;
  const int max_samples =
      std::max(1, options.max_samples_per_segment);
  const int sample_count =
      std::max(1, std::min(std::max(by_distance, by_heading), max_samples));

  std::vector<Point2D> sampled_corners;
  sampled_corners.reserve(static_cast<std::size_t>(sample_count + 1) * 4);
  for (int i = 0; i <= sample_count; ++i) {
    const double ratio =
        static_cast<double>(i) / static_cast<double>(sample_count);
    Point2D reference;
    reference.x = start.position.x +
                  (end.position.x - start.position.x) * ratio;
    reference.y = start.position.y +
                  (end.position.y - start.position.y) * ratio;
    const double heading = start_heading + dtheta * ratio;
    const auto box = BuildVehicleBoxFromReference(
        reference, heading, front_offset, rear_offset, half_width);
    sampled_corners.insert(sampled_corners.end(), box.begin(), box.end());
  }
  return ConvexHull(std::move(sampled_corners));
}

}  // namespace geometry
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_GEOMETRY_GEOMETRY2D_H_
