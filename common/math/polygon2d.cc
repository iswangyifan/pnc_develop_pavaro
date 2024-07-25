/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/math/polygon2d.h"

#include <algorithm>

#include "common/third_party/collision_lib/gjk.h"
#include "common/logger/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace pnc {

Polygon2d::Polygon2d(const std::vector<Vec2d>& points) 
    : corners_(std::move(points)) {
  BuildFromPoints();
}

Polygon2d::Polygon2d(const Box2d& box) {
  corners_ = box.corners();
  BuildFromPoints();
}

bool Polygon2d::IsOverlap(Polygon2d& polygon) {
  if (!is_convex_) {
    ComputeConvexHull();
    if (!is_convex_) {
      AERROR << "Polygon is not convex, ingore.";
      return false;
    }
  }
  if (polygon.is_convex()) {
    polygon.ComputeConvexHull();
    if (!polygon.is_convex()) {
      AERROR << "Polygon is not convex, ingore.";
      return false;
    }
  }

  if (polygon.max_x() < min_x_ || polygon.min_x() > max_x_ ||
      polygon.max_y() < min_y_ || polygon.min_y() > max_y_) {
    return false;
  }

  return GjkLevel1(polygon);
}

bool Polygon2d::IsOverlap(const Box2d& box) {
  if (!is_convex_) {
    ComputeConvexHull();
    if (!is_convex_) {
      AERROR << "Polygon is not convex, ingore.";
      return false;
    }
  }

  if (box.max_x() < min_x_ || box.min_x() > max_x_ ||
      box.max_y() < min_y_ || box.min_y() > max_y_) {
    return false;
  }

  return GjkLevel1(box);
}

bool Polygon2d::ComputeConvexHull() {
  if (num_of_corners_ < 3) {
    return false;
  }
  std::vector<int> sorted_indices(num_of_corners_);
  for (int i = 0; i < num_of_corners_; ++i) {
    sorted_indices[i] = i;
  }
  std::sort(sorted_indices.begin(), sorted_indices.end(),
            [&](const int idx1, const int idx2) {
              const Vec2d& pt1 = corners_[idx1];
              const Vec2d& pt2 = corners_[idx2];
              const double dx = pt1.x() - pt2.x();
              if (std::abs(dx) > kMathEpsilon) {
                return dx < 0.0;
              }
              return pt1.y() < pt2.y();
            });
  int count = 0;
  std::vector<int> results;
  results.reserve(num_of_corners_);
  int last_count = 1;
  for (int i = 0; i < 2 * num_of_corners_; ++i) {
    if (i == num_of_corners_) {
      last_count = count;
    }
    const int idx = sorted_indices[(i < num_of_corners_) ? i : (2 * num_of_corners_ - 1 - i)];
    const Vec2d &pt = corners_[idx];
    while (count > last_count &&
           CrossProd(corners_[results[count - 2]], corners_[results[count - 1]],
                     pt) <= kMathEpsilon) {
      results.pop_back();
      --count;
    }
    results.push_back(idx);
    ++count;
  }
  --count;
  if (count < 3) {
    return false;
  }
  std::vector<Vec2d> result_points;
  result_points.reserve(count);
  for (int i = 0; i < count; ++i) {
    result_points.push_back(corners_[results[i]]);
  }
  *this = Polygon2d(result_points);
  return true;
}

bool Polygon2d::IsPointOnBoundary(const Vec2d &point) const {
  if (corners_.size() < 3) {
    AERROR << "Polygon corner number is " << num_of_corners_;
    return false;
  }
  return std::any_of(
      line_segments_.begin(), line_segments_.end(),
      [&](const LineSegment2d &poly_seg) { return poly_seg.IsPointIn(point); });
}

bool Polygon2d::IsPointIn(const Vec2d &point) const {
  if (corners_.size() < 3) {
    AERROR << "Polygon corner number is " << num_of_corners_;
    return false;
  }
  if (IsPointOnBoundary(point)) {
    return true;
  }
  int j = num_of_corners_ - 1;
  int c = 0;
  for (int i = 0; i < num_of_corners_; ++i) {
    if ((corners_[i].y() > point.y()) != (corners_[j].y() > point.y())) {
      const double side = CrossProd(point, corners_[i], corners_[j]);
      if (corners_[i].y() < corners_[j].y() ? side > 0.0 : side < 0.0) {
        ++c;
      }
    }
    j = i;
  }
  return c & 1;
}

bool Polygon2d::HasOverlap(const LineSegment2d& line_segment) const {
  if (corners_.size() < 3) {
    AERROR << "Polygon corner number is " << num_of_corners_;
    return false;
  }
  if ((line_segment.start().x() < min_x_ && line_segment.end().x() < min_x_) ||
      (line_segment.start().x() > max_x_ && line_segment.end().x() > max_x_) ||
      (line_segment.start().y() < min_y_ && line_segment.end().y() < min_y_) ||
      (line_segment.start().y() > max_y_ && line_segment.end().y() > max_y_)) {
    return false;
  }
  Vec2d first;
  Vec2d last;
  return GetOverlap(line_segment, &first, &last);
}

bool Polygon2d::GetOverlap(const LineSegment2d &line_segment, 
                           Vec2d *const first,
                           Vec2d *const last) const {
  if (corners_.size() < 3 || first == nullptr || last == nullptr) {
    AERROR << "GetOverlap failed.";
    return false;
  }
  if (line_segment.length() <= kMathEpsilon) {
    if (!IsPointIn(line_segment.start())) {
      return false;
    }
    *first = line_segment.start();
    *last = line_segment.start();
    return true;
  }

  double min_proj = line_segment.length();
  double max_proj = 0;
  if (IsPointIn(line_segment.start())) {
    *first = line_segment.start();
    min_proj = 0.0;
  }
  if (IsPointIn(line_segment.end())) {
    *last = line_segment.end();
    max_proj = line_segment.length();
  }
  for (const auto &poly_seg : line_segments_) {
    Vec2d pt;
    if (poly_seg.GetIntersect(line_segment, &pt)) {
      const double proj = line_segment.ProjectOntoUnit(pt);
      if (proj < min_proj) {
        min_proj = proj;
        *first = pt;
      }
      if (proj > max_proj) {
        max_proj = proj;
        *last = pt;
      }
    }
  }
  return min_proj <= max_proj + kMathEpsilon;
}

double Polygon2d::DistanceTo(const Polygon2d& polygon) {
  return GjkLevel2(polygon);
}

void Polygon2d::BuildFromPoints() {
  num_of_corners_ = static_cast<int>(corners_.size());
  if (num_of_corners_ < 3) {
    AERROR << "Polygon corner number is " << num_of_corners_;
    is_convex_ = false;
    return;
  }

  // Make sure the points are in ccw order
  double area = 0.0;
  for (int i = 1; i < num_of_corners_; ++i) {
    area += CrossProd(corners_[0], corners_[i - 1], corners_[i]);
  }

  if (area < 0) {
    area = -area;
    std::reverse(corners_.begin(), corners_.end());
  }

  area /= 2.0;
  if (area <= kMathEpsilon) {
    AERROR << "Polygon area is 0.";
    is_convex_ = false;
    return; 
  }

  // Construct line_segments
  line_segments_.reserve(num_of_corners_);
  for (int i = 0; i < num_of_corners_; ++i) {
    line_segments_.emplace_back(corners_[i], corners_[Next(i)]);
  }

  // Check convexity.
  is_convex_ = true;
  for (int i = 0; i < num_of_corners_; ++i) {
    if (CrossProd(corners_[Prev(i)], corners_[i], corners_[Next(i)]) <=
        -kMathEpsilon) {
      is_convex_ = false;
      break;
    }
  }

  for (const auto &corner : corners_) {
    min_x_ = std::min(min_x_, corner.x());
    max_x_ = std::max(max_x_, corner.x());
    min_y_ = std::min(min_y_, corner.y());
    max_y_ = std::max(max_y_, corner.y());
  }
}

int Polygon2d::Next(int at) const { 
  return at >= num_of_corners_ - 1 ? 0 : at + 1;
}

int Polygon2d::Prev(int at) const { 
  return at == 0 ? num_of_corners_ - 1 : at - 1; 
}

bool Polygon2d::GjkLevel1(const Polygon2d& polygon) {
  Gjk::Polygon p, q;
  p.num_vertex = num_of_corners_;
  q.num_vertex = polygon.num_of_corners();

  p.vertices = new double* [p.num_vertex];
  q.vertices = new double* [q.num_vertex];

  for (int i = 0; i < p.num_vertex; ++i) {
    p.vertices[i] = new double[2];
    p.vertices[i][0] = corners_[i].x();
    p.vertices[i][1] = corners_[i].y();
  }

  for (int i = 0; i < q.num_vertex; ++i) {
    q.vertices[i] = new double[2];
    q.vertices[i][0] = polygon.corners()[i].x();
    q.vertices[i][1] = polygon.corners()[i].y();
  }

  bool level_1 = Gjk::GjkLevel1(p, q);

  for (int i = 0; i < p.num_vertex; ++i) {
    delete p.vertices[i];
  }
  for (int i = 0; i < q.num_vertex; ++i) {
    delete q.vertices[i];
  }
  delete p.vertices;
  delete q.vertices;
  
  return level_1;
}

bool Polygon2d::GjkLevel1(const Box2d& box) {
  Gjk::Polygon p, q;
  p.num_vertex = num_of_corners_;
  q.num_vertex = 4;

  p.vertices = new double* [p.num_vertex];
  q.vertices = new double* [q.num_vertex];

  for (int i = 0; i < p.num_vertex; ++i) {
    p.vertices[i] = new double[2];
    p.vertices[i][0] = corners_[i].x();
    p.vertices[i][1] = corners_[i].y();
  }

  for (int i = 0; i < q.num_vertex; ++i) {
    q.vertices[i] = new double[2];
    q.vertices[i][0] = box.corners()[i].x();
    q.vertices[i][1] = box.corners()[i].y();
  }

  bool level_1 = Gjk::GjkLevel1(p, q);

  for (int i = 0; i < p.num_vertex; ++i) {
    delete p.vertices[i];
  }
  for (int i = 0; i < q.num_vertex; ++i) {
    delete q.vertices[i];
  }
  delete p.vertices;
  delete q.vertices;

  return level_1;
}

double Polygon2d::GjkLevel2(const Polygon2d& polygon) {
  Gjk::Polygon p, q;
  p.num_vertex = num_of_corners_;
  q.num_vertex = polygon.num_of_corners();

  p.vertices = new double* [p.num_vertex];
  q.vertices = new double* [q.num_vertex];

  for (int i = 0; i < p.num_vertex; ++i) {
    p.vertices[i] = new double[2];
    p.vertices[i][0] = corners_[i].x();
    p.vertices[i][1] = corners_[i].y();
  }

  for (int i = 0; i < q.num_vertex; ++i) {
    q.vertices[i] = new double[2];
    q.vertices[i][0] = polygon.corners()[i].x();
    q.vertices[i][1] = polygon.corners()[i].y();
  }

  double level_2 = Gjk::GjkLevel2(p, q);

  for (int i = 0; i < p.num_vertex; ++i) {
    delete p.vertices[i];
  }
  for (int i = 0; i < q.num_vertex; ++i) {
    delete q.vertices[i];
  }
  delete p.vertices;
  delete q.vertices;
  
  return level_2;
}

} // namespace pnc
} // namespace deepway
