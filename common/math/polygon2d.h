/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_POLYGON2D_H_
#define COMMON_MATH_POLYGON2D_H_

#include <vector>
#include <limits>

#include "common/math/box2d.h"
#include "pnc_point.pb.h"

namespace deepway {
namespace pnc {

class Polygon2d {
 public:
  Polygon2d() = default;
  ~Polygon2d() = default;
  
  explicit Polygon2d(const std::vector<Point2D>& points);
  explicit Polygon2d(const Box2d& box);

  bool IsOverlap(Polygon2d& polygon);

  bool IsOverlap(const Box2d& box);

  bool is_convex() const {
    return is_convex_;
  }

  bool ComputeConvexHull();

  double DistanceTo(const Polygon2d& polygon);

  int num_of_corners() const {
    return num_of_corners_;
  }

  const std::vector<Point2D>& corners() const {
    return corners_;
  }

  double min_x() const {
    return min_x_;
  }

  double max_x() const {
    return max_x_;
  }

  double min_y() const {
    return min_y_;
  }

  double max_y() const {
    return max_y_;
  }

 private:
  bool GjkLevel1(const Polygon2d& polygon);
  bool GjkLevel1(const Box2d& box);
  double GjkLevel2(const Polygon2d& polygon);
  void BuildFromPoints();
  int Next(int at) const;
  int Prev(int at) const;

 private:
  bool is_convex_ = false;
  int num_of_corners_;
  std::vector<Point2D> corners_;
  
  double max_x_ = std::numeric_limits<double>::lowest();
  double min_x_ = std::numeric_limits<double>::max();
  double max_y_ = std::numeric_limits<double>::lowest();
  double min_y_ = std::numeric_limits<double>::max();
};

} // namespace pnc
} // namespace deepway

#endif // COMMON_MATH_POLYGON2D_H_