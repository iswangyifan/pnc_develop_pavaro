/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/occ/util.h"

namespace deepway {
namespace pnc {
namespace occ {

Eigen::Vector2d ToEigen(const OccPoint& p) {
  return {p.x(), p.y()};
}

OccPoint ToOccPoint(const Eigen::Vector2d& p) {
  return OccPoint(p.x(), p.y());
}

double IntersectionArea(
    const OccPolygon& a,
    const OccPolygon& b) {
  std::vector<OccPolygon> output;
  bg::intersection(a, b, output);
  double area = 0.0;
  for (auto& p : output) {
    area += bg::area(p);
  }
  return area;
}

double Precision(
    const OccPolygon& poly,
    const OBB& box) {
  double inter = IntersectionArea(poly, box.polygon);
  return inter / box.area;
}

bool Inside(
    const Eigen::Vector2d& p,
    const Eigen::Vector2d& n,
    double d) {
  return p.dot(n) <= d;
}

Eigen::Vector2d Intersect(
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b,
    const Eigen::Vector2d& n,
    double d) {
  Eigen::Vector2d ab = b - a;
  double t = (d - a.dot(n)) / ab.dot(n);
  return a + t * ab;
}

double AngleDiff(
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b) {

  auto clamp = [](auto v, auto lo, auto hi) { 
    return v < lo ? lo : (v > hi ? hi : v); 
  };
  double c = a.dot(b);

  c = clamp(c,-1.0,1.0);
  return acos(c);
}

} // namespace occ
} // namespace pnc
} // namespace deepway
