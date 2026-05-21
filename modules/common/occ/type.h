/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include <vector>
#include <memory>
#include <queue>
#include <cmath>
#include <limits>

#include <Eigen/Dense>

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/algorithms/area.hpp>
#include <boost/geometry/algorithms/convex_hull.hpp>

namespace deepway {
namespace pnc {
namespace occ {

namespace bg = boost::geometry;
using OccPoint = bg::model::d2::point_xy<double>;
using OccPolygon = bg::model::polygon<OccPoint>;

struct OBB {
  int id;
  
  Eigen::Vector2d center;
  double heading;

  Eigen::Vector2d axis_u;
  Eigen::Vector2d axis_v;

  double half_u;
  double half_v;

  double area;

  OccPolygon polygon;
};

} // namespace occ
} // namespace pnc
} // namespace deepway
