/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_TYPE_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_TYPE_H_

#include <vector>
#include <Eigen/Core>

#include "common/math/line_segment2d.h"

namespace deepway {
namespace planning {

constexpr int kStateNum = 6;
constexpr int kControlNum = 2;

struct Point {
  double x;
  double y;

  Point(const double _x = 0.0, const double _y = 0.0) {
    x = _x;
    y = _y;
  }
};

struct StateSE2 : Point {
  double theta;
  StateSE2(
      const double _x = 0.0, 
      const double _y = 0.0, 
      const double _theta = 0.0)
    : Point(_x, _y) 
    , theta(_theta) {}
  
  StateSE2(
      const Point& pt,
      const double _theta = 0.0)
    : Point(pt) 
    , theta(_theta) {}
};

struct Cost {
  double total_cost = 0.0;
  double target_cost = 0.0;
  double dynamic_cost = 0.0;
  double corridor_cost = 0.0;
  double lane_boundary_cost = 0.0;

  Cost() = default;

  Cost(const double c0, const double c1, const double c2,
       const double c3, const double c4)
    : total_cost(c0), target_cost(c1), dynamic_cost(c2)
    , corridor_cost(c3), lane_boundary_cost(c4) {}
};

using ConvexPolygon = std::vector<Eigen::Vector2d>;
using ConvexPolygons = std::vector<ConvexPolygon>;

// Note: ax + by < c, Vector3d << a, b, c
using Constraint = Eigen::Vector3d;
using NodeConstraints = std::vector<Constraint>;
using CorridorConstraints = std::vector<NodeConstraints>;

using LaneConstraints = 
    std::vector<std::pair<Constraint, pnc::LineSegment2d>>;

using State = Eigen::Matrix<double, kStateNum, 1>;
using Control = Eigen::Matrix<double, kControlNum, 1>;
using SystemMatrix = Eigen::Matrix<double, kStateNum, kStateNum>;
using InputMatrix = Eigen::Matrix<double, kStateNum, kControlNum>;

struct EnvelopeCircleInfo {
  double x;
  double y;
  double dx;
  double dy;
  Constraint left_lane_constraint;
  Constraint right_lane_constraint;

  EnvelopeCircleInfo() = default;

  EnvelopeCircleInfo(
      const double _x, 
      const double _y, 
      const double _dx, 
      const double _dy, 
      const Constraint& left_const, 
      const Constraint& right_const) 
    : x(_x)
    , y(_y)
    , dx(_dx)
    , dy(_dy)
    , left_lane_constraint(left_const)
    , right_lane_constraint(right_const) {}
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_TYPE_H_