/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/trajectory_optimizer/corridor.h"

#include <opencv2/opencv.hpp>
#include <opencv2/core/core.hpp>
#include <cmath>

#include "common/truck_config/truck_config_provider.h"
#include "common/logger/logger.h"
#include "common/math/vec2d.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace planning {

void Corridor::Init(
    const std::shared_ptr<PlanningInternal>& internal,
    const CorridorConfig& config, 
    const double disc_radius,
    const double safe_margin,
    const bool handle_lane_constraints,
    const double dt,
    const double horizon) {
  dt_ = dt;
  horizon_ = horizon;
  internal_ = internal;
  config_ = config;
  disc_radius_ = disc_radius;
  safe_margin_ = safe_margin;
  handle_lane_constraints_ = handle_lane_constraints;
  points_.clear();
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  env_.SetParams(dt_, horizon_, config_.sample_multiple());
}

bool Corridor::Process(
    Frame* const frame, 
    const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
    CorridorConstraints* const corridor,
    LaneConstraints* const left_lane_constraints,
    LaneConstraints* const right_lane_constraints) {

  pnc::TrajectoryPoint satrt_point = frame->planning_start_point();
  origin_ = StateSE2(
      satrt_point.path_point().x(), 
      satrt_point.path_point().y(),
      satrt_point.path_point().theta());
  
  if (!CheckInput(coarse_trajectory, 
                  corridor, 
                  left_lane_constraints, 
                  right_lane_constraints)) {
    return false;
  }

  if (!env_.Init(frame)) {
    AERROR << "Environment init error.";
    return false;
  }

  std::vector<pnc::TrajectoryPoint> trajectory = coarse_trajectory;
  Nomalize(&trajectory);

  if (!BuildCorridors(trajectory, corridor)) {
    AERROR << "Build Obstacles Corridor Failed.";
    return false;
  }

  if (handle_lane_constraints_) {
    if (!BuildLaneConstraints(
             frame, 
             left_lane_constraints,
             right_lane_constraints)) {
      AERROR << "Build Lane Constraints ERROR.";
      return false;
    }
  }

  return true;
}

void Corridor::Nomalize(
    std::vector<pnc::TrajectoryPoint>* const trajectory) {
  for (auto& tp : *trajectory) {
    double x = tp.path_point().x();
    double y = tp.path_point().y();
    double theta = tp.path_point().theta();
    pnc::TransformLocalToVehicleCoord(
          origin_.x, origin_.y, origin_.theta, 
          &x, &y, &theta);
    tp.mutable_path_point()->set_x(x);
    tp.mutable_path_point()->set_y(y);
    tp.mutable_path_point()->set_theta(theta);
  }
}

bool Corridor::CheckInput(
    const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
    CorridorConstraints* const corridor,
    LaneConstraints* const left_lane_constraints,
    LaneConstraints* const right_lane_constraints) {
  if (coarse_trajectory.empty()) {
    AERROR << "Coarse Trajectory is empty.";
    return false;
  }
  if (corridor == nullptr) {
    AERROR << "Input corridor ptr is nullptr.";
    return false;
  }
  if (handle_lane_constraints_ && 
      (left_lane_constraints == nullptr || 
       right_lane_constraints == nullptr)) {
    AERROR << "Input lane_constraints ptr is nullptr.";
    return false;
  }
  return true;
}

bool Corridor::BuildCorridors(
    const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
    CorridorConstraints* const corridor) {
  corridor->clear();
  NodeConstraints node_constraints;
  std::vector<Point>& obstacles_points = env_.QueryStaticObstaclesPoints();
  int static_obs_pts_size = static_cast<int>(obstacles_points.size());
  for (const auto& pt : coarse_trajectory) {
    node_constraints.clear();
    obstacles_points.resize(static_obs_pts_size);
    env_.QueryDynamicObstaclesPoints(pt.relative_time(), &obstacles_points);
    AddBarrierPoints(pt, &obstacles_points);

    if (!BuildNodeCorridor(
             pt.path_point().x(), 
             pt.path_point().y(), 
             obstacles_points, 
             &node_constraints)) {
      AERROR << "Build Node Corridor Constraints Failed.";
      return false;
    }
    corridor->push_back(node_constraints);
  }
  ShrinkAndNormalizeCorridorConstraints(corridor);
  return true;
}

void Corridor::AddBarrierPoints(
    const pnc::TrajectoryPoint& pt,
    std::vector<Point>* points) {
  double cos_heading = std::cos(pt.path_point().theta());
  double sin_heading = std::sin(pt.path_point().theta());

  const double dx1 = cos_heading * config_.max_axis_x();
  const double dy1 = sin_heading * config_.max_axis_x();
  const double dx2 = sin_heading * config_.max_axis_y();
  const double dy2 = -cos_heading * config_.max_axis_y();
  
  std::vector<Point> corners;
  corners.emplace_back(pt.path_point().x() + dx1 + dx2, pt.path_point().y() + dy1 + dy2);
  corners.emplace_back(pt.path_point().x() + dx1 - dx2, pt.path_point().y() + dy1 - dy2);
  corners.emplace_back(pt.path_point().x() - dx1 - dx2, pt.path_point().y() - dy1 - dy2);
  corners.emplace_back(pt.path_point().x() - dx1 + dx2, pt.path_point().y() - dy1 + dy2);

  double ratio_step = 1.0 / config_.sample_multiple();
  for (int i = 0; i < corners.size(); ++i) {
    int index_next = static_cast<int>((i + 1) % static_cast<int>(corners.size()));
    for (double ratio = 0.0; ratio < 1.0 - pnc::kMathEpsilon; ratio += ratio_step) {
      double x = corners[i].x * (1 - ratio) + corners[index_next].x * ratio; 
      double y = corners[i].y * (1 - ratio) + corners[index_next].y * ratio; 
      points->emplace_back(x, y);
    }
  }
}

bool Corridor::BuildNodeCorridor(
    const double origin_x, 
    const double origin_y,
    const std::vector<Point>& barrier_points,
    NodeConstraints* const node_constraints) {
  
  std::vector<Point> filtered_points;
  for (const auto& pt : barrier_points) {
    double dx = pt.x - origin_x;
    double dy = pt.y - origin_y;
    if (std::fabs(dx) > config_.max_diff_x() || std::fabs(dy) > config_.max_diff_y()) {
      continue;
    }

    double norm2 = std::sqrt(dx * dx + dy * dy);
    if (norm2 < pnc::kMathEpsilon) {
      continue;
    }

    filtered_points.push_back(pt);
  }

  double safe_radius = config_.radius();
  int flip_pts_num = 0;
  std::vector<cv::Point2f> flipData(barrier_points.size() + 1, cv::Point2f(0, 0));
  for (int i = 0; i < filtered_points.size(); ++i) {
    double dx = filtered_points[i].x - origin_x;
    double dy = filtered_points[i].y - origin_y;
    if (std::fabs(dx) > config_.max_diff_x() || std::fabs(dy) > config_.max_diff_y()) {
      continue;
    }

    double norm2 = std::sqrt(dx * dx + dy * dy);
    if (norm2 < pnc::kMathEpsilon) {
      continue;
    }

    if (norm2 < config_.radius()) {
      safe_radius = norm2;
    }

    if (norm2 < pnc::kMathEpsilon) {
      continue;
    }

    flipData[i].x = static_cast<float>(dx + 2 * (config_.radius() - norm2) * dx / norm2);
    flipData[i].y = static_cast<float>(dy + 2 * (config_.radius() - norm2) * dy / norm2);
    ++flip_pts_num;
  }
  

  if (flip_pts_num < 4) {
    AERROR << "Barrier Points for Galaxy is less than 4.";
    return false;
  }

  std::vector<int> vertexIndice;
  cv::convexHull(flipData, vertexIndice, false, false);

  bool isOriginAVertex = false;
  int OriginIndex = -1;
  std::vector<cv::Point2f> vertexData;
  for (int i = 0; i < static_cast<int>(vertexIndice.size()); i++) {
    int v = vertexIndice[i];
    if (v == filtered_points.size()) {
      isOriginAVertex = true;
      OriginIndex = i;
      vertexData.push_back(cv::Point2f(static_cast<float>(origin_x), 
                                       static_cast<float>(origin_y)));
    } else {
      vertexData.push_back(cv::Point2f(static_cast<float>(filtered_points[v].x), 
                                       static_cast<float>(filtered_points[v].y)));
    }
  }
  
  double interior_x = 0.0;
  double interior_y = 0.0;
  if (isOriginAVertex) {
    int last_index = (OriginIndex - 1) % static_cast<int>(vertexIndice.size());
    int next_index = (OriginIndex + 1) % static_cast<int>(vertexIndice.size());
    double dx = (filtered_points[vertexIndice[last_index]].x + origin_x + 
                 filtered_points[vertexIndice[next_index]].x) / 3 - origin_x;
    double dy = (filtered_points[vertexIndice[last_index]].y + origin_y + 
                 filtered_points[vertexIndice[next_index]].y) / 3 - origin_y;
    double d = std::sqrt(dx * dx + dy * dy);
    interior_x = 0.99 * safe_radius * dx / d + origin_x;
    interior_y = 0.99 * safe_radius * dy / d + origin_y;
  } else {
    interior_x = origin_x;
    interior_y = origin_y;
  }

  std::vector<int> vIndex2;
  cv::convexHull(vertexData, vIndex2, false, false); // counterclockwise right-hand

  std::vector<Eigen::Vector3f> temp_constraints; // (a,b,c) a x + b y <= c
  for (int j = 0; j < static_cast<int>(vIndex2.size()); j++) {
    int jplus1 = (j + 1) % static_cast<int>(vIndex2.size());
    cv::Point2f rayV = vertexData[vIndex2[jplus1]] - vertexData[vIndex2[j]];
    Eigen::Vector2f normalJ(rayV.y, -rayV.x);  // point to outside
    normalJ.normalize();
    int indexJ = vIndex2[j];
    while (indexJ != vIndex2[jplus1]) {
      double c = (vertexData[indexJ].x - interior_x) * normalJ(0) + 
                 (vertexData[indexJ].y - interior_y) * normalJ(1);
      temp_constraints.push_back(Eigen::Vector3f(normalJ(0), normalJ(1), static_cast<float>(c)));
      indexJ = (indexJ + 1) % static_cast<int>(vertexData.size());
    }
  }    

  std::vector<cv::Point2f> dualPoints(temp_constraints.size(), cv::Point2f(0,0));
  for (int i = 0; i < static_cast<int>(temp_constraints.size()); i++) {
    dualPoints[i].x = temp_constraints[i](0) / temp_constraints[i](2);
    dualPoints[i].y = temp_constraints[i](1) / temp_constraints[i](2);
  }
    
  std::vector<cv::Point2f> dualVertex;
  cv::convexHull(dualPoints, dualVertex, true, false);
  
  ConvexPolygon polygon;
  for (int i = 0; i < static_cast<int>(dualVertex.size()); i++) {
    int iplus1 = (i + 1) % static_cast<int>(dualVertex.size());
    cv::Point2f rayi = dualVertex[iplus1] - dualVertex[i];
    double c = rayi.y * dualVertex[i].x - rayi.x * dualVertex[i].y;
    polygon.push_back(Eigen::Vector2d(interior_x + rayi.y / c, interior_y - rayi.x / c));
  }

  for (int i = 0; i < static_cast<int>(polygon.size()); i++) {
    int iplus1 = (i + 1) % static_cast<int>(polygon.size());
    Eigen::Vector2d rayi = polygon.at(iplus1) - polygon.at(i);
    double c = -rayi[1] * polygon.at(i)[0] + rayi[0] * polygon.at(i)[1];
    node_constraints->push_back(Eigen::Vector3d(-rayi[1], rayi[0], c));
  }

  return true;
}

void Corridor::ShrinkAndNormalizeCorridorConstraints(
    CorridorConstraints* const corridor) {
  double shrink_dis = disc_radius_ + safe_margin_;
  for (NodeConstraints& node_constraints : *corridor) {
    for (Constraint& constraint : node_constraints) {
      ShrinkAndNormalizeConstraint(shrink_dis, &constraint);
    }
  }
}

void Corridor::ShrinkAndNormalizeLaneConstraints(
    LaneConstraints* const constraints) {
  //TODO: Subtract the error
  double shrink_dis = disc_radius_;
  for (auto& seg : *constraints) {
    ShrinkAndNormalizeConstraint(shrink_dis, &seg.first);
  }
}

void Corridor::ShrinkAndNormalizeConstraint(
    const double shrink_dis,
    Constraint* const constraint) {
  // Shrink
  double norm = ((*constraint)[0] * (*constraint)[0] + (*constraint)[1] * (*constraint)[1]) 
                    / std::hypot((*constraint)[0], (*constraint)[1]);
  (*constraint)[2] = (*constraint)[2] - shrink_dis * norm;

  // Normalize
  norm = std::sqrt(constraint->squaredNorm());
  (*constraint) = (*constraint) / norm;
}

bool Corridor::BuildLaneConstraints(
    Frame* const frame,
    LaneConstraints* const left_lane_constraints,
    LaneConstraints* const right_lane_constraints) {
  std::vector<Point> left_boundary, right_boundary;
  if (!env_.QueryLaneBoundaries(frame, &left_boundary, &right_boundary)) {
    AERROR << "Environment Query Lane Boundaries error.";
    return false;
  }

  if (!CalLeftLaneConstraints(left_boundary, left_lane_constraints)) {
    AERROR << "Calculate Left Lane Constraints Error.";
    return false;
  }

  if (!CalRightLaneConstraints(right_boundary, right_lane_constraints)) {
    AERROR << "Calculate Right Lane Constraints Error.";
    return false;
  }
  return true;
}

bool Corridor::CalLeftLaneConstraints(
    const std::vector<Point>& left_boundary,
    LaneConstraints* const left_lane_constraints) {
  left_lane_constraints->clear();
  if (left_boundary.size() < 2) {
    AERROR << "Left Lane Boundary point size is less than 2.";
    return false;
  }
  int num = static_cast<int>(left_boundary.size());
  for (int i = 1; i < num; ++i) {
    pnc::Vec2d start_pt = pnc::Vec2d(left_boundary[i].x, left_boundary[i].y);
    pnc::Vec2d end_pt = pnc::Vec2d(left_boundary[i - 1].x, left_boundary[i - 1].y);
    pnc::LineSegment2d segment(start_pt, end_pt);
    Constraint constraint = HalfPlaneConstraint(start_pt, end_pt);
    left_lane_constraints->push_back(std::pair(constraint, segment));
  }
  ShrinkAndNormalizeLaneConstraints(left_lane_constraints);
  return true;
}

bool Corridor::CalRightLaneConstraints(
    const std::vector<Point>& right_boundary,
    LaneConstraints* const right_lane_constraints) {
  right_lane_constraints->clear();
  if (right_boundary.size() < 2) {
    AERROR << "Right Lane Boundary point size is less than 2.";
    return false;
  }
  int num = static_cast<int>(right_boundary.size());
  for (int i = 1; i < num; ++i) {
    pnc::Vec2d start_pt = pnc::Vec2d(right_boundary[i - 1].x, right_boundary[i - 1].y);
    pnc::Vec2d end_pt = pnc::Vec2d(right_boundary[i].x, right_boundary[i].y);
    pnc::LineSegment2d segment(start_pt, end_pt);
    Constraint constraint = HalfPlaneConstraint(start_pt, end_pt);
    right_lane_constraints->push_back(std::pair(constraint, segment));
  }
  ShrinkAndNormalizeLaneConstraints(right_lane_constraints);
  return true;
}

Constraint Corridor::HalfPlaneConstraint(
    const pnc::Vec2d& start_pt,
    const pnc::Vec2d& end_pt) {
  pnc::Vec2d n = end_pt - start_pt;
  double a = n.y();
  double b = -n.x();
  double c = a * start_pt.x() + b * start_pt.y();
  Constraint res(a, b, c);
  return res;
}

}  // namespace planning
}  // namespace deepway