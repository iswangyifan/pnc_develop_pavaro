/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/trajectory_optimizer/environment.h"

#include <cmath>

#include "common/logger/logger.h"
#include "common/math/vec2d.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace planning {

void Environment::SetParams(
    const double dt,
    const double horizon,
    const double sample_multiple) {
  dt_ = dt;
  horizon_ = horizon;
  sample_multiple_ = sample_multiple;
}

bool Environment::Init(Frame* const frame) {
  pnc::TrajectoryPoint satrt_point = frame->planning_start_point();
  origin_ = StateSE2(
      satrt_point.path_point().x(), 
      satrt_point.path_point().y(),
      satrt_point.path_point().theta());

  static_obstacles_points_.clear();
  dynamic_obstacles_points_.clear();
  if (!GetObstacles(frame)) {
    AERROR << "Failed to get obstacles.";
    return false;
  }
  return true;
}

std::vector<Point>& 
Environment::QueryStaticObstaclesPoints() {
  return static_obstacles_points_;
}

// std::vector<Point>& 
// Environment::QueryDynamicObstaclesPoints(const double t) {
//   int index = static_cast<int>(t / dt_);
//   if (dynamic_obstacles_points_.find(index) == dynamic_obstacles_points_.end()) {
//     AERROR << "Query time go beyond dynamic obstacle life.";
//     std::vector<Point> res;
//     return res;
//   }
//   return dynamic_obstacles_points_[index];
// }

void Environment::QueryDynamicObstaclesPoints(
    const double t,
    std::vector<Point>* points) {
  int index = static_cast<int>(t / dt_);
  if (dynamic_obstacles_points_.find(index) == dynamic_obstacles_points_.end()) {
    AWARN << "Query time go beyond dynamic obstacle life.";
    return;
  }
  for(const auto& pt : dynamic_obstacles_points_[index]) {
    points->push_back(pt);
  }
}

bool Environment::GetObstacles(
    Frame* const frame) {
  const EudmData* euda_data_ptr = frame->eudm_data();
  if (euda_data_ptr == nullptr) {
    AERROR << "Eudm Data in nullptr.";
    return false;
  }
  if (!euda_data_ptr->has_opt_future()) {
    AERROR << "Eudm Data do not have opt_future.";
    return false;
  }
  if (euda_data_ptr->opt_future().realized_scenarios_size() == 0) {
    AERROR << "Eudm Data do not have realized_scenarios.";
    return false;
  }

  auto& scenario = euda_data_ptr->opt_future().realized_scenarios(0);
  for (const auto& obstacle : scenario.key_obstacles()) {
    if (obstacle.intention() == KeyObstacle::STATIONARY) {
      SampleStaticObstacle(obstacle);
    } else {
      SampleDynamicObstacle(obstacle);
    }
  }
  return true;
}

void Environment::SampleStaticObstacle(const KeyObstacle& obstalce) {
  double ratio_step = 1.0 / sample_multiple_;
  const auto& polygon = obstalce.obstacle().polygon_point();
  for (int i = 0; i < static_cast<int>(polygon.size()); ++i) {
    int index_next = (i + 1) % polygon.size();
    for (double ratio = 0.0; ratio < 1.0 - pnc::kMathEpsilon; ratio += ratio_step) {
      double x = polygon[i].x() * (1 - ratio) + polygon[index_next].x() * ratio; 
      double y = polygon[i].y() * (1 - ratio) + polygon[index_next].y() * ratio; 
      pnc::TransformLocalToVehicleCoord(
          origin_.x, origin_.y, origin_.theta, &x, &y);
      static_obstacles_points_.emplace_back(x, y);
    }
  }
}

void Environment::SampleDynamicObstacle(const KeyObstacle& obstalce) {
  if (!obstalce.trajectory_size() == 0) {
    AERROR << "Obstacle " << obstalce.obstacle().id() << " do not has trajectory.";
    return;
  }
  int num = static_cast<int>(obstalce.trajectory_size());
  const int kPredictionHorizon = static_cast<int>(std::floor(horizon_ / dt_ + 1));
  if (num != kPredictionHorizon) {
    AERROR << "Obstacle " << obstalce.obstacle().id() 
           << " trajectory size " << num << " error.";
    return;
  }

  double half_l = obstalce.obstacle().length() / 2.0;
  double half_w = obstalce.obstacle().width() / 2.0;

  std::vector<Point> vertex = {
      {+half_l, +half_w},  // front-left
      {+half_l, -half_w},  // front-right
      {-half_l, -half_w},  // rear-right
      {-half_l, +half_w}   // rear-left
  };
  
  double ratio_step = 1.0 / sample_multiple_;
  std::vector<Point> sample_points;
  for (int i = 0; i < vertex.size(); ++i) {
    int index_next = (i + 1) % static_cast<int>(vertex.size());
    for (double ratio = 0.0; ratio < 1.0 - pnc::kMathEpsilon; ratio += ratio_step) {
      double x = vertex[i].x * (1 - ratio) + vertex[index_next].x * ratio; 
      double y = vertex[i].y * (1 - ratio) + vertex[index_next].y * ratio; 
      sample_points.emplace_back(x, y);
    }
  }
  
  for (int i = 0; i < num; ++i) {
    const pnc::PathPoint& origin = obstalce.trajectory(i).path_point();
    if (dynamic_obstacles_points_.find(i) == dynamic_obstacles_points_.end()) {
      std::vector<Point> points;
      dynamic_obstacles_points_[i] = points;
    }

    for (const auto& pt : sample_points) {
      double gx = origin.x() + pt.x * std::cos(origin.theta()) - pt.y * std::sin(origin.theta());
      double gy = origin.y() + pt.x * std::sin(origin.theta()) + pt.y * std::cos(origin.theta());
      pnc::TransformLocalToVehicleCoord(
          origin_.x, origin_.y, origin_.theta, &gx, &gy);
      dynamic_obstacles_points_[i].emplace_back(gx, gy);
    }
  }
}

bool Environment::QueryLaneBoundaries(
    Frame* const frame,
    std::vector<Point>* const left_boundary,
    std::vector<Point>* const right_boundary) {
  (void)frame;
  (void)left_boundary;
  (void)right_boundary;
  return true;
}

}  // namespace planning
}  // namespace deepway
