/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_ENVIRONMENT_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_ENVIRONMENT_H_

#include <vector>
#include <unordered_map>

#include "common/frame/frame.h"
#include "tasks/optimizers/trajectory_optimizer/type.h"
#include "eudm.pb.h"

namespace deepway {
namespace planning {

class Environment {
 public:
  Environment() = default;
  ~Environment() = default;

  void SetParams(
      const double dt,
      const double horizon,
      const double sample_multiple);

  bool Init(Frame* const frame);

  std::vector<Point>& QueryStaticObstaclesPoints();

// std::vector<Point>& QueryDynamicObstaclesPoints(const double t);

  void QueryDynamicObstaclesPoints(
      const double t,
      std::vector<Point>* points);
  
  // TODO(mpt)
  bool QueryLaneBoundaries(
      Frame* const frame,
      std::vector<Point>* const left_boundary,
      std::vector<Point>* const right_boundary);

 private:
  bool GetObstacles(Frame* const frame);
  void SampleStaticObstacle(const KeyObstacle& obstalce);
  void SampleDynamicObstacle(const KeyObstacle& obstalce);

 private:
  double sample_multiple_ = 1.0;
  double dt_ = 0.2;
  double horizon_ = 8.0;
  StateSE2 origin_;
  std::vector<Point> static_obstacles_points_;
  std::unordered_map<int, std::vector<Point>> dynamic_obstacles_points_;
};


}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_ENVIRONMENT_H_