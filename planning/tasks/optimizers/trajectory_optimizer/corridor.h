/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_CORRIDOR_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_CORRIDOR_H_

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "tasks/optimizers/trajectory_optimizer/type.h"
#include "pnc_point.pb.h"
#include "task_config.pb.h"
#include "truck_config.pb.h"
#include "common/math/vec2d.h"
#include "tasks/optimizers/trajectory_optimizer/environment.h"
#include "common/math/vec2d.h"

namespace deepway {
namespace planning {

class Corridor {
 public:
  Corridor() = default;
  ~Corridor() = default;

  void Init(
      const std::shared_ptr<PlanningInternal>& internal,
      const CorridorConfig& config, 
      const double disc_radius,
      const double safe_margin,
      const bool handle_lane_constraints,
      const double dt,
      const double horizon);

  bool Process(
      Frame* const frame, 
      const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
      CorridorConstraints* const corridor,
      LaneConstraints* const left_lane_constraints,
      LaneConstraints* const right_lane_constraints);
  
 private:
  bool CheckInput(
      const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
      CorridorConstraints* const corridor,
      LaneConstraints* const left_lane_constraints,
      LaneConstraints* const right_lane_constraints);

  bool BuildCorridors(
      const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
      CorridorConstraints* const corridor);

  void AddBarrierPoints(
      const pnc::TrajectoryPoint& pt,
      std::vector<Point>* points);

  bool BuildNodeCorridor(
      const double origin_x, 
      const double origin_y,
      const std::vector<Point>& barrier_points,
      NodeConstraints* const node_constraints);

  void ShrinkAndNormalizeCorridorConstraints(
      CorridorConstraints* const corridor);

  void ShrinkAndNormalizeLaneConstraints(
      LaneConstraints* const constraints);

  void ShrinkAndNormalizeConstraint(
      const double shrink_dis,
      Constraint* const constraint);

  bool BuildLaneConstraints(
      Frame* const frame, 
      LaneConstraints* const left_lane_constraints,
      LaneConstraints* const right_lane_constraints);

  bool CalLeftLaneConstraints(
      const std::vector<Point>& left_boundary,
      LaneConstraints* const left_lane_constraints);

  bool CalRightLaneConstraints(
      const std::vector<Point>& right_boundary,
      LaneConstraints* const right_lane_constraints);

  Constraint HalfPlaneConstraint(
      const pnc::Vec2d& start_pt,
      const pnc::Vec2d& end_pt);

  void Nomalize(
      std::vector<pnc::TrajectoryPoint>* const trajectory);

 private:
  double dt_;
  double horizon_;
  StateSE2 origin_;
  std::shared_ptr<PlanningInternal> internal_;
  Environment env_;
  bool handle_lane_constraints_ = false;
  double disc_radius_;
  double safe_margin_;
  CorridorConfig config_;
  std::vector<std::vector<pnc::Vec2d>> points_;
  pnc::TruckConfig truck_config_;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_CORRIDOR_H_