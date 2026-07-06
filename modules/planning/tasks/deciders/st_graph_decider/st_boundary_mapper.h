/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_ST_BOUNDARY_MAPPER_H_
#define PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_ST_BOUNDARY_MAPPER_H_

#include "common/math/box2d.h"
#include "common/frame/frame.h"
#include "common/obstacle/obstacle.h"
#include "common/path/path_data.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/speed/st_boundary.h"
#include "truck_config.pb.h"
#include "common/planning_internal/planning_internal.h"

namespace deepway {
namespace planning {
class StBoundaryMapper {
 public:
  StBoundaryMapper(
      const StGraphDeciderConfig& st_graph_decider_config,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
      Frame* const frame,
      const std::shared_ptr<PlanningInternal>& internal); 

  ~StBoundaryMapper() = default;

  bool MapObstaclesToSTBoundaries();

 private:
  void ComputeSTBoundary(Obstacle* const obstacle_ptr);
  void ComputeLVSTBoundary(Obstacle* const obstacle_ptr);
  
  void ComputeSTBoundaryWithDecision(
    const ObjectDecisionType& decision, 
    Obstacle* const obstacle) const;
  void GenerateStopStBoundary(double lower_s, Obstacle* const obstacle_ptr);

  bool GetOverlapBoundaryPoints(
    const std::vector<pnc::PathPoint>& planned_path, 
    const Obstacle& obstacle, 
    std::vector<STPoint>* const upper_st_points, 
    std::vector<STPoint>* const lower_st_points);

  bool GetLVOverlapBoundaryPoints(
    const std::vector<pnc::PathPoint>& planned_path, 
    const Obstacle& obstacle, 
    std::vector<STPoint>* const upper_st_points, 
    std::vector<STPoint>* const lower_st_points);

  double CalculateBoxDistance(const pnc::PathPoint& path_point, 
                              const pnc::Box2d& obs_box);

  bool CheckOverlap(const pnc::PathPoint& path_point, 
                    const pnc::Box2d&  obs_box);

  bool CheckOccOverlap(const pnc::PathPoint& path_point,
                       pnc::Polygon2d& occ_polygon);

  pnc::Polygon2d GetOccPolygon(
      const Obstacle& obstacle,
      const pnc::TrajectoryPoint& traj_point) const;

  pnc::Box2d GenerateTractorBox(
    const pnc::PathPoint& path_point, const double l_buffer);
  
  pnc::Box2d GenerateTrailerBox(
    const pnc::PathPoint& path_point, const double l_buffer);

  bool IgnoreBackObstacleInCurrentLane(const Obstacle* const obstacle_ptr);

  bool IgnoreFrontObstaclesInOppositeLane(const Obstacle* const obstacle_ptr);

  bool IgnoreBackObstacles(const Obstacle* const obstacle_ptr);

  void PostProcess();

  bool HasKmergeOrRightTurnLane();

 private:
  StBoundaryMapper() = default;
  StBoundaryMapper(const StBoundaryMapper& st_boundary_mapper);
  const StGraphDeciderConfig& st_graph_config_;
  std::shared_ptr<ReferenceLineInfo> reference_line_info_;
  Frame* frame_;
  PathData path_data_;
  pnc::TruckConfig truck_config_;
  std::shared_ptr<PlanningInternal> internal_;
  std::vector<std::shared_ptr<STBoundary>> st_boundarys_;

};
} // namespace planning
    
} // namespace deepway


#endif // PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_ST_BOUNDARY_MAPPER_H_