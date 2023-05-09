/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_ST_BOUNDARY_MAPPER_H_
#define PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_ST_BOUNDARY_MAPPER_H_

#include "truck_config.pb.h"
#include "common/math/box2d.h"
#include "planning/common/frame/frame.h"
#include "planning/common/reference_line_info/reference_line_info.h"
#include "planning/common/obstacle/obstacle.h"
#include "planning/common/speed/st_boundary.h"
#include "planning/common/path/path_data.h"

namespace deepway {
namespace planning {
class StBoundaryMapper {
 public:
  StBoundaryMapper(
    ReferenceLineInfo* const reference_line_info, Frame* const frame); 

  virtual ~StBoundaryMapper() =default;

  bool MapObstaclesToSTBoundaries(
    std::vector<const STBoundary*>* ptr_st_boundaries, 
    std::vector<std::string>* ptr_obstacles_id_set
  );

  STBoundary* ComputeSTBoundary(Obstacle* ptr_obstacle);
  bool IsDangerousStopObs(Obstacle* ptr_obstacle);


  bool GetOverlapBoundaryPoints(
    const std::vector<pnc::PathPoint>& planned_path, 
    Obstacle* ptr_obstacle, 
    std::vector<STPoint>* upper_st_points, 
    std::vector<STPoint>* lower_st_points);
  double CalculateDistance(const pnc::PathPoint& path_point, 
                           const pnc::Box2d& obs_box, 
                           double l_buffer);
  STPoint SetSTPoint(double t, double s);

  pnc::Box2d GenerateTractorBox(
    const pnc::PathPoint& path_point, double l_buffer);
  
  pnc::Box2d GenerateTrailerBox(
    const pnc::PathPoint& path_point, double l_buffer);

 private:
  ReferenceLineInfo* reference_line_info_;
  Frame* frame_;
  PathData path_data_;
  pnc::TruckConfig truck_config_;

};
} // namespace planning
    
} // namespace deepway


#endif // PLANNING_TASKS_DECIDERS_ST_GRAPH_DECIDER_ST_BOUNDARY_MAPPER_H_