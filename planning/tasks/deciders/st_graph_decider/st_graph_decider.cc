/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/


#include <limits>
#include <string>
#include <vector>

#include "common/math/box2d.h"
#include "common/math/cartesian_frenet_conversion.h"
#include "planning/common/obstacle/obstacle.h"
#include "planning/common/speed/st_boundary.h"
#include "planning/common/speed/st_graph_data.h"
#include "planning/common/speed/st_point.h"
#include "planning/common/reference_line_info/reference_line_info.h"


#include "planning/tasks/deciders/st_graph_decider/st_graph_decider.h"
#include "planning/tasks/deciders/st_graph_decider/speed_limit_decider.h"
#include "planning/tasks/deciders/st_graph_decider/st_boundary_mapper.h"




namespace {

}
namespace deepway {
namespace planning {
  
using TrajectoryPoint = pnc::TrajectoryPoint;
using PathPoint = pnc::PathPoint;
using Box2d = pnc::Box2d;

StGraphDecider::StGraphDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void StGraphDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void StGraphDecider::Reset() {
  reference_line_info_ = nullptr;
  frame_ = nullptr;
  
}

bool StGraphDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  if (reference_line_info == nullptr || frame == nullptr) {
    AERROR << "ptr reference line info is nullptr";
    return false;
  }
  Reset();
  Task::Process(reference_line_info, frame);
  pnc_map::ReferenceLine reference_line = reference_line_info_->reference_line();
  auto planning_start_point = reference_line_info_->planning_start_point();
  // 1. Map obstacles into st graph
  std::vector<const STBoundary *> boundaries;
  std::vector<std::string> obstacles_id_set;
  StBoundaryMapper boundary_mapper(reference_line_info, frame);

  if (!boundary_mapper.MapObstaclesToSTBoundaries(
      &boundaries, &obstacles_id_set)) {
    return false;
  } 

  double min_s_on_st_graph = GetMinSonSTGraph(boundaries);
  

  // 2. Create speed limit along path
  SpeedLimitDecider speed_limit_decider(reference_line_info, frame);
  SpeedLimit speed_limit;
  if(!speed_limit_decider.GetSpeedLimit(&speed_limit)) {
    AERROR << "Failed to get speed limit";
    return false;
  }

  // Load generated st graph data back to frame
 
  double cruise_speed = reference_line.max_speed_limit();
  StGraphData* st_graph_data = reference_line_info_->mutable_st_graph_data();
  st_graph_data->LoadData(boundaries, min_s_on_st_graph, 
    planning_start_point, speed_limit, obstacles_id_set,
    cruise_speed);

  return true;
}

double StGraphDecider::GetMinSonSTGraph(
    const std::vector<const STBoundary*>& st_boundaries) {
  static constexpr double kDoubleEpsilon = 1e-6;
  double min_s_on_graph = std::numeric_limits<double>::max();
  for (const auto& ptr_boundary : st_boundaries) {
    const double left_bottom_point_s = ptr_boundary->bottom_left_point().s();
    const double right_bottom_point_s = ptr_boundary->bottom_right_point().s();
    const double lowest_s = std::min(left_bottom_point_s, 
                                     right_bottom_point_s);

    if (min_s_on_graph > lowest_s) {
        min_s_on_graph = lowest_s;
    }
  }
  return min_s_on_graph < kDoubleEpsilon ? 0.0 : min_s_on_graph;
  
}





} // namespace planning
} // namespace deepway
