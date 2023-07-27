/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/st_graph_decider/st_graph_decider.h"

#include <limits>
#include <string>
#include <vector>

#include "common/math/box2d.h"
#include "common/math/cartesian_frenet_conversion.h"
#include "common/time/time.h"
#include "planning/common/obstacle/obstacle.h"
#include "planning/common/speed/st_boundary.h"
#include "planning/common/speed/st_graph_data.h"
#include "planning/common/speed/st_point.h"
#include "planning/common/reference_line_info/reference_line_info.h"
#include "planning/tasks/deciders/st_graph_decider/speed_limit_decider.h"
#include "planning/tasks/deciders/st_graph_decider/st_boundary_mapper.h"

namespace deepway {
namespace planning {

StGraphDecider::StGraphDecider(
    const pnc::TaskConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  CHECK(config.has_st_graph_decider_config());
  st_graph_decider_config_ = config.st_graph_decider_config();
}

void StGraphDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void StGraphDecider::Reset() {
  reference_line_info_ = nullptr;
  frame_ = nullptr;
  path_data_ = nullptr;
}

bool StGraphDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  if (reference_line_info == nullptr || frame == nullptr) {
    AERROR << "ptr reference line info is nullptr";
    return false;
  }
  Task::Process(reference_line_info, frame);
  const auto& reference_line = reference_line_info_->reference_line();
  const auto& planning_start_point =
      reference_line_info_->planning_start_point();
  // 1. Map obstacles into st graph
  const double time_1 =  pnc::Time::NowInSeconds();
  std::vector<const STBoundary*> boundaries;
  std::vector<std::string> obstacles_id_set;

  StBoundaryMapper boundary_mapper(
      st_graph_decider_config_, reference_line_info, frame);
  if (!boundary_mapper.MapObstaclesToSTBoundaries()) {
    AERROR << "Map obstacles to st boundaries failed";
    return false;
  } 
  const double time_2 =  pnc::Time::NowInSeconds();
  ADEBUG << "The cost time for st_boundayies mapping = " 
         << (time_2 - time_1) * 1e3 << " ms";
         
  PathDecision* path_decision = reference_line_info_->path_decision();
  for (const auto* obstacle_ptr : path_decision->obstacles().Items()) {
    const auto& st_boundary = obstacle_ptr->st_boundary();
    if (!st_boundary.IsEmpty()) {
      ADEBUG << st_boundary.DebugString();
      boundaries.push_back(&(obstacle_ptr->st_boundary()));
      obstacles_id_set.push_back(obstacle_ptr->id());
    }
  }
  ADEBUG << "map obstacle to St_Graph size: " << boundaries.size();

  //2. Create speed limit along path
  SpeedLimitDecider speed_limit_decider(
      st_graph_decider_config_, reference_line_info, frame);
  SpeedLimit speed_limit;
  if(!speed_limit_decider.GetSpeedLimit(&speed_limit)) {
    AERROR << "Failed to get speed limit";
    return false;
  }

  // Load generated st graph data 
  double cruising_speed = reference_line_info_->cruise_speed();
  StGraphData* st_graph_data = reference_line_info_->mutable_st_graph_data();
  double path_data_length = reference_line_info_->path_data().TotalLength();
  st_graph_data->LoadData(
    boundaries, planning_start_point, speed_limit, obstacles_id_set,
    cruising_speed, path_data_length);
  return true;
}

// double StGraphDecider::GetMinSonSTGraph(
//     const std::vector<const STBoundary*>& st_boundaries) {
//   static constexpr double kDoubleEpsilon = 1e-6;
//   double min_s_on_graph = std::numeric_limits<double>::max();
//   for (const auto& boundary_ptr : st_boundaries) {
//     const double left_bottom_point_s = boundary_ptr->bottom_left_point().s();
//     const double right_bottom_point_s = boundary_ptr->bottom_right_point().s();
//     const double lowest_s = std::fmin(left_bottom_point_s, 
//                                      right_bottom_point_s);
//     if (min_s_on_graph > lowest_s) {
//         min_s_on_graph = lowest_s;
//     }
//   }
//   return min_s_on_graph < kDoubleEpsilon ? 0.0 : min_s_on_graph;
// }





} // namespace planning
} // namespace deepway
