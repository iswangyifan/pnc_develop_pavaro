/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/frame/frame.h"

#include <cmath>

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

namespace {
  using ReferenceLine = pnc_map::ReferenceLine;
} // namespace

bool Frame::Init(const double current_timestamp,
                 const pnc::TrajectoryPoint& planning_start_point,
                 const pnc::TruckState& truck_state,
                 const std::list<ReferenceLine>& reference_lines,
                 const LocalView& local_view) {
  planning_start_time_ = current_timestamp;
  planning_start_point_ = planning_start_point;
  truck_state_ = truck_state;
  local_view_ = local_view;
  BuilObstacleMap();
  BuildReferenceLineInfo(reference_lines);

  // debug
  ReferenceLineInfo ref_info;
  reference_line_infos_.push_back(ref_info);
  prioritized_reference_line_info_ptrs_.push_back(&reference_line_infos_.front());
  // debug
}

void Frame::BuilObstacleMap() {
  for (auto& ptr : Obstacle::CreateObstacles(*local_view_.prediction_obstacles)) {
    AddObstacle(*ptr);
  }
}

bool Frame::BuildReferenceLineInfo(
    const std::list<ReferenceLine>& reference_lines) {
  reference_line_infos_.clear();
  double min_dis = std::numeric_limits<double>::max();

  for (const ReferenceLine& reference_line : reference_lines) {
    ReferenceLineInfo reference_line_info(truck_state_, planning_start_point_, reference_line);
    
    if (reference_line.is_recommended_lane()) {
      recommended_lane_id_ = reference_line.id();
    }

    pnc::SLPoint truck_sl = reference_line_info.TruckDistance();
    if (std::fabs(truck_sl.l()) < min_dis) {
      min_dis = std::fabs(truck_sl.l());
      ego_lane_id_ = reference_line.id();
    }

    if (std::fabs(truck_sl.l()) < 10) {
      reference_line_info.Init(obstacles_);
      reference_line_infos_.push_back(reference_line_info);
    } else {
      continue;
    }
  }
}

void Frame::AddObstacle(const Obstacle& obstacle) {

}

} // namespace planning
} // namespace deepway