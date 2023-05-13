/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/frame/frame.h"

#include <cmath>
#include <limits>

#include "common/logger/logger.h"
#include "common/util/util.h"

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
  Reset();
  if (!InitFrameData()) {
    return false;
  }
  if (!BuildReferenceLineInfo(reference_lines)) {
    return false;
  }
  return true;
}

bool Frame::InitFrameData() {
  if (pnc::IsTruckStateValid(truck_state_)) {
    AERROR << "truck state is not valided.";
    return false;
  }
  AlignPredictionTime();
  for (auto& ptr : Obstacle::CreateObstacles(*local_view_.prediction_obstacles)) {
    AddObstacle(*ptr);
  }
  return true;
}

void Frame::AlignPredictionTime() {
  auto prediction_obstacles = local_view_.prediction_obstacles;
  if (!prediction_obstacles || !prediction_obstacles->has_header() ||
      !prediction_obstacles->header().has_timestamp_sec()) {
    return;
  }

  double prediction_header_time =
      prediction_obstacles->header().timestamp_sec();
  for (auto &obstacle : *prediction_obstacles->mutable_prediction_obstacle()) {
    for (auto &prediction_trajectory : *obstacle.mutable_prediction_trajectory()) {
      auto& trajectory = *prediction_trajectory.mutable_trajectory();
      for (auto &point : *trajectory.mutable_trajectory_point()) {
        point.set_relative_time(prediction_header_time + point.relative_time() -
                                planning_start_time_);
      }
      if (!trajectory.trajectory_point().empty() &&
          trajectory.trajectory_point().begin()->relative_time() < 0) {
        auto it = trajectory.trajectory_point().begin();
        while (it != trajectory.trajectory_point().end() &&
               it->relative_time() < 0) {
          ++it;
        }
        trajectory.mutable_trajectory_point()->erase(
            trajectory.trajectory_point().begin(), it);
      }
    }
  }
}

bool Frame::BuildReferenceLineInfo(
    const std::list<ReferenceLine>& reference_lines) {
  reference_line_infos_.clear();
  double min_dis = std::numeric_limits<double>::infinity();
  
  pnc::Vec2d truck_xy(truck_state_.tractor_state().x(), truck_state_.tractor_state().y());
  pnc::SLPoint truck_sl;

  for (const ReferenceLine& reference_line : reference_lines) {
    ReferenceLineInfo reference_line_info(truck_state_, planning_start_point_, reference_line);
    
    if (reference_line.is_recommended_lane()) {
      recommended_lane_id_ = reference_line.id();
    }

    if (!reference_line.XYToSL(truck_xy, &truck_sl)) {
      continue;
    }
    
    if (std::fabs(truck_sl.l()) < min_dis) {
      min_dis = std::fabs(truck_sl.l());
      ego_lane_id_ = reference_line.id();
    }

    if (reference_line_info.Init(obstacles())) {
      reference_line_infos_.push_back(reference_line_info);
    }
  }

  return !ego_lane_id_.empty();
}

const ReferenceLineInfo* Frame::FindDriveReferenceLineInfo() {
  double min_cost = std::numeric_limits<double>::infinity();
  const ReferenceLineInfo* drive_reference_line_info = nullptr;
  for (const auto &reference_line_info : reference_line_infos_) {
    if (reference_line_info.drivable() && reference_line_info.cost() < min_cost) {
      drive_reference_line_info = &reference_line_info;
      min_cost = reference_line_info.cost();
    }
  }
  return drive_reference_line_info;
}

void Frame::AddObstacle(const Obstacle& obstacle) {
  obstacles_.Add(obstacle.id(), obstacle);
}

const std::vector<const Obstacle*> Frame::obstacles() const {
  return obstacles_.Items();
}

const double Frame::planning_start_time() const {
  return planning_start_time_;
}

const std::string& Frame::ego_lane_id() const {
  return ego_lane_id_;
}

const std::string& Frame::recommended_lane_id() const {
  return recommended_lane_id_;
}

const pnc::TruckState& Frame::truck_state() const {
  return truck_state_;
}

const pnc::TrajectoryPoint& Frame::planning_start_point() const {
  return planning_start_point_;
}

void Frame::Reset() {
  ego_lane_id_.clear();
  recommended_lane_id_.clear();
}

} // namespace planning
} // namespace deepway