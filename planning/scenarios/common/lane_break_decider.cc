/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/scenarios/common/lane_break_decider.h"

namespace deepway {
namespace planning {

LaneBreakDecider::LaneBreakDecider(){
  truck_config_ = deepway::pnc::TruckConfigProvider::GetConfig();
}

bool LaneBreakDecider::Process(Frame* const frame) {
  if (frame == nullptr) {
    AERROR<< "[LaneBreakDecider] frame is nullptr...";
    return false;
  }
  // Traverse obstacles and update lane break status
  if (UpdateLaneBreakStatus(frame)) {
    // update trajectory speed data
    return UpdateDriveReferenceLineInfoSpeedData(frame);
  } 
  return false;
}

bool LaneBreakDecider::UpdateLaneBreakStatus(Frame* const frame) {
  best_reference_line_info_ = frame->FindDriveReferenceLineInfo();
  if (best_reference_line_info_ == nullptr) {
    AERROR << "[LaneBreakDecider] Do not find best reference line info!";
    return false;
  }
  // 1. ego car stop flag
  bool ego_is_stop = pnc::TruckStateProvider::speed() < 0.1;
  // get obstacle vector
  auto obstacles = 
      best_reference_line_info_->path_decision()->obstacles().Items();
  // 2. stop obs flag
  bool has_stop_obs = false;
  constexpr double kMinDistance = 10; // kMinDistance is TBD
  for (auto obstacle_ptr : obstacles) {
    double delta_s = obstacle_ptr->st_boundary().min_s();
    ADEBUG << "[LaneBreakDecider] delta_s is :" << delta_s;
    if (obstacle_ptr->longitudinal_decision().has_stop() && 
        delta_s < kMinDistance) {
      has_stop_obs = true;
      break;
    }
  }
  // time counting
  if (has_stop_obs && ego_is_stop) {
    ego_start_counter_ = 0;
    ego_stop_counter_ ++;
  } else {
    ego_start_counter_++;
    ego_stop_counter_ = 0;
  }
  ego_start_counter_ = pnc::Clamp(ego_start_counter_, 0, 10);
  ego_stop_counter_ = pnc::Clamp(ego_stop_counter_, 0, 10);
  // update lane break status
  if (status_ == LaneBreakStatus::FOLLOW) {
    if (ego_stop_counter_ >= 5) {
      status_ = LaneBreakStatus::BREAK;
    }
  } else {
    if (ego_start_counter_ >= 3) {
      status_ = LaneBreakStatus::FOLLOW;
    }
  }
  ADEBUG << "[LaneBreakDecider] status_ is :" 
         << static_cast<int>(status_) << ","
         << "truck speed is : " << pnc::TruckStateProvider::speed() << ","
         << "ego_is_stop : " << ego_is_stop << ","
         << "has_stop_obs : " << has_stop_obs << ","
         << "ego_start_counter_ " << ego_start_counter_ << ","
         << "ego_stop_counter_ " << ego_stop_counter_;
  return true;
}

bool LaneBreakDecider::UpdateDriveReferenceLineInfoSpeedData(
  Frame* const frame) {
  DiscretizedTrajectory* planning_trajectory = 
      best_reference_line_info_->mutable_trajectory();
  std::vector<pnc::TrajectoryPoint>* const stitching_trajectory =
      frame->mutable_stitching_trajectory();
  if (status_ == LaneBreakStatus::BREAK) {
    // reset planning trajectory
    // std::for_each(planning_trajectory->begin(), planning_trajectory->end(), 
    //               [](pnc::TrajectoryPoint &point){
    //   point.mutable_path_point()->set_x(0.0);
    //   point.mutable_path_point()->set_y(0.0);
    //   point.mutable_path_point()->set_theta(0.0);
    //   point.mutable_path_point()->set_s(0.0);
    //   point.set_v(0.0);
    //   point.set_a(0.0);
    //   point.set_da(0.0);
    // });
    planning_trajectory->clear();
    // reset stitching trajectory
    // std::for_each(stitching_trajectory->begin(), stitching_trajectory->end(), 
    //               [](pnc::TrajectoryPoint &point){
    //   point.mutable_path_point()->set_x(0.0);
    //   point.mutable_path_point()->set_y(0.0);
    //   point.mutable_path_point()->set_theta(0.0);
    //   point.mutable_path_point()->set_s(0.0);
    //   point.set_v(0.0);
    //   point.set_a(0.0);
    //   point.set_da(0.0);
    // });
    pnc::TrajectoryPoint &reserve_point = stitching_trajectory->back();
    reserve_point.mutable_path_point()->set_x(0.0);
    reserve_point.mutable_path_point()->set_y(0.0);
    reserve_point.mutable_path_point()->set_theta(0.0);
    reserve_point.mutable_path_point()->set_s(0.0);
    reserve_point.set_v(0.0);
    reserve_point.set_a(0.0);
    reserve_point.set_da(0.0);
    stitching_trajectory->clear();
    stitching_trajectory->emplace_back(reserve_point);
  }
  return true;
}

} // namespace planning
} // namespace deepway