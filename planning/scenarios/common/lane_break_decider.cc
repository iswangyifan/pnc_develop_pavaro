/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/scenarios/common/lane_break_decider.h"

#include "planning/common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning/common/speed/speed_data.h"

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
  bool is_pause = pnc::TruckStateProvider::speed() < 0.1;
  // get obstacle vector
  auto obstacles = 
    best_reference_line_info_->path_decision()->obstacles().Items();
  // 2. stop obs flag
  bool has_stop_obs = false;
  double param_tbd = 0;
  for (auto obstacle_ptr : obstacles) {
    double obstacle_ptr_start_s = obstacle_ptr->st_boundary().min_s();
    double delta_s = obstacle_ptr_start_s - 
      best_reference_line_info_->planning_start_point().path_point().s()-
      (truck_config_.tractor_config().wheel_base() +
      truck_config_.tractor_config().front_overhang_length() + 1.0);
    param_tbd = 20;
    ADEBUG << "[LaneBreakDecider] delta_s is :" << delta_s << ","
      << "obstacle_ptr_start_s : " << obstacle_ptr_start_s;
    if (obstacle_ptr->longitudinal_decision().has_stop() && 
        delta_s < param_tbd) {
      has_stop_obs = true;
      break;
    }
  }
  // 3. check path total length
  double path_len = best_reference_line_info_->path_data().TotalLength();
  // param tbd
  bool path_len_is_short = path_len < param_tbd;
  // time counting
  if ((has_stop_obs || path_len_is_short) && is_pause) {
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
      status_ == LaneBreakStatus::FOLLOW;
    }
  }
  ADEBUG << "[LaneBreakDecider] status_ is :" 
    << static_cast<int>(status_) << ","
    << "truck speed is : " << pnc::TruckStateProvider::speed() << ","
    << "is pause : " << is_pause << ","
    << "has_stop_obs : " << has_stop_obs << ","
    << "path_len : " << path_len;
  return true;
}

bool LaneBreakDecider::UpdateDriveReferenceLineInfoSpeedData(
  Frame* const frame) {
  SpeedData* speed_data = 
    best_reference_line_info_->mutable_speed_data();
  std::vector<pnc::TrajectoryPoint>* const stitching_trajectory =
    frame->mutable_stitching_trajectory();
  if (status_ == LaneBreakStatus::BREAK) {
    std::for_each(speed_data->begin(), 
      speed_data->end(), [](pnc::SpeedPoint &speed_point){
      speed_point.set_s(0.0);
      speed_point.set_v(0.0);
      speed_point.set_a(0.0);
      speed_point.set_da(0.0);
      });
    std::for_each(stitching_trajectory->begin(), 
      stitching_trajectory->end(), [](pnc::TrajectoryPoint &point){
      point.mutable_path_point()->set_s(0.0);
      point.set_v(0.0);
      point.set_a(0.0);
      point.set_da(0.0);
      });
  }
  // log for test
  // std::for_each(speed_data->begin(), 
  //   speed_data->end(), [](pnc::SpeedPoint &speed_point){
  //   ADEBUG << "[LaneBreakDecider] speed data is : "
  //     << speed_point.s() << ","
  //     << speed_point.v() << ","
  //     << speed_point.a() << ","
  //     << speed_point.da();
  //   });
  return true;
}

} // namespace planning
} // namespace deepway