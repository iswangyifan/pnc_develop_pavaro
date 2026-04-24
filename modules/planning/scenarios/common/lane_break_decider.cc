/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/common/lane_break_decider.h"

#include "common/truck_state/truck_state_provider.h"
#include "patterns/pattern_fsm.h"
#include "common/util/truck_helper.h"
#include <limits>

namespace deepway {
namespace planning {

LaneBreakDecider::LaneBreakDecider(std::shared_ptr<PlanningInternal>& internal)
    : internal_(internal) {
  truck_config_ = deepway::pnc::TruckConfigProvider::GetConfig();
}

bool LaneBreakDecider::Process(Frame* const frame) {
  if (frame == nullptr) {
    AERROR<< "[LaneBreakDecider] frame is nullptr...";
    return false;
  }
  if (is_first_run_) {
    auto* status =
        internal_->mutable_planning_status()
            ->mutable_lane_break_decider_status();
    if (!status->has_status()) {
      ADEBUG << "[LaneBreakDecider] has no status.";
      UpdateStatus(LaneBreakDeciderStatus::FOLLOW);
      is_first_run_ = false;
    }
  }
  // Traverse obstacles and update lane break status
  if (UpdateLaneBreakStatus(frame)) {
    // update trajectory speed data
    return UpdateDriveReferenceLineInfoSpeedData(frame);
  } 
  return false;
}

void LaneBreakDecider::UpdateStatus(
    const LaneBreakDeciderStatus::Status& status_code) {
  auto* status =
      internal_->mutable_planning_status()->mutable_lane_break_decider_status();
  status->set_status(status_code);
}

bool LaneBreakDecider::UpdateLaneBreakStatus(Frame* const frame) {
  best_reference_line_info_ = frame->FindDriveReferenceLineInfo();
  if (best_reference_line_info_ == nullptr) {
    AERROR << "[LaneBreakDecider] Do not find best reference line info!";
    return false;
  }
  // 1. ego car stop flag
  constexpr double ego_stop_speed_thres = 0.5;
  bool ego_is_stop = pnc::TruckStateProvider::speed() < ego_stop_speed_thres;
  // get obstacle vector
  auto obstacles = 
      best_reference_line_info_->path_decision()->obstacles().Items();
  // get ego vehicle position
  pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  pnc::PathPoint ego_pos;
  ego_pos.set_x(truck_state.tractor_state().x());
  ego_pos.set_y(truck_state.tractor_state().y());
  ego_pos.set_theta(truck_state.tractor_state().heading());
  pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
  SLBoundary ego_tractor_sl_boundary;
  double ego_end_s = best_reference_line_info_->tractor_sl_boundary().end_s();
  if (best_reference_line_info_->reference_line().GetSLBoundary(
          ego_tractor_box, &ego_tractor_sl_boundary)) {
    ego_end_s = ego_tractor_sl_boundary.end_s();
  }
  ADEBUG << "ego_end_s: " << ego_end_s;

  // 2. stop obs flag
  bool has_stop_obs = false;
  bool has_final_stop_point = false;
  double lon_dis_buffer = 0.0;
  double min_obs_delta_s = 300;
  for (auto obstacle_ptr : obstacles) {
    if (obstacle_ptr->st_boundary().IsEmpty()) {
      continue;
    }
    // get obstacle position
    SLBoundary obstacle_sl_boundary;
    double obs_start_s = 300.0;
    if (best_reference_line_info_->reference_line().GetSLBoundary(
            obstacle_ptr->bounding_box(),
            &obstacle_sl_boundary)) {
      obs_start_s = obstacle_sl_boundary.start_s();
    }
    double delta_s = obs_start_s - ego_end_s;
    if (delta_s < 0) {
      continue;
    }
    min_obs_delta_s = std::min(min_obs_delta_s, delta_s);
    ADEBUG << "[LaneBreakDecider]" << obstacle_ptr->id()
           << ", delta_s is :" << delta_s << ","
           << "longitudinal_distance_buffer is : "
           << obstacle_ptr->st_boundary().longitudinal_distance_buffer();
    // const double debounce_buffer =
    //     internal_->mutable_planning_status()
    //                 ->mutable_lane_break_decider_status()
    //                 ->status() == LaneBreakDeciderStatus::FOLLOW ? 5.0 : 10.0;
    lon_dis_buffer = obstacle_ptr->st_boundary().longitudinal_distance_buffer();
    if (obstacle_ptr->longitudinal_decision().has_stop() &&
      delta_s <= lon_dis_buffer) {
      if (obstacle_ptr->st_boundary().is_accurate_stop()) {
        has_final_stop_point = true;
      } else {
        has_stop_obs = true;
      }
    }
  }

  if (LeadVehicle::Instance()->is_valided() &&
      !LeadVehicle::Instance()->obstacle_ptr()->st_boundary().IsEmpty()) {

    // get lead vehicle position
    SLBoundary platoon_leader_sl_boundary;
    double platoon_obs_start_s = 300.0;
    if (best_reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &platoon_leader_sl_boundary)) {
      platoon_obs_start_s = platoon_leader_sl_boundary.start_s();
    }

    // delta s
    double delta_s = platoon_obs_start_s - ego_end_s;
    ADEBUG << "[LaneBreakDecider] lead vehicle: delta_s is :" << delta_s << ","
           << "longitudinal_distance_buffer is : "
           << LeadVehicle::Instance()->obstacle_ptr()->st_boundary()
                  .longitudinal_distance_buffer();
    // const double debounce_buffer =
    //     internal_->mutable_planning_status()
    //                 ->mutable_lane_break_decider_status()
    //                 ->status() == LaneBreakDeciderStatus::FOLLOW ? 2.0 : 10.0;
    lon_dis_buffer = LeadVehicle::Instance()
                         ->obstacle_ptr()
                         ->st_boundary()
                         .longitudinal_distance_buffer();
    ADEBUG << "has_stop: " << LeadVehicle::Instance()->obstacle_ptr()->longitudinal_decision().has_stop();
    if (LeadVehicle::Instance()->obstacle_ptr()->longitudinal_decision().has_stop() 
         && delta_s <= lon_dis_buffer && delta_s < min_obs_delta_s) {
      ADEBUG << "LeadVehicle epb_status: "
             << LeadVehicle::Instance()->brake_info().epb_status();
      if (LeadVehicle::Instance()->brake_info().epb_status() ==
              pnc::BrakeInfo::APPLIED ||
          PatternFsm::Instance()->platoon_mode() ==
              PlatoonMode::TAIL_DEPARTURE ||
          PatternFsm::Instance()->platoon_mode() == PlatoonMode::TAIL_JOINING) {
        has_final_stop_point = true;
      } else {
        has_stop_obs = true;
      }
    }

  } else if (LeadVehicle::Instance()->is_valided() &&
             LeadVehicle::Instance()->obstacle_ptr()->st_boundary().IsEmpty() &&
             has_stop_obs) {
        if (LeadVehicle::Instance()->brake_info().epb_status() ==
            pnc::BrakeInfo::APPLIED ||
        PatternFsm::Instance()->platoon_mode() == PlatoonMode::TAIL_DEPARTURE ||
        PatternFsm::Instance()->platoon_mode() == PlatoonMode::TAIL_JOINING) {
      ADEBUG << "Lead vehicle is stopped, and has a stopped obstacle";
      has_final_stop_point = true;
    }
  }

  // time counting
  if (has_final_stop_point && ego_is_stop) {
    ego_start_counter_ = 0;
    ego_stop_counter_ = 0;
    ego_final_point_stop_counter_++;
  } else if (has_stop_obs && ego_is_stop) {
    ego_start_counter_ = 0;
    ego_stop_counter_++;
    ego_final_point_stop_counter_ = 0;
  } else {
    ego_start_counter_++;
    ego_stop_counter_ = 0;
    ego_final_point_stop_counter_ = 0;
  }
  ego_start_counter_ = pnc::Clamp(ego_start_counter_, 0, 10);
  ego_stop_counter_ = pnc::Clamp(ego_stop_counter_, 0, 10);
  ego_final_point_stop_counter_ = 
      pnc::Clamp(ego_final_point_stop_counter_, 0, 10);
  // update lane break decider status
  auto* status =
      internal_->mutable_planning_status()->mutable_lane_break_decider_status();
  if (status->status() == LaneBreakDeciderStatus::FOLLOW) {
    if (ego_stop_counter_ >= 5) {
      UpdateStatus(LaneBreakDeciderStatus::BREAK);
    }
    if (ego_final_point_stop_counter_ >= 5) {
      UpdateStatus(LaneBreakDeciderStatus::FINALPOINTBREAK);
    }
  } else if (status->status() == LaneBreakDeciderStatus::BREAK) {
    if (ego_final_point_stop_counter_ >= 5) {
      UpdateStatus(LaneBreakDeciderStatus::FINALPOINTBREAK);
    }
    if (ego_start_counter_ >= 3) {
      UpdateStatus(LaneBreakDeciderStatus::FOLLOW);
    }
  } else {
    if (ego_start_counter_ >= 3) {
      UpdateStatus(LaneBreakDeciderStatus::FOLLOW);
    }
  }
  ADEBUG << "[LaneBreakDecider] status is :" 
         << status->status() << ", "
         << "truck speed is : " << pnc::TruckStateProvider::speed() << ", "
         << "ego_is_stop : " << ego_is_stop << ", "
         << "has_stop_obs : " << has_stop_obs << ", "
         << "has_final_stop_point : " << has_final_stop_point << ", "
         << "ego_start_counter_ " << ego_start_counter_ << ", "
         << "ego_stop_counter_ " << ego_stop_counter_<< ", "
         << "ego_final_point_stop_counter_ " << ego_final_point_stop_counter_;
  return true;
}

bool LaneBreakDecider::UpdateDriveReferenceLineInfoSpeedData(
    Frame* const frame) {
  DiscretizedTrajectory* planning_trajectory = 
      best_reference_line_info_->mutable_trajectory();
  std::vector<pnc::TrajectoryPoint>* const stitching_trajectory =
      frame->mutable_stitching_trajectory();
  if (stitching_trajectory->empty()) {
    return false;
  }

  auto* status =
      internal_->mutable_planning_status()->mutable_lane_break_decider_status();
  if (status->status() == LaneBreakDeciderStatus::BREAK || 
      status->status() == LaneBreakDeciderStatus::FINALPOINTBREAK) {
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
    pnc::TrajectoryPoint reserve_point = stitching_trajectory->back();
    reserve_point.mutable_path_point()->set_x(0.0);
    reserve_point.mutable_path_point()->set_y(0.0);
    reserve_point.mutable_path_point()->set_theta(0.0);
    if (FLAGS_use_utm_coordinate) {
      reserve_point.mutable_path_point()->set_x(pnc::TruckStateProvider::tractor_x());
      reserve_point.mutable_path_point()->set_y(pnc::TruckStateProvider::tractor_y());
      reserve_point.mutable_path_point()->set_theta(pnc::TruckStateProvider::tractor_heading());
    }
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