/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/ramp/ramp_stage.h"

#include "common/planning_gflags/planning_gflags.h"
#include "common/util/util.h"
#include "common/time/time.h"
#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {

RampStage::RampStage(
    const pnc::StageConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {
  if (config.has_lane_decider_config()) {
    lane_decider_ptr_.reset(new LaneDecider(config_.lane_decider_config(), internal_));
  } else {
    lane_decider_ptr_.reset(new LaneDecider(internal_));
  }
}

Stage::Status RampStage::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  internal_->mutable_planning_status()->clear_path_point_to_pass_through();
  auto lane_ids = frame->LanesToChangePoint();
  auto change_point_dist = frame->DistToChangePoint();
  auto target_lane_id = frame->ego_lane_id();
  auto lanes_to_target = 0;
  auto near = false;
  if (lane_ids.empty() || frame->ego_lane_id() == lane_ids.back()) {
    ADEBUG << "Ramp : empty or back, clear lane_ids";
    frame->ClearLanesToChangePoint();
  } else {
    auto ego_iter =
        std::find(lane_ids.begin(), lane_ids.end(), frame->ego_lane_id());
    if (ego_iter != lane_ids.end()) {
      target_lane_id = *std::next(ego_iter);
    } else {
      ADEBUG << "Ramp : end, clear lane_ids";
      frame->ClearLanesToChangePoint();
    }
    lanes_to_target = static_cast<int>(std::distance(ego_iter, lane_ids.end() - 1));
    near = lanes_to_target > 0 &&
           change_point_dist <=
               FLAGS_ramp_near_distance_threshold * lanes_to_target;
    ADEBUG << "lanes_to_target = " << lanes_to_target << " near = " << near;
  }
  // check direction (due to emlane id jump)
  if (target_lane_id != frame->ego_lane_id()) {
    bool lane_id_jump = false;
    switch (frame->DirectionToChangePoint()) {
      case pnc::Routing::LEFT:
        if (!frame->GetLeftReferenceLineInfo() ||
            frame->GetLeftReferenceLineInfo()->reference_line().id() !=
                target_lane_id) {
          lane_id_jump = true;
        }
        break;
      case pnc::Routing::RIGHT:
        if (!frame->GetRightReferenceLineInfo() ||
            frame->GetRightReferenceLineInfo()->reference_line().id() !=
                target_lane_id) {
          lane_id_jump = true;
        }
        break;
      default:
        break;
    }
    if (lane_id_jump) {
      frame->ClearLanesToChangePoint();
      target_lane_id = frame->ego_lane_id();
      AERROR << "Ramp : target lane mismatch environment, clear lane_ids";
    }
  }

  if (!lane_decider_ptr_->Process(target_lane_id, frame, &near)) {
    return Stage::Status::ERROR;
  }
  auto turn_signal =
      internal_->planning_status().lane_change_status().turn_signal();
  // Turn on the light according to the routing direction 
  LaneChangeStatus* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();
  if (lane_change_status->status() == LaneChangeStatus::LANE_FOLLOW 
    && change_point_dist > 0 && change_point_dist < 200) {
    switch (frame->DirectionToChangePoint()) {
      case pnc::Routing::LEFT:
        turn_signal = pnc::TurnSignal::TURN_LEFT;
        break;
      case pnc::Routing::RIGHT:
        turn_signal = pnc::TurnSignal::TURN_RIGHT;
        break;
      default:
        turn_signal = pnc::TurnSignal::TURN_NONE;
      break;
    }
  }

  lane_change_status->set_turn_signal(turn_signal);
  ADEBUG << "routing direction = " << frame->DirectionToChangePoint()
        << "; turn signal = " << lane_change_status->turn_signal();

  auto reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  if (near) {
    double current_lane_remain =
        change_point_dist -
        FLAGS_ramp_near_distance_threshold * (lanes_to_target - 1);
    if (current_lane_remain < 0) {
      AERROR << "Ramp: missing: lanes_to_target: " << lanes_to_target
             << " current_lane_remain: " << current_lane_remain;
      // TODO(tony): what action should we do here?
    }
    auto self_ref_line_info = reference_line_infos.back();

    pnc::Vec2d truck_xy(frame->truck_state().tractor_state().x(),
                        frame->truck_state().tractor_state().y());
    pnc::SLPoint truck_sl;
    const double truck_s =
        self_ref_line_info->reference_line().XYToSL(truck_xy, &truck_sl)
            ? truck_sl.s() : 25;

    const double stop_margin = 20.0;
    const std::string stop_id =
        "830000" + self_ref_line_info->reference_line().id();
    double through_s = truck_s + current_lane_remain;
    double stop_s = std::max(0.0, through_s - stop_margin);
    // TODO(tony): stop_s = 0 trajectory fallback will not stop
    if (-1 == planning::util::BuildStopDecision(stop_id, stop_s, 0.0, frame,
                                                self_ref_line_info)) {
      AERROR << "Ramp : BuildStopDecision error!";
    }

    double speed_from_reference_line = FLAGS_ramp_cruise_speed;
    self_ref_line_info->reference_line().GetSpeedLimitFromS(
        stop_s, &speed_from_reference_line);
    double speed = std::min(
        // FLAGS_ramp_cruise_speed,
        5.55,
        speed_from_reference_line);
    self_ref_line_info->set_cruise_speed(speed);

    if (reference_line_infos.size() > 1 && through_s > 0) {
      auto target_ref_line_info = reference_line_infos.front();
      const auto& through_point =
          target_ref_line_info->reference_line().GetReferencePoint(through_s);
      auto through = internal_->mutable_planning_status()
                         ->mutable_path_point_to_pass_through();
      through->set_x(through_point.x());
      through->set_y(through_point.y());
      through->set_theta(through_point.theta());
      ADEBUG << "Ramp : set through point! " << through->ShortDebugString();

      target_ref_line_info->reference_line().GetSpeedLimitFromS(
          through_s, &speed_from_reference_line);
      speed =
          std::min(FLAGS_ramp_cruise_speed, speed_from_reference_line);
      target_ref_line_info->set_cruise_speed(speed);
    }
  }
  const double now_time = frame->planning_start_time();
  for (auto& reference_line_info : reference_line_infos) {
    bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
    if (internal_->planning_status().lane_change_status().status() ==
            LaneChangeStatus::LANE_CHANGE && !status) {
      ADEBUG << "Ramp : update status lane_change to lane_follow";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time,
                   reference_line_info->path_id());
      continue;
    }
    if (status) {
      if (SelectPlannedTrajectory(frame, adc_trajectory)) {
        return Stage::Status::PROCESSING;
      } else {
        continue;
      }
    } else {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time,
                   reference_line_info->path_id());
      if (near) {
        AINFO << "Ramp : publish stop trajectory";
        auto special_ref = reference_line_infos.front();
        special_ref->set_trajectory(GenerateStopTrajectory(frame));
        special_ref->set_trajectory_type(ADCTrajectory::TRAJECTORY_FALLBACK);
        special_ref->set_drivable(true);
        special_ref->set_cost(0.0);
        if (SelectPlannedTrajectory(frame, adc_trajectory)) {
          return Stage::Status::PROCESSING;
        } else {
          continue;
        }
      }
      return Stage::Status::ERROR;
    }
  }
  return Stage::Status::ERROR;
}

void RampStage::UpdateStatus(
    const LaneChangeStatus::Status status_code,
    const double timestamp,
    const std::string& path_id) {
  LaneChangeStatus* lane_change_status = internal_->mutable_planning_status()
                                             ->mutable_lane_change_status();
  lane_change_status->set_timestamp(timestamp);
  lane_change_status->set_path_id(path_id);
  lane_change_status->set_status(status_code);
}

DiscretizedTrajectory RampStage::GenerateStopTrajectory(
    Frame* frame) const {
  auto* stitching_trajectory = frame->mutable_stitching_trajectory();
  bool empty_stitching_trajectory = stitching_trajectory->empty();
  DiscretizedTrajectory stop_trajectory;

  const double kDenseTimeReso = FLAGS_trajectory_time_min_interval;
  const double kSparseTimeReso = FLAGS_trajectory_time_max_interval;
  const double kDenseTimeSec = FLAGS_trajectory_time_high_density_period;
  const double kTotalTimeSec = FLAGS_trajectory_time_length;
  const double kAcc = pnc::TruckStateProvider::GetMaxDeceleration();
  if (kAcc > 0.0) {
    AERROR << "Ramp : kAcc error: " << kAcc;
  }

  pnc::TrajectoryPoint start_point;
  if (!empty_stitching_trajectory) {
    start_point = stitching_trajectory->back();
    start_point.set_a(kAcc);
    stitching_trajectory->clear();
    stitching_trajectory->emplace_back(start_point);
  } else {
    AINFO << "empty_stitching_trajectory, use zero point";
    pnc::PathPoint path_point;
    path_point.set_x(0.0);
    path_point.set_y(0.0);
    path_point.set_theta(0.0);
    if (FLAGS_use_utm_coordinate) {
      path_point.set_x(pnc::TruckStateProvider::tractor_x());
      path_point.set_y(pnc::TruckStateProvider::tractor_y());
      path_point.set_theta(pnc::TruckStateProvider::tractor_heading());
    }
    path_point.set_kappa(0.0);
    path_point.set_dkappa(0.0);
    path_point.set_ddkappa(0.0);
    path_point.set_s(0.0);
    path_point.set_theta_sub(0.0);
    start_point.mutable_path_point()->CopyFrom(path_point);
    start_point.set_v(0.0);
    start_point.set_a(0.0);
    start_point.set_relative_time(0.0);
  }
  
  auto traj_point = start_point;
  double cos_theta = std::cos(start_point.path_point().theta());
  double sin_theta = std::sin(start_point.path_point().theta());
  for (double cur_rel_time = kDenseTimeReso; cur_rel_time < kTotalTimeSec;) {
    double diff_time =
        cur_rel_time < kDenseTimeSec ? kDenseTimeReso : kSparseTimeReso;
    if (traj_point.v() > 0.0) {
      double target_v = std::max(0.0, traj_point.v() + kAcc * diff_time);
      double delta_s = 0.5 * (traj_point.v() + target_v) * diff_time;
      traj_point.set_a((target_v - traj_point.v()) / diff_time);
      traj_point.set_v(target_v);
      auto* pt = traj_point.mutable_path_point();
      pt->set_s(pt->s() + delta_s);
      pt->set_x(pt->x() + delta_s * cos_theta);
      pt->set_y(pt->y() + delta_s * sin_theta);
    } else {
      traj_point.set_v(0.0);
      traj_point.set_a(0.0);
    }
    traj_point.set_relative_time(start_point.relative_time() + cur_rel_time);
    stop_trajectory.AppendTrajectoryPoint(traj_point);
    cur_rel_time += diff_time;
  }

  return stop_trajectory;
}

} // namespace planning
} // namespace deepway