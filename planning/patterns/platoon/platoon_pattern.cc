/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "patterns/platoon/platoon_pattern.h"

#include "scenarios/lane_follow/lane_follow_scenario.h"
#include "scenarios/ramp/ramp_scenario.h"
#include "scenarios/emergency_stop/emergency_stop_scenario.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "scenarios/platoon/platoon_scenario.h"
#include "common/planning_gflags/planning_gflags.h"
#include "planning_scenario_config.pb.h"
#include "sl_boundary.pb.h"
#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "scenarios/scenario_factory.h"
#include "platoon/platoon_fsm.h"
#include "common/frame/frame.h"
#include "platoon/lead_vehicle.h"
#include "common/math/math_utils.h"
#include "common/util/truck_helper.h"

namespace deepway {
namespace planning {

PlatoonPattern::PlatoonPattern(
    const PatternConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Pattern(config, internal) {
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
}

bool PlatoonPattern::Init(
    std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  Pattern::Init(internal);
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
  return true;
}

Pattern::Status PlatoonPattern::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  internal_->mutable_planning_status()->mutable_platooning_status()
                                     ->set_pattern_type(config_.pattern_type());
  internal_->mutable_planning_status()->mutable_platooning_status()
           ->set_platoon_mode(PatternFsm::Instance()->platoon_mode());

  pnc::ScenarioType scenario_type = current_scenario_->scenario_type();

  // pnc::ScenarioType scenario_type = pnc::ScenarioType::INTERACTIVE;

  // calculate join platoon status
  if (!CalculatePlatoonStates(frame)) {
    AERROR << "calculate platoon states error";
  }


  if (current_scenario_->scenario_type() != pnc::ScenarioType::PLATOON) {
    if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
      scenario_type = pnc::ScenarioType::PLATOON;
    }
  }
  if (current_scenario_->scenario_type() == pnc::ScenarioType::PLATOON) {
    if (PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
      scenario_type = pnc::ScenarioType::LANE_FOLLOW;
    }
  }

  if (current_scenario_->scenario_type() != scenario_type) {
    current_scenario_ =
        ScenarioFactory::CreateScenario(scenario_type, internal_);
  }

  Scenario::Status status = current_scenario_->Process(frame, adc_trajectory);
  return StatusTrans(status);
}

bool PlatoonPattern::CalculatePlatoonStates(Frame* frame) {
  std::shared_ptr<ReferenceLineInfo> reference_line_info = nullptr;

  const auto& cur_refrence_line_info = frame->GetCurrentReferenceLineInfo();
  const auto& leader_refence_line_info = frame->GetPlatoonLeaderReferenceLineInfo();

  if (leader_refence_line_info) {
    reference_line_info = leader_refence_line_info;
  } else if (cur_refrence_line_info) {
    reference_line_info = cur_refrence_line_info;
  } else {
    ADEBUG << "leader_refence_line_info and cur_refrence_line_info are empty";
    return false;
  }
  if (!LeadVehicle::Instance()->is_valided()) {
    return false;
  }
  pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  double ego_heading = truck_state.tractor_state().heading();
  pnc::Vec2d ego_xy{truck_state.tractor_state().x(), truck_state.tractor_state().y()};
  pnc::SLPoint ego_sl;
  reference_line_info->reference_line().XYToSL(ego_xy, &ego_sl);

  double ego_left_lane_width = 3.75 / 2.0;
  double ego_right_lane_width = 3.75 / 2.0;
  reference_line_info->reference_line().GetLaneWidth(
      ego_sl.s(), &ego_left_lane_width, &ego_right_lane_width);

  std::string leader_lane_id = LeadVehicle::Instance()->lane_id();
  pnc::Vec2d leader_xy{LeadVehicle::Instance()->current_path_point().x(),
                       LeadVehicle::Instance()->current_path_point().y()};
  double leader_heading = LeadVehicle::Instance()->current_path_point().theta();
  pnc::SLPoint leader_sl;
  reference_line_info->reference_line().XYToSL(leader_xy, &leader_sl);

  bool is_in_same_lane = false;
  if (cur_refrence_line_info) {
    if (leader_lane_id == cur_refrence_line_info->reference_line().id()) {
      ADEBUG << "leader and ego in same lane, and have the same lane id";
      is_in_same_lane = true;
    } else {
      if (RoadTopologyHelper::Instance()->IsOverlap(
              leader_lane_id, cur_refrence_line_info->reference_line().id())) {
        ADEBUG << "leader and ego in same lane, lane id overlapped";
        is_in_same_lane = true;
      }
    }
  } else {
    if (ego_sl.l() > -ego_right_lane_width &&
        ego_sl.l() < ego_left_lane_width) {
      ADEBUG << "leader and ego in same lane, checked by sl";
      is_in_same_lane = true;
    } else {
      ADEBUG << "leader and ego not in same lane";
    }
  }

  SLBoundary leader_sl_boundary;
  double leader_start_s, leader_end_s;
  if (reference_line_info->reference_line().GetSLBoundary(
          LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
          &leader_sl_boundary)) {
    leader_start_s = leader_sl_boundary.start_s();
    leader_end_s = leader_sl_boundary.end_s();
  } else {
    leader_start_s = leader_sl.s() + LeadVehicle::Instance()->length() / 2;
    leader_end_s = leader_sl.s() - LeadVehicle::Instance()->length() / 2;
  }
  ADEBUG << "leader_start_s: " << leader_start_s
         << ", leader_end_s: " << leader_end_s;

  pnc::PathPoint ego_pos;
  ego_pos.set_x(ego_xy.x());
  ego_pos.set_y(ego_xy.y());
  ego_pos.set_theta(ego_heading);
  pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
  SLBoundary ego_tractor_sl_boundary;
  double ego_end_s = reference_line_info->tractor_sl_boundary().end_s();
  if (reference_line_info->reference_line().GetSLBoundary(
          ego_tractor_box, &ego_tractor_sl_boundary)) {
    ego_end_s = ego_tractor_sl_boundary.end_s();
  }
  ADEBUG << "ego_end_s: " << ego_end_s;

  double heading_difference =
      pnc::NormalizeAngle(ego_heading - leader_heading) * 180 / M_PI;
  double ego_speed = truck_state.tractor_state().linear_velocity();
  double leader_speed = LeadVehicle::Instance()->speed();
  double speed_difference = (leader_speed - ego_speed) * 3.6;
  double front_bumper_distance = leader_end_s - ego_end_s;
  double inter_distance = leader_start_s - ego_end_s;

  double time_headway = 0.0;
  if (ego_speed >= pnc::TruckConfigProvider::GetConfig()
                       .tractor_config()
                       .max_abs_speed_when_stopped()) {
    time_headway =
        (leader_start_s - ego_end_s - FLAGS_default_following_safe_distance) /
        ego_speed;
  }
  time_headway = std::max(0.0, time_headway);

  // ADEBUG << "ego_end_s: " << ego_end_s << ", leader_start_s: " << leader_start_s
  //        << ", leader_end_s: " << leader_end_s
  //        << ", leader_s: " << leader_sl.s();

  bool has_blocking_obstacles = false;
  if (is_in_same_lane) {
    for (const auto* iter : frame->obstacles()) {
      SLBoundary obstacle_sl_boundary_cur;
      Obstacle* obstacle_in_cur_ref =
          reference_line_info->path_decision()->Find(iter->id());
      if (obstacle_in_cur_ref) {
        obstacle_sl_boundary_cur = obstacle_in_cur_ref->sl_boundary();
        if (reference_line_info->reference_line().IsOnLane(
                obstacle_sl_boundary_cur)) {
          double obst_start_s = obstacle_sl_boundary_cur.start_s();
          double obst_end_s = obstacle_sl_boundary_cur.end_s();
          if ((obst_start_s > ego_end_s && obst_start_s < leader_start_s) ||
              (obst_end_s > ego_end_s && obst_end_s < leader_start_s)) {
            has_blocking_obstacles = true;
            // ADEBUG << "obst_start_s: " << obst_start_s
            //        << ", obst_end_s: " << obst_end_s;
            // ADEBUG << "obst, x: " << iter->perception_obstacle().position().x()
            //        << ", y: " << iter->perception_obstacle().position().y();
            break;
          }
        }
      }
    }
  }
  ADEBUG << "time_headway: " << time_headway
         << ", speed_difference: " << speed_difference
         << ", heading_difference: " << heading_difference
         << ", front_bumper_distance: " << front_bumper_distance
         << ", inter_distance: " << inter_distance
         << ", is_in_same_lane: " << is_in_same_lane
         << ", has_blocking_obstacles: " << has_blocking_obstacles;

  auto* join_platoon_status = internal_->mutable_planning_status()
                                  ->mutable_platooning_status()
                                  ->mutable_join_platoon_status();
  join_platoon_status->set_time_headway(time_headway);
  join_platoon_status->set_speed_difference(speed_difference);
  join_platoon_status->set_heading_difference(heading_difference);
  join_platoon_status->set_front_bumper_distance(inter_distance);
  join_platoon_status->set_is_in_same_lane(is_in_same_lane);
  join_platoon_status->set_has_blocking_obstacles(has_blocking_obstacles);

  return true;
}

} // namespace planning
} // namespace deepway