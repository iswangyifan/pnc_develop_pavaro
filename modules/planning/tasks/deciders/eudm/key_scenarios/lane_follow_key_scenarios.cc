/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"

#include <map>

#include "common/logger/logger.h"
#include "common/math/vec2d.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

LaneFollowKeyScenarios::LaneFollowKeyScenarios(
    const KeyScenariosConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : KeyScenarios(config, internal) {}

bool LaneFollowKeyScenarios::Generate(Frame* const frame) {
  key_scenarios_.clear();
  CalculateAreaScope(frame);
  frame->AssignObstaclesToLane();
  FilterObstacles(frame);

  CalculateDesiredSpeed(frame);
  std::tuple<bool, bool, bool, bool> ego_policy;
  if (!PickEgoPolicy(frame, &ego_policy)) {
    return false;
  }
  if (!std::get<0>(ego_policy) && 
      !std::get<1>(ego_policy) && 
      !std::get<2>(ego_policy) &&
      !std::get<3>(ego_policy)) {
    AERROR << "Not get any ego policy.";
    return false;
  }

  // For ego lane change left
  if (std::get<0>(ego_policy)) {
    GetLaneChangeLeftScenarios(frame);
  }

  // For ego lane keep / nudge
  if (std::get<1>(ego_policy)) {
    GetLaneKeepScenarios(frame);
  }

  // For ego lane keep right
  if (std::get<2>(ego_policy)) {
    GetLaneChangeRightScenarios(frame);
  }

  if (std::get<3>(ego_policy)) {
    GetPlatoonFollowScenarios(frame);
  }
  SetEudmKeyScenarios(frame);
  return true;
}

void LaneFollowKeyScenarios::CalculateAreaScope(Frame* const frame) {
  double ego_speed = pnc::TruckStateProvider::speed();
  double a_max = pnc::TruckConfigProvider::GetConfig().
             tractor_config().max_acceleration();
  s_front_ = config_.lon_min() + ego_speed * config_.horizon() 
      + 0.5 * a_max * config_.horizon() * config_.horizon();
  s_back_ = -config_.lon_min() - 0.5 * ego_speed * config_.horizon();

  AINFO << "[EUDM/KeyScenarios] CalculateAreaScope config: lon_min=" << config_.lon_min()
        << " horizon=" << config_.horizon()
        << " ego_speed=" << ego_speed << " a_max=" << a_max
        << " -> s_front=" << s_front_ << " s_back=" << s_back_;
  ego_back_edge_to_center_ = pnc::TruckConfigProvider::GetConfig().
      tractor_config().back_edge_to_center();
  if (pnc::TruckStateProvider::is_trailer_jointed()) {
    ego_back_edge_to_center_ += pnc::TruckConfigProvider::GetConfig().trailer_config().length();
  }

  ego_s_on_lanes_.clear();
  const auto& ref_line_infos = frame->GetReferenceLineInfos();
  for (const auto& reference_line_info : ref_line_infos) {
    const auto& sl_boundary = reference_line_info->tractor_sl_boundary();
    const std::string& id = reference_line_info->reference_line().id();
    double s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
    ego_s_on_lanes_[id] = s;
  }

  filtered_lane_ids_.clear();
  if (!frame->ego_lane_id().empty()) {
    filtered_lane_ids_.insert(frame->ego_lane_id());
    // AINFO << "[EUDM/KeyScenarios]   ego_lane_id: " << frame->ego_lane_id();
  }
  if (frame->GetLeftReferenceLineInfo()) {
    const std::string& id = frame->GetLeftReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   left_lane_id: " << id;
  }
  if (frame->GetRightReferenceLineInfo()) {
    const std::string& id = frame->GetRightReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   right_lane_id: " << id;
  }
  if (frame->GetLeftLeftReferenceLineInfo()) {
    const std::string& id = frame->GetLeftLeftReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   left_left_lane_id: " << id;
  }
  if (frame->GetRightRightReferenceLineInfo()) {
    const std::string& id = frame->GetRightRightReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   right_right_lane_id: " << id;
  }
  if (frame->GetPlatoonLeaderReferenceLineInfo()) {
    const std::string& id = frame->GetPlatoonLeaderReferenceLineInfo()->reference_line().id();
    filtered_lane_ids_.insert(id);
    // AINFO << "[EUDM/KeyScenarios]   platoon_leader_lane_id: " << id;
  }
  // AINFO << "[EUDM/KeyScenarios] filtered_lane_ids count: "
  //       << filtered_lane_ids_.size();
  // for (const auto& id : filtered_lane_ids_) {
  //   AINFO << "[EUDM/KeyScenarios]   filtered_lane_id: " << id;
  // }
}

void LaneFollowKeyScenarios::FilterObstacles(Frame* const frame) {
  filtered_obstcles_.clear();

  int non_occ_count = 0;
  for (auto* obstacle : frame->obstacles()) {
    if (!obstacle->is_occ()) {
      ++non_occ_count;
    }
  }
  AINFO << "[EUDM/KeyScenarios] FilterObstacles input: " << frame->obstacles().size()
        << " total, " << non_occ_count << " non-OCC obstacles";
  for (auto* obstacle : frame->obstacles()) {
    AINFO << "[EUDM/KeyScenarios]   obstacle: " << obstacle->id()
          << " is_occ=" << obstacle->is_occ()
          << " is_lead=" << obstacle->is_lead_vehicle();
  }

  AINFO << "[EUDM/KeyScenarios] FilterObstacles ego_lane_id: " << frame->ego_lane_id();
  AINFO << "[EUDM/KeyScenarios] FilterObstacles filtered_lane_ids:";
  for (const auto& id : filtered_lane_ids_) {
    AINFO << "[EUDM/KeyScenarios]   lane_id: " << id;
  }

  const Obstacle* leader_obstacle = nullptr;
  double leader_s = 200.0;

  // Get lead vehicle info from LeadVehicle singleton (V2V), not from frame->obstacles()
  if (LeadVehicle::Instance()->is_valided()) {
    leader_obstacle = LeadVehicle::Instance()->obstacle_ptr().get();
    // current_path_point().s() is invalid, convert x,y to s on ego lane
    auto ego_ref_line = frame->GetCurrentReferenceLineInfo();
    if (ego_ref_line != nullptr) {
      pnc::SLPoint leader_sl;
      if (ego_ref_line->reference_line().XYToSL(
              pnc::Vec2d(LeadVehicle::Instance()->current_path_point().x(),
                         LeadVehicle::Instance()->current_path_point().y()),
              &leader_sl)) {
        leader_s = leader_sl.s() - ego_s_on_lanes_[frame->ego_lane_id()];
      }
    }
    AINFO << "[EUDM/KeyScenarios] FilterObstacles lead_vehicle from singleton: vehicle_id="
          << LeadVehicle::Instance()->vehicle_id()
          << " s=" << leader_s
          << " lane_id=" << LeadVehicle::Instance()->lane_id()
          << " lane_change_dir=" << LeadVehicle::Instance()->lane_change_direction();
    if (leader_obstacle != nullptr) {
      filtered_obstcles_[leader_obstacle->id()] = leader_obstacle;
    }
  } else {
    AINFO << "[EUDM/KeyScenarios] FilterObstacles LeadVehicle singleton: not valid";
  }

  for (auto* obstacle : frame->obstacles()) {
    // Skip OCC obstacles
    if (obstacle->is_occ()) {
      AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id() << " reason: is_occ";
      continue;
    }

    ProjectInfo project_info = obstacle->nearest_project_info();
    if (project_info.s - ego_s_on_lanes_[project_info.lane_id] > s_front_ ||
        project_info.s - ego_s_on_lanes_[project_info.lane_id] < s_back_) {
      AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id() << " reason: out_of_range"
            << " s=" << project_info.s << " ego_s=" << ego_s_on_lanes_[project_info.lane_id]
            << " s_front=" << s_front_ << " s_back=" << s_back_;
      continue;
    }

    if (obstacle->nearest_project_info().lane_id == frame->ego_lane_id()) {
      filtered_obstcles_[obstacle->id()] = obstacle;
      continue;
    }

    if (!IsOnAttentionLanes(obstacle->project_infos(), filtered_lane_ids_)) {
      AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id() << " reason: not_on_attention_lanes"
            << " nearest_lane=" << obstacle->nearest_project_info().lane_id;
      continue;
    }

    // For non-ego-lane obstacles, skip if farther than platoon leader
    if (LeadVehicle::Instance()->is_valided() && 
        project_info.s - ego_s_on_lanes_[project_info.lane_id] > leader_s) {
      AINFO << "[EUDM/KeyScenarios] FilterObstacles skip obstacle: " << obstacle->id() << " reason: farther_than_leader"
            << " obs_rel_s=" << (project_info.s - ego_s_on_lanes_[project_info.lane_id]) << " leader_s=" << leader_s;
      continue;
    }

    filtered_obstcles_[obstacle->id()] = obstacle;
  }

  // Create a virtual obstacle on ego lane at the same longitudinal
  // distance as the platoon leader, with the same trajectory behavior.
  // Skip if the leader is already on the ego lane.
  if (LeadVehicle::Instance()->is_valided() && !frame->ego_lane_id().empty() &&
      LeadVehicle::Instance()->lane_id() != frame->ego_lane_id()) {
    auto ego_ref_line_info = frame->GetCurrentReferenceLineInfo();
    if (ego_ref_line_info != nullptr && leader_obstacle != nullptr) {
      const auto& ego_ref_line = ego_ref_line_info->reference_line();

      // Project leader's current position onto ego lane
      double leader_x = leader_obstacle->perception_obstacle().position().x();
      double leader_y = leader_obstacle->perception_obstacle().position().y();

      pnc::SLPoint leader_sl;
      if (ego_ref_line.XYToSL(pnc::Vec2d(leader_x, leader_y), &leader_sl)) {
        pnc::PathPoint ref_pt = ego_ref_line.GetReferencePoint(leader_sl.s());

        pnc::PerceptionObstacle virtual_perception =
            leader_obstacle->perception_obstacle();
        virtual_perception.mutable_position()->set_x(ref_pt.x());
        virtual_perception.mutable_position()->set_y(ref_pt.y());
        virtual_perception.set_heading(ref_pt.theta());

        // Project leader's trajectory onto ego lane to preserve behavior
        pnc::Trajectory virtual_traj;
        const auto& leader_traj = leader_obstacle->trajectory();
        for (const auto& leader_tp : leader_traj.trajectory_point()) {
          pnc::SLPoint tp_sl;
          if (ego_ref_line.XYToSL(
                  pnc::Vec2d(leader_tp.path_point().x(),
                             leader_tp.path_point().y()),
                  &tp_sl)) {
            pnc::PathPoint ego_pt = ego_ref_line.GetReferencePoint(tp_sl.s());
            pnc::TrajectoryPoint virtual_tp;
            virtual_tp.mutable_path_point()->CopyFrom(ego_pt);
            virtual_tp.set_v(leader_tp.v());
            virtual_tp.set_a(leader_tp.a());
            virtual_tp.set_relative_time(leader_tp.relative_time());
            virtual_traj.add_trajectory_point()->CopyFrom(virtual_tp);
          }
        }

        virtual_leader_obstacle_ = std::make_unique<Obstacle>(
            "virtual_leader", virtual_perception, virtual_traj,
            false, static_cast<uint32_t>(ManeuverType::STRAIGHT), false);

        filtered_obstcles_["virtual_leader"] = virtual_leader_obstacle_.get();
      }
    }
  }
  

  AINFO << "[EUDM/KeyScenarios] FilterObstacles: " << filtered_obstcles_.size() << " obstacles";
  for (const auto& obs : filtered_obstcles_) {
    AINFO << "[EUDM/KeyScenarios]   obstacle: " << obs.first;
  } 
  FilterObstaclesBackofEgo(frame);
}

void LaneFollowKeyScenarios::FilterObstaclesBackofEgo(
    Frame* const frame) {
  if (filtered_obstcles_.empty()) {
    return;
  }

  if (!frame->ego_lane_id().empty()) {
    FilterObstaclesBackofEgoOnLane(frame->ego_lane_id());
  }
  if (frame->GetLeftReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetRightReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetLeftLeftReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
      frame->GetLeftLeftReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetRightRightReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
      frame->GetRightRightReferenceLineInfo()->reference_line().id());
  }

  FilterObstaclesBackofEgoOnNoLane(frame->ego_lane_id(), Direction::LEFT);
  FilterObstaclesBackofEgoOnNoLane(frame->ego_lane_id(), Direction::RIGHT);

}

void LaneFollowKeyScenarios::FilterObstaclesBackofEgoOnLane(
    const std::string& lane_id) {
  if (filtered_obstcles_.empty()) {
    return;
  }

  std::map<double, std::string> sorted_obstacles;
  for (const auto& obstacle : filtered_obstcles_) {
    double s;
    if (!PositionObstacleOnLane(lane_id, obstacle.second->project_infos(), &s)) {
      continue;
    }
    s = s - ego_s_on_lanes_[lane_id] + obstacle.second->length() / 2 + ego_back_edge_to_center_;
    if (obstacle.second->nearest_project_info().lane_id == lane_id && 
        IsObstacleOnLane(lane_id, obstacle.second->project_infos()) &&
        s < pnc::kMathEpsilon) {
      sorted_obstacles.insert({s, obstacle.first});
    }
  }
  if (!sorted_obstacles.empty()) {
    sorted_obstacles.erase(std::prev(sorted_obstacles.end()));
  }
  for (const auto& obs : sorted_obstacles) {
    if (filtered_obstcles_.find(obs.second) != filtered_obstcles_.end()) {
      filtered_obstcles_.erase(obs.second);
    }
  }
}

void LaneFollowKeyScenarios::FilterObstaclesBackofEgoOnNoLane(
    const std::string& lane_id,
    const Direction& direction) {
  if (filtered_obstcles_.empty()) {
    return;
  }

  std::map<double, std::string> sorted_obstacles;
  for (const auto& obstacle : filtered_obstcles_) {
    if (!obstacle.second->project_infos().empty()) {
      continue;
    }
    if (obstacle.second->nearest_project_info().lane_id != lane_id) {
      continue;
    }
    
    double s = obstacle.second->nearest_project_info().s;
    double l = obstacle.second->nearest_project_info().l;
    s = s - ego_s_on_lanes_[lane_id] + obstacle.second->length() / 2 + ego_back_edge_to_center_;
    if (s < pnc::kMathEpsilon && 
        ((direction == Direction::LEFT && l > pnc::kMathEpsilon) ||
         (direction == Direction::RIGHT && l < pnc::kMathEpsilon))) {
      sorted_obstacles.insert({s, obstacle.first});
    }
  }
  if (!sorted_obstacles.empty()) {
    sorted_obstacles.erase(std::prev(sorted_obstacles.end()));
  }
  for (const auto& obs : sorted_obstacles) {
    if (filtered_obstcles_.find(obs.second) != filtered_obstcles_.end()) {
      filtered_obstcles_.erase(obs.second);
    }
  }
}

bool LaneFollowKeyScenarios::PositionObstacleOnLane(
    const std::string& lane_id,
    const std::vector<ProjectInfo>& project_infos,
    double* const s) {
  for (const auto& pi : project_infos) {
    if (pi.lane_id == lane_id) {
      *s = pi.s;
      return true;
    }
  }
  return false;
}

bool LaneFollowKeyScenarios::IsOnAttentionLanes(
    const std::vector<ProjectInfo>& project_infos,
    const std::unordered_set<std::string>& attention_lane_ids) {
   //AINFO << "[EUDM/KeyScenarios] IsOnAttentionLanes_end ";     
  for (const auto& pi : project_infos) {
    if (attention_lane_ids.count(pi.lane_id)) {
  //AINFO << "[EUDM/KeyScenarios] attention_lane_ids.count "; 
      return true;
    }
  }
  //AINFO << "[EUDM/KeyScenarios] IsOnAttentionLanes_finish ";     
  return false;
}

bool LaneFollowKeyScenarios::IsObstacleOnLane(
    const std::string& lane_id,
    const std::vector<ProjectInfo>& project_infos) {
  for (const auto& pi : project_infos) {
    if (lane_id == pi.lane_id) {
      return true;
    }
  }
  return false;
}

bool LaneFollowKeyScenarios::PickEgoPolicy(
    Frame* const frame,
    std::tuple<bool, bool, bool, bool>* const ego_policy) {
  const EudmData* const euda_data_ptr = frame->eudm_data();
  if (euda_data_ptr == nullptr) {
    AERROR << "Eudm data is nullptr!";
    return false;
  }

  if (euda_data_ptr->action_sequences_size() == 0) {
    AERROR << "Action sequences is empty.";
    return false;
  }

  *ego_policy = std::make_tuple(false, false, false, false);
  for (int i = 0; i < euda_data_ptr->action_sequences_size(); ++i) {
    if (euda_data_ptr->action_sequences(i).main_lat_action() 
            == EudmLatAction::LANE_KEEPING) {
      std::get<1>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::LANE_CHANGE_LEFT) {
      std::get<0>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::LANE_CHANGE_RIGHT) {
      std::get<2>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::PLATOON_FOLLOWING) {
      std::get<3>(*ego_policy) = true;
    }
  }
  return true;
}


bool LaneFollowKeyScenarios::GetLaneKeepScenarios(
    Frame* const frame) {
        AINFO << "[EUDM/KeyScenarios] GetLaneKeepScenarios: ";
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (frame->GetLeftReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (frame->GetRightReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  AINFO << "[EUDM/KeyScenarios] interested_lane_ids_end ";
  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_KEEPING);
  scenario.set_probability(1.0);

  for (const auto& obs_pair : filtered_obstcles_) {
    AINFO << "[EUDM/KeyScenarios] GetLaneKeepScenarios checking obstacle: " << obs_pair.first
          << " nearest_lane=" << obs_pair.second->nearest_project_info().lane_id;
    for (const auto& pi : obs_pair.second->project_infos()) {
      AINFO << "[EUDM/KeyScenarios]   projected on lane: " << pi.lane_id;
    }
    AINFO << "[EUDM/KeyScenarios]   interested_lane_ids:";
    for (const auto& id : interested_lane_ids_) {
      AINFO << "[EUDM/KeyScenarios]     " << id;
    }
    if (IsOnAttentionLanes(obs_pair.second->project_infos(), 
                           interested_lane_ids_) ||
        (LeadVehicle::Instance()->is_valided() &&
         obs_pair.second->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) ||
        IsAttentionONLeftLeftLane(frame, obs_pair.second) ||
        IsAttentionONRightRightLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }
  // Add virtual leader obstacle if exists
  if (virtual_leader_obstacle_) {
    scenario.add_key_obstacles()->CopyFrom(
        ConstructKeyObstacle(frame, virtual_leader_obstacle_.get()));
  }

  double desired_speed = FLAGS_default_cruise_speed;
  if (!frame->ego_lane_id().empty()) {
    auto iter = desired_speed_.find(frame->ego_lane_id());
    if (iter != desired_speed_.end()) {
      desired_speed = iter->second;
    }
  }
  scenario.set_desired_speed(desired_speed); 

  AINFO << "[EUDM/KeyScenarios] LaneKeep: " << scenario.key_obstacles_size() << " obstacles";
  key_scenarios_.push_back(scenario);
  return true;
}

bool LaneFollowKeyScenarios::GetPlatoonFollowScenarios(
    Frame* const frame) {
  AINFO << "[EUDM/KeyScenarios] GetPlatoonFollowScenarios: ";
  auto lane_change_dir = LeadVehicle::Instance()->lane_change_direction();
  auto platoon_leader_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();

  if (platoon_leader_ref_line == nullptr) {
    return GetLaneKeepScenarios(frame);
  }

  const std::string& leader_lane_id =
      platoon_leader_ref_line->reference_line().id();

  // Check leader's lane relative to ego
  bool leader_in_left = false;
  if (frame->GetLeftReferenceLineInfo()) {
    leader_in_left = (frame->GetLeftReferenceLineInfo()->reference_line().id() ==
                      leader_lane_id);
  }
  bool leader_in_right = false;
  if (frame->GetRightReferenceLineInfo()) {
    leader_in_right =
        (frame->GetRightReferenceLineInfo()->reference_line().id() ==
         leader_lane_id);
  }
  bool leader_in_ego =
      (!frame->ego_lane_id().empty() && frame->ego_lane_id() == leader_lane_id);

  // Leader changing left or leader already in left lane → left lane change
  if (lane_change_dir == pnc::TurnSignal::TURN_LEFT || leader_in_left) {
    GetLaneChangeLeftScenarios(frame);
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    AINFO << "[EUDM/KeyScenarios] PlatoonFollow(leader_left): " << key_scenarios_.back().key_obstacles_size() << " obstacles";
    return true;
  }

  // Leader changing right or leader already in right lane → right lane change
  if (lane_change_dir == pnc::TurnSignal::TURN_RIGHT || leader_in_right) {
    GetLaneChangeRightScenarios(frame);
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    AINFO << "[EUDM/KeyScenarios] PlatoonFollow(leader_right): " << key_scenarios_.back().key_obstacles_size() << " obstacles";
    return true;
  }

  // Leader not changing and in ego lane → lane keep
  if (lane_change_dir == pnc::TurnSignal::TURN_NONE && leader_in_ego) {
    GetLaneKeepScenarios(frame);
    key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
    AINFO << "[EUDM/KeyScenarios] PlatoonFollow(leader_ego): " << key_scenarios_.back().key_obstacles_size() << " obstacles";
    return true;
  }

  // Default fallback
  GetLaneKeepScenarios(frame);
  key_scenarios_.back().set_ego_policy_label(EudmLatAction::PLATOON_FOLLOWING);
  AINFO << "[EUDM/KeyScenarios] PlatoonFollow(default): " << key_scenarios_.back().key_obstacles_size() << " obstacles";
  return true;
}

bool LaneFollowKeyScenarios::GetLaneChangeLeftScenarios(
    Frame* const frame) {
      AINFO << "[EUDM/KeyScenarios] GetLaneChangeLeftScenarios: ";
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (frame->GetLeftReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  // if (frame->GetRightReferenceLineInfo()) {
  //   interested_lane_ids_.insert(
  //       frame->GetRightReferenceLineInfo()->reference_line().id());
  // }

  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_CHANGE_LEFT);
  scenario.set_probability(1.0);
  for (const auto& obs_pair : filtered_obstcles_) {
        if (IsOnAttentionLanes(obs_pair.second->project_infos(), 
                           interested_lane_ids_) ||
        (LeadVehicle::Instance()->is_valided() &&
         obs_pair.second->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) ||
        IsAttentionONLeftLeftLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second) ||
        IsAttentionONRightLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }

  // Add virtual leader obstacle if exists
  if (virtual_leader_obstacle_) {
    scenario.add_key_obstacles()->CopyFrom(
        ConstructKeyObstacle(frame, virtual_leader_obstacle_.get()));
  }

  double desired_speed = FLAGS_default_cruise_speed;
  if (frame->GetLeftReferenceLineInfo()) {
    auto iter = desired_speed_.find(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
    if (iter != desired_speed_.end()) {
      desired_speed = iter->second;
    }
  }
  scenario.set_desired_speed(desired_speed);

  AINFO << "[EUDM/KeyScenarios] LaneChangeLeft: " << scenario.key_obstacles_size() << " obstacles";
  key_scenarios_.push_back(scenario);
  return true;
}

bool LaneFollowKeyScenarios::GetLaneChangeRightScenarios(
    Frame* const frame) {
   AINFO << "[EUDM/KeyScenarios] GetLaneChangeRightScenarios: ";   
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (frame->GetRightReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  // if (!frame->GetRightReferenceLineInfo()) {
  //   interested_lane_ids_.insert(
  //       frame->GetRightReferenceLineInfo()->reference_line().id());
  // }

  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_CHANGE_LEFT);
  scenario.set_probability(1.0);
  for (const auto& obs_pair : filtered_obstcles_) {
    if (IsOnAttentionLanes(obs_pair.second->project_infos(), 
                           interested_lane_ids_) ||
        (LeadVehicle::Instance()->is_valided() &&
         obs_pair.second->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) ||
        IsAttentionONRightRightLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second) || 
        IsAttentionONLeftLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }

  // Add virtual leader obstacle if exists
  if (virtual_leader_obstacle_) {
    scenario.add_key_obstacles()->CopyFrom(
        ConstructKeyObstacle(frame, virtual_leader_obstacle_.get()));
  }

  double desired_speed = FLAGS_default_cruise_speed;
  if (frame->GetRightReferenceLineInfo()) {
    auto iter = desired_speed_.find(
        frame->GetRightReferenceLineInfo()->reference_line().id());
    if (iter != desired_speed_.end()) {
      desired_speed = iter->second;
    }
  }
  scenario.set_desired_speed(desired_speed);

  AINFO << "[EUDM/KeyScenarios] LaneChangeRight: " << scenario.key_obstacles_size() << " obstacles";
  key_scenarios_.push_back(scenario);
  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONLeftLeftLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
         AINFO << "[EUDM/KeyScenarios] IsAttentionONLeftLeftLane_end ";   
  if (!frame->GetLeftLeftReferenceLineInfo()) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetLeftLeftReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetLeftLeftReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::RIGHT_CHANGE) {
    return false;
  }

  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONRightLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
               AINFO << "[EUDM/KeyScenarios] IsAttentionONRightLane_end ";   
  if (!frame->GetRightReferenceLineInfo()) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetRightReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetRightReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::LEFT_CHANGE) {
    return false;
  }
  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONLeftLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
  AINFO << "[EUDM/KeyScenarios] IsAttentionONLeftLane_end ";   
  if (!frame->GetLeftReferenceLineInfo()) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetLeftReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetLeftReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::RIGHT_CHANGE) {
    return false;
  }
  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONRightRightLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
                     AINFO << "[EUDM/KeyScenarios] IsAttentionONRightRightLane_end ";   
  if (!frame->GetRightRightReferenceLineInfo()) {
    return false;
  }

  if (IsObstacleOnLane(
          frame->GetRightRightReferenceLineInfo()->reference_line().id(),
          obstacle->project_infos())) {
    return false;
  }

  if (frame->GetRightRightReferenceLineInfo()->reference_line().id() != 
      obstacle->nearest_project_info().lane_id) {
    return false;
  }

  if (obstacle->maneuver_type() != ManeuverType::LEFT_CHANGE) {
    return false;
  }

  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONNoLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
  AINFO << "[EUDM/KeyScenarios] IsAttentionONNoLane_end ";   
  if (!obstacle->project_infos().empty()) {
    return false;
  }

  if (frame->ego_lane_id().empty()) {
    return false;
  }

  if (frame->ego_lane_id() != obstacle->nearest_project_info().lane_id) {
    return false;
  }

  return true;
}

KeyObstacle 
LaneFollowKeyScenarios::ConstructKeyObstacle(
    Frame* const frame,
    const Obstacle* const obstacle) {
  KeyObstacle key_obstacle;
  key_obstacle.set_id(obstacle->id());
  key_obstacle.set_probability(1.0);
  key_obstacle.mutable_obstacle()->CopyFrom(obstacle->perception_obstacle());
  const auto& trajectory = obstacle->trajectory();
  for (const auto& tp : trajectory.trajectory_point()) {
    auto* ct = key_obstacle.add_trajectory();
    ct->mutable_path_point()->CopyFrom(tp.path_point());
    ct->set_v(tp.v());
    ct->set_a(tp.a());
    ct->set_relative_time(tp.relative_time());
    ct->set_delta(0.0);
  }
  if (obstacle->maneuver_type() == ManeuverType::UNKNOWN) {
    key_obstacle.set_intention(KeyObstacle::UNKNOWN);
  } else if (obstacle->maneuver_type() == ManeuverType::STATIONARY) {
    key_obstacle.set_intention(KeyObstacle::STATIONARY);
  } else if (obstacle->maneuver_type() == ManeuverType::MOVING) {
    key_obstacle.set_intention(KeyObstacle::MOVING);
  } else if (obstacle->maneuver_type() == ManeuverType::LEFT_CHANGE) {
    key_obstacle.set_intention(KeyObstacle::LANE_CHANGE_LEFT);
  } else if (obstacle->maneuver_type() == ManeuverType::RIGHT_CHANGE) {
    key_obstacle.set_intention(KeyObstacle::LANE_CHANGE_RIGHT);
  } else if (obstacle->maneuver_type() == ManeuverType::STRAIGHT) {
    key_obstacle.set_intention(KeyObstacle::LANE_KEEPING);
  }

  key_obstacle.set_target_lane_id(ObstacleTargetLaneID(frame, obstacle));
  return key_obstacle;
}

std::string 
LaneFollowKeyScenarios::ObstacleTargetLaneID(
    Frame* const frame,
    const Obstacle* const obstacle) {
  if (obstacle->project_infos().empty()) {
      // Lead vehicle from singleton has no project_infos, use its lane_id
      if (LeadVehicle::Instance()->is_valided() &&
          obstacle->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
        return LeadVehicle::Instance()->lane_id();
      }
      // Virtual leader obstacle created on ego lane
      if (obstacle->id() == "virtual_leader") {
        return frame->ego_lane_id();
      }
      return "";
  }

  if (obstacle->maneuver_type() == ManeuverType::UNKNOWN || 
      obstacle->maneuver_type() == ManeuverType::STATIONARY ||
      obstacle->maneuver_type() == ManeuverType::MOVING ||
      obstacle->maneuver_type() == ManeuverType::STRAIGHT) {
    return obstacle->nearest_project_info().lane_id;
  }
  
  if (obstacle->maneuver_type() == ManeuverType::LEFT_CHANGE) {
    if (frame->GetRightRightReferenceLineInfo() && 
        frame->GetRightReferenceLineInfo() &&
        obstacle->nearest_project_info().lane_id == 
            frame->GetRightRightReferenceLineInfo()->reference_line().id()) {
      return frame->GetRightReferenceLineInfo()->reference_line().id();
    }

    if (frame->GetRightReferenceLineInfo() && 
        !frame->ego_lane_id().empty() &&
        obstacle->nearest_project_info().lane_id == 
            frame->GetRightReferenceLineInfo()->reference_line().id()) {
      return frame->ego_lane_id();
    }

    if (!frame->ego_lane_id().empty() && 
        frame->GetLeftReferenceLineInfo() &&
        obstacle->nearest_project_info().lane_id == frame->ego_lane_id()) {
      return frame->GetLeftReferenceLineInfo()->reference_line().id();
    }

    if (frame->GetLeftReferenceLineInfo() && 
        frame->GetLeftLeftReferenceLineInfo() &&
        obstacle->nearest_project_info().lane_id == 
            frame->GetLeftReferenceLineInfo()->reference_line().id()) {
      return frame->GetLeftLeftReferenceLineInfo()->reference_line().id();
    }

    return "";
  }

  if (obstacle->maneuver_type() == ManeuverType::RIGHT_CHANGE) {
    if (frame->GetLeftLeftReferenceLineInfo() && 
        frame->GetLeftReferenceLineInfo() &&
        obstacle->nearest_project_info().lane_id == 
            frame->GetLeftLeftReferenceLineInfo()->reference_line().id()) {
      return frame->GetLeftReferenceLineInfo()->reference_line().id();
    }

    if (frame->GetLeftReferenceLineInfo() && 
        !frame->ego_lane_id().empty() &&
        obstacle->nearest_project_info().lane_id == 
            frame->GetLeftReferenceLineInfo()->reference_line().id()) {
      return frame->ego_lane_id();
    }

    if (!frame->ego_lane_id().empty() && 
        frame->GetRightReferenceLineInfo() &&
        obstacle->nearest_project_info().lane_id == frame->ego_lane_id()) {
      return frame->GetRightReferenceLineInfo()->reference_line().id();
    }

    if (frame->GetRightReferenceLineInfo() && 
        frame->GetRightRightReferenceLineInfo() &&
        obstacle->nearest_project_info().lane_id == 
            frame->GetRightReferenceLineInfo()->reference_line().id()) {
      return frame->GetRightRightReferenceLineInfo()->reference_line().id();
    }
    return "";
  }
  return "";
}

void LaneFollowKeyScenarios::CalculateDesiredSpeed(Frame* const frame) {
  desired_speed_.clear();
  for (const auto& reference_line_info : frame->GetReferenceLineInfos()) {
    // 0. target speed
    const double target_speed = reference_line_info->cruise_speed();

    // 1. speed limit by kappa
    const std::vector<pnc::PathPoint>& ref_points =
        reference_line_info->reference_line().reference_points();
    double ego_s = ego_s_on_lanes_[reference_line_info->reference_line().id()];
    double max_kappa = pnc::kMathEpsilon;
    for (const auto& pt : ref_points) {
      if (pt.s() < ego_s) {
        continue;
      }
      max_kappa = std::max(max_kappa, std::fabs(pt.kappa()));
    }
    double min_radius = 1 / max_kappa;
    min_radius = std::max(min_radius, 10.0);

    const pnc::TruckConfig& truck_config =
        pnc::TruckConfigProvider::GetConfig();
    const auto& steer_info = frame->GetSteerInfo();
    double steer_ratio = truck_config.tractor_config().steer_ratio();
    double wheel_base = truck_config.tractor_config().wheel_base();
    double steer_angle = steer_info.steer_angle_actual() / steer_ratio;
    double steer_radius =
        wheel_base / (std::fabs(steer_angle) + pnc::kMathEpsilon);
    steer_radius = pnc::Clamp(steer_radius, 10.0, 1e5);

    double max_centric_acceleration_limit =
        CalMaxCentricAccelerationLimit(min_radius);
    double max_centric_acceleration_limit_by_steer_angle =
        CalMaxCentricAccelerationLimit(steer_radius);
    max_centric_acceleration_limit =
        std::fmin(max_centric_acceleration_limit,
                  max_centric_acceleration_limit_by_steer_angle);
    double speed_limit_by_kappa =
        std::sqrt(max_centric_acceleration_limit / max_kappa);

    // 2. speed limit by map
    double speed_limit_by_map = target_speed;
    if (FLAGS_enable_map_speed_limit) {
      for (double s = ego_s; s < ref_points.back().s(); s += 10.0) {
        if (s > ego_s + 80.0) {
          break;
        }
        double speed_limit_ref_line = target_speed;
        reference_line_info->reference_line().GetSpeedLimitFromS(
            s, &speed_limit_ref_line);
        speed_limit_by_map = std::min(speed_limit_by_map, speed_limit_ref_line);
      }
    }
    desired_speed_[reference_line_info->reference_line().id()] = std::min(
        std::min(target_speed, speed_limit_by_kappa), speed_limit_by_map);
  }
}

double LaneFollowKeyScenarios::CalMaxCentricAccelerationLimit(const double min_radius) {
  double max_lat_acc = 1.5;
  if (min_radius >= 250.0) {
    max_lat_acc = max_lat_acc * 1.0;
  } else if (min_radius >= 50.0 && min_radius < 250.0) {
    max_lat_acc = max_lat_acc * (1.0 - ((250 - min_radius) / 100) * 0.1); 
  } else if (min_radius >= 10.0 && min_radius < 50.0) {
    max_lat_acc = max_lat_acc * (0.1 + 0.7 * (min_radius - 10) / (50 - 10)); 
  } else {
    max_lat_acc = max_lat_acc * 0.1;
  }
  max_lat_acc = pnc::Clamp(max_lat_acc, 0.2 * max_lat_acc, max_lat_acc);
  return max_lat_acc;
}

} // namespace planning
} // namespace deepway