/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"

#include <map>

#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"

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
  
  std::tuple<bool, bool, bool> ego_policy;
  if (!PickEgoPolicy(frame, &ego_policy)) {
    return false;
  }
  if (!std::get<0>(ego_policy) && 
      !std::get<1>(ego_policy) && 
      !std::get<2>(ego_policy)) {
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
  ego_back_edge_to_center_ = pnc::TruckConfigProvider::GetConfig().
      tractor_config().back_edge_to_center();
  if (pnc::TruckStateProvider::is_trailer_jointed()) {
    ego_back_edge_to_center_ += pnc::TruckConfigProvider::GetConfig().trailer_config().length();
  }

  ego_s_on_lanes_.clear();
  for (const auto& reference_line_info : frame->GetReferenceLineInfos()) {
    const auto& sl_boundary = reference_line_info->tractor_sl_boundary();
    const std::string& id = reference_line_info->reference_line().id();
    double s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
    ego_s_on_lanes_[id] = s;
  }

  filtered_lane_ids_.clear();
  if (!frame->ego_lane_id().empty()) {
    filtered_lane_ids_.insert(frame->ego_lane_id());
  }
  if (!frame->GetLeftReferenceLineInfo()) {
    filtered_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetRightReferenceLineInfo()) {
    filtered_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetLeftLeftReferenceLineInfo()) {
    filtered_lane_ids_.insert(
        frame->GetLeftLeftReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetRightRightReferenceLineInfo()) {
    filtered_lane_ids_.insert(
        frame->GetRightRightReferenceLineInfo()->reference_line().id());
  }
}

void LaneFollowKeyScenarios::FilterObstacles(Frame* const frame) {
  filtered_obstcles_.clear();
  for (auto* obstacle : frame->obstacles()) {
    ProjectInfo project_info = obstacle->nearest_project_info();
    if (project_info.s - ego_s_on_lanes_[project_info.lane_id] > s_front_ ||
        project_info.s - ego_s_on_lanes_[project_info.lane_id] < s_back_) {
      continue;
    }

    if (obstacle->nearest_project_info().lane_id == frame->ego_lane_id()) {
      filtered_obstcles_[obstacle->id()] = obstacle;
      continue;
    }

    if (!IsOnAttentionLanes(obstacle->project_infos(), filtered_lane_ids_)) {
      continue;
    }
    filtered_obstcles_[obstacle->id()] = obstacle;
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
  if (!frame->GetLeftReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetRightReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetLeftLeftReferenceLineInfo()) {
    FilterObstaclesBackofEgoOnLane(
      frame->GetLeftLeftReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetRightRightReferenceLineInfo()) {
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
    s = s - ego_s_on_lanes_[lane_id] + obstacle.second->length() + ego_back_edge_to_center_;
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
    s = s - ego_s_on_lanes_[lane_id] + obstacle.second->length() + ego_back_edge_to_center_;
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
  for (const auto& pi : project_infos) {
    if (attention_lane_ids.count(pi.lane_id)) {
      return true;
    }
  }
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
    std::tuple<bool, bool, bool>* const ego_policy) {
  const EudmData* const euda_data_ptr = frame->eudm_data();
  if (euda_data_ptr == nullptr) {
    AERROR << "Eudm data is nullptr!";
    return false;
  }

  if (euda_data_ptr->action_sequences_size() == 0) {
    AERROR << "Action sequences is empty.";
    return false;
  }

  *ego_policy = std::make_tuple(false, false, false);
  for (int i = 0; i < euda_data_ptr->action_sequences_size(); ++i) {
    if (euda_data_ptr->action_sequences(i).main_lat_action() 
            == EudmLatAction::LANE_KEEPING ||
        euda_data_ptr->action_sequences(i).main_lat_action() 
            == EudmLatAction::NUDGE) {
      std::get<1>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::LANE_CHANGE_LEFT) {
      std::get<0>(*ego_policy) = true;
    } else if (euda_data_ptr->action_sequences(i).main_lat_action() 
                   == EudmLatAction::LANE_CHANGE_RIGHT) {
      std::get<2>(*ego_policy) = true;
    }
  }
  return true;
}


bool LaneFollowKeyScenarios::GetLaneKeepScenarios(
    Frame* const frame) {
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (!frame->GetLeftReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetRightReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }

  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_KEEPING);
  scenario.set_probability(1.0);
  for (const auto& obs_pair : filtered_obstcles_) {
    if (IsOnAttentionLanes(obs_pair.second->project_infos(), 
                           interested_lane_ids_) ||
        IsAttentionONLeftLeftLane(frame, obs_pair.second) ||
        IsAttentionONRightRightLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }
  key_scenarios_.push_back(scenario);
  return true;
}

bool LaneFollowKeyScenarios::GetLaneChangeLeftScenarios(
    Frame* const frame) {
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (!frame->GetLeftReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetRightReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }

  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_CHANGE_LEFT);
  scenario.set_probability(1.0);
  for (const auto& obs_pair : filtered_obstcles_) {
    if (IsOnAttentionLanes(obs_pair.second->project_infos(), 
                           interested_lane_ids_) ||
        IsAttentionONLeftLeftLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }
  key_scenarios_.push_back(scenario);
  return true;
}

bool LaneFollowKeyScenarios::GetLaneChangeRightScenarios(
    Frame* const frame) {
  std::unordered_set<std::string> interested_lane_ids_;
  if (!frame->ego_lane_id().empty()) {
    interested_lane_ids_.insert(frame->ego_lane_id());
  }
  if (!frame->GetLeftReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetLeftReferenceLineInfo()->reference_line().id());
  }
  if (!frame->GetRightReferenceLineInfo()) {
    interested_lane_ids_.insert(
        frame->GetRightReferenceLineInfo()->reference_line().id());
  }

  EudmScenario scenario;
  int id = static_cast<int>(key_scenarios_.size());
  scenario.set_id(id);
  scenario.set_ego_policy_label(EudmLatAction::LANE_CHANGE_LEFT);
  scenario.set_probability(1.0);
  for (const auto& obs_pair : filtered_obstcles_) {
    if (IsOnAttentionLanes(obs_pair.second->project_infos(), 
                           interested_lane_ids_) ||
        IsAttentionONRightRightLane(frame, obs_pair.second) ||
        IsAttentionONNoLane(frame, obs_pair.second)) {
      scenario.add_key_obstacles()->CopyFrom(ConstructKeyObstacle(frame, obs_pair.second));
    }
  }
  key_scenarios_.push_back(scenario);
  return true;
}

bool LaneFollowKeyScenarios::IsAttentionONLeftLeftLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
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

bool LaneFollowKeyScenarios::IsAttentionONRightRightLane(
    Frame* const frame,
    const Obstacle* const obstacle) {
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
  key_obstacle.mutable_trajectory()->CopyFrom(obstacle->trajectory().trajectory_point());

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

} // namespace planning
} // namespace deepway