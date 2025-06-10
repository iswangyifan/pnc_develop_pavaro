/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/dcp_tree/lane_follow_dcp_tree.h"

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/math/vec2d.h"

namespace deepway {
namespace planning {

LaneFollowDcpTree::LaneFollowDcpTree(
    const DCPTreeConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : DcpTree(config, internal) {
  lon_actions_.assign({EudmLonAction::MODERATE, 
                       EudmLonAction::AGGRESSIVE,
                       EudmLonAction::Conservative});
  lat_actions_.assign({EudmLatAction::LANE_KEEPING,
                       EudmLatAction::LANE_CHANGE_LEFT,
                       EudmLatAction::LANE_CHANGE_RIGHT});
}

bool LaneFollowDcpTree::Generate(Frame* const frame) {
  action_sequences_.clear();
  
  CalculateOngoingAction(frame);

  const int tree_height = config_.tree_height();
  const double layer_time = config_.action_duration();

  for (int i = 0; i < lon_actions_.size(); ++i) {
    std::vector<DcpAction> ongoing_action_sequence;
    ongoing_action_sequence.emplace_back(
        ConstructDcpAction(lon_actions_[i], ongoing_action_.lat_action(),
                           ongoing_action_.during_time()));
    for (int h = 1; h < tree_height; ++h) {
      for (int j = 0; j < lat_actions_.size(); ++j) {
        if (lat_actions_[j] != ongoing_action_.lat_action()) {
          std::vector<DcpAction> temp_sequence(ongoing_action_sequence);
          DcpAction action =
              ConstructDcpAction(lon_actions_[i], lat_actions_[j], layer_time);
          temp_sequence.insert(temp_sequence.end(), tree_height - h, action);
          action_sequences_.emplace_back(ConstructActionSequence(
              "", ongoing_action_.lon_action(), ongoing_action_.lat_action(), temp_sequence));
        }
      }
      ongoing_action_sequence.emplace_back(ConstructDcpAction(
          lon_actions_[i], ongoing_action_.lat_action(), layer_time));
    }
    action_sequences_.emplace_back(ConstructActionSequence(
        "", ongoing_action_.lon_action(), ongoing_action_.lat_action(), ongoing_action_sequence));
  }
  for (auto& action_seq : action_sequences_) {
    double last_layer_time = layer_time - ongoing_action_.during_time();
    last_layer_time = std::max(0.0, last_layer_time);
    action_seq.mutable_dcp_actions(action_seq.dcp_actions_size() - 1)->set_during_time(last_layer_time);
  }
  ADEBUG << "action_sequence size: " << action_sequences_.size();

  if (!Prune(frame)) {
    return false;
  }
  
  // This can be done together with the construction of the behavior tree, 
  // but it is clearer to do it this way.
  CalculateMainIntention(frame);

  SetActionSequences(frame);

  return true;
}

bool LaneFollowDcpTree::CalculateOngoingAction(
    Frame* const frame) {
  // update ongoing action(root of DCP tree) by last action sequence and current
  // ego states

  auto& prev_trajectory =  internal_->publishable_trajectory();
  if (prev_trajectory.empty()) {
    ADEBUG << "last publishable trajectory is empty";
    ongoing_action_.set_lon_action(EudmLonAction::MODERATE);
    ongoing_action_.set_lat_action(EudmLatAction::LANE_KEEPING);
    ongoing_action_.set_during_time(config_.action_duration()); 
    return true;
  }

  if (!internal_->planning_status().has_eudm_action_sequence()) {
    ADEBUG << "last publishable action sequence is empty";
    return false;
  }
  ActionSequence last_action_sequence =
      internal_->planning_status().eudm_action_sequence();
  double relative_time = pnc::Time::NowInSeconds() -
                             internal_->publishable_trajectory().header_time();

  if (relative_time < pnc::kMathEpsilon) {
    return false;
  }
  double total_time = 0.0;
  for (int i = 0; i < last_action_sequence.dcp_actions_size(); ++i) {
    total_time += last_action_sequence.dcp_actions(i).during_time();
    if (relative_time + pnc::kMathEpsilon < total_time) {
      ongoing_action_ = last_action_sequence.dcp_actions(i);
      ongoing_action_.set_during_time(total_time - relative_time);
    }
  }

  if (total_time < pnc::kMathEpsilon) {
    ADEBUG << "last publishable action sequence is empty";
    return false;
  }

  UpdateOngoingAction(frame);

  return true;
}

void LaneFollowDcpTree::UpdateOngoingAction(
    Frame* const frame) {
  // if ego is in lane change, Check if lane change is complete
  if (ongoing_action_.lat_action() == EudmLatAction::LANE_KEEPING ||
      ongoing_action_.lat_action() == EudmLatAction::NUDGE) {
    return;
  }

  if (ongoing_action_.lat_action() == EudmLatAction::LANE_CHANGE_LEFT &&
      frame->GetLeftReferenceLineInfo() == nullptr) {
    ongoing_action_.set_lat_action(EudmLatAction::LANE_KEEPING);
    ongoing_action_.set_during_time(config_.action_duration());
    return;
  }

  if (ongoing_action_.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT &&
      frame->GetRightReferenceLineInfo() == nullptr) {
    ongoing_action_.set_lat_action(EudmLatAction::LANE_KEEPING);
    ongoing_action_.set_during_time(config_.action_duration()); 
    return;
  }
  
  // need to refine
  if (internal_->planning_status().eudm_action_sequence().has_target_lane_id()) {
    std::string lane_id = internal_->planning_status().eudm_action_sequence().target_lane_id();
    if (frame->ego_lane_id() == lane_id && 
        (ongoing_action_.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
         ongoing_action_.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT)) {
      ADEBUG << "Lane change complete.";
      ongoing_action_.set_lat_action(EudmLatAction::LANE_KEEPING);
      ongoing_action_.set_during_time(config_.action_duration()); 
      return;
    }
  }
}

DcpAction LaneFollowDcpTree::ConstructDcpAction(
    const EudmLonAction& lon_action,
    const EudmLatAction& lat_action,
    const double duration) {
  DcpAction action;
  action.set_lon_action(lon_action);
  action.set_lat_action(lat_action);
  action.set_during_time(duration);
  return action;
}

ActionSequence LaneFollowDcpTree::ConstructActionSequence(
    const std::string& target_lane_id,
    const EudmLonAction& lon_action,
    const EudmLatAction& lat_action,
    const std::vector<DcpAction>& dcp_actions) {
  ActionSequence action_sequence;
  action_sequence.set_target_lane_id(target_lane_id);
  action_sequence.set_main_lon_action(lon_action);
  action_sequence.set_main_lat_action(lat_action);
  for (const auto& action : dcp_actions) {
    action_sequence.add_dcp_actions()->CopyFrom(action);
  }
  return action_sequence;
}

bool LaneFollowDcpTree::Prune(Frame* const frame) {
  if (action_sequences_.empty()) {
    return false;
  }

  ADEBUG << "action_sequence size before prune: " << action_sequences_.size();

  for (auto iter = action_sequences_.begin(); iter != action_sequences_.end();) {
    bool need_erase = false;
    for (int i = 1; i < iter->dcp_actions_size(); ++i) {
      if ((iter->dcp_actions(i - 1).lat_action() == EudmLatAction::LANE_CHANGE_LEFT &&
           iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) ||
          (iter->dcp_actions(i - 1).lat_action() == EudmLatAction::LANE_CHANGE_RIGHT &&
           iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_LEFT)) {
        need_erase = true;
        break;
      }
    }
    if (need_erase) {
      iter = action_sequences_.erase(iter);
    } else {
      ++iter;
    }
  }

  bool allow_left = true;
  bool allow_right = true;
  CheckAloowLaneChange(frame, &allow_left, &allow_right);
  for (auto iter = action_sequences_.begin(); iter != action_sequences_.end();) {
    bool need_erase = false;
    for (int i = 1; i < iter->dcp_actions_size(); ++i) {
      if ((iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_LEFT &&
           !allow_left) ||
          (iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_RIGHT &&
           !allow_right)) {
        need_erase = true;
        break;
      } 
    }
    if (need_erase) {
      iter = action_sequences_.erase(iter);
    } else {
      ++iter;
    }
  }

  ADEBUG << "action_sequence size after prune: " << action_sequences_.size();

  return true;
}

void LaneFollowDcpTree::CheckAloowLaneChange(
    Frame* const frame,
    bool* const allow_left,
    bool* const allow_right) {
  if (frame->GetLeftReferenceLineInfo() == nullptr) {
    *allow_left = false;
  } else {
    *allow_left = true;
  }

  if (frame->GetRightReferenceLineInfo() == nullptr) {
    *allow_right = false;
  } else {
    *allow_right = true;
  }
}

void LaneFollowDcpTree::CalculateMainIntention(
    Frame* const frame) {
  for (auto iter = action_sequences_.begin(); iter != action_sequences_.end(); ++iter) {
    bool lane_change = false;
    for (int i = 0; i < iter->dcp_actions_size(); ++i) {
      if (iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_LEFT) {
        iter->set_target_lane_id(frame->GetLeftReferenceLineInfo()->reference_line().id());
        iter->set_main_lon_action(iter->dcp_actions(i).lon_action());
        iter->set_main_lat_action(EudmLatAction::LANE_CHANGE_LEFT);
        lane_change = true;
        break;
      } else if (iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
        iter->set_target_lane_id(frame->GetRightReferenceLineInfo()->reference_line().id());
        iter->set_main_lon_action(iter->dcp_actions(i).lon_action());
        iter->set_main_lat_action(EudmLatAction::LANE_CHANGE_RIGHT);
        lane_change = true;
        break;
      }
    }

    if (!lane_change) {
      iter->set_target_lane_id(frame->ego_lane_id());
      iter->set_main_lon_action(iter->dcp_actions(0).lon_action());
      iter->set_main_lat_action(EudmLatAction::LANE_KEEPING);
    }
  }
}

}  // namespace planning
}  // namespace deepway