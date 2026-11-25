/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/dcp_tree/lane_follow_dcp_tree.h"

#include <algorithm>
#include <cmath>

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/math/vec2d.h"

namespace deepway {
namespace planning {

LaneFollowDcpTree::LaneFollowDcpTree(
      const DCPTreeConfig &config,
      const std::shared_ptr<PlanningInternal> &internal)
      : DcpTree(config, internal)
{
      lon_actions_.assign({EudmLonAction::MODERATE,
                          EudmLonAction::AGGRESSIVE,
                          EudmLonAction::CONSERVATIVE,
                          EudmLonAction::BORROW});
    // lat_actions_.assign({EudmLatAction::LANE_KEEPING,
    //                       EudmLatAction::LANE_CHANGE_LEFT,
    //                       EudmLatAction::LANE_CHANGE_RIGHT});
      lat_actions_.assign({EudmLatAction::LANE_KEEPING});
  //if (internal_->planning_status().scenario_status().scenario_type() == pnc::ScenarioType::LANE_FOLLOW)
  //{ For test
    if (LeadVehicle::Instance()->is_valided()) {
      lat_actions_.push_back(EudmLatAction::PLATOON_FOLLOWING);
    }
  //}

  AINFO << "[EUDM/DcpTree] lat_actions: ";
  for (const auto& lat : lat_actions_) {
    AINFO << "[EUDM/DcpTree]   " << EudmLatAction_Name(lat);
  }
}

bool LaneFollowDcpTree::Generate(Frame *const frame)
{
  ADEBUG << "EUDM_DCP Tree Generate " ;
  action_sequences_.clear();

  CalculateOngoingAction(frame);

  const int tree_height = config_.tree_height();
  const double layer_time = config_.action_duration();

  const EudmLonAction ongoing_lon = ongoing_action_.lon_action();
  const EudmLatAction ongoing_lat = ongoing_action_.lat_action();

  // Collect actions that differ from ongoing (candidates for change)
  std::vector<EudmLatAction> diff_lat_actions;
  for (const auto& lat : lat_actions_) {
    if (lat != ongoing_lat) {
      diff_lat_actions.push_back(lat);
    }
  }
  std::vector<EudmLonAction> diff_lon_actions;
  for (const auto& lon : lon_actions_) {
    if (lon != ongoing_lon) {
      diff_lon_actions.push_back(lon);
    }
  }

  // Helper: build a DCP action sequence given change layers.
  // t_lat / t_lon: the layer index (0-based) at which lat/lon changes.
  // tree_height means "no change" for that dimension.
  auto build_sequence = [&](int t_lat, int t_lon,
                             EudmLonAction new_lon, EudmLatAction new_lat) {
    std::vector<DcpAction> seq;
    // Layer 0: ongoing action with remaining time
    seq.emplace_back(ConstructDcpAction(ongoing_lon, ongoing_lat,
                                        ongoing_action_.during_time()));
    for (int t = 1; t < tree_height; ++t) {
      EudmLonAction lon = (t < t_lon) ? ongoing_lon : new_lon;
      EudmLatAction lat = (t < t_lat) ? ongoing_lat : new_lat;
      seq.emplace_back(ConstructDcpAction(lon, lat, layer_time));
    }
    return seq;
  };

  // Case 1: No changes — all layers keep the ongoing action
  action_sequences_.emplace_back(ConstructActionSequence(
      "", ongoing_lon, ongoing_lat,
      build_sequence(tree_height, tree_height, ongoing_lon, ongoing_lat)));

  // Case 2: Only lateral changes (lon stays ongoing)
  for (const auto& new_lat : diff_lat_actions) {
    for (int t_lat = 1; t_lat < tree_height; ++t_lat) {
      action_sequences_.emplace_back(ConstructActionSequence(
          "", ongoing_lon, new_lat,
          build_sequence(t_lat, tree_height, ongoing_lon, new_lat)));
    }
  }

  // Case 3: Only longitudinal changes (lat stays ongoing)
  for (const auto& new_lon : diff_lon_actions) {
    for (int t_lon = 1; t_lon < tree_height; ++t_lon) {
      action_sequences_.emplace_back(ConstructActionSequence(
          "", new_lon, ongoing_lat,
          build_sequence(tree_height, t_lon, new_lon, ongoing_lat)));
    }
  }

  // Case 4: Both lat and lon change (at possibly different layers)
  for (const auto& new_lat : diff_lat_actions) {
    for (const auto& new_lon : diff_lon_actions) {
      for (int t_lat = 1; t_lat < tree_height; ++t_lat) {
        for (int t_lon = 1; t_lon < tree_height; ++t_lon) {
          action_sequences_.emplace_back(ConstructActionSequence(
              "", new_lon, new_lat,
              build_sequence(t_lat, t_lon, new_lon, new_lat)));
        }
      }
    }
  }

  // Adjust the last layer's time to account for ongoing_action_ remaining time
  for (auto& action_seq : action_sequences_) {
    double last_layer_time = layer_time - ongoing_action_.during_time();
    last_layer_time = std::max(0.0, last_layer_time);
    action_seq.mutable_dcp_actions(action_seq.dcp_actions_size() - 1)
        ->set_during_time(last_layer_time);
  }

  ADEBUG << "action_sequence size: " << action_sequences_.size();

  if (!Prune(frame))
  {
    return false;
  }

  // This can be done together with the construction of the behavior tree,
  // but it is clearer to do it this way.
  CalculateMainIntention(frame);

  SetActionSequences(frame);

  AINFO << "[EUDM/DcpTree] final action_sequences: "
        << frame->eudm_data()->action_sequences_size();
  for (int i = 0; i < frame->eudm_data()->action_sequences_size(); ++i) {
    const auto& seq = frame->eudm_data()->action_sequences(i);
    AINFO << "[EUDM/DcpTree]   seq[" << i << "] main="
          << EudmLatAction_Name(seq.main_lat_action())
          << "/" << EudmLonAction_Name(seq.main_lon_action())
          << " target=" << seq.target_lane_id()
          << " actions=" << seq.dcp_actions_size();
    for (int j = 0; j < seq.dcp_actions_size(); ++j) {
      const auto& act = seq.dcp_actions(j);
      AINFO << "[EUDM/DcpTree]     [" << j << "] "
            << EudmLatAction_Name(act.lat_action()) << "/"
            << EudmLonAction_Name(act.lon_action())
            << " t=" << act.during_time();
    }
  }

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
    // Lane cruise (PLATOON_AUTONOMOUS_FOLLOW_STAGE) defaults to lane keeping; platoon follow
    // keeps the historical platoon-following default.
    ongoing_action_.set_lat_action(
        internal_->planning_status().scenario_status().stage_type() ==
                pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE
            ? EudmLatAction::LANE_KEEPING
            : EudmLatAction::PLATOON_FOLLOWING);
    ongoing_action_.set_during_time(0.0);
    return true;
  }
  
  if (!internal_->planning_status().eudm_status().has_eudm_action_sequence() ||
      internal_->planning_status()
              .eudm_status()
              .eudm_action_sequence()
              .dcp_actions_size() == 0) {
    ADEBUG << "last publishable action sequence is empty";
    return false;
  }

  ActionSequence last_action_sequence =
      internal_->planning_status().eudm_status().eudm_action_sequence();
  last_action_ = last_action_sequence.dcp_actions(1);  //first layer time = 0
  ongoing_action_ = last_action_;
  ongoing_action_.set_during_time(0.0);

  UpdateOngoingAction(frame);

  // 找不到自车车道时保持车道推演不了，剪枝又不动第 0 层，所有序列都会失败、
  // 退成刹停。领航车轨迹还在就改成跟车。
  if (ongoing_action_.lat_action() == EudmLatAction::LANE_KEEPING &&
      frame->ego_lane_id().empty() &&
      frame->GetPlatoonLeaderReferenceLineInfo() != nullptr) {
    AINFO << "[EUDM/DcpTree] ego lane lost, ongoing LANE_KEEPING -> "
             "PLATOON_FOLLOWING";
    ongoing_action_.set_lat_action(EudmLatAction::PLATOON_FOLLOWING);
  }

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

  UpdateLaneChangeStatus(frame);

  // need to refine  判断变道是否完成，更新ongoing_action_
  // if (internal_->planning_status().eudm_status().eudm_action_sequence().has_target_lane_id()) {
  //   std::string lane_id = internal_->planning_status().eudm_status().eudm_action_sequence().target_lane_id();
  //   if (frame->ego_lane_id() == lane_id && 
  //       (ongoing_action_.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
  //        ongoing_action_.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT)) {
  //     ADEBUG << "Lane change complete.";
  //     ongoing_action_.set_lat_action(EudmLatAction::LANE_KEEPING);
  //     ongoing_action_.set_during_time(config_.action_duration()); 
  //     return;
  //   }
  // }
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
      if ((iter->dcp_actions(i - 1).lat_action() == EudmLatAction::PLATOON_FOLLOWING &&
           iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) ||
          (iter->dcp_actions(i - 1).lat_action() == EudmLatAction::PLATOON_FOLLOWING &&
           iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_LEFT)) {
        need_erase = true;
        break;
      }
      if (iter->dcp_actions(i ).lon_action() == EudmLonAction::AGGRESSIVE &&
           iter->dcp_actions(i).lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
        need_erase = true;
        break;
      }
      if (iter->dcp_actions(i ).lon_action() == EudmLonAction::BORROW &&
           iter->dcp_actions(i).lat_action() != EudmLatAction::PLATOON_FOLLOWING) {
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
  bool allow_lanekeep = true;
  CheckAllowLaneChange(frame, &allow_left, &allow_right);
  CheckAllowLaneKeep(frame, &allow_lanekeep);
  AINFO << "[EUDM/DcpTree] Prune: allow_lanekeep=" << allow_lanekeep;

  for (auto iter = action_sequences_.begin(); iter != action_sequences_.end();) {
    bool need_erase = false;
    for (int i = 1; i < iter->dcp_actions_size(); ++i) {
      if ((iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_LEFT &&
           !allow_left) ||
          (iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_CHANGE_RIGHT &&
           !allow_right) ||
          (iter->dcp_actions(i).lat_action() == EudmLatAction::LANE_KEEPING &&
           !allow_lanekeep)) {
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

  // Prune: keep only sequences where the last three layers have the same
  // lateral and longitudinal actions.  With 3 lon × 2 lat = 6 sequences.
  for (auto iter = action_sequences_.begin(); iter != action_sequences_.end();) {
    bool need_erase = false;
    const int n = iter->dcp_actions_size();
    if (n >= 3) {
      const EudmLatAction lat = iter->dcp_actions(n - 1).lat_action();
      const EudmLonAction lon = iter->dcp_actions(n - 1).lon_action();
      for (int i = n - 3; i < n - 1; ++i) {
        if (iter->dcp_actions(i).lat_action() != lat ||
            iter->dcp_actions(i).lon_action() != lon) {
          need_erase = true;
          break;
        }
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

void LaneFollowDcpTree::CheckAllowLaneChange(
    Frame *const frame,
    bool *const allow_left,
    bool *const allow_right)
{
  if (frame->GetLeftReferenceLineInfo() == nullptr)
  {
    *allow_left = false;
  }
  else
  {
    *allow_left = true;
  }

  if (frame->GetRightReferenceLineInfo() == nullptr)
  {
    *allow_right = false;
  }
  else
  {
    *allow_right = true;
  }
  auto scenario_type =
      internal_->planning_status().scenario_status().scenario_type();
  // If there is a platoon leader, only allow lane change to the leader's lane
  if ((scenario_type == pnc::ScenarioType::PLATOON ||
       scenario_type == pnc::ScenarioType::PLATOON_TOLL_GATE))
  {
    auto platoon_leader_ref_line =
        frame->FindReferenceLineInfoById(LeadVehicle::Instance()->lane_id());
    if (platoon_leader_ref_line != nullptr)
    {
      const std::string &leader_lane_id =
          platoon_leader_ref_line->reference_line().id();

      auto left_ref_line = frame->GetLeftReferenceLineInfo();
      if (left_ref_line == nullptr ||
          left_ref_line->reference_line().id() != leader_lane_id)
      {
        *allow_left = false;
      }

      auto right_ref_line = frame->GetRightReferenceLineInfo();
      if (right_ref_line == nullptr ||
          right_ref_line->reference_line().id() != leader_lane_id)
      {
        *allow_right = false;
      }
    }

    // In platoon scenario, respect lead vehicle's lane change direction:
    // if leader changes left → forbid right; if leader changes right → forbid left

    auto lane_change_dir = LeadVehicle::Instance()->lane_change_direction();
    if (lane_change_dir == pnc::TurnSignal::TURN_LEFT)
    {
      *allow_right = false;
    }
    else if (lane_change_dir == pnc::TurnSignal::TURN_RIGHT)
    {
      *allow_left = false;
    }
  }
}

void LaneFollowDcpTree::CheckAllowLaneKeep(
    Frame* const frame,
    bool* const allow_lanekeep) {
  if (frame->ego_lane_id().empty()) {
    *allow_lanekeep = false;
    AINFO << "[EUDM/DcpTree] CheckAllowLaneKeep: ego_lane_id empty";
    return;
  }
  *allow_lanekeep = true;
  AINFO << "[EUDM/DcpTree] CheckAllowLaneKeep: use ego_lane_id="
        << frame->ego_lane_id();

  // 编队时本车道和领航车线分岔（路口转向道、分流），沿本车道走就离队了，
  // 不给这个选项。领航车正常变道只差一个车道宽，不受影响。
  // 没有跟领航车的动作时不删，否则一个序列都不剩。
  constexpr double kMaxDistToLeaderLine = 7.0;  // m，约两个车道宽
  const bool has_platoon_following =
      std::find(lat_actions_.begin(), lat_actions_.end(),
                EudmLatAction::PLATOON_FOLLOWING) != lat_actions_.end();
  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON ||
      !has_platoon_following) {
    return;
  }
  const double dist = MaxDistToLeaderLine(frame);
  if (dist > kMaxDistToLeaderLine) {
    *allow_lanekeep = false;
    AINFO << "[EUDM/DcpTree] CheckAllowLaneKeep: ego lane "
          << frame->ego_lane_id() << " is " << dist
          << "m off leader line, no lane keeping";
  }
}

double LaneFollowDcpTree::MaxDistToLeaderLine(Frame* const frame) {
  constexpr double kHorizon = 6.0;        // s，EUDM 推演时长
  constexpr double kMinLookAhead = 30.0;  // m
  constexpr double kStep = 2.0;           // m
  const auto leader_ref = frame->GetPlatoonLeaderReferenceLineInfo();
  const auto ego_ref = frame->FindReferenceLineInfoById(frame->ego_lane_id());
  if (leader_ref == nullptr || ego_ref == nullptr) {
    return 0.0;
  }
  const auto& leader_line = leader_ref->reference_line();
  const auto& ego_line = ego_ref->reference_line();
  const auto& start = frame->planning_start_point();
  pnc::SLPoint start_sl;
  if (!ego_line.XYToSL(
          pnc::Vec2d(start.path_point().x(), start.path_point().y()),
          &start_sl)) {
    return 0.0;
  }
  const double end_s =
      std::min(ego_line.length(),
               start_sl.s() + std::max(kMinLookAhead, start.v() * kHorizon));
  double max_dist = 0.0;
  for (double s = std::max(0.0, start_sl.s()); s <= end_s; s += kStep) {
    const auto pt = ego_line.GetReferencePoint(s);
    pnc::SLPoint sl;
    // 投到领航车线两端以外的点不算，那段没有线可比。
    if (!leader_line.XYToSL(pnc::Vec2d(pt.x(), pt.y()), &sl) ||
        sl.s() < 0.0 || sl.s() > leader_line.length()) {
      continue;
    }
    max_dist = std::max(max_dist, std::fabs(sl.l()));
  }
  return max_dist;
}

void LaneFollowDcpTree::CalculateMainIntention(
    Frame* const frame) {
  for (auto iter = action_sequences_.begin(); iter != action_sequences_.end(); ++iter) {
    bool lane_change = false;
    // Layer 0 is the ongoing action and is never simulated by the forward
    // simulation (which starts from layer 1), so the main intention of a
    // sequence is defined by the second layer (index 1) and the layers after
    // it.  Scanning from layer 0 would let the ongoing action override the
    // sequence identity (e.g. a sequence that switches to LANE_KEEPING at
    // layer 1 would still be labelled PLATOON_FOLLOWING).
    for (int i = 1; i < iter->dcp_actions_size(); ++i) {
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
      } else if (iter->dcp_actions(i).lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
        auto leader_ref = frame->GetPlatoonLeaderReferenceLineInfo();
        if (leader_ref != nullptr) {
          iter->set_target_lane_id(leader_ref->reference_line().id());
        }
        iter->set_main_lon_action(iter->dcp_actions(i).lon_action());
        iter->set_main_lat_action(EudmLatAction::PLATOON_FOLLOWING);
        lane_change = true;
        break;
      }
    }
    if (!lane_change) {
      // Keep main_lat_action / main_lon_action consistent with the second
      // layer (index 1); fall back to layer 0 only if it does not exist.
      const int main_idx = iter->dcp_actions_size() > 1 ? 1 : 0;
      iter->set_target_lane_id(frame->ego_lane_id());
      iter->set_main_lon_action(iter->dcp_actions(main_idx).lon_action());
      iter->set_main_lat_action(EudmLatAction::LANE_KEEPING);
    }
  }
}

void LaneFollowDcpTree::SetLaneChangeStatus(
    EudmLaneChangeStatus::Status status,
    std::shared_ptr<ReferenceLineInfo> const pre_ref_line_info,
    std::shared_ptr<ReferenceLineInfo> const target_ref_line_info) {
  auto* lane_change_status = internal_->mutable_planning_status()
                                 ->mutable_eudm_status()
                                 ->mutable_eudm_lane_change_statue();

  lane_change_status->set_status(status);
  lane_change_status->set_pre_lane_id(pre_ref_line_info->reference_line().id());
  lane_change_status->set_pre_lane_order(
      static_cast<int>(pre_ref_line_info->reference_line().lane_order()));
  lane_change_status->set_target_lane_id(
      target_ref_line_info->reference_line().id());
  lane_change_status->set_target_lane_order(
      static_cast<int>(target_ref_line_info->reference_line().lane_order()));
}

bool LaneFollowDcpTree::UpdateLaneChangeStatus(Frame* const frame) {
  EudmLatAction last_lat_action = last_action_.lat_action();
  EudmLatAction ongoing_lat_action = ongoing_action_.lat_action();
  auto* lane_change_status = internal_->mutable_planning_status()
                                 ->mutable_eudm_status()
                                 ->mutable_eudm_lane_change_statue();
  
  auto cur_ref_line_info = frame->GetCurrentReferenceLineInfo();
  if (cur_ref_line_info == nullptr) {
    return false;
  }

  if (last_lat_action == EudmLatAction::LANE_KEEPING ||
      last_lat_action == EudmLatAction::PLATOON_FOLLOWING) {
    if (ongoing_lat_action == EudmLatAction::LANE_CHANGE_LEFT) {
      auto left_ref_line_info = frame->GetLeftReferenceLineInfo();
      if (left_ref_line_info == nullptr) {
        return false;
      }
      SetLaneChangeStatus(EudmLaneChangeStatus::LANE_CHANGE_LEFT,
                          cur_ref_line_info, left_ref_line_info);
    } else if (ongoing_lat_action == EudmLatAction::LANE_CHANGE_RIGHT) {
      auto right_ref_line_info = frame->GetRightReferenceLineInfo();
      if (right_ref_line_info == nullptr) {
        return false;
      }
      SetLaneChangeStatus(EudmLaneChangeStatus::LANE_CHANGE_RIGHT,
                          cur_ref_line_info, right_ref_line_info);
    }
    return true;
  }

  if ((last_lat_action == EudmLatAction::LANE_CHANGE_LEFT ||
       last_lat_action == EudmLatAction::LANE_CHANGE_RIGHT) &&
      (ongoing_lat_action == EudmLatAction::LANE_KEEPING ||
       ongoing_lat_action == EudmLatAction::PLATOON_FOLLOWING)) {
    SetLaneChangeStatus(EudmLaneChangeStatus::LANE_KEEP, cur_ref_line_info,
                        cur_ref_line_info);
    return true;
  }

  if ((ongoing_lat_action == EudmLatAction::LANE_CHANGE_LEFT ||
       ongoing_lat_action == EudmLatAction::LANE_CHANGE_RIGHT) &&
      (lane_change_status->status() == EudmLaneChangeStatus::LANE_CHANGE_LEFT ||
       lane_change_status->status() ==
           EudmLaneChangeStatus::LANE_CHANGE_RIGHT)) {
    if (CheckLaneChangingCompletion(frame)) {
      ADEBUG << "Lane change complete.";
      ongoing_action_.set_lat_action(EudmLatAction::LANE_KEEPING);
      ongoing_action_.set_during_time(config_.action_duration());
      SetLaneChangeStatus(EudmLaneChangeStatus::LANE_KEEP, cur_ref_line_info,
                          cur_ref_line_info);
    }
  }

  return true;
}

bool LaneFollowDcpTree::CheckLaneChangingCompletion(Frame* const frame) {
  auto* eudm_lane_change_status = internal_->mutable_planning_status()
                                      ->mutable_eudm_status()
                                      ->mutable_eudm_lane_change_statue();
  if (eudm_lane_change_status->status() == EudmLaneChangeStatus::LANE_KEEP) {
    return true;
  }
  if (ongoing_action_.lat_action() == EudmLatAction::LANE_KEEPING ||
      ongoing_action_.lat_action() == EudmLatAction::NUDGE) {
    return true;
  }

  auto pre_ref_line_info =
      frame->FindReferenceLineInfoById(eudm_lane_change_status->pre_lane_id());
  auto target_ref_line_info = frame->FindReferenceLineInfoById(
      eudm_lane_change_status->target_lane_id());
  if (pre_ref_line_info == nullptr || target_ref_line_info == nullptr) {
    pre_ref_line_info = frame->FindReferenceLineInfoByOrder(
        eudm_lane_change_status->pre_lane_order());
    target_ref_line_info = frame->FindReferenceLineInfoByOrder(
        eudm_lane_change_status->target_lane_order());
  }
  if (pre_ref_line_info == nullptr || target_ref_line_info == nullptr) {
    return true;
  }

  pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                      frame->planning_start_point().path_point().y()};
  pnc::SLPoint truck_sl_pre_lane, truck_sl_target_lane;
  if (!pre_ref_line_info->reference_line().XYToSL(truck_xy,
                                                  &truck_sl_pre_lane) ||
      !target_ref_line_info->reference_line().XYToSL(truck_xy,
                                                    &truck_sl_target_lane)) {
    return true;
  }
  double changing_percentage =
      std::fabs(truck_sl_pre_lane.l()) /
      (std::fabs(truck_sl_pre_lane.l()) + std::fabs(truck_sl_target_lane.l()));
  constexpr double changing_completion_threshold = 0.6;
  ADEBUG << "changing_percentage: " << changing_percentage
         << ", threshold: " << changing_completion_threshold;
  if (changing_percentage > changing_completion_threshold) {
    return true;
  }

 return false;
}

}  // namespace planning
}  // namespace deepway