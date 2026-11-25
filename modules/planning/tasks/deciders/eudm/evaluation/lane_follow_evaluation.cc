/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/logger/logger.h"
#include "common/planning_gflags/planning_gflags.h"
#include "tasks/deciders/eudm/evaluation/lane_follow_evaluation.h"
#include "tasks/deciders/eudm/rss_checker/rss_checker.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/truck_helper.h"
#include "platoon/platoon_instruction.h"
#include "platoon/lead_vehicle.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"


namespace deepway {
namespace planning {

LaneFollowEvaluation::LaneFollowEvaluation(
    const EvaluationConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : Evaluation(config, internal) {}

bool LaneFollowEvaluation::Evaluate(Frame* const frame) {

  if (!CalculateCosts(frame)) {
    AERROR << "Failed to calculate costs";
    return false;
  }

  SortSimulatedFutures(frame);

  SelectOptimalFuture(frame);

  // Print sorted futures with cost breakdown
  const auto& eudm_data = *frame->eudm_data();
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM] ===== Sorted futures (by cost, ascending) =====";
  }
  for (int i = 0; i < eudm_data.simulated_futures_size(); ++i) {
    const auto& future = eudm_data.simulated_futures(i);
    const auto& seq = future.action_sequence();

    // Build action sequence string
    std::string seq_str;
    for (int k = 0; k < seq.dcp_actions_size(); ++k) {
      if (k > 0) seq_str += " -> ";
      const auto& act = seq.dcp_actions(k);
      seq_str += EudmLatAction_Name(act.lat_action());
      seq_str += "/";
      seq_str += EudmLonAction_Name(act.lon_action());
    }

    // Get cost breakdown from first scenario
    double eff = 0, saf = 0, nav = 0, pla = 0, beh = 0;
    if (future.realized_scenarios_size() > 0) {
      double dummy_cost;
      CalculateOneScenarioCost(future.realized_scenarios(0), seq,
                               &dummy_cost, frame, &eff, &saf, &nav, &pla, &beh);
    }

    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM]   [" << i << "] "
      << " target_lane=" << seq.target_lane_id()
      << " cost=" << future.cost()
      << " eff=" << eff << " saf=" << saf << " nav=" << nav
      << " pla=" << pla << " beh=" << beh
      << " seq=[" << seq_str << "]";
    }
  }

  return true;
}

bool LaneFollowEvaluation::CalculateCosts(Frame* const frame) {
  auto* eudm_data = frame->mutable_eudm_data();

  for (int i = 0; i < eudm_data->simulated_futures_size(); ++i) {
    Future* future = eudm_data->mutable_simulated_futures(i);
    const ActionSequence& action_sequence = future->action_sequence();

    double total_cost = 0.0;
    double total_prob = 0.0;

    for (int j = 0; j < future->realized_scenarios_size(); ++j) {
      double scenario_cost = 0.0;
      const EudmScenario& scenario = future->realized_scenarios(j);
      if (!CalculateOneScenarioCost(scenario, action_sequence,
                                    &scenario_cost, frame)) {

        scenario_cost = std::numeric_limits<double>::infinity();
      }
      total_cost += scenario_cost * scenario.probability();
      total_prob += scenario.probability();
    }

    // Normalize by total probability
    if (total_prob > 1e-6) {
      total_cost /= total_prob;
    } else {
      total_cost = std::numeric_limits<double>::infinity();
    }

    future->set_cost(total_cost);

    std::string seq_str;
    for (int k = 0; k < action_sequence.dcp_actions_size(); ++k) {
      if (k > 0) seq_str += " -> ";
      const auto& act = action_sequence.dcp_actions(k);
      seq_str += EudmLatAction_Name(act.lat_action());
      seq_str += "/";
      seq_str += EudmLonAction_Name(act.lon_action());
    }
  }

  return true;
}

void LaneFollowEvaluation::GetActionLayerTime(
    const ActionSequence& action_sequence,
    std::vector<double>* const layer_time) {
  layer_time->clear();
  for (int i = 0; i < action_sequence.dcp_actions_size(); ++i) {
    if (i == 0) {
      layer_time->emplace_back(action_sequence.dcp_actions(i).during_time());
    } else {
      layer_time->emplace_back((*layer_time)[i - 1] +
                                action_sequence.dcp_actions(i).during_time());
    }
  }
}

bool LaneFollowEvaluation::CalculateOneScenarioCost(
    const EudmScenario& scenario, const ActionSequence& action_sequence,
    double* const cost,
    Frame* const frame,
    double* efficiency_cost_out,
    double* safety_cost_out,
    double* navigation_cost_out,
    double* platoon_cost_out,
    double* behavior_cost_out) {
  std::vector<double> action_layer_time;
  GetActionLayerTime(action_sequence, &action_layer_time);

  // efficiency cost
  double efficiency_cost = 0.0;
  if (!CalculateEfficiencyCost(scenario, action_layer_time,
                               &efficiency_cost)) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM] CalculateOneScenarioCost FAILED: efficiency, lat="
      << EudmLatAction_Name(action_sequence.main_lat_action());
    }
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // safety cost
  double safety_cost = 0.0;
  if (!CalculateSafetyCost(scenario, action_layer_time,
                           &safety_cost)) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM] CalculateOneScenarioCost FAILED: safety, lat="
      << EudmLatAction_Name(action_sequence.main_lat_action());
    }
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // navigation cost
  double navigation_cost = 0.0;
  if (!CalculateNavigationCost(action_sequence, action_layer_time,
                               &navigation_cost)) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM] CalculateOneScenarioCost FAILED: navigation, lat="
      << EudmLatAction_Name(action_sequence.main_lat_action());
    }
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // platoon cost
  double platoon_cost = 0.0;
  if (!CalculatePlatoonCost(scenario, action_sequence, action_layer_time,
                            &platoon_cost, frame)) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM] CalculateOneScenarioCost FAILED: platoon, lat="
      << EudmLatAction_Name(action_sequence.main_lat_action());
    }
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // behavior cost
  double behavior_cost = 0.0;
  if (!CalculateBehaviorCost(scenario, action_sequence, action_layer_time,
                              &behavior_cost)) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM] CalculateOneScenarioCost FAILED: behavior, lat="
      << EudmLatAction_Name(action_sequence.main_lat_action());
    }
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // Total cost = efficiency + safety + navigation + platoon + behavior
  // Weighted by action duration, consistent with EudmPlanner::CostFunction
  double total_duration = 0.0;
  if (!action_layer_time.empty()) {
    total_duration = action_layer_time.back();
  }
  *cost = (efficiency_cost + safety_cost + navigation_cost + platoon_cost +
           behavior_cost) *
          total_duration;

  if (efficiency_cost_out) *efficiency_cost_out = efficiency_cost;
  if (safety_cost_out) *safety_cost_out = safety_cost;
  if (navigation_cost_out) *navigation_cost_out = navigation_cost;
  if (platoon_cost_out) *platoon_cost_out = platoon_cost;
  if (behavior_cost_out) *behavior_cost_out = behavior_cost;

  return true;
}

bool LaneFollowEvaluation::CalculateEfficiencyCost(
  const EudmScenario& scenario,std::vector<double> layer_time,
    double* const efficiency_cost) {
  constexpr double kEgoLackSpeedToDesiredSpeedWeight = 0.05;
  constexpr double kEgoOverSpeedToDesiredSpeedWeight = 0.03;
  constexpr double kEgoDesiredSpeedTolerateGap = 1.0;
  constexpr double kEgoBehindLeadSpeedThreshold = 0.5;
  constexpr double kEgoBehindLeadSpeedUnitCost = 0.1;

  const auto& ego_trajectory = scenario.ego_trajectory();
  if (ego_trajectory.empty()) {
    return false;
  }
  int layer_index = 0;
  double initial_time = ego_trajectory[0].relative_time();
  double desired_v = PlatoonInstruction::Instance()->command().target_speed();

  for (int i = 0; i < static_cast<int>(ego_trajectory.size()); ++i) {
    const auto& pt = ego_trajectory[i];
    if (layer_index >= static_cast<int>(layer_time.size())) {
      break;
    }
    if (pt.relative_time() - initial_time < layer_time[layer_index]) {
      continue;
    }
    layer_index++;
    double ego_v = pt.v();

      // Speed deviation from desired (consistent with EudmPlanner::CostFunction)
    if (ego_v < desired_v) {
      double added_cost =
        kEgoLackSpeedToDesiredSpeedWeight * std::fabs(ego_v - desired_v);
      *efficiency_cost += added_cost;
    } else if (ego_v > desired_v + kEgoDesiredSpeedTolerateGap) {
      double added_cost =
        kEgoOverSpeedToDesiredSpeedWeight *
        std::fabs(ego_v - desired_v - kEgoDesiredSpeedTolerateGap);
      *efficiency_cost += added_cost;
    }

    double leading_v = 100.0;
    std::string leading_id;
    if (LeadVehicle::Instance()->is_valided() &&
        LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
      leading_id = LeadVehicle::Instance()->obstacle_ptr()->id();
      for (const auto& obstacle : scenario.key_obstacles()) {
        if (obstacle.id() == leading_id &&
            i < obstacle.trajectory_size()) {
          leading_v = obstacle.trajectory(i).v();
          break;
        }
      }
    }

    if((leading_v < 100.0) &&
        leading_v - ego_v > kEgoBehindLeadSpeedThreshold) {
      const double speed_gap = leading_v - ego_v;
      const double added_cost =
          kEgoBehindLeadSpeedUnitCost *
          (speed_gap - kEgoBehindLeadSpeedThreshold);
      *efficiency_cost += added_cost;
    }
  }
  return true;
}

bool LaneFollowEvaluation::CalculateSafetyCost(
  const EudmScenario& scenario, std::vector<double> layer_time,
    double* const safety_cost) {
  constexpr double kObstInflatedLength = 0.5;
  constexpr double kObstInflatedWidth = 0.2;
  // RSS-like safety cost: proportional to inverse distance * relative velocity
  // Consistent with EudmPlanner::CostFunction::EvaluateSafetyStatus
  constexpr double kSafetyDistanceWeight = 10.0;
  constexpr double kSafetyVelocityWeight = 1.0;
  constexpr double kMinSafetyDistance = 1.0;

  const auto& ego_traj = scenario.ego_trajectory();
  if (ego_traj.empty()) {
    return false;
  }
  int layer_index = 0;
  double initial_time = ego_traj[0].relative_time();
  for (int i = 0; i < static_cast<int>(ego_traj.size()); ++i) {
    const CandidateTrajectoryPoint& ego_pt = ego_traj[i];
    bool check_distance = false;
    if (layer_index < static_cast<int>(layer_time.size()) &&
        ego_pt.relative_time() - initial_time >= layer_time[layer_index]) {
      check_distance = true;
      layer_index++;
    }

    pnc::Box2d ego_box =
        pnc::TruckStateProvider::is_trailer_jointed()
            ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
            : pnc::TruckHelper::TractorBox(ego_pt.path_point());

    for (const KeyObstacle& obst : scenario.key_obstacles()) {
      const auto& obst_traj = obst.trajectory();
      if (obst_traj.size() != ego_traj.size()) {
        ADEBUG << "obstacle traj size is not equal to ego";
        return false;
      }
      const CandidateTrajectoryPoint& obst_pt = obst_traj[i];
      pnc::Box2d obst_box(obst_pt.path_point().x(),
                          obst_pt.path_point().y(),
                          obst_pt.path_point().theta(),
                          obst.obstacle().length() - kObstInflatedLength,
                          obst.obstacle().width() - kObstInflatedWidth);

      // Collision check: inflated box overlap → infinite cost
      if (i <= 20 && ego_box.IsOverlap(obst_box)) {
        *safety_cost = 0.5;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/PlatoonCost] safety_cost=20";
        }
        return true;
      }

      // RSS-based safety check for every state (consistent with
      // EudmPlanner::CostFunction::EvaluateSafetyStatus)
      // {
      //   RssChecker::RssFrenetState ego_fs, other_fs;
      //   double dx = ego_pt.path_point().x() - obst_pt.path_point().x();
      //   double dy = ego_pt.path_point().y() - obst_pt.path_point().y();
      //   double ego_heading = ego_pt.path_point().theta();
      //   double longi_dist =
      //       dx * std::cos(ego_heading) + dy * std::sin(ego_heading);
      //   double lat_dist =
      //       -dx * std::sin(ego_heading) + dy * std::cos(ego_heading);
      //   ego_fs.s = 0.0;
      //   ego_fs.v_s = ego_pt.v();
      //   ego_fs.d = 0.0;
      //   ego_fs.v_d = 0.0;
      //   other_fs.s = longi_dist;
      //   other_fs.v_s = obst_pt.v();
      //   other_fs.d = lat_dist;
      //   other_fs.v_d = 0.0;

      //   RssChecker::RssVehicleParams ego_vp, other_vp;
      //   const auto& truck_config =
      //       pnc::TruckConfigProvider::GetConfig().tractor_config();
      //   ego_vp.length = truck_config.length();
      //   ego_vp.width = truck_config.width();
      //   ego_vp.d_cr = truck_config.wheel_base() * 0.5;
      //   other_vp.length = obst.obstacle().length();
      //   other_vp.width = obst.obstacle().width();
      //   other_vp.d_cr = other_vp.length * 0.5;

      //   RssChecker::RssConfig rss_config;
      //   bool is_rss_safe = true;
      //   RssChecker::LongitudinalViolateType lon_type;
      //   double rss_vel_low = 0.0, rss_vel_up = 0.0;
      //   RssChecker::RssCheck(ego_fs, other_fs, ego_vp, other_vp, rss_config,
      //                        &is_rss_safe, &lon_type, &rss_vel_low,
      //                        &rss_vel_up);
      //   if (!is_rss_safe) {
      //     constexpr double kRssOverSpeedLinearCoeff = 0.1;
      //     constexpr double kRssOverSpeedPowerCoeff = 0.01;
      //     constexpr double kRssLackSpeedLinearCoeff = 0.1;
      //     constexpr double kRssLackSpeedPowerCoeff = 0.01;
      //     if (lon_type == RssChecker::LongitudinalViolateType::TooFast) {
      //       *safety_cost +=
      //           kRssOverSpeedLinearCoeff * ego_pt.v() *
      //           std::pow(10.0,
      //                    kRssOverSpeedPowerCoeff *
      //                        std::fabs(ego_pt.v() - rss_vel_up));
      //     } else if (lon_type ==
      //                RssChecker::LongitudinalViolateType::TooSlow) {
      //       *safety_cost +=
      //           kRssLackSpeedLinearCoeff * ego_pt.v() *
      //           std::pow(10.0,
      //                    kRssLackSpeedPowerCoeff *
      //                        std::fabs(ego_pt.v() - rss_vel_low));
      //     }
      //   }
      // }

      if (!check_distance) {
        continue;
      }

      // // Compute distance and relative velocity cost (RSS-like)
      // double dx = ego_pt.path_point().x() - obst_pt.path_point().x();
      // double dy = ego_pt.path_point().y() - obst_pt.path_point().y();
      // double dist = std::hypot(dx, dy);

      // // Project into longitudinal direction (ego heading)
      // double ego_heading = ego_pt.path_point().theta();
      // double longi_dist =
      //     dx * std::cos(ego_heading) + dy * std::sin(ego_heading);
    }
  }

  return true;
}

bool LaneFollowEvaluation::CalculateNavigationCost(
    const ActionSequence& action_sequence,
    std::vector<double> layer_time, double* const navigation_cost) {
  constexpr double kLaneChangeLeftUnitCost = 3.0;
  constexpr double kLaneChangeRightUnitCost = 3.0;

  *navigation_cost = 0.0;

  // Use the 2nd and 3rd actions (index 1 and 2) instead of main_lat_action
  const bool mode_is_lane_cruise = internal_->planning_status().scenario_status().stage_type() ==
                              pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE;
  const int actions_size = action_sequence.dcp_actions_size();
  for (int idx = 1; idx < actions_size && idx <= 3; ++idx) {
    EudmLatAction lat = action_sequence.dcp_actions(idx).lat_action();
    if (lat == EudmLatAction::LANE_CHANGE_LEFT) {
      *navigation_cost += kLaneChangeLeftUnitCost;
    } else if (lat == EudmLatAction::LANE_CHANGE_RIGHT) {
      *navigation_cost += kLaneChangeRightUnitCost;
    } else if (lat == EudmLatAction::PLATOON_FOLLOWING) {
      *navigation_cost += mode_is_lane_cruise ? 0.1 : 0.0;
    } else if (lat == EudmLatAction::LANE_KEEPING) {
      *navigation_cost += mode_is_lane_cruise ? 0.0 : 0.1;
    }
  }

  return true;
}

bool LaneFollowEvaluation::CalculatePlatoonCost(
    const EudmScenario& scenario, const ActionSequence& action_sequence,
    std::vector<double> layer_time, double* const platoon_cost,
    Frame* const frame) {
  *platoon_cost = 0.0;

  // Find the platoon leader from key obstacles using LeadVehicle singleton
  const KeyObstacle* leader = nullptr;
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (const auto& obst : scenario.key_obstacles()) {
      if (obst.id() == lead_id) {
        leader = &obst;
        break;
      }
    }
  }

  if (leader == nullptr) {
    return true;  // No leader, no platoon cost
  }

  const auto& ego_trajectory = scenario.ego_trajectory();
  if (ego_trajectory.empty()) {
    return false;
  }

  constexpr double kLaneMatchReward = -2.0;       // Negative = reward for matching
  constexpr double kLongitudinalWeight = 0.1;      // Penalty per meter deviation
  constexpr double kLateralWeight = 0.2;           // Penalty per meter lateral deviation
  constexpr double kDesiredLongitudinalGap = 15.0; // Desired following distance
  constexpr double kLaneKeepOnWrongLanePenalty = 2.0;
  constexpr double kCruiseSameLaneLaneKeepReward = -1.0;  // per LK layer, negative = reward

  // 1a. Lane match: reward when the sequence target lane is the leader's lane or the platoon
  //     leader reference line (9999).
  std::string platoon_ref_line_id;
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    platoon_ref_line_id = platoon_ref_line->reference_line().id();
  }

  // Lane-cruise same-lane state, shared by the 1a match suppression and the 1d LK reward.
  // Same-lane mirrors CheckPlatoonInSameLane: empty/equal lane ids or topologically overlapping
  // (topology-based, robust to leader target_lane_id resolution jitter).
  const bool mode_is_lane_cruise = internal_->planning_status().scenario_status().stage_type() ==
                                   pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE;
  const std::string leader_lane_id = LeadVehicle::Instance()->lane_id();
  const std::string ego_lane_id = frame->ego_lane_id();
  bool cruise_same_lane = false;
  if (mode_is_lane_cruise && LeadVehicle::Instance()->is_valided()) {
    cruise_same_lane = leader_lane_id.empty() || leader_lane_id == ego_lane_id;
    if (!cruise_same_lane && !ego_lane_id.empty()) {
      cruise_same_lane = RoadTopologyHelper::Instance()->IsOverlap(
                         leader_lane_id, ego_lane_id);
    }
  }

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/PlatoonCost] leader->target_lane_id="
    << leader->target_lane_id()
    << " action_seq.target_lane_id=" << action_sequence.target_lane_id()
    << " platoon_ref_line_id=" << platoon_ref_line_id;
  }

  // The 9999 match is PF-only (LK targets a map lane), hence a PF bias; suppressed when cruising
  // same-lane so the 1d reward decides the preference. Platoon follow and the cruise different-lane
  // (follow-the-leader) case are unchanged.
  const bool match_via_leader_lane = action_sequence.target_lane_id() == leader->target_lane_id();
  const bool match_via_platoon_ref = platoon_ref_line != nullptr &&
                                     action_sequence.target_lane_id() == platoon_ref_line_id &&
                                     !(mode_is_lane_cruise && cruise_same_lane);
  if (match_via_leader_lane || match_via_platoon_ref) {
    *platoon_cost += kLaneMatchReward;
  }

  // 1b. Lane keep penalty: if ego is on a different lane from the leader,
  //     lane keeping is a bad choice (should change lane to follow leader).
  {
    if (platoon_ref_line != nullptr) {
      // Judge by the lane LK keeps (frame's ego lane). The nearest lane flips
      // to the leader's lane past mid lane change while LK still targets the
      // old lane, dropping this penalty and cancelling the change (L4-45312).
      std::string ego_lane_id = frame->ego_lane_id();
      if (ego_lane_id.empty() || ego_lane_id == platoon_ref_line_id) {
        // Fall back to ego's nearest lane (excluding platoon leader ref line)
        ego_lane_id.clear();
        pnc::Vec2d ego_xy(ego_trajectory[0].path_point().x(),
                          ego_trajectory[0].path_point().y());
        double min_dis = std::numeric_limits<double>::max();
        pnc::SLPoint ego_sl;
        for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
          if (ref_line_info->reference_line().id() == platoon_ref_line_id) continue;
          if (!ref_line_info->reference_line().XYToSL(ego_xy, &ego_sl)) continue;
          if (std::fabs(ego_sl.l()) < min_dis) {
            min_dis = std::fabs(ego_sl.l());
            ego_lane_id = ref_line_info->reference_line().id();
          }
        }
      }
      if (!ego_lane_id.empty() &&
          ego_lane_id != leader->target_lane_id()) {
        // Ego is on a different lane from the leader → penalize each
        // lane-keeping layer, since staying on the wrong lane is bad.
        for (const auto& action : action_sequence.dcp_actions()) {
          if (action.lat_action() == EudmLatAction::LANE_KEEPING) {
            *platoon_cost += kLaneKeepOnWrongLanePenalty;
          }
        }
      }
    }
  }

  // 1c. Leader cutting into the ego lane: latch while the leader is outside the ego lane and
  //     moving in (l>0 + TURN_RIGHT, or l<0 + TURN_LEFT on the ego reference line), and reward LK
  //     to stay put and merge later. Unlock once the leader's whole box is fully inside the ego lane.
  {
    static bool leader_changing_to_ego_lane_ = false;
    static int leader_changing_direction_ = 0;  // 1=right, -1=left, 0=none
    const std::string ego_lane_id = frame->ego_lane_id();
    auto ego_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
    if (LeadVehicle::Instance()->is_valided() &&
        LeadVehicle::Instance()->obstacle_ptr() != nullptr &&
        ego_ref_line != nullptr) {
      const double lane_half_width =
          ego_ref_line->reference_line().lane_width() * 0.5;
      // Leader's bounding box on the ego's reference line.
      const auto& pov =
          LeadVehicle::Instance()->obstacle_ptr()->perception_obstacle();
      pnc::Box2d lead_box(pov.position().x(), pov.position().y(),
                          pov.heading(), pov.length(), pov.width());
      SLBoundary lead_sl_boundary;
      if (ego_ref_line->reference_line().GetSLBoundary(
              lead_box, &lead_sl_boundary)) {
        const double lead_l =
            (lead_sl_boundary.start_l() + lead_sl_boundary.end_l()) * 0.5;
        const pnc::TurnSignal lc_dir =
            LeadVehicle::Instance()->lane_change_direction();
        // Also check the lead vehicle's heading points toward the ego lane.
        constexpr double kHeadingThreshold = 2.0 * M_PI / 180.0;
        pnc::SLPoint lead_center_sl;
        const pnc::Vec2d lead_xy(pov.position().x(), pov.position().y());
        bool heading_ok = false;
        if (ego_ref_line->reference_line().XYToSL(lead_xy, &lead_center_sl)) {
          const double ref_heading =
              ego_ref_line->reference_line()
                  .GetReferencePoint(lead_center_sl.s())
                  .theta();
          const double hdiff =
              pnc::NormalizeAngle(pov.heading() - ref_heading);
          heading_ok =
              (lead_l > 0.25 && hdiff < -kHeadingThreshold) ||
              (lead_l < -0.25 && hdiff > kHeadingThreshold);
        }
        const bool moving_toward_ego_lane =
            ((lc_dir == pnc::TurnSignal::TURN_RIGHT && lead_l > 0.25) ||
             (lc_dir == pnc::TurnSignal::TURN_LEFT && lead_l < -0.25)) &&
            heading_ok;
        // Lock: leader still beyond half the lane width from the ego lane
        // center while moving toward the ego lane.
        const bool outside_ego_lane = std::fabs(lead_l) > lane_half_width + pov.width() * 0.4;
        // Unlock: the leader's whole box is inside the ego lane.
        const bool fully_in_ego_lane =
            (lead_sl_boundary.start_l() >= -lane_half_width &&
            lead_sl_boundary.end_l() <= lane_half_width) || 
            (leader_changing_direction_ == 1 && lead_sl_boundary.end_l() <= lane_half_width ) || 
            (leader_changing_direction_ == -1 && lead_sl_boundary.start_l() >= -lane_half_width);
        const bool leader_cancel_lc = (lc_dir == pnc::TurnSignal::TURN_NONE) && 
            std::fabs(lead_l) > lane_half_width + pov.width() / 2;
        pnc::Vec2d ego_xy(ego_trajectory[0].path_point().x(),
                        ego_trajectory[0].path_point().y());
        bool ego_near_platoon_ref_line = false;
        pnc::SLPoint ego_sl;
        if (platoon_ref_line != nullptr &&
            platoon_ref_line->reference_line().XYToSL(ego_xy, &ego_sl)) {
          if (std::fabs(ego_sl.l()) < 0.5) {
            ego_near_platoon_ref_line = true;
          } else {
            ego_near_platoon_ref_line = false;
          }
        } else {
          ego_near_platoon_ref_line = true;
        }
        // Check if the ego is within its own lane (lateral projection within
        // half lane width on the ego reference line).
        pnc::SLPoint ego_sl_on_ego;
        bool ego_in_own_lane = false;
        if (ego_ref_line->reference_line().XYToSL(ego_xy, &ego_sl_on_ego)) {
          ego_in_own_lane = std::fabs(ego_sl_on_ego.l()) < lane_half_width - 1.0;
        }
        if ((moving_toward_ego_lane && outside_ego_lane && ego_in_own_lane) || leader_changing_to_ego_lane_) {
          leader_changing_to_ego_lane_ = true;
          if (lc_dir == pnc::TurnSignal::TURN_RIGHT) {
            leader_changing_direction_ = 1;
          } else if (lc_dir == pnc::TurnSignal::TURN_LEFT) {
            leader_changing_direction_ = -1;
          }
        }
        if ((fully_in_ego_lane && ego_near_platoon_ref_line) || leader_cancel_lc) {
          leader_changing_to_ego_lane_ = false;
          leader_changing_direction_ = 0;
        }
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/PlatoonCost] leader cut-in latch update: lead_l="
          << lead_l << " l=[" << lead_sl_boundary.start_l() << ","
          << lead_sl_boundary.end_l()
          << "] half_width=" << lane_half_width
          << " lc_dir=" << static_cast<int>(lc_dir)
          << " outside=" << outside_ego_lane
          << "moving_toward_ego_lane=" << moving_toward_ego_lane
          << "ego_in_own_lane=" << ego_in_own_lane
          << " fully_in=" << fully_in_ego_lane
          << " latched=" << leader_changing_to_ego_lane_
          << " leader_cancel_lc=" << leader_cancel_lc;
        }
      }
      if (leader_changing_to_ego_lane_) {
        constexpr double kLaneKeepOnLeaderCutInReward = -4.7;
        for (const auto& action : action_sequence.dcp_actions()) {
          if (action.lat_action() == EudmLatAction::LANE_KEEPING && action.lon_action() == EudmLonAction::MODERATE) {
            *platoon_cost += kLaneKeepOnLeaderCutInReward;
          }
        }
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/PlatoonCost] leader lane-changing into ego lane "
          << "(latched), reward LK, ego_lane_id=" << ego_lane_id;
        }
      }
    }
  }

  // 1d. Cruise same-lane LK preference: a small per-LK-layer reward gives LANE_KEEPING soft
  //     priority over PLATOON_FOLLOWING (PF can still outbid on safety/efficiency). Stops once the
  //     leader leaves the lane, letting 1b + the restored PF match switch back to following it.
  if (mode_is_lane_cruise && cruise_same_lane) {
    for (const auto& action : action_sequence.dcp_actions()) {
      if (action.lat_action() == EudmLatAction::LANE_KEEPING) {
        *platoon_cost += kCruiseSameLaneLaneKeepReward;
      }
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/PlatoonCost] lane-cruise same-lane, reward LK ego_lane="
            << ego_lane_id << " leader_lane=" << leader_lane_id;
    }
  }

  // 2. Distance deviation: penalize longitudinal and lateral gap from leader
  int layer_index = 0;
  double initial_time = ego_trajectory[0].relative_time();
  const auto& leader_traj = leader->trajectory();

  // for (int i = 0; i < static_cast<int>(ego_trajectory.size()); ++i) {
  //   const auto& ego_pt = ego_trajectory[i];
  //   if (layer_index >= static_cast<int>(layer_time.size())) {
  //     break;
  //   }
  //   if (ego_pt.relative_time() - initial_time < layer_time[layer_index]) {
  //     continue;
  //   }
  //   layer_index++;

  //   if (i >= leader_traj.size()) continue;
  //   const auto& leader_pt = leader_traj[i];

  //   double dx = leader_pt.path_point().x() - ego_pt.path_point().x();
  //   double dy = leader_pt.path_point().y() - ego_pt.path_point().y();

  //   // Project distance into leader's heading frame
  //   double leader_heading = leader_pt.path_point().theta();
  //   double longi_dist =
  //       dx * std::cos(leader_heading) + dy * std::sin(leader_heading);
  //   double lati_dist =
  //       -dx * std::sin(leader_heading) + dy * std::cos(leader_heading);

  //   // Penalize deviation from desired longitudinal gap
  //   *platoon_cost +=
  //       kLongitudinalWeight * std::fabs(longi_dist - kDesiredLongitudinalGap);
  //   // Penalize lateral deviation (should stay in same lane as leader)
  //   *platoon_cost += kLateralWeight * std::fabs(lati_dist);
  // }

  // 3. Heading difference penalty: if ego heading differs from leader
  //    heading by more than 40°, penalize proportionally to the difference.
  constexpr double kHeadingDiffThreshold = 30.0 * M_PI / 180.0;
  constexpr double kHeadingDiffWeight = 1.0;  // Per radian penalty
  int heading_layer_index = 0;
  double heading_initial_time = ego_trajectory[0].relative_time();
  for (int i = 0; i < static_cast<int>(ego_trajectory.size()); ++i) {
    const auto& ego_pt = ego_trajectory[i];
    if (heading_layer_index >= static_cast<int>(layer_time.size())) {
      break;
    }
    if (ego_pt.relative_time() - heading_initial_time <
        layer_time[heading_layer_index]) {
      continue;
    }
    heading_layer_index++;

    if (i >= static_cast<int>(leader_traj.size())) continue;
    const auto& leader_pt = leader_traj[i];

    double heading_diff = std::fabs(pnc::NormalizeAngle(
        ego_pt.path_point().theta() - leader_pt.path_point().theta()));
    if (heading_diff > kHeadingDiffThreshold) {
      *platoon_cost += kHeadingDiffWeight * (heading_diff - kHeadingDiffThreshold);
    }
  }

  return true;
}

bool LaneFollowEvaluation::CalculateBehaviorCost(
    const EudmScenario& scenario, const ActionSequence& action_sequence,
    std::vector<double> layer_time, double* const behavior_cost) {
  *behavior_cost = 0.0;

  const auto& ego_trajectory = scenario.ego_trajectory();
  if (ego_trajectory.empty()) {
    return false;
  }

  constexpr double kAccelPenaltyWeight = 0.8;     // Per m/s² acceleration
  constexpr double kDecelPenaltyWeight = 1.0;     // Per m/s² deceleration
  constexpr double kLaneChangeUnitPenalty = 2.0;  // Per lane change action
  constexpr double kLaneChangeCancelPenalty = 3.0; // Cancel penalty

  // // 1. Acceleration/deceleration penalty: penalize |acc| at each layer boundary
  // //    Consistent with the idea that jerky driving is undesirable
  // int layer_index = 0;
  // double initial_time = ego_trajectory[0].relative_time();
  // for (int i = 0; i < static_cast<int>(ego_trajectory.size()); ++i) {
  //   const auto& pt = ego_trajectory[i];
  //   if (layer_index >= static_cast<int>(layer_time.size())) {
  //     break;
  //   }
  //   if (pt.relative_time() - initial_time < layer_time[layer_index]) {
  //     continue;
  //   }
  //   layer_index++;

  //   double acc = pt.a();
  //   if (acc > 0.0) {
  //     *behavior_cost += kAccelPenaltyWeight * std::fabs(acc);
  //   } else {
  //     *behavior_cost += kDecelPenaltyWeight * std::fabs(acc);
  //   }
  // }

  // 2. Lane change penalty: count each lane change action in the sequence
  int lane_change_count = 0;
  bool has_lane_change = false;
  for (const auto& action : action_sequence.dcp_actions()) {
    if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
        action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
      lane_change_count++;
      has_lane_change = true;
    }
  }
  *behavior_cost += kLaneChangeUnitPenalty * lane_change_count;

  // 3. Lane change cancellation penalty: a lane change action followed by
  //    lane keeping indicates the lane change was started but not completed
  if (has_lane_change) {
    bool prev_is_lane_change = false;
    for (const auto& action : action_sequence.dcp_actions()) {
      if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
          action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
        prev_is_lane_change = true;
      } else if (prev_is_lane_change &&
                 action.lat_action() == EudmLatAction::LANE_KEEPING) {
        *behavior_cost += kLaneChangeCancelPenalty;
        break;  // only penalize once per sequence
      }
    }
  }

  // 4. Behavior consistency reward: Layer 0 and Layer 1 same action → reward
  //    Lateral and longitudinal calculated separately
  constexpr double kLatConsistencyReward = -0.5;
  constexpr double kLonConsistencyReward = -0.2;
  constexpr double kLonBorrowReward = -20;
  if (action_sequence.dcp_actions_size() >= 2) {
    const auto& layer0 = action_sequence.dcp_actions(0);
    const auto& layer1 = action_sequence.dcp_actions(1);

    const bool mode_is_lane_cruise = internal_->planning_status().scenario_status().stage_type() ==
                                     pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE;
    const bool lat_default_match = mode_is_lane_cruise
                                 ? (layer1.lat_action() == EudmLatAction::LANE_KEEPING)
                                 : (layer1.lat_action() == EudmLatAction::PLATOON_FOLLOWING);
    if (layer0.lat_action() == layer1.lat_action() || lat_default_match) {
      *behavior_cost += kLatConsistencyReward;
    }
    if (layer0.lon_action() == layer1.lon_action() || layer1.lon_action() == EudmLonAction::MODERATE) {
      *behavior_cost += kLonConsistencyReward;
    }
    if (layer1.lon_action() == EudmLonAction::AGGRESSIVE) {
      *behavior_cost += kAccelPenaltyWeight;
    }
    if (layer1.lon_action() == EudmLonAction::CONSERVATIVE) {
      *behavior_cost += kDecelPenaltyWeight;
    }
    if (layer1.lon_action() == EudmLonAction::BORROW &&
        ego_trajectory[0].v() < 3.0) {
      *behavior_cost += kLonBorrowReward;
    }
  }

  return true;
}

} // namespace planning
} // namespace deepway