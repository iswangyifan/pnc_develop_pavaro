/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/logger/logger.h"
#include "tasks/deciders/eudm/evaluation/lane_follow_evaluation.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/truck_helper.h"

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

  SortSimulatedFutures();

  SelectOptimalFuture(frame);

  AINFO << "LaneFollowEvaluation::Evaluate success";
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
                                    &scenario_cost)) {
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
    double* const cost) {
  std::vector<double> action_layer_time;
  GetActionLayerTime(action_sequence, &action_layer_time);

  // efficiency cost
  double efficiency_cost = 0.0;
  if (!CalculateEfficiencyCost(scenario, action_layer_time,
                               &efficiency_cost)) {
    ADEBUG << "calculate efficiency cost failed";
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // safety cost
  double safety_cost = 0.0;
  if (!CalculateSafetyCost(scenario, action_layer_time,
                           &safety_cost)) {
    ADEBUG << "calculate safety cost failed";
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // navigation cost
  double navigation_cost = 0.0;
  if (!CalculateNavigationCost(action_sequence, action_layer_time,
                               &navigation_cost)) {
    ADEBUG << "calculate navigation cost failed";
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // platoon cost
  double platoon_cost = 0.0;
  if (!CalculatePlatoonCost(scenario, action_sequence, action_layer_time,
                            &platoon_cost)) {
    ADEBUG << "calculate platoon cost failed";
    *cost = std::numeric_limits<double>::infinity();
    return false;
  }

  // behavior cost
  double behavior_cost = 0.0;
  if (!CalculateBehaviorCost(scenario, action_sequence, action_layer_time,
                              &behavior_cost)) {
    ADEBUG << "calculate behavior cost failed";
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

  return true;
}

bool LaneFollowEvaluation::CalculateEfficiencyCost(
    const EudmScenario& scenario, std::vector<double> layer_time,
    double* const efficiency_cost) {
  constexpr double kEgoLackSpeedToDesiredSpeedWeight = 0.3;
  constexpr double kEgoOverSpeedToDesiredSpeedWeight = 0.03;
  constexpr double kEgoDesiredSpeedTolerateGap = 1.0;
  // Leading vehicle blocking cost weights, consistent with
  // EudmPlanner::CostFunction's efficiency cost design
  constexpr double kEgoBlockedByLeadingUnitCost = 0.5;
  constexpr double kLeadingBlockedDesiredVelUnitCost = 0.2;
  constexpr double kLeadingDistanceThreshold = 50.0;

  const auto& ego_trajectory = scenario.ego_trajectory();
  if (ego_trajectory.empty()) {
    return false;
  }
  int layer_index = 0;
  double initial_time = ego_trajectory[0].relative_time();
  double desired_v = scenario.desired_speed();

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
      *efficiency_cost +=
          kEgoLackSpeedToDesiredSpeedWeight * std::fabs(ego_v - desired_v);
    } else if (ego_v > desired_v + kEgoDesiredSpeedTolerateGap) {
      *efficiency_cost +=
          kEgoOverSpeedToDesiredSpeedWeight *
          std::fabs(ego_v - desired_v - kEgoDesiredSpeedTolerateGap);
    }

    // Leading vehicle blocking: when ego is below desired speed and
    // blocked by a leading vehicle, add extra penalty
    if (ego_v < desired_v) {
      for (const auto& obst : scenario.key_obstacles()) {
        if (i >= obst.trajectory_size()) {
          continue;
        }
        const auto& obst_pt = obst.trajectory(i);
        double dx = pt.path_point().x() - obst_pt.path_point().x();
        double dy = pt.path_point().y() - obst_pt.path_point().y();
        double dist = std::hypot(dx, dy);
        // Check if obstacle is ahead of ego (rough longitudinal check)
        double ego_heading = pt.path_point().theta();
        double proj_longitudinal =
            dx * std::cos(ego_heading) + dy * std::sin(ego_heading);
        if (proj_longitudinal > 0.0 && dist < kLeadingDistanceThreshold) {
          double leading_v = obst_pt.v();
          double distance_ratio =
              std::max(0.2, 1.0 - dist / kLeadingDistanceThreshold);
          double ego_blocked =
              ego_v > leading_v ? ego_v - leading_v : 0.0;
          double leading_to_desired =
              leading_v < desired_v ? desired_v - leading_v : 0.0;
          *efficiency_cost +=
              distance_ratio *
              (kEgoBlockedByLeadingUnitCost * ego_blocked +
               kLeadingBlockedDesiredVelUnitCost * leading_to_desired);
          break;  // only consider the first leading vehicle
        }
      }
    }
  }
  return true;
}

bool LaneFollowEvaluation::CalculateSafetyCost(
    const EudmScenario& scenario, std::vector<double> layer_time,
    double* const safety_cost) {
  constexpr double kObstInflatedLength = 2.0;
  constexpr double kObstInflatedWidth = 1.0;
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
                          obst.obstacle().length() + kObstInflatedLength,
                          obst.obstacle().width() + kObstInflatedWidth);

      // Collision check: inflated box overlap → infinite cost
      if (ego_box.IsOverlap(obst_box)) {
        *safety_cost = std::numeric_limits<double>::infinity();
        return true;
      }

      if (!check_distance) {
        continue;
      }

      // Compute distance and relative velocity cost (RSS-like)
      double dx = ego_pt.path_point().x() - obst_pt.path_point().x();
      double dy = ego_pt.path_point().y() - obst_pt.path_point().y();
      double dist = std::hypot(dx, dy);

      // Project into longitudinal direction (ego heading)
      double ego_heading = ego_pt.path_point().theta();
      double longi_dist =
          dx * std::cos(ego_heading) + dy * std::sin(ego_heading);

      // Only penalize obstacles that are ahead (positive longitudinal)
      if (longi_dist > 0.0) {
        double rel_vel = ego_pt.v() - obst_pt.v();
        // Safety cost grows as distance decreases and relative velocity increases
        double safe_dist = std::max(kMinSafetyDistance, longi_dist);
        *safety_cost += kSafetyDistanceWeight / safe_dist +
                        kSafetyVelocityWeight * std::max(0.0, rel_vel) /
                            safe_dist;
      }
    }
  }

  return true;
}

bool LaneFollowEvaluation::CalculateNavigationCost(
    const ActionSequence& action_sequence,
    std::vector<double> layer_time, double* const navigation_cost) {
  // Consistent with EudmPlanner::CostFunction navigation cost:
  // Lane change actions incur a preference cost; lane keeping is free.
  constexpr double kLaneChangeLeftUnitCost = 0.5;
  constexpr double kLaneChangeRightUnitCost = 0.5;

  EudmLatAction main_lat = action_sequence.main_lat_action();

  *navigation_cost = 0.0;

  if (main_lat == EudmLatAction::LANE_CHANGE_LEFT) {
    *navigation_cost = kLaneChangeLeftUnitCost;
  } else if (main_lat == EudmLatAction::LANE_CHANGE_RIGHT) {
    *navigation_cost = kLaneChangeRightUnitCost;
  } else if (main_lat == EudmLatAction::PLATOON_FOLLOWING) {
    // Platoon following is preferred over lane change but has a small cost
    *navigation_cost = 0.1;
  }
  // LANE_KEEPING: zero navigation cost

  return true;
}

bool LaneFollowEvaluation::CalculatePlatoonCost(
    const EudmScenario& scenario, const ActionSequence& action_sequence,
    std::vector<double> layer_time, double* const platoon_cost) {
  *platoon_cost = 0.0;

  // Find the platoon leader from key obstacles (id = "virtual_leader")
  const KeyObstacle* leader = nullptr;
  for (const auto& obst : scenario.key_obstacles()) {
    if (obst.id() == "virtual_leader") {
      leader = &obst;
      break;
    }
  }
  if (leader == nullptr) {
    return true;  // No leader, no platoon cost
  }

  const auto& ego_trajectory = scenario.ego_trajectory();
  if (ego_trajectory.empty()) {
    return false;
  }

  constexpr double kLaneMatchReward = -5.0;       // Negative = reward for matching
  constexpr double kLongitudinalWeight = 0.1;      // Penalty per meter deviation
  constexpr double kLateralWeight = 0.2;           // Penalty per meter lateral deviation
  constexpr double kDesiredLongitudinalGap = 15.0; // Desired following distance

  // 1. Lane match: reward if target lane matches leader's lane
  if (action_sequence.target_lane_id() == leader->target_lane_id()) {
    *platoon_cost += kLaneMatchReward;
  }

  // 2. Distance deviation: penalize longitudinal and lateral gap from leader
  int layer_index = 0;
  double initial_time = ego_trajectory[0].relative_time();
  const auto& leader_traj = leader->trajectory();

  for (int i = 0; i < static_cast<int>(ego_trajectory.size()); ++i) {
    const auto& ego_pt = ego_trajectory[i];
    if (layer_index >= static_cast<int>(layer_time.size())) {
      break;
    }
    if (ego_pt.relative_time() - initial_time < layer_time[layer_index]) {
      continue;
    }
    layer_index++;

    if (i >= leader_traj.size()) continue;
    const auto& leader_pt = leader_traj[i];

    double dx = leader_pt.path_point().x() - ego_pt.path_point().x();
    double dy = leader_pt.path_point().y() - ego_pt.path_point().y();

    // Project distance into leader's heading frame
    double leader_heading = leader_pt.path_point().theta();
    double longi_dist =
        dx * std::cos(leader_heading) + dy * std::sin(leader_heading);
    double lati_dist =
        -dx * std::sin(leader_heading) + dy * std::cos(leader_heading);

    // Penalize deviation from desired longitudinal gap
    *platoon_cost +=
        kLongitudinalWeight * std::fabs(longi_dist - kDesiredLongitudinalGap);
    // Penalize lateral deviation (should stay in same lane as leader)
    *platoon_cost += kLateralWeight * std::fabs(lati_dist);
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

  constexpr double kAccelPenaltyWeight = 0.5;     // Per m/s² acceleration
  constexpr double kDecelPenaltyWeight = 0.3;     // Per m/s² deceleration
  constexpr double kLaneChangeUnitPenalty = 2.0;  // Per lane change action
  constexpr double kLaneChangeCancelPenalty = 3.0; // Cancel penalty

  // 1. Acceleration/deceleration penalty: penalize |acc| at each layer boundary
  //    Consistent with the idea that jerky driving is undesirable
  int layer_index = 0;
  double initial_time = ego_trajectory[0].relative_time();
  for (int i = 0; i < static_cast<int>(ego_trajectory.size()); ++i) {
    const auto& pt = ego_trajectory[i];
    if (layer_index >= static_cast<int>(layer_time.size())) {
      break;
    }
    if (pt.relative_time() - initial_time < layer_time[layer_index]) {
      continue;
    }
    layer_index++;

    double acc = pt.a();
    if (acc > 0.0) {
      *behavior_cost += kAccelPenaltyWeight * std::fabs(acc);
    } else {
      *behavior_cost += kDecelPenaltyWeight * std::fabs(acc);
    }
  }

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
  constexpr double kLonConsistencyReward = -0.5;
  if (action_sequence.dcp_actions_size() >= 2) {
    const auto& layer0 = action_sequence.dcp_actions(0);
    const auto& layer1 = action_sequence.dcp_actions(1);
    if (layer0.lat_action() == layer1.lat_action()) {
      *behavior_cost += kLatConsistencyReward;
    }
    if (layer0.lon_action() == layer1.lon_action()) {
      *behavior_cost += kLonConsistencyReward;
    }
  }

  return true;
}

} // namespace planning
} // namespace deepway