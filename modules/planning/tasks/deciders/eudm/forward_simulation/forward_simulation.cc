/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <limits>
#include <cmath>

#include "common/time/time.h"
#include "common/logger/logger.h"
#include "common/thread_pool/thread_pool.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/idm.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"
#include "tasks/deciders/eudm/controller/cacc.h"
#include "tasks/deciders/eudm/controller/vehicle_model.h"
#include "common/math/box2d.h"
#include "common/util/truck_helper.h"
#include "tasks/deciders/eudm/rss_checker/rss_checker.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning{

thread_local std::unordered_map<std::string, std::vector<ForwardSimulation::ObstacleInfo>>
    ForwardSimulation::obstacle_groups_;
thread_local std::vector<pnc::PathPoint> ForwardSimulation::shifted_path_;

ForwardSimulation::ForwardSimulation(
    const ForwardSimulationConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : config_(config), internal_(internal) {}

bool ForwardSimulation::ClosedLoopSimulate(Frame* const frame) {
  // AINFO << "[EUDM/ForwardSim] ClosedLoopSimulate start";
  if (!SimulationInit(frame)) {
    AERROR << "Closed loop simulation init failed";
    return false;
  }

  if (!ConstructFutures(frame)) {
    AERROR << "Construct Futures Failed.";
    return false;
  }

  // AINFO << "[EUDM/ForwardSim] futures_ count: " << futures_.size();

  // Single-threaded for loop to avoid data race on shared frame/scenario state
  for (auto& future : futures_) {
    if (!SimulateOneFuture(frame, &future)) {
      future.set_cost(std::numeric_limits<double>::infinity());
    }
  }

  for (auto& future : futures_) {
    if (!std::isinf(future.cost())) {
      frame->mutable_eudm_data()->add_simulated_futures()->CopyFrom(future);
    }
  }

// AINFO << "[EUDM/ForwardSim] simulated futures: "
//       << frame->eudm_data()->simulated_futures_size();
// for (int i = 0; i < frame->eudm_data()->simulated_futures_size(); ++i) {
//   const auto& future = frame->eudm_data()->simulated_futures(i);
//   const auto& seq = future.action_sequence();
//   AINFO << "[EUDM/ForwardSim]   future[" << i << "] cost=" << future.cost()
//         << " main=" << EudmLatAction_Name(seq.main_lat_action())
//         << "/" << EudmLonAction_Name(seq.main_lon_action())
//         << " actions=" << seq.dcp_actions_size();
//   for (int j = 0; j < seq.dcp_actions_size(); ++j) {
//     const auto& act = seq.dcp_actions(j);
//     AINFO << "[EUDM/ForwardSim]     [" << j << "] "
//           << EudmLatAction_Name(act.lat_action()) << "/"
//           << EudmLonAction_Name(act.lon_action())
//           << " t=" << act.during_time();
//   }
// }

  return true;
}

bool ForwardSimulation::SimulationInit(Frame* const frame) {
  const auto& pnc_start = frame->planning_start_point();
  wheel_base_ =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  plannig_start_point_.mutable_path_point()->CopyFrom(pnc_start.path_point());
  plannig_start_point_.set_v(pnc_start.v());
  plannig_start_point_.set_a(pnc_start.a());
  plannig_start_point_.set_relative_time(pnc_start.relative_time());
  plannig_start_point_.set_delta(
      std::atan(pnc_start.path_point().kappa() * wheel_base_));
  safety_checker_ptr_ =
      std::make_unique<SafetyChecker>(config_.safety_checker_config(), frame);
  return true;
}

bool ForwardSimulation::ConstructFutures(Frame* const frame) {
  (void)frame;
  futures_.clear();
  int id = 0;
  for (const auto& action_sequence : frame->eudm_data()->action_sequences()) {
    for (const auto& key_scenario : frame->eudm_data()->key_scenarios()) {
      if (action_sequence.main_lat_action() == key_scenario.ego_policy_label()) {
        Future future;
        future.set_id(id);
        future.set_cost(0.0);
        future.mutable_action_sequence()->CopyFrom(action_sequence);
        future.add_realized_scenarios()->CopyFrom(key_scenario);
        futures_.push_back(future);
        ++id;
      } 
    }
  }
  // AINFO << "[EUDM/ForwardSim] ConstructFutures: " << futures_.size()
//       << " futures to simulate";
// for (const auto& future : futures_) {
//   const auto& seq = future.action_sequence();
//   for (int j = 0; j < seq.dcp_actions_size(); ++j) {
//     const auto& act = seq.dcp_actions(j);
//     AINFO << "[EUDM/ForwardSim]     [" << j << "] "
//           << EudmLatAction_Name(act.lat_action()) << "/"
//           << EudmLonAction_Name(act.lon_action())
//           << " t=" << act.during_time();
//   }
// }
  return !futures_.empty();
}

bool ForwardSimulation::PrepareSimScenario(Frame* const frame,
                                           EudmScenario* const scenario) {
  // init ego and obstacle's trajectory
  scenario->clear_ego_trajectory();
  scenario->add_ego_trajectory()->CopyFrom(plannig_start_point_);

  obstacle_groups_.clear();
  for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
    KeyObstacle* obst = scenario->mutable_key_obstacles(i);
    const auto& perception_obst = obst->obstacle();
    // Save prediction trajectory before clearing
    std::vector<CandidateTrajectoryPoint> pred_traj;
    for (const auto& tp : obst->trajectory()) {
      pred_traj.push_back(tp);
    }
    // Print lead vehicle prediction timestamps
    if (LeadVehicle::Instance()->is_valided() &&
        obst->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
      AINFO << "[EUDM/ForwardSim] lead pred time: ";
      for (size_t pi = 0; pi < pred_traj.size(); ++pi) {
        AINFO << "  [" << pi << "] t=" << pred_traj[pi].relative_time()
              << " v=" << pred_traj[pi].v() << " a=" << pred_traj[pi].a();
      }
    }
    obst->clear_trajectory();
    CandidateTrajectoryPoint ct;
    ct.mutable_path_point()->set_x(perception_obst.position().x());
    ct.mutable_path_point()->set_y(perception_obst.position().y());
    ct.mutable_path_point()->set_theta(perception_obst.heading());
    ct.set_v(std::hypot(perception_obst.velocity().x(),
                        perception_obst.velocity().y()));
    ct.set_a(std::hypot(perception_obst.acceleration().x(),
                        perception_obst.acceleration().y()));
    ct.set_relative_time(plannig_start_point_.relative_time());
    ct.mutable_path_point()->set_s(0.0);
    ct.set_delta(0.0);
    obst->add_trajectory()->CopyFrom(ct);

    // group obstacles by lane
    pnc::Box2d bounding_box(perception_obst.position().x(),
                            perception_obst.position().y(),
                            perception_obst.heading(), perception_obst.length(),
                            perception_obst.width());
    for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
      if (ref_line_info->reference_line().id() != obst->target_lane_id()) {
        continue;
      }
      SLBoundary sl_boundary;
      if (!ref_line_info->reference_line().GetSLBoundary(bounding_box,
                                                         &sl_boundary)) {
        break;
      }
      obstacle_groups_[obst->target_lane_id()].emplace_back(
          ObstacleInfo(obst->id(), sl_boundary, bounding_box, false,
                       perception_obst.length(), perception_obst.width(),
                       WheelBaseEstimation(perception_obst.length()), ct,
                       obst->id() == "virtual_leader" ||
                           (LeadVehicle::Instance()->is_valided() &&
                            obst->id() ==
                                LeadVehicle::Instance()->obstacle_ptr()->id()),
                       pred_traj));
      break;
    }
  }

  return true;
}

void ForwardSimulation::FindGapVehicles(
    Frame* const frame, EudmScenario* const scenario,
    const google::protobuf::RepeatedPtrField<DcpAction>& actions,
    std::string* gap_front_id, std::string* gap_rear_id) {

  gap_front_id->clear();
  gap_rear_id->clear();

  // Check if the action sequence has a lane change
  bool has_lane_change = false;
  for (const auto& action : actions) {
    if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
        action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
      has_lane_change = true;
      break;
    }
  }
  if (!has_lane_change) return;

  // Determine target lane from the first lane change action
  for (const auto& action : actions) {
    if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
        action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
      auto ego_target_ref_line = GetTargetRefLine(action, frame);
      if (ego_target_ref_line == nullptr) return;

      std::string target_lane_id =
          ego_target_ref_line->reference_line().id();
      auto it = obstacle_groups_.find(target_lane_id);
      if (it == obstacle_groups_.end()) return;

      const auto& obst_group = it->second;
      if (obst_group.empty()) return;

      // Project ego XY onto target lane to get longitudinal position
      const auto& ego_pt =
          scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
      pnc::SLPoint ego_sl;
      if (!ego_target_ref_line->reference_line().XYToSL(
              pnc::Vec2d(ego_pt.path_point().x(), ego_pt.path_point().y()),
              &ego_sl)) {
        return;
      }
      const double ego_s = ego_sl.s();

      // Find leader vehicle on target lane
      int leader_idx = -1;
      for (size_t j = 0; j < obst_group.size(); ++j) {
        if (obst_group[j].is_lead_vehicle) {
          leader_idx = static_cast<int>(j);
          break;
        }
      }

      // Find rear vehicle: largest s < ego_s, front: smallest s > ego_s
      int rear_idx = -1;
      int front_idx = -1;
      for (size_t j = 0; j < obst_group.size(); ++j) {
        double s = (obst_group[j].sl_boundary.start_s() +
                    obst_group[j].sl_boundary.end_s()) / 2.0;
        if (s < ego_s) {
          rear_idx = static_cast<int>(j);
        } else if (s > ego_s && front_idx < 0) {
          front_idx = static_cast<int>(j);
          break;  // sorted by s, first one > ego_s is the front
        }
      }

      // Select gap vehicles: prefer leader as front
      if (leader_idx >= 0 && leader_idx > rear_idx) {
        *gap_front_id = obst_group[leader_idx].obst_id;
        *gap_rear_id = (leader_idx > 0) ? obst_group[leader_idx - 1].obst_id
                                        : "";
      } else {
        if (front_idx >= 0) *gap_front_id = obst_group[front_idx].obst_id;
        if (rear_idx >= 0) *gap_rear_id = obst_group[rear_idx].obst_id;
      }
      return;
    }
  }
}

bool ForwardSimulation::SimulateOneFuture(Frame* const frame,
                                          Future* const future) {
  // AINFO << "[EUDM/ForwardSim] SimulateOneFuture start, scenarios="
//       << future->realized_scenarios_size()
//       << " actions=" << future->action_sequence().dcp_actions_size();
  for (int i = 0; i < future->realized_scenarios_size(); ++i) {
    EudmScenario* scenario = future->mutable_realized_scenarios(i);
    PrepareSimScenario(frame, scenario);

    std::string gap_front_id;
    std::string gap_rear_id;
    FindGapVehicles(frame, scenario, future->action_sequence().dcp_actions(),
                    &gap_front_id, &gap_rear_id);

    for (const auto& action : future->action_sequence().dcp_actions()) {
      std::vector<double> dt_steps;
      GetSimTimeSteps(action, &dt_steps);
      AINFO << "[EUDM/ForwardSim] action lat="
            << EudmLatAction_Name(action.lat_action())
            << " lon=" << EudmLonAction_Name(action.lon_action())
            << " during=" << action.during_time()
            << " dt_steps=" << dt_steps.size()
            << " ego_traj_before=" << scenario->ego_trajectory_size();
      // Print lead vehicle trajectory size before propagate
      for (int j = 0; j < scenario->key_obstacles_size(); ++j) {
        const auto& obst = scenario->key_obstacles(j);
        if (obst.id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
          AINFO << "[EUDM/ForwardSim] lead vehicle " << obst.id()
                << " traj_size_before=" << obst.trajectory_size();
          break;
        }
      }
      if (!PropagateOneAction(dt_steps, frame, action, scenario,
                              gap_front_id, gap_rear_id)) {
        AINFO << "[EUDM/ForwardSim] Propagate one action FAILED";
        return false;
      }
      AINFO << "[EUDM/ForwardSim] action done, ego_traj_after="
            << scenario->ego_trajectory_size();
      // Print lead vehicle trajectory size after propagate
      for (int j = 0; j < scenario->key_obstacles_size(); ++j) {
        const auto& obst = scenario->key_obstacles(j);
        if (obst.id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
          AINFO << "[EUDM/ForwardSim] lead vehicle " << obst.id()
                << " traj_size_after=" << obst.trajectory_size();
          break;
        }
      }
    }

    // Print lead vehicle trajectory point size
    const std::string lead_id =
        LeadVehicle::Instance()->obstacle_ptr()->id();
    for (int j = 0; j < scenario->key_obstacles_size(); ++j) {
      const auto& obst = scenario->key_obstacles(j);
      if (obst.id() == lead_id) {
        AINFO << "[EUDM/ForwardSim] lead vehicle " << lead_id
              << " trajectory size=" << obst.trajectory_size();
        break;
      }
    }
  }

  return true;
}

void ForwardSimulation::GetSimTimeSteps(
    const DcpAction& action, std::vector<double>* const dt_steps) {
  double time_step = config_.sim_time_step();
  double time_total = action.during_time();
  int num = static_cast<int>(std::floor(time_total / time_step));
  double dt_remain = time_total - num * time_step;
  std::vector<double> steps(num, time_step);
  if (dt_remain > pnc::kMathEpsilon) {
    steps.emplace_back(dt_remain);
  }
  *dt_steps = steps;
}

bool ForwardSimulation::PropagateOneAction(std::vector<double>& dt_steps,
                                           Frame* const frame,
                                           const DcpAction& action,
                                           EudmScenario* const scenario,
                                           const std::string& gap_front_id,
                                           const std::string& gap_rear_id) {
  // AINFO << "[EUDM/ForwardSim] PropagateOneAction start, lat="
//       << EudmLatAction_Name(action.lat_action())
//       << " lon=" << EudmLonAction_Name(action.lon_action());
  if (scenario->ego_trajectory_size() < 1) {
    return false;
  }
  auto ego_target_ref_line = GetTargetRefLine(action, frame);
  if (ego_target_ref_line == nullptr) {
    // Fallback: for LANE_KEEPING, find nearest reference line by ego position
    // if (action.lat_action() == EudmLatAction::LANE_KEEPING) {
    //   const auto& ego_pt =
    //       scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
    //   ego_target_ref_line = frame->FindNearestReferenceLineInfo(
    //       ego_pt.path_point().x(), ego_pt.path_point().y());
    // }
    // if (ego_target_ref_line == nullptr) {
      ADEBUG << "cannot find target ref line for lat_action: "
             << EudmLatAction_Name(action.lat_action());
      return false;
    // }
  }

  InsertEgoToObstGroups(frame, scenario, ego_target_ref_line);
  SortObstaclesOnEachLane();

  IdmConfigs ego_idm_params;
  PurePursuitConfigs ego_pp_params;
  SetEgoSimulationParams(scenario, action, &ego_idm_params, &ego_pp_params);
  int start_index = scenario->ego_trajectory_size();
  for (size_t i = 0; i < dt_steps.size(); ++i) {
    if (!EgoAgentForwardSimOneStep(dt_steps[i], frame, ego_idm_params,
                                   ego_pp_params, ego_target_ref_line,
                                   action, scenario,
                                   gap_front_id, gap_rear_id)) {
      ADEBUG << "ego agent forward simulation one step failed";
      return false;
    }
    if (!OtherAgentsForwardSimOneStep(dt_steps[i], frame, scenario)) {
      ADEBUG << "other agents forward simulation one step failed";
      return false;
    }
    // Insert ego into nearest reference line's obstacle group
    const auto& ego_pt =
        scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
    auto nearest_ref_line = frame->FindNearestReferenceLineInfo(
        ego_pt.path_point().x(), ego_pt.path_point().y());
    if (nearest_ref_line != nullptr) {
      InsertEgoToObstGroups(frame, scenario, nearest_ref_line);
      SortObstaclesOnEachLane();
    }
  }
  // ADEBUG << "StrictSafetyCheck start";
  // int end_index = scenario->ego_trajectory_size() - 1;
  // if (!safety_checker_ptr_->StrictSafetyCheck(start_index, end_index,
  //                                             scenario)) {
  //   ADEBUG << "strict safety check after one action failed";
  //   return false;
  // }
  // ADEBUG << "StrictSafetyCheck end";
  return true;
}

void ForwardSimulation::ApplyGapBasedPlanning(
    const std::string& gap_front_id, const std::string& gap_rear_id,
    const std::vector<pnc::PathPoint>& target_path,
    const State& init_state,
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
    const DcpAction& action, EudmScenario* const scenario,
    IdmConfigs* local_idm_params,
    const std::vector<pnc::PathPoint>** path_ptr) {
  // AINFO << "[EUDM/ForwardSim] ApplyGapBasedPlanning start, front="
//       << (gap_front_id.empty() ? "none" : gap_front_id)
//       << " rear=" << (gap_rear_id.empty() ? "none" : gap_rear_id);
  *path_ptr = &target_path;

  if (gap_front_id.empty() && gap_rear_id.empty()) return;

  std::string target_lane_id = target_ref_line->reference_line().id();
  auto it = obstacle_groups_.find(target_lane_id);
  if (it == obstacle_groups_.end()) return;

  const auto& obst_group = it->second;

  // Look up gap vehicles by ID
  const ObstacleInfo* front_obst = nullptr;
  const ObstacleInfo* rear_obst = nullptr;
  for (const auto& obs : obst_group) {
    if (!gap_front_id.empty() && obs.obst_id == gap_front_id) {
      front_obst = &obs;
    }
    if (!gap_rear_id.empty() && obs.obst_id == gap_rear_id) {
      rear_obst = &obs;
    }
  }

  // Get ego's SL on target lane
  pnc::SLPoint ego_sl;
  if (!target_ref_line->reference_line().XYToSL(
          pnc::Vec2d(init_state(0), init_state(1)), &ego_sl)) {
    return;
  }

  const double ego_s = ego_sl.s();
  const double ego_v = init_state(3);
  const double s_dot_pref = scenario->desired_speed();

  double s_r = -std::numeric_limits<double>::max();
  double s_dot_r = 0.0;
  if (rear_obst) {
    s_r = rear_obst->sl_boundary.end_s();
    s_dot_r = rear_obst->pt.v();
  }

  double s_f = std::numeric_limits<double>::max();
  double s_dot_f = std::numeric_limits<double>::max();
  if (front_obst) {
    s_f = front_obst->sl_boundary.start_s();
    s_dot_f = front_obst->pt.v();
  }

  constexpr double l_min = 5.0;
  constexpr double T_safe = 2.0;

  double s_dot_des = std::min(std::max(s_dot_r, s_dot_pref), s_dot_f);
  local_idm_params->set_desired_velocity(s_dot_des);

  // For lane change actions, also check gap feasibility
  bool is_lane_change =
      (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
       action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT);
  if (is_lane_change) {
    double s_tr = s_r + l_min + T_safe * s_dot_r;
    double s_tf = s_f - l_min - T_safe * ego_v;
    double s_des = std::min(std::max(s_tr, ego_s), s_tf);

    double ego_length =
        pnc::TruckConfigProvider::GetConfig().tractor_config().length();
    if (pnc::TruckStateProvider::is_trailer_jointed()) {
      ego_length +=
          pnc::TruckConfigProvider::GetConfig().trailer_config().length();
    }
    bool gap_too_small = (s_f - s_r < ego_length);

    if (s_des < ego_s || gap_too_small) {
      shifted_path_ = target_path;
      for (auto& pt : shifted_path_) {
        double sin_h = std::sin(pt.theta());
        double cos_h = std::cos(pt.theta());
        pt.set_x(pt.x() - ego_sl.l() * sin_h);
        pt.set_y(pt.y() + ego_sl.l() * cos_h);
      }
      *path_ptr = &shifted_path_;
    }
  }
}

bool ForwardSimulation::EgoAgentForwardSimOneStep(
    double dt, Frame* const frame, const IdmConfigs& idm_params,
    const PurePursuitConfigs& pp_params,
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
    const DcpAction& action,
    EudmScenario* const scenario,
    const std::string& gap_front_id, const std::string& gap_rear_id) {
  // AINFO << "[EUDM/ForwardSim] EgoAgentForwardSimOneStep start, lat="
//       << EudmLatAction_Name(action.lat_action())
//       << " lon=" << EudmLonAction_Name(action.lon_action());
  const auto& initial_point =
      scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  std::pair<std::string, LonState> leading_vehicle;
  bool is_collision = false;
  FindEgosLeadingVehicle(frame, initial_point, target_ref_line,
                         &leading_vehicle, &is_collision);
  if (is_collision) {
    return false;
  }

  // Check if ego is following the lead vehicle → use CACC instead of IDM
  // Also applies to virtual leader created on ego lane
  bool use_cacc = false;
  // if (!leading_vehicle.first.empty()) {
  //   for (auto& eg : obstacle_groups_) {
  //     for (const auto& obs : eg.second) {
  //       if (obs.is_lead_vehicle && !obs.is_ego &&
  //           obs.obst_id == leading_vehicle.first) {
  //         use_cacc = true;
  //         break;
  //       }
  //     }
  //     if (use_cacc) break;
  //   }
  // }
  AINFO << "[EUDM/ForwardSim] use_cacc=" << (use_cacc ? "true" : "false")
        << " leading_vehicle=" << leading_vehicle.first
        << " lat=" << EudmLatAction_Name(action.lat_action())
        << " lon=" << EudmLonAction_Name(action.lon_action());

  const std::vector<pnc::PathPoint>& target_path =
      target_ref_line->reference_line().reference_points();

  State init_state(initial_point.path_point().x(),
                   initial_point.path_point().y(),
                   initial_point.path_point().theta(), initial_point.v());
  Control last_control(
      initial_point.a(),
      std::atan(initial_point.path_point().kappa() * wheel_base_));
  State next_state;

  const std::vector<pnc::PathPoint>* path_ptr = nullptr;
  IdmConfigs local_idm_params = idm_params;
  ApplyGapBasedPlanning(gap_front_id, gap_rear_id, target_path, init_state,
                        target_ref_line, action, scenario,
                        &local_idm_params, &path_ptr);

  // For lane change, also consider gap front vehicle's acceleration
  const LonState* gap_front_ptr = nullptr;
  LonState gap_front_state;
  if ((action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
       action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) &&
      !gap_front_id.empty()) {
    std::string target_lane_id = target_ref_line->reference_line().id();
    auto it = obstacle_groups_.find(target_lane_id);
    if (it != obstacle_groups_.end()) {
      for (const auto& obs : it->second) {
        if (obs.obst_id == gap_front_id) {
          pnc::SLPoint ego_sl;
          if (target_ref_line->reference_line().XYToSL(
                  pnc::Vec2d(init_state(0), init_state(1)), &ego_sl)) {
            double dist = obs.sl_boundary.start_s() - ego_sl.s();
            gap_front_state(0) = dist > 0.0 ? dist : 0.0;
            gap_front_state(1) = obs.pt.v();
            gap_front_state(2) = obs.pt.a();
            gap_front_ptr = &gap_front_state;
          }
          break;
        }
      }
    }
  }

  if (!PropagateOneStep(dt, local_idm_params, pp_params, wheel_base_,
                        init_state, *path_ptr, leading_vehicle.second,
                        &last_control, &next_state, use_cacc,
                        gap_front_ptr)) {
    ADEBUG << "Ego propagate one step failed";
    return false;
  }

  CandidateTrajectoryPoint next_point;
  next_point.mutable_path_point()->set_x(next_state(0));
  next_point.mutable_path_point()->set_y(next_state(1));
  next_point.mutable_path_point()->set_theta(next_state(2));
  next_point.mutable_path_point()->set_kappa(std::tan(last_control(1)) /
                                             wheel_base_);
  next_point.set_v(next_state(3));
  next_point.set_a(last_control(0));
  next_point.set_delta(last_control(1));
  next_point.set_relative_time(initial_point.relative_time() + dt);
  next_point.mutable_path_point()->set_s(
      initial_point.path_point().s() +
      std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1)));

  scenario->add_ego_trajectory()->CopyFrom(next_point);

  return true;
}

bool ForwardSimulation::OtherAgentsForwardSimOneStep(
    double sim_dt, Frame* const frame, EudmScenario* const scenario) {
  IdmConfigs idm_params = config_.obst_idm_params(); // need to refine
  PurePursuitConfigs pp_params = config_.pp_params();
  for (auto& group : obstacle_groups_) {
    auto target_ref_line = frame->FindReferenceLineInfoById(group.first);
    const std::vector<pnc::PathPoint>& target_path =
        target_ref_line->reference_line().reference_points();
    auto& obst_vec = group.second;

    // Find ego's s in this lane group to determine ahead/behind
    double ego_s = -1.0;
    for (const auto& obs : obst_vec) {
      if (obs.is_ego) {
        ego_s = (obs.sl_boundary.start_s() + obs.sl_boundary.end_s()) / 2.0;
        break;
      }
    }

    for (size_t i = 0; i < obst_vec.size(); ++i) {
      ObstacleInfo& obst_info = obst_vec[i];
      if (obst_info.is_ego) {
        continue;
      }

      double obst_s = (obst_info.sl_boundary.start_s() +
                       obst_info.sl_boundary.end_s()) / 2.0;

      // Obstacles ahead of ego, or lead vehicle, or ego not in this lane:
      // use prediction trajectory (GetPointAtTime-style binary search + interpolation).
      if ((obst_info.is_lead_vehicle ||
           (ego_s > 0.0 && obst_s > ego_s) ||
           ego_s < 0.0) &&
          !obst_info.prediction_traj.empty()) {
        double target_time = obst_info.pt.relative_time() + sim_dt;
        auto& traj = obst_info.prediction_traj;
        auto comp = [](const CandidateTrajectoryPoint& p, double t) {
          return p.relative_time() < t;
        };
        auto it = std::lower_bound(traj.begin(), traj.end(), target_time,
                                   comp);
        CandidateTrajectoryPoint next_point;
        if (it == traj.begin()) {
          next_point = *it;
        } else if (it == traj.end()) {
          next_point = traj.back();
        } else {
          const auto& prev = *(it - 1);
          const auto& next = *it;
          double alpha = (target_time - prev.relative_time()) /
                         (next.relative_time() - prev.relative_time());
          alpha = pnc::Clamp(alpha, 0.0, 1.0);
          next_point.mutable_path_point()->set_x(
              prev.path_point().x() +
              alpha * (next.path_point().x() - prev.path_point().x()));
          next_point.mutable_path_point()->set_y(
              prev.path_point().y() +
              alpha * (next.path_point().y() - prev.path_point().y()));
          next_point.mutable_path_point()->set_theta(
              prev.path_point().theta() +
              alpha * (next.path_point().theta() - prev.path_point().theta()));
          next_point.set_v(prev.v() + alpha * (next.v() - prev.v()));
          next_point.set_a(prev.a() + alpha * (next.a() - prev.a()));
        }
        next_point.set_relative_time(target_time);
        obst_info.pt = next_point;

        for (int j = 0; j < scenario->key_obstacles_size(); ++j) {
          KeyObstacle* obst = scenario->mutable_key_obstacles(j);
          if (obst->id() == obst_info.obst_id) {
            obst->add_trajectory()->CopyFrom(next_point);
            break;
          }
        }

        pnc::Box2d bounding_box(next_point.path_point().x(),
                                next_point.path_point().y(),
                                next_point.path_point().theta(),
                                obst_info.length, obst_info.width);
        SLBoundary sl_boundary;
        if (!target_ref_line->reference_line().GetSLBoundary(
                bounding_box, &sl_boundary)) {
          ADEBUG << "get obst[" << obst_info.obst_id
                 << "]'s sl boundary failed";
          return false;
        }
        obst_info.sl_boundary = sl_boundary;
        obst_info.bounding_box = bounding_box;
        continue;
      }

      // Normal IDM+PP simulation for obstacles behind ego
      LonState leading_lon_state;
      FindObstsLeadingVehicle(i, obst_vec, &leading_lon_state);

      State init_state(obst_info.pt.path_point().x(),
                       obst_info.pt.path_point().y(),
                       obst_info.pt.path_point().theta(), obst_info.pt.v());
      Control last_control(
          obst_info.pt.a(),
          std::atan(obst_info.pt.path_point().kappa() * obst_info.wheel_base));
      State next_state;
      if (!PropagateOneStep(sim_dt, idm_params, pp_params, obst_info.wheel_base,
                            init_state, target_path, leading_lon_state,
                            &last_control, &next_state)) {
        ADEBUG << "obst[" << obst_info.obst_id << "] propagate one step failed";
        return false;
      }

      CandidateTrajectoryPoint next_point;
      next_point.mutable_path_point()->set_x(next_state(0));
      next_point.mutable_path_point()->set_y(next_state(1));
      next_point.mutable_path_point()->set_theta(next_state(2));
      next_point.mutable_path_point()->set_kappa(std::tan(last_control(1)) /
                                                 obst_info.wheel_base);
      next_point.set_v(next_state(3));
      next_point.set_a(last_control(0));
      next_point.set_delta(last_control(1));
      next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
      next_point.mutable_path_point()->set_s(
          obst_info.pt.path_point().s() +
          std::hypot(next_state(0) - init_state(0),
                     next_state(1) - init_state(1)));
      obst_info.pt = next_point;

      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        KeyObstacle* obst = scenario->mutable_key_obstacles(i);
        if (obst->id() == obst_info.obst_id) {
          obst->add_trajectory()->CopyFrom(next_point);
          break;
        }
      }

      pnc::Box2d bounding_box(
          next_point.path_point().x(), next_point.path_point().y(),
          next_point.path_point().theta(), obst_info.length, obst_info.width);
      SLBoundary sl_boundary;
      if (!target_ref_line->reference_line().GetSLBoundary(bounding_box,
                                                          &sl_boundary)) {
        ADEBUG << "get obst[" << obst_info.obst_id << "]'s sl boundary failed";
        return false;
      }
      obst_info.sl_boundary = sl_boundary;
      obst_info.bounding_box = bounding_box;
    }
  }
  return true;
}

bool ForwardSimulation::PropagateOneStep(
    double sim_dt, const IdmConfigs& idm_params,
    const PurePursuitConfigs& pp_params, double wheel_base,
    const State& init_state, const std::vector<pnc::PathPoint>& target_path,
    const LonState& leading_state, Control* const last_control,
State* const next_state, bool use_cacc,
    const LonState* gap_front_state) {

  double desired_acc = 0.0;

  auto compute_idm_acc = [&](const LonState& ls) {
    IntelligentDriverModel idm;
    IDMParameters idm_params_struct{
        idm_params.desired_velocity(),  idm_params.desired_time_headway(),
        idm_params.max_acceleration(),  idm_params.comfortable_deceleration(),
        idm_params.min_safe_distance(), idm_params.acceleration_exponent()};
    idm.Init(idm_params_struct);
    return idm.ComputeAcceleration(init_state(3), ls(1), ls(0));
  };

  if (use_cacc) {
    CACCController cacc;
    CACCParameters cacc_params;
    cacc_params.desired_velocity = idm_params.desired_velocity();
    cacc_params.desired_time_gap = idm_params.desired_time_headway();
    cacc_params.min_safe_distance = idm_params.min_safe_distance();
    cacc.Init(cacc_params);
    double ego_s = 0.0;
    if (!target_path.empty()) {
      ego_s = target_path.front().s();
    }
    desired_acc = cacc.ComputeAcceleration(
        init_state(3), leading_state(1), ego_s,
        ego_s + leading_state(0), leading_state(2));
  } else {
    desired_acc = compute_idm_acc(leading_state);
  }

  // For lane change actions, also consider gap front vehicle's acceleration
  if (gap_front_state != nullptr && (*gap_front_state)(0) < 1e6) {
    double gap_acc = compute_idm_acc(*gap_front_state);
    desired_acc = std::min(desired_acc, gap_acc);
  }

  // TODO: if an obstacle is initially static, set desired_acc is zero
  LimitLongitudinalControl(sim_dt, (*last_control)(0), &desired_acc);

  PurePursuitController pure_pursuit;
  pure_pursuit.Init(wheel_base, pp_params.lookahead_dist_ratio(),
                    pp_params.min_lookahead_dist());
  double steer_angle = 0.0;
  pure_pursuit.ComputeControlCommand(target_path, init_state, &steer_angle);
  LimitLateralControl(sim_dt, init_state(3), (*last_control)(1), &steer_angle);

  Control control_vector(desired_acc, steer_angle);
  VehicleModel vehicle_model;
  vehicle_model.Init(wheel_base);
  *next_state = vehicle_model.UpdateState(init_state, control_vector, sim_dt);

  *last_control= control_vector;
  return true;
}

void ForwardSimulation::LimitLongitudinalControl(double dt, double last_acc,
                                                 double* const desired_acc) {
  const double max_acc = FLAGS_longitudinal_acceleration_upper_bound;
  const double min_acc = FLAGS_longitudinal_acceleration_lower_bound;
  const double max_jerk = FLAGS_longitudinal_jerk_upper_bound;
  const double min_jerk = FLAGS_longitudinal_jerk_lower_bound;

  double desired_jerk = (*desired_acc - last_acc) / dt;
  desired_jerk = pnc::Clamp(desired_jerk, min_jerk, max_jerk);
  *desired_acc = last_acc + desired_jerk * dt;
  *desired_acc = pnc::Clamp(*desired_acc, min_acc, max_acc);
}

void ForwardSimulation::LimitLateralControl(double dt, double velocity,
                                            double last_steer_angle,
                                            double* const steer_angle) {
  const double max_lateral_acc = FLAGS_lateral_acceleration_bound;
  const double min_lateral_acc = -FLAGS_lateral_acceleration_bound;
  const double max_lateral_jerk = FLAGS_lateral_jerk_bound;
  const double min_lateral_jerk = -FLAGS_lateral_jerk_bound;

  const auto truck_param =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double steer_angle_limit =
      truck_param.max_steer_angle() / truck_param.steer_ratio() / 180.0 * M_PI;
  const double steer_angle_rate_limit = truck_param.max_steer_angle_rate() /
                                        truck_param.steer_ratio() / 180.0 *
                                        M_PI;

  double desired_lat_acc =
      std::pow(velocity, 2) * std::tan(*steer_angle) / wheel_base_;
  double last_lat_acc =
      std::pow(velocity, 2) * std::tan(last_steer_angle) / wheel_base_;
  double desired_lat_jerk = (desired_lat_acc - last_lat_acc) / dt;
  desired_lat_jerk =
      pnc::Clamp(desired_lat_jerk, min_lateral_jerk, max_lateral_jerk);
  desired_lat_acc = last_lat_acc + desired_lat_jerk * dt;
  desired_lat_acc =
      pnc::Clamp(desired_lat_acc, min_lateral_acc, max_lateral_acc);
  *steer_angle = std::atan(desired_lat_acc * wheel_base_ /
                           (std::max(velocity * velocity, 1e-2)));

  double steer_angle_rate =
      pnc::NormalizeAngle(*steer_angle - last_steer_angle) / dt;
  steer_angle_rate = pnc::Clamp(steer_angle_rate, -steer_angle_rate_limit,
                                steer_angle_rate_limit);
  *steer_angle = pnc::NormalizeAngle(last_steer_angle + steer_angle_rate * dt);
  *steer_angle =
      pnc::Clamp(*steer_angle, -steer_angle_limit, steer_angle_limit);
}

void ForwardSimulation::SetEgoSimulationParams(
    EudmScenario* const scenario, const DcpAction& action,
    IdmConfigs* const idm_params, PurePursuitConfigs* const pp_params) {
  if (action.lon_action() == EudmLonAction::MODERATE) {
    *idm_params = config_.moderate_idm_params();
    idm_params->set_desired_velocity(scenario->desired_speed());
  } else if (action.lon_action() == EudmLonAction::AGGRESSIVE) {
    *idm_params = config_.aggressive_idm_params();
    idm_params->set_desired_velocity(scenario->desired_speed() * 1.1);
  } else if (action.lon_action() == EudmLonAction::CONSERVATIVE) {
    *idm_params = config_.conservative_idm_params();
    idm_params->set_desired_velocity(scenario->desired_speed() * 0.9);
  }
  *pp_params = config_.pp_params();
}

void ForwardSimulation::InsertEgoToObstGroups(
    Frame* const frame, EudmScenario* const scenario, 
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line) {
  for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
    if (ref_line_info->reference_line().id() !=
        target_ref_line->reference_line().id()) {
      continue;
    }
    // clear ego
    auto& target_lane_obst_group =
        obstacle_groups_[target_ref_line->reference_line().id()];
    for (auto iter = target_lane_obst_group.begin();
         iter != target_lane_obst_group.end();) {
      if (iter->is_ego) {
        iter = target_lane_obst_group.erase(iter);
        break;
      } else {
        ++iter;
      }
    }

    // insert ego
    const CandidateTrajectoryPoint& pt =
        scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
    pnc::Box2d ego_box =
        pnc::TruckStateProvider::is_trailer_jointed()
            ? pnc::TruckHelper::TractorTrailerBox(pt.path_point())
            : pnc::TruckHelper::TractorBox(pt.path_point());
    SLBoundary sl_boundary;
    if (!ref_line_info->reference_line().GetSLBoundary(ego_box, &sl_boundary)) {
      break;
    }
    target_lane_obst_group.emplace_back(ObstacleInfo(
        "", sl_boundary, ego_box, true,
        pnc::TruckConfigProvider::GetConfig().tractor_config().length(),
        pnc::TruckConfigProvider::GetConfig().tractor_config().width(),
        pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base(),
        pt));
  }
}

void ForwardSimulation::SortObstaclesOnEachLane() {
  for (auto& it : obstacle_groups_) {
    auto& obst_vec = it.second;
    std::sort(obst_vec.begin(), obst_vec.end(),
              [](const ObstacleInfo& a, const ObstacleInfo& b) {
                return a.sl_boundary.start_s() < b.sl_boundary.start_s();
              });
  }
}

bool ForwardSimulation::GetTargetPath(
    const DcpAction& action, Frame* const frame,
    std::vector<pnc::PathPoint>* const target_path) {
  bool find_target_path = false;
  auto cur_ref_line_info = frame->GetCurrentReferenceLineInfo();
  auto left_ref_line_info = frame->GetLeftReferenceLineInfo();
  auto right_ref_line_info = frame->GetRightReferenceLineInfo();
  if (action.lat_action() == EudmLatAction::LANE_KEEPING &&
      cur_ref_line_info != nullptr) {
    *target_path = cur_ref_line_info->reference_line().reference_points();
    find_target_path = true;
  } else if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT &&
             left_ref_line_info != nullptr) {
    *target_path = left_ref_line_info->reference_line().reference_points();
    find_target_path = true;
  } else if (action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT &&
             right_ref_line_info != nullptr) {
    *target_path = right_ref_line_info->reference_line().reference_points();
    find_target_path = true;
  }

  return find_target_path;
}

const std::shared_ptr<ReferenceLineInfo> ForwardSimulation::GetTargetRefLine(
    const DcpAction& action, Frame* const frame) {
  if (action.lat_action() == EudmLatAction::LANE_KEEPING) {
    auto ref_line = frame->GetCurrentReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  } else if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT) {
    auto ref_line = frame->GetLeftReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  } else if (action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
    auto ref_line = frame->GetRightReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  } else if (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    auto ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (ref_line != nullptr) return ref_line;
  }
  return nullptr;
}

bool ForwardSimulation::FindEgosLeadingVehicle(
    Frame* const frame, const CandidateTrajectoryPoint& initial_point,
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
    std::pair<std::string, LonState>* const leading_vehicle,
    bool* const is_collision) {
  // // AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle start";
  // Default: virtual leader so leading_vehicle always has a valid value.
  leading_vehicle->first = "virtual_leader";
  leading_vehicle->second = LonState(1000.0, initial_point.v(), 0.0);
  bool find_leading_vehicle = false;
  const double lateral_range = config_.lateral_range();

  // 1. find leading vehicle on target lane
  std::string target_lane_id = target_ref_line->reference_line().id();
  const auto& obst_group = obstacle_groups_[target_lane_id];
  bool find_ego = false;
  bool find_leading_vehicle_target_lane = false;
  std::pair<std::string, LonState> leading_vehicel_target_lane;
  ObstacleInfo ego_on_target_lane;
  for (size_t i = 0; i < obst_group.size(); ++i) {
    if (!obst_group[i].is_ego && !find_ego) {
      continue;
    } else if (obst_group[i].is_ego && !find_ego) {
      find_ego = true;
      ego_on_target_lane = obst_group[i];
      continue;
    }
    const ObstacleInfo& obst_info = obst_group[i];
    const double longi_distance = obst_info.sl_boundary.start_s() -
                                  ego_on_target_lane.sl_boundary.end_s();
    if (obst_info.sl_boundary.start_l() <
            ego_on_target_lane.sl_boundary.end_l() + lateral_range &&
        obst_info.sl_boundary.end_l() >
            ego_on_target_lane.sl_boundary.start_l() - lateral_range &&
        longi_distance > 0.0) {
      if (obst_info.bounding_box.IsOverlap(ego_on_target_lane.bounding_box)) {
        ADEBUG << "ego collides with leading obstacles on target lane";
        *is_collision = true;
        return false;
      }
      find_leading_vehicle_target_lane = true;
      leading_vehicel_target_lane.first = obst_info.obst_id;
      leading_vehicel_target_lane.second =
          LonState(longi_distance, obst_info.pt.v(), obst_info.pt.a());
      break;  // found the closest vehicle ahead, stop searching
    }
  }
  find_leading_vehicle = find_leading_vehicle_target_lane;
  *leading_vehicle = leading_vehicel_target_lane;

  // 2. find leading vehicle on ego lane
  auto ego_ref_line = frame->FindNearestReferenceLineInfo(
      initial_point.path_point().x(), initial_point.path_point().y());
  if (ego_ref_line == nullptr) {
    return find_leading_vehicle;
  }
  std::string ego_lane_id = ego_ref_line->reference_line().id();
  bool find_leading_vehicle_ego_lane = false;
  std::pair<std::string, LonState> leading_vehicel_ego_lane;
  if (target_lane_id != ego_lane_id) {
    pnc::Box2d ego_box =
          pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
              : pnc::TruckHelper::TractorBox(initial_point.path_point());
    SLBoundary ego_sl_boundary;
    if (!ego_ref_line->reference_line().GetSLBoundary(ego_box,
                                                      &ego_sl_boundary)) {
      ADEBUG << "get ego sl boundary failed";
      return find_leading_vehicle;
    }
    const auto& obst_group_ego_lane = obstacle_groups_[ego_lane_id];
    for (size_t i = 0; i < obst_group_ego_lane.size(); ++i) {
      const ObstacleInfo& obst_info = obst_group_ego_lane[i];
      if (obst_info.sl_boundary.start_l() >
              ego_sl_boundary.end_l() + lateral_range ||
          obst_info.sl_boundary.end_l() <
              ego_sl_boundary.start_l() - lateral_range) {
        continue;
      }
      const double longi_distance =
          obst_info.sl_boundary.start_s() - ego_sl_boundary.end_s();
      if (longi_distance > 0.0) {
        if (obst_info.bounding_box.IsOverlap(ego_box)) {
          ADEBUG << "ego collides with leading obstacles on ego lane";
          *is_collision = true;
          return false;
        }
        leading_vehicel_ego_lane.first = obst_info.obst_id;
        leading_vehicel_ego_lane.second =
            LonState(longi_distance, obst_info.pt.v(), obst_info.pt.a());
        find_leading_vehicle_ego_lane = true;
        break;
      }
    }
  }

  // 3. select leading vehicle
  if (find_leading_vehicle_target_lane && find_leading_vehicle_ego_lane) {
    find_leading_vehicle = true;
    // select the vehicle results in larger deceleration
    IntelligentDriverModel idm;
    IdmConfigs idm_params = config_.moderate_idm_params();
    IDMParameters idm_params_struct{
        idm_params.desired_velocity(),  idm_params.desired_time_headway(),
        idm_params.max_acceleration(),  idm_params.comfortable_deceleration(),
        idm_params.min_safe_distance(), idm_params.acceleration_exponent()};
    idm.Init(idm_params_struct);
    double acc_target_lane = idm.ComputeAcceleration(
        initial_point.v(), leading_vehicel_target_lane.second(1),
        leading_vehicel_target_lane.second(0));
    double acc_ego_lane = idm.ComputeAcceleration(
        initial_point.v(), leading_vehicel_ego_lane.second(1),
        leading_vehicel_ego_lane.second(0));
    if (acc_target_lane < acc_ego_lane) {
      *leading_vehicle = leading_vehicel_target_lane;
    } else {
      *leading_vehicle = leading_vehicel_ego_lane;
    }
  } else if (find_leading_vehicle_target_lane) {
    find_leading_vehicle = true;
    *leading_vehicle = leading_vehicel_target_lane;
  } else if (find_leading_vehicle_ego_lane) {
    find_leading_vehicle = true;
    *leading_vehicle = leading_vehicel_ego_lane;
  }

  return find_leading_vehicle;
}

void ForwardSimulation::FindObstsLeadingVehicle(
    size_t index, const std::vector<ObstacleInfo>& obst_vec,
    LonState* const leading_lon_state) {
  if (index < obst_vec.size() - 1) {
    auto& obst_info = obst_vec[index + 1];
    (*leading_lon_state)(0) = obst_info.sl_boundary.start_s();
    (*leading_lon_state)(1) = obst_info.pt.v();
    (*leading_lon_state)(2) = obst_info.pt.a();
  } else {
    (*leading_lon_state)(0) = 1e6;
    (*leading_lon_state)(1) = 0.0;
    (*leading_lon_state)(2) = 0.0;
  }
}

bool ForwardSimulation::IsObstacleOnLane(
    const std::string& lane_id, const std::vector<ProjectInfo>& project_infos) {
  for (const auto& pi : project_infos) {
    if (lane_id == pi.lane_id) {
      return true;
    }
  }
  return false;
}

ProjectInfo ForwardSimulation::FindObstacleProjectionInfo(
    const std::string& lane_id, const std::vector<ProjectInfo>& project_infos) {
  for (const auto& pi : project_infos) {
    if (lane_id == pi.lane_id) {
      return pi;
    }
  }
  ProjectInfo project_info;
  return project_info;
}

double ForwardSimulation::WheelBaseEstimation(double length) {
  constexpr double kWheelBaseRatio = 0.6;
  constexpr double kMaxWheelBase = 6.0;
  return std::min(length * kWheelBaseRatio, kMaxWheelBase);
}

} // namespace planning
} // namespace deepway
