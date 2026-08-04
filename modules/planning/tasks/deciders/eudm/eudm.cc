/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/time/time.h"
#include "tasks/deciders/eudm/eudm.h"
#include "tasks/deciders/eudm/dcp_tree/lane_follow_dcp_tree.h"
#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"
#include "tasks/deciders/eudm/evaluation/lane_follow_evaluation.h"
#include "platoon/lead_vehicle.h"

#include <chrono>

namespace deepway {
namespace planning {

EUDM::EUDM(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal) 
    : Task(config, internal) {
  task_config_ = config_.eudm_config();
  AINFO << "EUDM::Construct" ;
}

void EUDM::Init(const pnc::TaskConfig& config) {
  AINFO << "EUDM::Init called, config: " << config.DebugString();
  config_ = config;
  task_config_ = config_.eudm_config();
  
  forward_simulation_.reset(new ForwardSimulation(
      task_config_.forward_simulation_config(), internal_));
  switch (internal_->planning_status().scenario_status().scenario_type()) {
    case pnc::ScenarioType::LANE_FOLLOW:
    case pnc::ScenarioType::RAMP:
    case pnc::ScenarioType::PLATOON:
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
    case pnc::ScenarioType::EMERGENCY_STOP:
    case pnc::ScenarioType::INTERACTIVE:
      dcp_tree_.reset(new LaneFollowDcpTree(task_config_.dcp_tree_config(), internal_));
      key_scenarios_.reset(new LaneFollowKeyScenarios(task_config_.key_scenarios_config(), internal_));
      evaluation_.reset(new LaneFollowEvaluation(task_config_.evaluation_config(), internal_));
      break;
    default:
      AERROR << "Planning scenario type error";
      break;
  }
}

void EUDM::Reset() {

}

bool EUDM::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
       if (reference_line_info == nullptr || frame == nullptr) {
    return false;
  }
  Task::Process(reference_line_info,frame);
  ADEBUG << "EUDM::Process: " << task_config_.enabled();

  

  // 1. Guided Action Branching: generate dcp tree according to current planning
  // scenario
  double t0 = pnc::Time::WallNowInSeconds();
  if (!dcp_tree_->Generate(frame_)) {
    AINFO << "EUDM::dcp_tree_ Generate failed";
    return false;
  }
  double t1 = pnc::Time::WallNowInSeconds();
  AINFO << "EUDM::dcp_tree_ done, action_sequences="
        << frame_->eudm_data()->action_sequences_size()
        << ", cost=" << (t1 - t0) * 1000.0 << "ms";

  // 2. Guided Observation Branching: conditioning on ego policy, pick out
  // relevant obstacles, and generate critical scenarios for forward simulation
  if (!key_scenarios_->Generate(frame_)) {
    AINFO << "EUDM::key_scenarios_ Generate failed";
    return false;
  }
  double t2 = pnc::Time::WallNowInSeconds();
  AINFO << "EUDM::key_scenarios_ done, scenarios="
        << frame_->eudm_data()->key_scenarios_size()
        << ", cost=" << (t2 - t1) * 1000.0 << "ms";

  // 3. Multi-agent Forward Simulation: closed-loop forward simulation to
  // realize each critical scenario
  if (!forward_simulation_->ClosedLoopSimulate(frame_)) {
    AINFO << "EUDM::forward_simulation_ failed";
    return false;
  }
  double t3 = pnc::Time::WallNowInSeconds();
  AINFO << "EUDM::forward_simulation_ done, futures="
        << frame_->eudm_data()->simulated_futures_size()
        << ", cost=" << (t3 - t2) * 1000.0 << "ms";

  // 4. Polocy Evaluation: Evaluate the cost of each policiy weighted by
  // critical scenarios, and select the best action sequence
  evaluation_->Evaluate(frame_);
  double t4 = pnc::Time::WallNowInSeconds();
  AINFO << "EUDM::evaluation_ done, cost=" << (t4 - t3) * 1000.0 << "ms"
        << ", total=" << (t4 - t0) * 1000.0 << "ms";

  // Print ranked action sequences
  auto* eudm_data = frame_->eudm_data();
  AINFO << "EUDM ranked actions:";
  for (int i = 0; i < eudm_data->opt_future_size(); ++i) {
    const auto& future = eudm_data->opt_future(i);
    const auto& seq = future.action_sequence();
    AINFO << "  #" << (i + 1) << " cost=" << future.cost()
          << " main=" << EudmLatAction_Name(seq.main_lat_action())
          << "/" << EudmLonAction_Name(seq.main_lon_action())
          << " target=" << seq.target_lane_id()
          << " actions=" << seq.dcp_actions_size();
    for (int j = 0; j < seq.dcp_actions_size(); ++j) {
      const auto& act = seq.dcp_actions(j);
      AINFO << "    [" << j << "] "
            << EudmLatAction_Name(act.lat_action()) << "/"
            << EudmLonAction_Name(act.lon_action())
            << " t=" << act.during_time();
    }
  }
  if (eudm_data->has_backup_future()) {
    const auto& backup = eudm_data->backup_future().action_sequence();
    AINFO << "  backup: main=" << EudmLatAction_Name(backup.main_lat_action())
          << " lon=" << EudmLonAction_Name(backup.main_lon_action());
  }

  // Output lead vehicle ID for visualization
  if (LeadVehicle::Instance()->is_valided()) {
    AINFO << "EUDM_LEAD_ID " << LeadVehicle::Instance()->obstacle_ptr()->id();
  }

  // Output forward simulation trajectories for all optimal futures
  for (int fi = 0; fi < eudm_data->opt_future_size(); ++fi) {
    const auto& opt_future = eudm_data->opt_future(fi);
    const auto& seq = opt_future.action_sequence();
    // Output action info for this future
    AINFO << "EUDM_ACTION " << fi
          << " " << EudmLatAction_Name(seq.main_lat_action())
          << " " << EudmLonAction_Name(seq.main_lon_action())
          << " " << seq.dcp_actions_size();
    for (int j = 0; j < seq.dcp_actions_size(); ++j) {
      const auto& act = seq.dcp_actions(j);
      AINFO << "EUDM_ACTION " << fi << " step " << j
            << " " << EudmLatAction_Name(act.lat_action())
            << " " << EudmLonAction_Name(act.lon_action())
            << " " << act.during_time();
    }
    if (opt_future.realized_scenarios_size() > 0) {
      const auto& scenario = opt_future.realized_scenarios(0);
      // Print all key obstacle IDs for the optimal future
      if (fi == 0) {
        AINFO << "EUDM_OBST_IDS " << fi << " count="
              << scenario.key_obstacles_size();
        for (const auto& obst : scenario.key_obstacles()) {
          AINFO << "  " << obst.id();
        }
      }
      for (const auto& pt : scenario.ego_trajectory()) {
        AINFO << "EUDM_TRAJ " << fi << " ego " << pt.path_point().x() << " "
              << pt.path_point().y() << " " << pt.path_point().theta() << " "
              << pt.v() << " " << pt.a() << " " << pt.relative_time();
      }
      for (const auto& obst : scenario.key_obstacles()) {
        for (const auto& pt : obst.trajectory()) {
          AINFO << "EUDM_TRAJ " << fi << " " << obst.id() << " "
                << pt.path_point().x() << " " << pt.path_point().y() << " "
                << pt.path_point().theta() << " " << pt.v() << " " << pt.a()
                << " " << pt.relative_time();
        }
      }
    }
  }

  // Output prediction trajectories for visualization
  for (const auto& key_scenario : frame_->eudm_data()->key_scenarios()) {
    for (const auto& obst : key_scenario.key_obstacles()) {
      int n = obst.trajectory_size();
      double dt = 0.0;
      double total_time = 0.0;
      if (n >= 2) {
        dt = obst.trajectory(1).relative_time() -
             obst.trajectory(0).relative_time();
        total_time = obst.trajectory(n - 1).relative_time() -
                     obst.trajectory(0).relative_time();
      }
      AINFO << "EUDM_PRED_INFO " << obst.id() << " points=" << n
            << " dt=" << dt << " total_time=" << total_time;
      for (const auto& pt : obst.trajectory()) {
        AINFO << "EUDM_PRED " << obst.id() << " " << pt.path_point().x()
              << " " << pt.path_point().y() << " " << pt.path_point().theta()
              << " " << pt.v() << " " << pt.a() << " "
              << pt.relative_time();
      }
    }
  }

  internal_->mutable_planning_status()
      ->mutable_eudm_status()
      ->mutable_eudm_action_sequence()
      ->CopyFrom(frame_->eudm_data()->opt_future(0).action_sequence());


  return true;
}

}  // namespace planning
}  // namespace deepway