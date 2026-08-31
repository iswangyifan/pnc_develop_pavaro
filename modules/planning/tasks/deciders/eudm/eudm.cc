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
  if (!task_config_.enabled()) {
    AERROR << "Skip EUDM according config.";
    return true;
  }
  if (reference_line_info == nullptr || frame == nullptr) {
    return false;
  }
  Task::Process(reference_line_info,frame);

  // Print all reference line IDs and path IDs
  AINFO << "EUDM ref_lines: current=" << reference_line_info->path_id()
        << ", total=" << frame_->GetReferenceLineInfos().size();
  for (const auto& ref_info : frame_->GetReferenceLineInfos()) {
    AINFO << " ref_line: id=" << ref_info->reference_line().id()
          << " path_id=" << ref_info->path_id()
          << " length=" << ref_info->reference_line().length()
          << " lane_order=" << ref_info->reference_line().lane_order()
          << " is_from_platooning_member=" << ref_info->reference_line().is_from_platooning_member()
          << " left_lane_id=" << ref_info->reference_line().left_lane_id()
          << " right_lane_id=" << ref_info->reference_line().right_lane_id()
          << " lane_type=" << ref_info->reference_line().lane_type()
          << " lane_width=" << ref_info->reference_line().lane_width();
  }
  AINFO << "EUDM lead_vehicle: id="
        << (LeadVehicle::Instance()->is_valided()
                ? LeadVehicle::Instance()->obstacle_ptr()->id()
                : "none")
        << " lane_id=\"" << LeadVehicle::Instance()->lane_id()
        << " speed=" << LeadVehicle::Instance()->speed()
        << " acc=" << LeadVehicle::Instance()->acceleration()
        << " is_lane_change=" << LeadVehicle::Instance()->is_lane_change()
        << " lane_change_start_point_x="
        << LeadVehicle::Instance()->lane_change_start_point().x()
        << " lane_change_start_point_y="
        << LeadVehicle::Instance()->lane_change_start_point().y()
        << " lane_change_start_point_theta="
        << LeadVehicle::Instance()->lane_change_start_point().theta()
        << " lane_change_direction=" << LeadVehicle::Instance()->lane_change_direction();
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    const auto& traj = LeadVehicle::Instance()->obstacle_ptr()->trajectory();
    AINFO << "EUDM lead_vehicle pred_traj: size="
          << traj.trajectory_point_size();
    for (int i = 0; i < traj.trajectory_point_size(); ++i) {
      const auto& tp = traj.trajectory_point(i);
      AINFO << "  pred_traj[" << i << "]: t=" << tp.relative_time()
            << " x=" << tp.path_point().x()
            << " y=" << tp.path_point().y()
            << " v=" << tp.v() << " a=" << tp.a();
    }
  }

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

  // Print forward-simulation trajectories (ego + key vehicles) and prediction
  // trajectories of other key vehicles.
  // const auto& eudm_data_ref = *frame_->eudm_data();
  // for (int si = 0; si < eudm_data_ref.key_scenarios_size(); ++si) {
  //   const auto& scen = eudm_data_ref.key_scenarios(si);
  //   AINFO << "[EUDM/PredTraj] scenario[" << si << "] policy="
  //         << EudmLatAction_Name(scen.ego_policy_label())
  //         << " key_obstacles=" << scen.key_obstacles_size();
  //   for (int oi = 0; oi < scen.key_obstacles_size(); ++oi) {
  //     const auto& obst = scen.key_obstacles(oi);
  //     AINFO << "[EUDM/PredTraj]   obst[" << oi << "] id=" << obst.id()
  //           << " target_lane=" << obst.target_lane_id()
  //           << " pred_points=" << obst.trajectory_size();
  //     for (int pi = 0; pi < obst.trajectory_size(); ++pi) {
  //       const auto& tp = obst.trajectory(pi);
  //       AINFO << "[EUDM/PredTraj]     [" << pi << "] t=" << tp.relative_time()
  //             << " x=" << tp.path_point().x()
  //             << " y=" << tp.path_point().y()
  //             << " v=" << tp.v() << " a=" << tp.a();
  //     }
  //   }
  // }
  // for (int fi = 0; fi < eudm_data_ref.simulated_futures_size(); ++fi) {
  //   const auto& future = eudm_data_ref.simulated_futures(fi);
  //   const auto& seq = future.action_sequence();
  //   AINFO << "[EUDM/SimTraj] future[" << fi << "] cost=" << future.cost()
  //         << " main=" << EudmLatAction_Name(seq.main_lat_action())
  //         << "/" << EudmLonAction_Name(seq.main_lon_action())
  //         << " scenarios=" << future.realized_scenarios_size();
  //   for (int sr = 0; sr < future.realized_scenarios_size(); ++sr) {
  //     const auto& scen = future.realized_scenarios(sr);
  //     AINFO << "[EUDM/SimTraj]   scenario[" << sr << "] ego_points="
  //           << scen.ego_trajectory_size()
  //           << " key_obstacles=" << scen.key_obstacles_size();
  //     for (int pi = 0; pi < scen.ego_trajectory_size(); ++pi) {
  //       const auto& tp = scen.ego_trajectory(pi);
  //       if (pi % 5 == 0) {
  //         AINFO << "[EUDM/SimTraj]     ego[" << pi << "] t=" << tp.relative_time()
  //               << " x=" << tp.path_point().x()
  //               << " y=" << tp.path_point().y()
  //               << " v=" << tp.v() << " a=" << tp.a();
  //       }
  //     }
  //     for (int oi = 0; oi < scen.key_obstacles_size(); ++oi) {
  //       const auto& obst = scen.key_obstacles(oi);
  //       AINFO << "[EUDM/SimTraj]   obst[" << oi << "] id=" << obst.id()
  //             << " sim_points=" << obst.trajectory_size();
  //       for (int pi = 0; pi < obst.trajectory_size(); ++pi) {
  //         const auto& tp = obst.trajectory(pi);
  //         AINFO << "[EUDM/SimTraj]     [" << pi << "] t=" << tp.relative_time()
  //               << " x=" << tp.path_point().x()
  //               << " y=" << tp.path_point().y()
  //               << " v=" << tp.v() << " a=" << tp.a();
  //       }
  //     }
  //   }
  // }

  // 4. Polocy Evaluation: Evaluate the cost of each policiy weighted by
  // critical scenarios, and select the best action sequence
  evaluation_->Evaluate(frame_);
  double t4 = pnc::Time::WallNowInSeconds();
  AINFO << "EUDM::evaluation_ done, cost=" << (t4 - t3) * 1000.0 << "ms"
        << ", total=" << (t4 - t0) * 1000.0 << "ms";

  auto* eudm_data = frame_->eudm_data();

  // Print backup trajectory for debugging
  if (eudm_data->has_backup_future()) {
    const auto& backup = eudm_data->backup_future();
    for (int sr = 0; sr < backup.realized_scenarios_size(); ++sr) {
      const auto& scen = backup.realized_scenarios(sr);
      AINFO << "EUDM_BACKUP_TRAJ_START traj_size=" << scen.ego_trajectory_size();
      for (int pi = 0; pi < scen.ego_trajectory_size(); ++pi) {
        const auto& tp = scen.ego_trajectory(pi);
        AINFO << "EUDM_BACKUP_TRAJ " << tp.path_point().x()
              << " " << tp.path_point().y()
              << " " << tp.path_point().theta()
              << " " << tp.v() << " " << tp.a()
              << " " << tp.relative_time()
              << " " << tp.path_point().s();
      }
      AINFO << "EUDM_BACKUP_TRAJ_END";
    }
  }

  // Print ranked action sequences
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
  
  // Print optimal future's forward simulation trajectories (ego + key obstacles)
  if (eudm_data->opt_future_size() > 0) {
    const auto& opt_future = eudm_data->opt_future(0);
    AINFO << "EUDM_TRAJ_OPTIMAL cost=" << opt_future.cost();
    for (int sr = 0; sr < opt_future.realized_scenarios_size(); ++sr) {
      const auto& scen = opt_future.realized_scenarios(sr);
      // Ego trajectory
      for (int pi = 0; pi < scen.ego_trajectory_size(); ++pi) {
        const auto& tp = scen.ego_trajectory(pi);
        AINFO << "EUDM_TRAJ ego " << tp.path_point().x()
              << " " << tp.path_point().y()
              << " " << tp.path_point().theta()
              << " " << tp.v() << " " << tp.a()
              << " " << tp.relative_time()
              << " " << tp.delta();
      }
      // Key obstacle trajectories (forward simulation)
      for (int oi = 0; oi < scen.key_obstacles_size(); ++oi) {
        const auto& obst = scen.key_obstacles(oi);
        for (int pi = 0; pi < obst.trajectory_size(); ++pi) {
          const auto& tp = obst.trajectory(pi);
          AINFO << "EUDM_TRAJ " << obst.id()
                << " " << tp.path_point().x()
                << " " << tp.path_point().y()
                << " " << tp.path_point().theta()
                << " " << tp.v() << " " << tp.a()
                << " " << tp.relative_time()
                << " " << tp.delta();
        }
        // // Prediction trajectory for this obstacle (from frame)
        // for (auto* obs : frame_->obstacles()) {
        //   if (obs->id() == obst.id()) {
        //     for (const auto& tp : obs->trajectory().trajectory_point()) {
        //       AINFO << "EUDM_PRED " << obst.id()
        //             << " " << tp.path_point().x()
        //             << " " << tp.path_point().y()
        //             << " " << tp.path_point().theta()
        //             << " " << tp.v() << " " << tp.a()
        //             << " " << tp.relative_time();
        //     }
        //     break;
        //   }
        // }
      }
    }
  }
  // // Print reference lines for lane visualization (used by
  // // plot_eudm_mcto_compare.py to draw the platoon leader ref line '9999').
  // for (const auto& ref_line_info : frame_->GetReferenceLineInfos()) {
  //   const auto& ref_line = ref_line_info->reference_line();
  //   const double lane_width = ref_line.lane_width();
  //   for (const auto& pt : ref_line.reference_points()) {
  //     AINFO << "EUDM_REF_LINE " << ref_line.id()
  //           << " " << pt.x() << " " << pt.y()
  //           << " " << pt.theta() << " " << lane_width;
  //   }
  // }

  if (eudm_data->opt_future_size() > 0) {
    internal_->mutable_planning_status()
        ->mutable_eudm_status()
        ->mutable_eudm_action_sequence()
        ->CopyFrom(frame_->eudm_data()->opt_future(0).action_sequence());
  }

  AINFO << "EUDM_CYCLE_END";

  return true;
}

}  // namespace planning
}  // namespace deepway