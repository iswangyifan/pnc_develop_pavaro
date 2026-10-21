/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <limits>
#include <cmath>
#include "common/time/time.h"
#include "common/logger/logger.h"
#include "common/thread_pool/thread_pool.h"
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
#include "common/util/coordinate.h"
#include "tasks/deciders/eudm/rss_checker/rss_checker.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"

namespace deepway {
namespace planning{

// 方向盘转速上限随车速变化：低速放开，高速维持 truck_config 里的 200 deg/s。
// 表内线性插值，表外取端点值。
constexpr double kSteerRateSpeed[] = {2.0, 5.0, 10.0, 15.0};          // m/s
constexpr double kSteerRateAtWheel[] = {900.0, 600.0, 300.0, 200.0};  // deg/s
constexpr int kSteerRateSize = 4;

// Platoon moderate -> conservative virtual obstacle: when enabled, a collision
// detected while forward-simulating the platoon-moderate action sequence
// (layers 1..N-1 all PLATOON_FOLLOWING/MODERATE) is recorded and turned into
// an extra, ego-only virtual obstacle for the platoon conservative forward
// simulation.  Defined here (inside eudm) so the change stays local to this
// module.
DEFINE_bool(enable_platoon_collision_virtual_obstacle, true,
            "enable platoon moderate collision virtual obstacle");

DEFINE_bool(enable_eudm_lc_steer_avoidance, true,
            "enable eudm lane-change side obstacle avoidance");

namespace {
// 卡车-挂车全局绑定表：trailer obst_id -> (leading_id, 成功帧计数)。
// 计数满 4 即永久绑定（同帧只计一次）；
// 任一 id 不在场景 key_obstacles 中即删除。
// 注意：planning 回调逐帧轮换线程池 worker 线程执行（实测 TID 每帧不同），
// 但帧间串行无并发，故用进程共享表（不能用 thread_local，否则跨帧丢失）。
struct TruckTrailerPairBinding {
  std::string leading_id;
  int success_count = 0;
  double last_count_time = -1.0;  // 最近计数的 planning_start_time
};
std::unordered_map<std::string, TruckTrailerPairBinding>
    g_truck_trailer_pair_bindings;

// 卡车-挂车全局绑定清理：trailer 或 leading 任一 id 不在
// frame->eudm_data()->key_scenarios() 的关键障碍物集合中即删除。
// 每 planning 帧在 SimulationInit 调用一次。
void CleanTruckTrailerBindings(Frame* const frame) {
  const auto in_key_obs = [&](const std::string& id) {
    for (const auto& scenario : frame->eudm_data()->key_scenarios()) {
      for (const auto& obst : scenario.key_obstacles()) {
        if (obst.id() == id) return true;
      }
    }
    return false;
  };
  for (auto it = g_truck_trailer_pair_bindings.begin();
       it != g_truck_trailer_pair_bindings.end();) {
    if (!in_key_obs(it->first) || !in_key_obs(it->second.leading_id)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] TruckTrailerBinding: removing binding for obst_id="
              << it->first;
      }
      it = g_truck_trailer_pair_bindings.erase(it);
    } else {
      ++it;
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    std::string dump;
    for (const auto& kv : g_truck_trailer_pair_bindings) {
      dump += kv.first + "->{leading=" + kv.second.leading_id +
              ",cnt=" + std::to_string(kv.second.success_count) +
              ",last_t=" + std::to_string(kv.second.last_count_time) + "} ";
    }
    AINFO << "[EUDM/ForwardSim] TruckTrailerBinding: after clean size="
          << g_truck_trailer_pair_bindings.size() << " [" << dump << "]";
  }
}
}  // namespace

// Gap 加塞优化 1（FindGapVehicles）：领航车后方紧贴加塞社会车辆、且自车追不上该加塞车时，
// 把 gap front 从领航车改判为加塞车，再找加塞车后方车辆作为新的gap rear；
// 无 gap rear 则不做贴边博弈。
DEFINE_bool(enable_eudm_gap_cutin_front_reassign, true,
            "reassign gap front to the cut-in vehicle behind the lead");

// Gap 加塞优化 2（FindGapVehicles）：改判触发条件中的“追不上加塞车”用运动学追及判定（GapCutInCatchUpInfeasible）给出：
// 在剩余仿真时间内自车（考虑自车车道前方慢车压速）能否追到与加塞车并排。
// 关闭时退回启发式（自车道前方不远处有比加塞车更慢的慢车阻挡 || 自车落后加塞车很多）。
// ApplyGapBasedPlanning保持原有 lat_track_offset 逻辑不变。
DEFINE_bool(enable_eudm_gap_catchup_gate, true,
            "use kinematic catch-up check to trigger the gap front reassignment");

thread_local std::unordered_map<std::string, std::vector<ForwardSimulation::ObstacleInfo>>
    ForwardSimulation::obstacle_groups_;
thread_local std::vector<pnc::PathPoint> ForwardSimulation::shifted_path_;
thread_local double ForwardSimulation::last_leading_s_ =
    std::numeric_limits<double>::max();
thread_local bool ForwardSimulation::cut_in_active_ = false;
thread_local bool ForwardSimulation::braking_comfort_ = false;
thread_local bool ForwardSimulation::pedestrian_ahead_ = false;
thread_local double ForwardSimulation::lat_track_offset_ = 0.0;
thread_local double ForwardSimulation::ego_platoon_l_ = 0.0;
thread_local pnc::TurnSignal ForwardSimulation::lc_turn_dir_ =
    pnc::TurnSignal::TURN_NONE;
thread_local double ForwardSimulation::lc_turn_dir_last_seen_time_ =
    -std::numeric_limits<double>::max();
thread_local double ForwardSimulation::cut_in_duration_ = 0.0;
thread_local bool ForwardSimulation::leading_vehicle_faster_ = false;
thread_local bool ForwardSimulation::sharp_turn_active_ = false;
thread_local int ForwardSimulation::sharp_turn_recovery_counter_ = 0;
thread_local std::string ForwardSimulation::last_leading_id_;
std::unordered_map<std::string, bool>
    ForwardSimulation::obs_is_static_;
std::string ForwardSimulation::lead_vehicle_target_lane_id_;
std::unordered_map<int, bool> ForwardSimulation::first_step_cut_in_active_;
std::unordered_map<int, double> ForwardSimulation::first_step_cut_in_duration_;
std::unordered_map<int, std::string>
    ForwardSimulation::last_lay1_first_step_leading_id_;
std::unordered_map<int, double>
    ForwardSimulation::last_lay1_first_step_leading_s_;
std::unordered_map<int, bool> ForwardSimulation::first_step_processed_;

// Lead vehicle precomputation: 30 steps of leader trajectory, shared by all futures.
bool ForwardSimulation::lead_precomputed_ = false;
std::vector<ForwardSimulation::LightObstacleInfo>
    ForwardSimulation::lead_precomputed_steps_;
int ForwardSimulation::lead_precomputed_step_index_ = 0;

ForwardSimulation::ForwardSimulation(
    const ForwardSimulationConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : config_(config), internal_(internal) {
  // 这两个是按横向行为（lat_key）存储的全局（非 thread_local）跨帧状态，
  // 初始化应在 eudm 建立时（EUDM::Init 里构造本对象）完成，而不是每帧的
  // SimulationInit 里重置。
  first_step_cut_in_active_.clear();
  first_step_cut_in_duration_.clear();
}

bool ForwardSimulation::ClosedLoopSimulate(Frame* const frame) {
  // AINFO << "[EUDM/ForwardSim] ClosedLoopSimulate start";
  const double t_start = pnc::Time::WallNowInSeconds();

  if (!SimulationInit(frame)) {
    AERROR << "Closed loop simulation init failed";
    return false;
  }

  const double t_init = pnc::Time::WallNowInSeconds();

  // Build obstacle id -> is_static flag map from frame obstacles, shared
  // across all futures and scenarios in this planning cycle.
  obs_is_static_.clear();
  obs_is_static_.reserve(frame->obstacles().size());
  for (const auto* frame_obst : frame->obstacles()) {
    obs_is_static_[frame_obst->id()] = frame_obst->is_static();
  }

  if (!ConstructFutures(frame)) {
    AERROR << "Construct Futures Failed.";
    return false;
  }

  // Compute ego's lateral position on the platoon leader reference line.
  // Used by the lane-change side avoidance to infer the leader's turn
  // direction when no turn signal is latched.
  ego_platoon_l_ = 0.0;
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    pnc::SLPoint ego_sl;
    if (platoon_ref_line->reference_line().XYToSL(
            pnc::Vec2d(plannig_start_point_.path_point().x(),
                       plannig_start_point_.path_point().y()),
            &ego_sl)) {
      ego_platoon_l_ = ego_sl.l();
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/LCSteer] ego_platoon_l=" << ego_platoon_l_;
  }

  // Leader turn / lane-change direction for this planning cycle.  The
  // direction is latched from the leader's turn signal and, once a signal has
  // been seen, kept for kLcTurnDirHoldTime even after the signal is switched
  // off ("领航灯" 熄灭后仍保留), so the lane-change side avoidance is not
  // dropped mid-manoeuvre.  The ego-lateral-offset fallback is applied at the
  // point of use, not here.
  {
    constexpr double kLcTurnDirHoldTime = 10.0;  // s
    const double now = pnc::Time::WallNowInSeconds();
    const pnc::TurnSignal signal =
        LeadVehicle::Instance()->current_turn_signal();
    if (signal == pnc::TurnSignal::TURN_LEFT ||
        signal == pnc::TurnSignal::TURN_RIGHT) {
      lc_turn_dir_ = signal;
      lc_turn_dir_last_seen_time_ = now;
    } else if (now - lc_turn_dir_last_seen_time_ > kLcTurnDirHoldTime) {
      // Signal off for longer than the hold: clear the latched direction.
      lc_turn_dir_ = pnc::TurnSignal::TURN_NONE;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/LCSteer] lc_turn_dir=" << static_cast<int>(lc_turn_dir_)
            << " signal=" << static_cast<int>(signal)
            << " hold_age=" << (now - lc_turn_dir_last_seen_time_)
            << " ego_platoon_l=" << ego_platoon_l_;
    }
  }

  const double t_construct = pnc::Time::WallNowInSeconds();

  bool platoon_moderate_ok = true;
  auto simulate_future = [&](Future* const future) {
    const double t_future_start = pnc::Time::WallNowInSeconds();
    if (!SimulateOneFuture(frame, future)) {
      future->set_cost(std::numeric_limits<double>::infinity());
      if (IsLatLonSequence(future->action_sequence(),
                           EudmLatAction::PLATOON_FOLLOWING,
                           EudmLonAction::MODERATE)) {
        platoon_moderate_ok = false;
      }
    }
    const double t_future_end = pnc::Time::WallNowInSeconds();
    AINFO << "[EUDM/ForwardSim] SimulateOneFuture id=" << future->id()
          << " cost=" << future->cost()
          << " time=" << (t_future_end - t_future_start) * 1000.0
          << "ms";
  };

  if (FLAGS_enable_platoon_collision_virtual_obstacle) {
    // Phase 1: simulate the platoon-moderate action sequence first so a
    // collision it hits can be recorded.  是否推演成功由 simulate_future
    // 里的 platoon_moderate_ok 统一记录。
    for (auto& future : futures_) {
      if (IsLatLonSequence(future.action_sequence(),
                           EudmLatAction::PLATOON_FOLLOWING,
                           EudmLonAction::MODERATE)) {
        simulate_future(&future);
      }
    }
    // Turn the recorded collision into an extra, ego-only virtual obstacle.
    BuildVirtualObstacle();
    // Phase 2: simulate the remaining futures in the original order.  The
    // platoon-conservative action sequences use the virtual obstacle.
    for (auto& future : futures_) {
      if (IsLatLonSequence(future.action_sequence(),
                           EudmLatAction::PLATOON_FOLLOWING,
                           EudmLonAction::MODERATE)) {
        continue;
      }
      // platoon-moderate 推演成功时跟车方案已可用，lanekeeping 的
      // conservative/aggressive 队列不再推演；置成 inf 让下面按 cost 收集
      // simulated_futures 的循环直接把它剔除。
      if (platoon_moderate_ok &&
          (IsLatLonSequence(future.action_sequence(),
                            EudmLatAction::LANE_KEEPING,
                            EudmLonAction::CONSERVATIVE) ||
           IsLatLonSequence(future.action_sequence(),
                            EudmLatAction::LANE_KEEPING,
                            EudmLonAction::AGGRESSIVE))) {
        if (FLAGS_enable_eudm_debug_print) {
          ADEBUG << "[EUDM/ForwardSim] skip lanekeeping CONSERVATIVE/AGGRESSIVE "
                 << ": platoon moderate simulated ok";
        }
        future.set_cost(std::numeric_limits<double>::infinity());
        continue;
      }
      simulate_future(&future);
    }
  } else {
    // Forward simulation with for loop
    for (auto& future : futures_) {
      simulate_future(&future);
    }
  }
  const double t_simulate = pnc::Time::WallNowInSeconds();

  for (auto& future : futures_) {
    if (!std::isinf(future.cost())) {
      frame->mutable_eudm_data()->add_simulated_futures()->Swap(&future);
    }
  }
  const double t_update = pnc::Time::WallNowInSeconds();
  // Always generate a default backup future: deceleration-to-stop along
  // the platoon leader's reference line with max jerk and deceleration.
  GenerateBackupFuture(frame);
  const double t_backup = pnc::Time::WallNowInSeconds();

  AINFO << "[EUDM/ForwardSim] ClosedLoopSimulate timing: init="
        << (t_init - t_start) * 1000.0
        << "ms construct=" << (t_construct - t_init) * 1000.0
        << "ms simulate=" << (t_simulate - t_construct) * 1000.0
        << "ms (futures=" << futures_.size() << ")"
        << " update=" << (t_update - t_simulate) * 1000.0
        << "ms backup=" << (t_backup - t_update) * 1000.0
        << "ms total=" << (t_backup - t_start) * 1000.0 << "ms";

  return true;
}

bool ForwardSimulation::SimulationInit(Frame* const frame) {
  CleanTruckTrailerBindings(frame);
  const auto& pnc_start = frame->planning_start_point();
  wheel_base_ =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  plannig_start_point_.mutable_path_point()->CopyFrom(pnc_start.path_point());
  plannig_start_point_.set_v(pnc_start.v());
  plannig_start_point_.set_is_lead(false);
  plannig_start_point_.set_a(pnc_start.a());
  plannig_start_point_.set_relative_time(pnc_start.relative_time());
  plannig_start_point_.set_delta(
      std::atan(pnc_start.path_point().kappa() * wheel_base_));
  safety_checker_ptr_ =
      std::make_unique<SafetyChecker>(config_.safety_checker_config(), frame);
  lead_precomputed_ = false;
  lead_precomputed_step_index_ = 0;
  last_leading_s_ = std::numeric_limits<double>::max();
  cut_in_active_ = false;
  cut_in_duration_ = 0.0;
  leading_vehicle_faster_ = false;
  pedestrian_ahead_ = false;
  lat_track_offset_ = 0.0;
  // Reset the per-lateral-behavior first-step processed flags so that each
  // lateral behavior runs the if (ego_trajectory_size() == 1) logic at most
  // once in this planning cycle.
  first_step_processed_.clear();
  // Clear the platoon moderate -> conservative virtual obstacle state.
  platoon_moderate_collision_ = PlatoonCollisionRecord();
  active_virtual_obstacle_ = VirtualObstacle();
  return true;
}

void ForwardSimulation::UpdateSharpTurnState(Frame* const frame) {
  // === Locking (detection) ===
  if (!sharp_turn_active_) {
    bool should_lock = false;
    const double ego_v = frame->planning_start_point().v();
    const double ego_heading =
        frame->planning_start_point().path_point().theta();

    // Condition 1: lead vehicle heading diff > 80 deg AND speed < 5 m/s
    if (LeadVehicle::Instance()->is_valided() && ego_v < 5.0) {
      const double lead_heading =
          LeadVehicle::Instance()->current_path_point().theta();
      const double heading_diff =
          std::fabs(pnc::NormalizeAngle(ego_heading - lead_heading));
      if (heading_diff > 70.0 * M_PI / 180.0) {
        should_lock = true;
      }
    }

    // Condition 2: curvature radius < 100 m AND speed < 5 m/s
    if (!should_lock && ego_v < 5.0) {
      const double kappa =
          frame->planning_start_point().path_point().kappa();
      const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon
                                     ? 1.0 / std::abs(kappa)
                                     : std::numeric_limits<double>::max();
      if (turn_radius < 50.0) {
        should_lock = true;
      }
    }

    if (should_lock) {
      sharp_turn_active_ = true;
      sharp_turn_recovery_counter_ = 0;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] SharpTurn: LOCKED";
      }
    }
    return;
  }

  // === Recovery ===
  constexpr double kRecoveryHeadingThreshold = 10.0 * M_PI / 180.0;  // 15 deg
  constexpr double kRecoveryLateralDist = 0.4;                         // m
  constexpr int kRecoveryFrames = 10;

  double heading_error = std::numeric_limits<double>::max();
  if (LeadVehicle::Instance()->is_valided()) {
    const double ego_heading =
        frame->planning_start_point().path_point().theta();
    const double lead_heading =
        LeadVehicle::Instance()->current_path_point().theta();
    heading_error = std::fabs(pnc::NormalizeAngle(ego_heading - lead_heading));
  }

  double ego_l_dist = std::numeric_limits<double>::max();
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    pnc::SLPoint ego_sl;
    pnc::Vec2d ego_xy(frame->planning_start_point().path_point().x(),
                      frame->planning_start_point().path_point().y());
    if (platoon_ref_line->reference_line().XYToSL(ego_xy, &ego_sl)) {
      ego_l_dist = std::fabs(ego_sl.l());
    }
  }

  if (heading_error < kRecoveryHeadingThreshold &&
      ego_l_dist < kRecoveryLateralDist) {
    ++sharp_turn_recovery_counter_;
  } else {
    sharp_turn_recovery_counter_ = 0;
  }

  if (sharp_turn_recovery_counter_ >= kRecoveryFrames) {
    sharp_turn_active_ = false;
    sharp_turn_recovery_counter_ = 0;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] SharpTurn: UNLOCKED";
    }
  }
}

bool ForwardSimulation::ConstructFutures(Frame* const frame) {
  UpdateSharpTurnState(frame);
  futures_.clear();
  int id = 0;
  for (const auto& action_sequence : frame->eudm_data()->action_sequences()) {
    for (const auto& key_scenario : frame->eudm_data()->key_scenarios()) {
      if (action_sequence.main_lat_action() == key_scenario.ego_policy_label()) {
        if (FLAGS_enable_eudm_debug_print) {
          std::string actions_str;
          for (int k = 0; k < action_sequence.dcp_actions_size(); ++k) {
            if (!actions_str.empty()) actions_str += " -> ";
            const auto& act = action_sequence.dcp_actions(k);
            actions_str += EudmLatAction_Name(act.lat_action()) + "/" +
                           EudmLonAction_Name(act.lon_action()) +
                           "(" + std::to_string(act.during_time()) + "s)";
          }
          AINFO << "[EUDM/ForwardSim] ConstructFutures: pair id=" << id
          << " main_lat=" << EudmLatAction_Name(action_sequence.main_lat_action())
          << " scenario_label=" << EudmLatAction_Name(key_scenario.ego_policy_label())
          << " actions=[" << actions_str << "]";
        }

        futures_.emplace_back();
        auto& future = futures_.back();
        future.set_id(id);
        future.set_cost(0.0);
        future.mutable_action_sequence()->CopyFrom(action_sequence);
        future.add_realized_scenarios()->CopyFrom(key_scenario);
        ++id;
      } 
    }
  }

  // Clean up stale per-lateral-behavior lay1-first-step records.  Lateral
  // behaviors that are not part of the current dcp tree output's action
  // sequences (their lay1 main_lat_action) are not simulated in this frame,
  // so their recorded "previous forward simulation first-step leading vehicle"
  // and per-behavior first-step cut-in flag must be reset.  Otherwise, when
  // such a behavior reappears later, the stale previous id would falsely
  // trigger a cut-in on its very first state.
  {
    std::vector<int> stale_lat_keys;
    // Collect all lat keys recorded across the per-behavior maps.
    std::vector<int> recorded_keys;
    recorded_keys.reserve(
        last_lay1_first_step_leading_id_.size() +
        first_step_cut_in_active_.size() +
        first_step_cut_in_duration_.size());
    for (const auto& kv : last_lay1_first_step_leading_id_) {
      recorded_keys.push_back(kv.first);
    }
    for (const auto& kv : first_step_cut_in_active_) {
      recorded_keys.push_back(kv.first);
    }
    for (const auto& kv : first_step_cut_in_duration_) {
      recorded_keys.push_back(kv.first);
    }
    std::sort(recorded_keys.begin(), recorded_keys.end());
    recorded_keys.erase(
        std::unique(recorded_keys.begin(), recorded_keys.end()),
        recorded_keys.end());
    for (const int lat_key : recorded_keys) {
      bool present = false;
      for (const auto& action_sequence : frame->eudm_data()->action_sequences()) {
        if (action_sequence.dcp_actions_size() > 1 &&
            static_cast<int>(action_sequence.dcp_actions(1).lat_action()) ==
                lat_key) {
          present = true;
          break;
        }
      }
      if (!present) {
        stale_lat_keys.push_back(lat_key);
      }
    }
    for (const int lat_key : stale_lat_keys) {
      last_lay1_first_step_leading_id_.erase(lat_key);
      last_lay1_first_step_leading_s_.erase(lat_key);
      first_step_cut_in_active_.erase(lat_key);
      first_step_cut_in_duration_.erase(lat_key);
    }
    // Print the remaining elements of last_lay1_first_step_leading_id_
    // (keyed by lateral behavior) after the stale cleanup.
    for (const auto& kv : last_lay1_first_step_leading_id_) {
      const double prev_s = last_lay1_first_step_leading_s_[kv.first];
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] ConstructFutures: last_lay1_leading_id["
        << EudmLatAction_Name(static_cast<EudmLatAction>(kv.first))
        << "]=" << kv.second << " s=" << prev_s;
      }
    }
  }

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] ConstructFutures: action_sequences="
    << frame->eudm_data()->action_sequences_size()
    << " key_scenarios=" << frame->eudm_data()->key_scenarios_size()
    << " futures=" << futures_.size();
  }

  return !futures_.empty();
}

bool ForwardSimulation::PrepareSimScenario(Frame* const frame,
                                           EudmScenario* const scenario) {
  // init ego and obstacle's trajectory
  scenario->clear_ego_trajectory();
  scenario->add_ego_trajectory()->CopyFrom(plannig_start_point_);

  obstacle_groups_.clear();
  // for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
  //   AINFO << "[EUDM/ForwardSim] key_obstacles_acc"
  //         << scenario->mutable_key_obstacles(i)->obstacle().PerceptionObstacle().acceleration().x();
  //         << scenario->mutable_key_obstacles(i)->obstacle().PerceptionObstacle().acceleration().x();
  // }
  for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
    KeyObstacle* obst = scenario->mutable_key_obstacles(i);
    const auto& perception_obst = obst->obstacle();
    // Save prediction trajectory before clearing
    std::vector<CandidateTrajectoryPoint> pred_traj;
    for (const auto& tp : obst->trajectory()) {
      pred_traj.push_back(tp);
    }

    obst->clear_trajectory();
    bool is_lead_obstacle =
    (LeadVehicle::Instance()->is_valided() &&
     obst->id() == LeadVehicle::Instance()->obstacle_ptr()->id());
    if (is_lead_obstacle) {
      // Record the lead vehicle obstacle's target lane id.
      lead_vehicle_target_lane_id_ = obst->target_lane_id();
    }
    CandidateTrajectoryPoint ct;

    // 感知位置是规划时刻 t=0 的，推演从拼接起点时刻开始，按预测挪过去。
    // 领航车、带 V2V 的目标和静止目标不挪。
    double init_x = perception_obst.position().x();
    double init_y = perception_obst.position().y();
    if (FLAGS_enable_obstacle_time_alignment && !is_lead_obstacle &&
        perception_obst.message_source() == 0 &&
        std::hypot(perception_obst.velocity().x(),
                   perception_obst.velocity().y()) >= 0.5) {
      PredictionXYAt(pred_traj, plannig_start_point_.relative_time(), &init_x,
                     &init_y);
    }
    auto* pp = ct.mutable_path_point();
    pp->set_x(init_x);
    pp->set_y(init_y);
    pp->set_theta(perception_obst.heading());
    ct.set_is_lead(false);
    ct.set_v(std::hypot(perception_obst.velocity().x(),
                        perception_obst.velocity().y()));
    ct.set_a(perception_obst.acceleration().x() *
                 std::cos(perception_obst.heading()) +
             perception_obst.acceleration().y() *
                 std::sin(perception_obst.heading()));
    ct.set_relative_time(plannig_start_point_.relative_time());
    pp->set_s(0.0);
    ct.set_delta(0.0);

    obst->add_trajectory()->CopyFrom(ct);

    // group obstacles by lane
    pnc::Box2d bounding_box(init_x, init_y, perception_obst.heading(),
                            perception_obst.length(), perception_obst.width());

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
                           (LeadVehicle::Instance()->is_valided() &&
                            obst->id() ==
                                LeadVehicle::Instance()->obstacle_ptr()->id()),
                       pred_traj, perception_obst.sub_type()));
      obstacle_groups_[obst->target_lane_id()].back().init_sl_boundary =
          sl_boundary;
      obstacle_groups_[obst->target_lane_id()].back().init_box = bounding_box;
      obstacle_groups_[obst->target_lane_id()].back().is_static =
          (obs_is_static_[obst->id()] && ct.v() < 0.5) ||
          perception_obst.sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
          perception_obst.sub_type() == pnc::PerceptionObstacle::ST_OTHER_CONE;          
      // 已永久绑定：构建时直接恢复配对标志。
      const auto bound_it = g_truck_trailer_pair_bindings.find(obst->id());
      if (bound_it != g_truck_trailer_pair_bindings.end() &&
          bound_it->second.success_count >= 4) {
        auto& new_obs = obstacle_groups_[obst->target_lane_id()].back();
        new_obs.is_truck_trailer_pair = true;
        new_obs.truck_trailer_leading_id = bound_it->second.leading_id;
      }
      break;
    }
  }
  SortObstaclesOnEachLane();
  // Add ego to the nearest reference line group (excluding the following/path
  // trajectory reference line, e.g. 9999), so that obstacle_groups_ indexed by
  // the ego's nearest lane contains the ego.
  const auto& ego_pt = plannig_start_point_;
  pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
          : pnc::TruckHelper::TractorBox(ego_pt.path_point());
  std::string ego_lane_id =
      FindEgoLaneId(frame, pnc::Vec2d(ego_pt.path_point().x(), ego_pt.path_point().y()));
  if (ego_lane_id.empty() && LeadVehicle::Instance()->is_valided()) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) {
      ego_lane_id = platoon_ref_line->reference_line().id();
    }
  }
  auto ego_nearest_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
  if (ego_nearest_ref_line != nullptr) {
    SLBoundary ego_sl_boundary;
    if (ego_nearest_ref_line->reference_line().GetSLBoundary(ego_box,
                                                             &ego_sl_boundary)) {
                                                              
      obstacle_groups_[ego_nearest_ref_line->reference_line().id()].emplace_back(
          ObstacleInfo(
              "ego", ego_sl_boundary, ego_box, true,
              pnc::TruckConfigProvider::GetConfig().tractor_config().length(),
              pnc::TruckConfigProvider::GetConfig().tractor_config().width(),
              pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base(),
              ego_pt));
      obstacle_groups_[ego_nearest_ref_line->reference_line().id()].back().init_sl_boundary =
          ego_sl_boundary;
      obstacle_groups_[ego_nearest_ref_line->reference_line().id()].back().init_box =
          ego_box;
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    for (const auto& kv : obstacle_groups_) {
      std::string obst_ids;
      for (const auto& obs : kv.second) {
        obst_ids += obs.obst_id + " ";
      }
      AINFO << "[EUDM/ForwardSim] obstacle_groups: ref_id="
      << kv.first << " obst_ids=[" << obst_ids << "]";
    }
  }
  lead_precomputed_step_index_ = 0;
  if (!lead_precomputed_ && LeadVehicle::Instance()->is_valided()) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] lead_precomputed_ true";
    }
    PrecomputeLeadVehicle(frame, scenario);
    lead_precomputed_ = true;
  }
  return true;
}

bool ForwardSimulation::PredictionXYAt(
    const std::vector<CandidateTrajectoryPoint>& traj, const double t,
    double* const x, double* const y) {
  if (traj.empty() || t < traj.front().relative_time() ||
      t > traj.back().relative_time()) {
    return false;
  }
  size_t hi = 1;
  while (hi < traj.size() && traj[hi].relative_time() < t) {
    ++hi;
  }
  if (hi >= traj.size()) {
    *x = traj.back().path_point().x();
    *y = traj.back().path_point().y();
    return true;
  }
  const auto& p0 = traj[hi - 1];
  const auto& p1 = traj[hi];
  const double span = p1.relative_time() - p0.relative_time();
  const double r = span > 1e-6 ? (t - p0.relative_time()) / span : 0.0;
  *x = p0.path_point().x() + r * (p1.path_point().x() - p0.path_point().x());
  *y = p0.path_point().y() + r * (p1.path_point().y() - p0.path_point().y());
  return true;
}

std::string ForwardSimulation::FindLeadVehicleLaneId() {
  if (!LeadVehicle::Instance()->is_valided()) return "";
  const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.obst_id == lead_id && !obs.is_ego) {
        return kv.first;
      }
    }
  }
  return "";
}

std::string ForwardSimulation::FindEgoLaneId(Frame* const frame,
                                             const pnc::Vec2d& ego_xy) {
  std::string platoon_lane_id;
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    platoon_lane_id = platoon_ref_line->reference_line().id();
  }
  std::shared_ptr<ReferenceLineInfo> ego_ref_line;
  double min_dis = std::numeric_limits<double>::infinity();
  pnc::SLPoint ego_sl;
  for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
    if (ref_line_info->reference_line().id() == platoon_lane_id) continue;
    if (!ref_line_info->reference_line().XYToSL(ego_xy, &ego_sl)) continue;
    if (std::fabs(ego_sl.l()) > 2.7) continue;
    if (std::fabs(ego_sl.l()) < min_dis) {
      min_dis = std::fabs(ego_sl.l());
      ego_ref_line = ref_line_info;
    }
  }
  return ego_ref_line ? ego_ref_line->reference_line().id() : "";
}

std::shared_ptr<ReferenceLineInfo> ForwardSimulation::GetGapReferenceLine(
    Frame* const frame, const DcpAction& action, const pnc::Vec2d& ego_xy) {
  // Lane change action: keep current behavior (target lane).
  if (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT) {
    return frame->GetLeftReferenceLineInfo();
  }
  if (action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT) {
    return frame->GetRightReferenceLineInfo();
  }
  if (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    // Follow mode: if ego is changing lanes, use the lane in the direction of
    // the lead vehicle's lane change.
    const pnc::Vec2d start_xy(plannig_start_point_.path_point().x(),
                              plannig_start_point_.path_point().y());
    pnc::TurnSignal lc_dir = LeadVehicle::Instance()->lane_change_direction();
    if (lc_dir == pnc::TurnSignal::TURN_LEFT) {
      return ReachableGapLane(frame->GetLeftReferenceLineInfo(), start_xy);
    }
    if (lc_dir == pnc::TurnSignal::TURN_RIGHT) {
      return ReachableGapLane(frame->GetRightReferenceLineInfo(), start_xy);
    }
    // Lead and ego not on the same lane → use the lead vehicle's lane.
    std::string lead_lane_id = lead_vehicle_target_lane_id_;
    if (!lead_lane_id.empty()) {
      std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
      if (ego_lane_id.empty() || lead_lane_id != ego_lane_id) {
        auto lead_ref_line = frame->FindReferenceLineInfoById(lead_lane_id);
        if (lead_ref_line != nullptr) {
          return ReachableGapLane(lead_ref_line, start_xy);
        }
      }
    }
    // Follow mode without lane change and lead/ego on the same lane:
    // no gap lookup needed.
    return nullptr;
  }
  return nullptr;
}

std::shared_ptr<ReferenceLineInfo> ForwardSimulation::ReachableGapLane(
    const std::shared_ptr<ReferenceLineInfo>& ref_line,
    const pnc::Vec2d& start_xy) {
  // 紧邻车道这个距离不超过本车道宽（2~3m），隔了一整条车道就超过 5m。
  constexpr double kMaxDistToLaneEdge = 4.0;  // m
  if (ref_line == nullptr) {
    return nullptr;
  }
  pnc::SLPoint start_sl;
  if (!ref_line->reference_line().XYToSL(start_xy, &start_sl)) {
    return ref_line;
  }
  const double dist_to_edge =
      std::fabs(start_sl.l()) - ref_line->reference_line().lane_width() * 0.5;
  if (dist_to_edge > kMaxDistToLaneEdge) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindGap: lane "
            << ref_line->reference_line().id() << " is " << dist_to_edge
            << "m away, not a gap lane";
    }
    return nullptr;
  }
  return ref_line;
}

void ForwardSimulation::FindGapVehicles(
    Frame* const frame, EudmScenario* const scenario,
    const DcpAction& action,
    std::string* gap_front_id, std::string* gap_rear_id,
    std::string* gap_lane_id) {

  gap_front_id->clear();
  gap_rear_id->clear();

  // 大曲率弯道下 gap 查找不可靠，直接返回
  {
    const double kappa = plannig_start_point_.path_point().kappa();
    const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon
                                   ? 1.0 / std::abs(kappa)
                                   : std::numeric_limits<double>::max();
    if (turn_radius < 50.0) {
      return;
    }
  }

  // Only lane change / follow mode actions need a gap.
  if (action.lat_action() != EudmLatAction::LANE_CHANGE_LEFT &&
      action.lat_action() != EudmLatAction::LANE_CHANGE_RIGHT &&
      action.lat_action() != EudmLatAction::PLATOON_FOLLOWING) {
    // AINFO << "[EUDM/ForwardSim] FindGap: not a lane change/follow action, return";
    return;
  }

  const auto& ego_pt =
      scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  const pnc::Vec2d ego_xy(ego_pt.path_point().x(), ego_pt.path_point().y());

  auto ego_target_ref_line = GetGapReferenceLine(frame, action, ego_xy);
  if (ego_target_ref_line == nullptr) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindGap: no gap reference line, return";
    }
    return;
  }

  std::string target_lane_id_val =
      ego_target_ref_line->reference_line().id();
  if (gap_lane_id != nullptr) {
    *gap_lane_id = target_lane_id_val;
  }

  // 自车车道或目标车道是虚拟车道线（收费广场等，地上没有线），不按车道找 gap、
  // 偏移参考线，照常跟领航车线。
  {
    constexpr double kPreviewDist = 10.0;  // m，同 lane_decider
    auto is_virtual_lane =
        [&](const std::shared_ptr<ReferenceLineInfo>& ref_line) {
          pnc::SLPoint sl;
          if (ref_line == nullptr ||
              !ref_line->reference_line().XYToSL(ego_xy, &sl)) {
            return false;
          }
          pnc::LaneMarkingType left, right;
          ref_line->reference_line().GetLaneMarkingType(sl.s() + kPreviewDist,
                                                        &left, &right);
          return left == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL ||
                 right == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL;
        };
    const std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
    if (is_virtual_lane(ego_target_ref_line) ||
        (!ego_lane_id.empty() &&
         is_virtual_lane(frame->FindReferenceLineInfoById(ego_lane_id)))) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindGap: virtual lane marking on lane "
              << target_lane_id_val << " or ego lane " << ego_lane_id
              << ", return";
      }
      return;
    }
  }

  // If the target lane is the platoon follow reference line, the gap lookup is
  // normally not needed.  Exception: the leader lane-change scenario, where the
  // ego still needs the gap lookup so that `ApplyGapBasedPlanning` can hold /
  // adjust the ego laterally while following the leader's reference line.
  //
  // The exception is only taken when the platoon follow reference line is
  // entirely inside the leader's lane, which is judged by:
  //   1. the ego's projection point on the platoon follow reference line
  //      projects onto the ego lane farther laterally than the leader does
  //      (l_ego_proj > l_leader - 0.25);
  //   2. the leader is clearly out of the ego lane (l_leader > half of the
  //      ego lane width), so that a leader moving back into the ego lane does
  //      not trigger the exception by mistake.
  {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr &&
        target_lane_id_val == platoon_ref_line->reference_line().id()) {
      bool keep_gap_lookup = false;
      const std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
      if (!ego_lane_id.empty()) {
        auto ego_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
        if (ego_ref_line != nullptr) {
          // Leader lateral distance on the ego lane.
          double lead_l_on_current = std::numeric_limits<double>::max();
          if (LeadVehicle::Instance()->is_valided()) {
            const auto& lv_pt = LeadVehicle::Instance()->current_path_point();
            pnc::SLPoint lv_sl;
            if (ego_ref_line->reference_line().XYToSL(pnc::Vec2d(lv_pt.x(), lv_pt.y()), &lv_sl)) {
              lead_l_on_current = std::fabs(lv_sl.l());
            }
          }
          // The ego's projection point on the platoon follow reference line,
          // projected onto the ego lane.
          double platoon_l_on_current = -std::numeric_limits<double>::max();
          double ego_l_on_platoon = -std::numeric_limits<double>::max();
          const auto& platoon_ref_line_geometry = platoon_ref_line->reference_line();
          pnc::SLPoint ego_sl_on_platoon;
          if (platoon_ref_line_geometry.length() > pnc::kMathEpsilon &&
              platoon_ref_line_geometry.XYToSL(ego_xy, &ego_sl_on_platoon)) {
            ego_l_on_platoon = std::fabs(ego_sl_on_platoon.l());
            const pnc::PathPoint ego_pt_on_platoon =
                platoon_ref_line_geometry.GetReferencePoint(ego_sl_on_platoon.s());
            pnc::SLPoint platoon_sl_on_current;
            if (ego_ref_line->reference_line().XYToSL(
                    pnc::Vec2d(ego_pt_on_platoon.x(), ego_pt_on_platoon.y()),
                    &platoon_sl_on_current)) {
              platoon_l_on_current = std::fabs(platoon_sl_on_current.l());
            }
          }
          // Half width of the ego's own lane: the leader must be more than
          // half a lane away from the ego lane centerline, so that a leader
          // moving back into the ego lane does not trigger the exception.
          const double ego_lane_half_width = ego_ref_line->reference_line().lane_width() * 0.5;
          // 0.25 m tolerance: the platoon follow reference line only needs to
          // be laterally at least as far as the leader.
          keep_gap_lookup = ((platoon_l_on_current > lead_l_on_current - 0.25) && (ego_l_on_platoon > ego_lane_half_width)) ||
                            (lead_l_on_current > ego_lane_half_width * 2 - 0.25) || 
                            (platoon_l_on_current > ego_lane_half_width * 2 - 0.25);
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindGap: platoon follow ref line check"
                  << " ego_lane=" << ego_lane_id
                  << " platoon_l_on_current=" << platoon_l_on_current
                  << " ego_l_on_platoon=" << ego_l_on_platoon
                  << " lead_l_on_current=" << lead_l_on_current
                  << " ego_lane_half_width=" << ego_lane_half_width
                  << " keep_gap_lookup=" << keep_gap_lookup;
          }
        }
      }
      if (!keep_gap_lookup) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindGap: target_lane=" << target_lane_id_val
          << " is platoon follow ref line, return";
        }
        return;
      }
    }
  }

  // std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
  // pnc::TurnSignal lc_dir = LeadVehicle::Instance()->lane_change_direction();
  // std::string lc_dir_str =
  //     lc_dir == pnc::TurnSignal::TURN_LEFT   ? "LEFT"
  //     : lc_dir == pnc::TurnSignal::TURN_RIGHT ? "RIGHT"
  //                                             : "NONE";

  auto it = obstacle_groups_.find(target_lane_id_val);
  const bool has_gap_obst_group = (it != obstacle_groups_.end() && !it->second.empty());
  if (!has_gap_obst_group) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindGap: target_lane=" << target_lane_id_val
      << " not in obstacle_groups_ or empty";
    }
  }

  // Variables that depend on obst_group are computed inside the if block below.
  int rear_idx = -1;
  int front_idx = -1;
  // Gap-rear candidate behind the lead vehicle (largest s < lead_s), taken
  // from the target lane group or from the ego-lane side vehicles.
  std::string lead_rear_id;
  double lead_rear_s = -std::numeric_limits<double>::max();

  // Project ego XY onto target lane to get longitudinal position
  pnc::SLPoint ego_sl;
  if (!ego_target_ref_line->reference_line().XYToSL(ego_xy, &ego_sl)) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindGap: XYToSL failed, return";
    }
    return;
  }
  const double ego_s = ego_sl.s();

  // Build a set of obstacle IDs to skip for gap finding: traffic cones and
  // pedestrians.  These should not be considered as gap vehicles.
  std::unordered_set<std::string> skip_gap_ids;
  for (int ki = 0; ki < scenario->key_obstacles_size(); ++ki) {
    const auto& key_obs = scenario->key_obstacles(ki);
    const auto& pov = key_obs.obstacle();
    const bool is_cone =
        pov.sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
        pov.sub_type() == pnc::PerceptionObstacle::ST_OTHER_CONE;
    const bool is_pedestrian =
        pov.sub_type() == pnc::PerceptionObstacle::ST_PEDESTRIAN;
    if (is_cone || is_pedestrian) {
      skip_gap_ids.insert(key_obs.id());
    }
  }

  // Gap front defaults to the lead vehicle, obtained from the LeadVehicle
  // singleton. Gap rear is the vehicle on the gap lane immediately behind the
  // lead vehicle's projection onto the gap lane (largest s < lead_s).
  // This loops over ALL obstacle_groups_, not just the target lane, so it is
  // independent of has_gap_obst_group.
  std::string lead_id;
  double lead_s = -1.0;
  pnc::Box2d lead_bounding_box(0, 0, 0, 0, 0);
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {
    lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    // Find the lead vehicle's latest simulated bounding box and project it
    // onto the gap (target) reference line to get its start_s.
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.is_lead_vehicle && !obs.is_ego && obs.obst_id == lead_id) {
          lead_bounding_box = obs.bounding_box;
          SLBoundary lead_sl_boundary;
          if (ego_target_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &lead_sl_boundary)) {
            lead_s = lead_sl_boundary.start_s();
          }
          break;
        }
      }
      if (lead_s >= 0.0) break;
    }
  }

  // obst_group-dependent computations (rear_idx, front_idx, lead_rear_id)
  if (has_gap_obst_group) {
    const auto& obst_group = it->second;

    // Find rear vehicle: largest s < ego_s, front: smallest s > ego_s
    for (size_t j = 0; j < obst_group.size(); ++j) {
      if (obst_group[j].is_ego) continue;
      if (skip_gap_ids.count(obst_group[j].obst_id)) continue;
      double s = (obst_group[j].sl_boundary.start_s() +
                  obst_group[j].sl_boundary.end_s()) / 2.0;
      if (s < ego_s) {
        rear_idx = static_cast<int>(j);
      } else if (s > ego_s && front_idx < 0) {
        front_idx = static_cast<int>(j);
        break;  // sorted by s, first one > ego_s is the front
      }
    }

    // lead_rear: largest s < lead_s
    if (lead_s >= 0.0) {
      for (size_t j = 0; j < obst_group.size(); ++j) {
        if (obst_group[j].is_ego) continue;
        if (skip_gap_ids.count(obst_group[j].obst_id)) continue;
        double s = obst_group[j].sl_boundary.end_s();
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindGap:   j=" << j
          << " obst_id=" << obst_group[j].obst_id
          << " s=" << s << " lead_s=" << lead_s
          << " s<lead_s=" << (s < lead_s);
        }
        if (s < lead_s && s > lead_rear_s) {
          lead_rear_s = s;
          lead_rear_id = obst_group[j].obst_id;
        }
      }
    }
  }

  // Ego-lane side gap-rear candidate: same selection as
  // FindNearestLcSideObstacle, but the side is the lead vehicle's side.
  if (lead_s >= 0.0) {
    const std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
    const auto side_it = obstacle_groups_.find(ego_lane_id);
    if (!ego_lane_id.empty() && side_it != obstacle_groups_.end()) {
      const pnc::Box2d ego_box =
          pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(
                    plannig_start_point_.path_point())
              : pnc::TruckHelper::TractorBox(
                    plannig_start_point_.path_point());
      const double ego_heading = ego_box.heading();
      const double cos_h = std::cos(ego_heading);
      const double sin_h = std::sin(ego_heading);
      const pnc::Vec2d ego_center = ego_box.center();
      const double ego_half_width = ego_box.width() * 0.5;
      const double ego_half_length = ego_box.length() * 0.5;
      const pnc::Vec2d lead_rel = lead_bounding_box.center() - ego_center;
      const double lead_lateral = -lead_rel.x() * sin_h + lead_rel.y() * cos_h;
      for (const auto& obs : side_it->second) {
        if (obs.is_ego || obs.is_lead_vehicle) continue;
        if (skip_gap_ids.count(obs.obst_id)) continue;
        if (obs.obst_id == lead_id) continue;
        // Same filters as FindNearestLcSideObstacle.
        if (obs.is_static ||
            obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN ||
            obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
            obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
          continue;
        }
        if (std::fabs(pnc::NormalizeAngle(obs.pt.path_point().theta() -
                                          ego_heading)) > M_PI_4) {
          continue;
        }
        // Only vehicles on the lead vehicle's side and outside the ego body.
        const pnc::Vec2d rel(obs.init_box.center().x() - ego_center.x(),
                             obs.init_box.center().y() - ego_center.y());
        const double lat = -rel.x() * sin_h + rel.y() * cos_h;
        if (lead_lateral * lat <= 0.0) continue;
        if (std::fabs(lat) <= ego_half_width) continue;
        // Longitudinal overlap with the ego body.
        {
          double min_lon = std::numeric_limits<double>::max();
          double max_lon = -std::numeric_limits<double>::max();
          for (const auto& corner : obs.init_box.corners()) {
            const pnc::Vec2d v = corner - ego_center;
            const double lon = v.x() * cos_h + v.y() * sin_h;
            min_lon = std::min(min_lon, lon);
            max_lon = std::max(max_lon, lon);
          }
          if (max_lon < -ego_half_length + 0.1 || min_lon > ego_half_length) {
            continue;
          }
        }
        // Box-to-box distance < 1.5 m.
        if (pnc::Box2d::ApproximateDistance(ego_box, obs.init_box) >= 1.5) {
          continue;
        }
        // Align onto the gap lane to compare s.
        SLBoundary obs_sl_on_target;
        if (!ego_target_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_target)) {
          continue;
        }
        const double s = obs_sl_on_target.end_s();
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindGap: ego lane side obs="
                << obs.obst_id << " lat=" << lat
                << " lead_lateral=" << lead_lateral << " s=" << s
                << " lead_s=" << lead_s << " s<lead_s=" << (s < lead_s);
        }
        if (s < lead_s && s > lead_rear_s) {
          lead_rear_s = s;
          lead_rear_id = obs.obst_id;
        }
      }
    }
  }

  // If no gap rear found on the target lane behind the lead, try overlapping
  // lanes (e.g. merge lanes).  Use IsObstacleInFront to check if the lead
  // vehicle is ahead of the obstacle on the overlapping lane, qualifying as a
  // gap rear candidate.
  // Also search the platoon ref line when the target lane is not the platoon
  // ref line, so that obstacles on the platoon ref line (e.g. a social vehicle
  // behind the leader) can be found as gap rear candidates.
  if (lead_rear_id.empty() && lead_s >= 0.0) {
    AINFO << "[EUDM/ForwardSim] FindGap: overlap lane true";
    // Determine the platoon ref line id for the extended search below.
    std::string platoon_ref_line_id;
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) {
      platoon_ref_line_id = platoon_ref_line->reference_line().id();
    }
    for (const auto& kv : obstacle_groups_) {
      if (kv.first == target_lane_id_val) continue;
      const auto ot = RoadTopologyHelper::Instance()->OverlapType(
          target_lane_id_val, kv.first);
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindGap: ot(" << target_lane_id_val
              << ", " << kv.first << ")=" << static_cast<int>(ot);
      }
      // Accept this lane if it has a split overlap with the target lane,
      // OR if it is the platoon ref line (even without split overlap).
      const bool is_platoon_ref = !platoon_ref_line_id.empty() && kv.first == platoon_ref_line_id;
      
      if (ot == OverlapInfo::kSplit) {
        // Split overlap lane: search for gap rear among obstacles before the
        // split point (those past the split have diverged from the target lane).
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindGap: overlap lane=" << kv.first
                << " (split)";
        }
        const auto overlap_range = RoadTopologyHelper::Instance()->OverlapInfoRange(kv.first);
        for (const auto& obs : kv.second) {
          if (obs.is_ego) continue;
          if (skip_gap_ids.count(obs.obst_id)) continue;
          if (obs.obst_id == lead_id) continue;
          const double obs_init_end = obs.init_sl_boundary.end_s();
          const double split_end = overlap_range.empty()
              ? std::numeric_limits<double>::max()
              : overlap_range.back();
          if (obs_init_end >= split_end) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindGap: split obs="
                    << obs.obst_id << " init_s_end=" << obs_init_end
                    << " split_end=" << split_end << " -> after, skip";
            }
            continue;
          }
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindGap: split obs="
                  << obs.obst_id << " init_s_end=" << obs_init_end
                  << " split_end=" << split_end << " -> before";
          }
          if (IsObstacleInFront(obs.bounding_box, lead_bounding_box, 0.0)) {
            *gap_rear_id = obs.obst_id;
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindGap: overlap_lead_rear found="
                    << obs.obst_id << " from_lane=" << kv.first << " (split)";
            }
            break;
          }
        }
        if (!gap_rear_id->empty()) break;
      } else if (is_platoon_ref) {
        // Platoon ref line: no split boundary, search all obstacles.
        // Additional check: the lead vehicle and the candidate obstacle must
        // be on the same side of the ego (both left or both right).
        const double ego_heading = plannig_start_point_.path_point().theta();
        const pnc::Vec2d ego_center(plannig_start_point_.path_point().x(),
                                    plannig_start_point_.path_point().y());
        const pnc::Vec2d ego_lat_dir(-std::sin(ego_heading),
                                      std::cos(ego_heading));
        const pnc::Vec2d lead_rel = lead_bounding_box.center() - ego_center;
        const double lead_lateral = lead_rel.x() * ego_lat_dir.x() +
                                    lead_rel.y() * ego_lat_dir.y();
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindGap: platoon ref lane=" << kv.first
                << " lead_lateral=" << lead_lateral;
        }
        for (const auto& obs : kv.second) {
          if (obs.is_ego) continue;
          if (skip_gap_ids.count(obs.obst_id)) continue;
          if (obs.obst_id == lead_id) continue;
          // Same-side check: obstacle must be on the same side as the lead
          // vehicle relative to the ego's heading direction.
          const pnc::Vec2d obs_rel = obs.bounding_box.center() - ego_center;
          const double obs_lateral = obs_rel.x() * ego_lat_dir.x() +
                                     obs_rel.y() * ego_lat_dir.y();
          if (lead_lateral * obs_lateral < 0.0) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindGap: platoon ref obs="
                    << obs.obst_id << " obs_lateral=" << obs_lateral
                    << " -> opposite side, skip";
            }
            continue;
          }
          if (IsObstacleInFront(obs.bounding_box, lead_bounding_box, 0.0)) {
            *gap_rear_id = obs.obst_id;
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] FindGap: platoon ref rear found="
                    << obs.obst_id << " from_lane=" << kv.first
                    << " obs_lateral=" << obs_lateral;
            }
            break;
          }
        }
        if (!gap_rear_id->empty()) break;
      }
    }
  }

  // 加塞车改判 gap front：领航车后方紧贴着一辆社会车辆（加塞车，即上面的gap 后车候选 lead_rear_id），
  // 且自车追不上该加塞车时，贴边博弈拿不到加塞车前方的缺口，把加塞车作为前车跟在其后方更合理。触发条件：
  // 加塞车紧贴领航车后方 && 追不上加塞车。
  // 满足时把 gap front 从领航车改为加塞车，再找加塞车正后方的车辆作为新的gap rear：
  //   - 后方没有车辆 -> ApplyGapBasedPlanning 无 rear 可博弈，lat_track_offset保持 0，自车直接完成变道、跟在加塞车后方；
  //   - 后方有车辆 -> 继续由 ApplyGapBasedPlanning 判断是否贴边博弈。
  bool cut_in_front_reassigned = false;
  if (FLAGS_enable_eudm_gap_cutin_front_reassign && !lead_id.empty() &&
      lead_s >= 0.0 && !lead_rear_id.empty() && ego_target_ref_line != nullptr) {
    const std::string cut_in_id = lead_rear_id;
    const ObstacleInfo* cut_in_obst = nullptr;
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.obst_id == cut_in_id && !obs.is_ego) {
          cut_in_obst = &obs;
          break;
        }
      }
      if (cut_in_obst != nullptr) break;
    }
    if (cut_in_obst != nullptr) {
      const pnc::Box2d ego_start_box = pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(plannig_start_point_.path_point())
              : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());

      // 条件 A：加塞车确实紧贴领航车后方（领航车 start_s - 加塞车 end_s < 阈值，且加塞车速不比领航车慢很多）。
      SLBoundary cut_in_sl_on_target;
      if (!ego_target_ref_line->reference_line().GetSLBoundaryFast(
              cut_in_obst->bounding_box, &cut_in_sl_on_target)) {
        cut_in_sl_on_target = cut_in_obst->sl_boundary;
      }
      const double lead_to_cut_in = lead_s - cut_in_sl_on_target.end_s();
      const double lead_v = LeadVehicle::Instance()->speed();
      // 自车能加塞进领航车与加塞车之间所需的最小间距：
      // 自车长度 + 2 m + 0.5 s × 自车车速。
      const double EgoCanCutInDist = ego_start_box.length() + 2.0 + 0.5 * plannig_start_point_.v();
      const bool cut_in_behind_lead = lead_to_cut_in > -1.0 && lead_to_cut_in < EgoCanCutInDist &&
                                      cut_in_obst->pt.v() >= lead_v - 5.0;

      // 条件 B：自车车道前方不远处有阻挡慢车，且它比加塞车还慢（自车被它压制、快不起来，贴边追不上加塞车）。
      const int catchup_traj_size = scenario->ego_trajectory_size();
      const auto& ego_now = scenario->ego_trajectory(catchup_traj_size - 1);
      const pnc::Box2d ego_now_box = pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(ego_now.path_point())
              : pnc::TruckHelper::TractorBox(ego_now.path_point());
      double ego_lane_slow_v = 0.0;
      double ego_lane_slow_longi = 0.0;
      const std::string slow_id = FindEgoLaneSlowVehicle(frame, ego_now_box, ego_target_ref_line, 
          target_lane_id_val, lead_id, cut_in_obst->pt.v(), &ego_lane_slow_v,
          &ego_lane_slow_longi);

      // 条件 C：自车比加塞车落后很多（且自车不比它快多少，追不动）。
      SLBoundary ego_box_sl_on_target;
      double ego_to_cut_in = std::numeric_limits<double>::max();
      const bool ego_init_on_target_ok =
          ego_target_ref_line->reference_line().GetSLBoundaryFast(ego_start_box, &ego_box_sl_on_target, ego_s);
      if (ego_init_on_target_ok) {
        ego_to_cut_in = cut_in_sl_on_target.end_s() - ego_box_sl_on_target.start_s();
      }
      // 自车明显落后加塞车的基准距离：10 m + 1 s × 自车车速 + 自车半长 + 加塞车半长。
      const double MinEgoToCutInDist = 10.0 + plannig_start_point_.v() +
                   (ego_start_box.length() + cut_in_obst->length) * 0.5;
      const bool far_behind_cut_in = ego_to_cut_in > MinEgoToCutInDist &&
                                     plannig_start_point_.v() < cut_in_obst->pt.v() + 2.0;

      // 追及判定 flag 默认为启发式（B：自车车道前方不远处有比加塞车更慢的阻挡慢车 || C：自车落后加塞车很多且追不动）        
      bool cannot_catch_cut_in = !slow_id.empty() || far_behind_cut_in;
      // 追不上与否由运动学追及判定（GapCutInCatchUpInfeasible）给出：剩余仿真时间内自车（考虑自车车道前方慢车压速）能否追到与加塞车并排
      if (cut_in_behind_lead && FLAGS_enable_eudm_gap_catchup_gate) {
        double catchup_gap_now = 0.0;
        double catchup_remaining = 0.0;
        // ego_now / ego_now_box 已在条件 B 处构造（当前仿真步位姿）。
        SLBoundary ego_now_sl_on_target;
        if (ego_target_ref_line->reference_line().GetSLBoundaryFast(
                ego_now_box, &ego_now_sl_on_target, ego_s)) {
          // 当前时刻加塞车前缘(end_s)到自车后缘(start_s)的纵向距离（目标车道坐标系）。
          catchup_gap_now = std::max(0.0, cut_in_sl_on_target.end_s() - ego_now_sl_on_target.start_s());
        }
        // 剩余仿真时间 = 整个动作序列结束时刻 − 当前仿真时刻。
        catchup_remaining = std::max(0.0, sim_horizon_end_time_ - ego_now.relative_time());
        // 阻挡慢车速度与其纵向距离（无阻挡传 -1 / 0）：运动学判定内自车终点
        // 位置被限制在“慢车按其速度推进后的终点位置 − 安全距离”以内。
        const double catchup_pos_error = catchup_gap_now;
        const double catchup_block_v = !slow_id.empty() ? ego_lane_slow_v : -1.0;
        const double catchup_block_dist = !slow_id.empty() ? ego_lane_slow_longi : 0.0;
        cannot_catch_cut_in = GapCutInCatchUpInfeasible(*cut_in_obst, catchup_pos_error,
            MinEgoToCutInDist, ego_now.v(), catchup_remaining, catchup_block_v,
            catchup_block_dist, scenario);
      }

      // 最终判断：加塞车紧贴领航车后方 && 追不上加塞车
      if (cut_in_behind_lead && cannot_catch_cut_in) {
        // 在目标车道组里找加塞车后方（end_s 最大且 < 加塞车 start_s）的车辆作为新的 gap rear。
        std::string new_rear_id;
        double new_rear_s = -std::numeric_limits<double>::max();
        const auto tg_it = obstacle_groups_.find(target_lane_id_val);
        if (tg_it != obstacle_groups_.end()) {
          for (const auto& obs : tg_it->second) {
            if (obs.is_ego) continue;
            if (obs.obst_id == cut_in_id || obs.obst_id == lead_id) continue;
            if (skip_gap_ids.count(obs.obst_id)) continue;
            const double s = obs.sl_boundary.end_s();
            if (s < cut_in_sl_on_target.start_s() && s > new_rear_s) {
              new_rear_s = s;
              new_rear_id = obs.obst_id;
            }
          }
        }
        *gap_front_id = cut_in_id;
        gap_rear_id->clear();
        if (!new_rear_id.empty()) *gap_rear_id = new_rear_id;
        cut_in_front_reassigned = true;
        AINFO << "[EUDM/ForwardSim] FindGap: CUTIN_FRONT_REASSIGN front "
              << lead_id << " -> " << cut_in_id
              << " lead_to_cut_in=" << lead_to_cut_in
              << " cut_in_v=" << cut_in_obst->pt.v() << " lead_v=" << lead_v
              << " ego_to_cut_in=" << ego_to_cut_in
              << " slow_id=" << (slow_id.empty() ? "none" : slow_id)
              << " slow_v=" << ego_lane_slow_v
              << " new_rear=" << (new_rear_id.empty() ? "none" : new_rear_id);
      }
    }
  }

  if (cut_in_front_reassigned) {
    // 已改判为以加塞车为 gap front，保留上面的 gap_front/gap_rear，
    // 不再走默认分派（否则 gap_front 会被重新写回领航车）。
  } else if (!lead_id.empty()) {
    // Gap front defaults to the lead vehicle, regardless of whether the target
    // lane has an obstacle group.
    *gap_front_id = lead_id;
    if (!lead_rear_id.empty()) *gap_rear_id = lead_rear_id;
  } else if (has_gap_obst_group) {
    // No lead vehicle: fall back to the vehicles on the target lane.
    const auto& obst_group = it->second;
    if (front_idx >= 0) *gap_front_id = obst_group[front_idx].obst_id;
    if (rear_idx >= 0) *gap_rear_id = obst_group[rear_idx].obst_id;
  }
}

std::string ForwardSimulation::FindEgoLaneSlowVehicle(
    Frame* const frame, const pnc::Box2d& ego_box,
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
    const std::string& target_lane_id, const std::string& lead_id,
    double cut_in_v, double* out_speed, double* out_longi) {
  if (out_speed != nullptr) *out_speed = 0.0;
  if (out_longi != nullptr) *out_longi = 0.0;
  if (target_ref_line == nullptr) return "";
  const pnc::Vec2d ego_xy(ego_box.center().x(), ego_box.center().y());
  const std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
  if (ego_lane_id.empty() || ego_lane_id == target_lane_id) return "";

  // 自车在目标车道上的横向范围，用作“与自车同横向走廊”的判定基准。
  SLBoundary ego_sl_on_target;
  if (!target_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_on_target)) {
    return "";
  }

  const double ego_speed = plannig_start_point_.v();
  std::string slow_id;
  double min_longi = std::numeric_limits<double>::max();
  double slow_v = 0.0;
  for (const auto& kv : obstacle_groups_) {
    if (kv.first != ego_lane_id) continue;
    for (const auto& obs : kv.second) {
      if (obs.is_ego || obs.is_static) continue;
      if (!lead_id.empty() && obs.obst_id == lead_id) continue;
      if (obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN ||
          obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
          obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
        continue;
      }
      // 只取明显慢于自车的车辆。
      if (obs.pt.v() >= ego_speed - 1.0) continue;
      // 还要慢于领航车后方的加塞车：它不比加塞车慢时，压不住自车追赶加塞车。
      if (cut_in_v >= 0.0 && obs.pt.v() >= cut_in_v - 3.0) continue;
      // 必须在自车前方。
      if (!IsObstacleInFront(ego_box, obs.bounding_box, 0.0)) continue;
      // 与自车横向走廊重叠（目标车道坐标系）。
      SLBoundary obs_sl_on_target;
      if (!target_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_target)) {
        continue;
      }
      if (obs_sl_on_target.end_l() < ego_sl_on_target.start_l() - 0.5 ||
          obs_sl_on_target.start_l() > ego_sl_on_target.end_l() + 0.5) {
        continue;
      }
      const double longi = obs_sl_on_target.start_s() - ego_sl_on_target.end_s();
      // 还要在自车前方不远处：太远时短时间内压不到自车速度，不构成追及障碍。
      constexpr double kMaxSlowAheadDist = 30.0;  // m
      if (longi > kMaxSlowAheadDist) continue;
      if (longi < min_longi) {
        min_longi = longi;
        slow_id = obs.obst_id;
        slow_v = obs.pt.v();
      }
    }
  }
  if (out_speed != nullptr && !slow_id.empty()) *out_speed = slow_v;
  if (out_longi != nullptr && !slow_id.empty()) *out_longi = min_longi;
  return slow_id;
}

bool ForwardSimulation::GapCutInCatchUpInfeasible(
    const ObstacleInfo& cut_in_obst, double lag_dist,
    double min_ego_to_cut_in_dist, double ego_v,
    double action_remaining_time, double ego_lane_slow_v,
    double ego_lane_slow_dist,
    const EudmScenario* const scenario) const {
  // 剩余时间太短不做判定，避免误杀正常博弈。
  if (action_remaining_time < 0.5) return false;
  const double window = action_remaining_time;

  // 加塞车保持初速度匀速前进：取当前仿真速度与初始速度的较大者，避免仿真中被自车压速后低估其逃逸能力。
  double cut_in_v = std::max(cut_in_obst.pt.v(), cut_in_obst.init_v);

  // 自车实际快不起来，用前瞻仿真轨迹的当前能力速度；否则按起点速度 + 舒适加速度上限冲刺估计。
  double ego_forward_v = ego_v;
  const int traj_size = scenario->ego_trajectory_size();
  const double t_now = scenario->ego_trajectory(traj_size - 1).relative_time();
  for (int i = 0; i < traj_size; ++i) {
    const auto& pt = scenario->ego_trajectory(i);
    if (pt.relative_time() > t_now + 2.0) break;
    if (pt.v() > ego_forward_v) ego_forward_v = pt.v();
  }
  const double ego_cap_acc = FLAGS_comfortable_longitudinal_acceleration_upper_bound;

  // 运动学估计（窗口内终点位置比较）：
  // 1) 自车以前瞻速度 + 舒适加速度上限推进：ego_free = v0·w + 0.5·a·w²；
  //    若自车道前方有阻挡慢车（ego_lane_slow_v >= 0），慢车按其当前速度推进，自车终点位置被限制在“慢车终点位置 − 安全距离”以内；
  // 2) 加塞车保持速度推进：终点位置 cutin_final = lag_dist + cut_in_v·w。
  // 3) 窗口结束时与加塞车的剩余距离 final_gap = cutin_final − ego_pos（车头-车头）。
  //    判为可追上（任一）：a. 明显缩短；b. 绝对贴近
  const double ego_free = ego_forward_v * window + 0.5 * std::max(0.0, ego_cap_acc) * window * window;
  constexpr double kEgoSlowSafeGap = 3.0;     // m，自车被慢车压速时的跟车间距
  constexpr double kCatchUpCloseRatio = 0.5;  // “明显缩短距离”比例
  constexpr double kCatchUpRefWindow = 6.0;      // s，参考满时域
  double ego_pos = ego_free;
  double slow_final = 0.0;
  if (ego_lane_slow_v >= 0.0) {
    slow_final = std::max(0.0, ego_lane_slow_dist) + ego_lane_slow_v * window;
    ego_pos = std::min(ego_free, std::max(0.0, slow_final - kEgoSlowSafeGap));
  }
  const double cut_in_dist = cut_in_v * window;
  const double cutin_final = lag_dist + cut_in_dist;
  const double final_gap = cutin_final - ego_pos;
  const double window_frac = std::min(window / kCatchUpRefWindow, 1.0);
  const double catchup_min_final_dist = min_ego_to_cut_in_dist * kCatchUpCloseRatio * window_frac;
  const bool gap_closed = final_gap <= kCatchUpCloseRatio * lag_dist;
  const bool close_enough = final_gap <= catchup_min_final_dist;
  const bool can_catch_up = gap_closed || close_enough;

  if (!can_catch_up) {
    AINFO << "[EUDM/ForwardSim] GapCutInCatchUpInfeasible: cut_in="
          << cut_in_obst.obst_id << " window=" << window
          << " lag_dist=" << lag_dist
          << " cut_in_v=" << cut_in_v << " ego_v=" << ego_v
          << " ego_forward_v=" << ego_forward_v << " block_v=" << ego_lane_slow_v
          << " block_dist=" << ego_lane_slow_dist
          << " ego_free=" << ego_free << " slow_final=" << slow_final
          << " ego_pos=" << ego_pos << " cutin_final=" << cutin_final
          << " final_gap=" << final_gap
          << " min_final_dist=" << catchup_min_final_dist;
  }
  return !can_catch_up;
}

bool ForwardSimulation::SimulateOneFuture(Frame* const frame,
                                          Future* const future) {
  // Reset per-future state at the start of each future.
  pedestrian_ahead_ = false;
  lat_track_offset_ = 0.0;
  // 整个动作序列（第 1 层起，第 0 层是正在执行的动作）仿真结束时的相对时刻，供追及门控换算剩余仿真时间。
  {
    double total_duration = 0.0;
    for (int ai = 1; ai < future->action_sequence().dcp_actions_size(); ++ai) {
      total_duration += future->action_sequence().dcp_actions(ai).during_time();
    }
    sim_horizon_end_time_ = plannig_start_point_.relative_time() + total_duration;
  }
  // AINFO << "[EUDM/ForwardSim] SimulateOneFuture start, scenarios="
//       << future->realized_scenarios_size()
//       << " actions=" << future->action_sequence().dcp_actions_size();
  for (int i = 0; i < future->realized_scenarios_size(); ++i) {
    EudmScenario* scenario = future->mutable_realized_scenarios(i);

    PrepareSimScenario(frame, scenario);
    // Log prediction trajectories (EUDM_PRED) for the first future only,
    // since prediction_traj is identical across all futures.  Used by
    // plot_obstacle_comparison.py to compare with EUDM_TRAJ.
    if (FLAGS_enable_eudm_debug_print) {
      if (future->id() == 0) {
        for (const auto& kv : obstacle_groups_) {
          for (const auto& obs : kv.second) {
            if (obs.is_ego || obs.prediction_traj.empty()) continue;
            for (const auto& pt : obs.prediction_traj) {
              AINFO << "[EUDM/ForwardSim] EUDM_PRED " << obs.obst_id << " "
                    << pt.path_point().x() << " " << pt.path_point().y() << " "
                    << pt.path_point().theta() << " " << pt.v() << " "
                    << pt.a() << " " << pt.relative_time();
            }
          }
        }
      }
      // Print action sequence
      {
        std::string actions_str;
        for (const auto& act : future->action_sequence().dcp_actions()) {
          if (!actions_str.empty()) actions_str += " -> ";
          actions_str += EudmLatAction_Name(act.lat_action()) + "/" +
                         EudmLonAction_Name(act.lon_action());
        }
        AINFO << "[EUDM/ForwardSim] CurDcp: action_sequence=["
              << actions_str << "]";
      }
    }

    std::vector<std::string> front_continue_skip_ids;
    // For the platoon-moderate action sequence, record any collision so that a
    // virtual obstacle can be built for the platoon-conservative sequences.
    const bool record_platoon_collision =
        FLAGS_enable_platoon_collision_virtual_obstacle &&
        IsLatLonSequence(future->action_sequence(),
                         EudmLatAction::PLATOON_FOLLOWING,
                         EudmLonAction::MODERATE);
    for (int ai = 1; ai < future->action_sequence().dcp_actions_size(); ++ai) {
      const auto& action = future->action_sequence().dcp_actions(ai);
      std::vector<double> dt_steps;
      GetSimTimeSteps(action, &dt_steps);
      if (!PropagateOneAction(dt_steps, frame, action, scenario,
                              &front_continue_skip_ids,
                              record_platoon_collision)) {
        return false;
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
                                           std::vector<std::string>* front_continue_skip_ids,
                                           bool record_platoon_collision) {
  const bool is_lane_change =
      (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
       action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT);
  if (scenario->ego_trajectory_size() < 1) {
    return false;
  }
  auto ego_target_ref_line = GetTargetRefLine(action, frame);
  if (ego_target_ref_line == nullptr) {
      if (FLAGS_enable_eudm_debug_print) {
        ADEBUG << "cannot find target ref line for lat_action: "
        << EudmLatAction_Name(action.lat_action());
      }
      return false;
  }

  // Find the gap front/rear vehicles once per action.
  std::string gap_front_id;
  std::string gap_rear_id;
  std::string gap_target_lane_id;
  FindGapVehicles(frame, scenario, action, &gap_front_id, &gap_rear_id,
                  &gap_target_lane_id);

  IdmConfigs ego_idm_params;
  PurePursuitConfigs ego_pp_params;
  SetEgoSimulationParams(scenario, action, &ego_idm_params, &ego_pp_params);
  int start_index = scenario->ego_trajectory_size();
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateOneAction: lat="
    << EudmLatAction_Name(action.lat_action())
    << " lon=" << EudmLonAction_Name(action.lon_action())
    << " start_index=" << start_index;
  }

  for (size_t i = 0; i < dt_steps.size(); ++i) {
    std::string ego_leading_id;
      if (!EgoAgentForwardSimOneStep(dt_steps[i], frame, ego_idm_params,
                                     ego_pp_params, ego_target_ref_line,
                                     action, scenario,
                                     gap_front_id, gap_rear_id,
                                     gap_target_lane_id, &ego_leading_id)) {
          if (FLAGS_enable_eudm_debug_print) {
            ADEBUG << "ego agent forward simulation one step failed";
          }
        return false;
      }
      if (!OtherAgentsForwardSimOneStep(dt_steps[i], frame, scenario,
                                        ego_leading_id, gap_rear_id)) {
          if (FLAGS_enable_eudm_debug_print) {
            ADEBUG << "other agents forward simulation one step failed";
          }
        return false;
      }
    // Insert ego into nearest reference line's obstacle group
    InsertEgoToObstGroups(frame, scenario);
    SortObstaclesOnEachLane();
  }
  if (FLAGS_enable_eudm_debug_print) {
    ADEBUG << "StrictSafetyCheck start" << "gap_rear_id = " << gap_rear_id;
  }
  int end_index = scenario->ego_trajectory_size() - 1;
  // DCP 树只有 2 个动作序列且当前横向行为是 PLATOON_FOLLOWING 时，
  // 标记标志位，让 StrictSafetyCheck 内部忽略最后 0.5s 的碰撞。
  bool skip_last_half_second = (frame->eudm_data()->action_sequences_size() <= 2 &&
                                 action.lat_action() == EudmLatAction::PLATOON_FOLLOWING);
  std::vector<SafetyCollisionHit> collision_hits;
  // Overlaps beyond a social vehicle's predicted path (extrapolated part) are
  // not hard collisions. The lead vehicle and obstacles without prediction are
  // checked as before.
  std::unordered_map<std::string, double> pred_path_lengths;
  for (const auto& group : obstacle_groups_) {
    for (const auto& obs : group.second) {
      if (!obs.is_ego && !obs.is_lead_vehicle && obs.pred_path_length > 0.0) {
        pred_path_lengths[obs.obst_id] = obs.pred_path_length;
      }
    }
  }
  if (!safety_checker_ptr_->StrictSafetyCheck(start_index, end_index,
                                              scenario,
                                              gap_rear_id,
                                              front_continue_skip_ids,
                                              &collision_hits,
                                              skip_last_half_second,
                                              &pred_path_lengths)) {
    if (record_platoon_collision) {
      for (const auto& hit : collision_hits) {
        // Only record collisions where the ego runs into the social vehicle.
        if (!hit.ego_hits_obs) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/VirtualObs] RecordPlatoonCollision: skip obst="
                  << scenario->key_obstacles(hit.obst_index).id()
                  << " (obs hit ego, not ego hit obs)";
          }
          continue;
        }
        RecordPlatoonCollision(hit.obst_index, hit.first_overlap_index,
                               scenario);
      }
    }
    if (FLAGS_enable_eudm_debug_print) {
      ADEBUG << "strict safety check after one action failed";
    }
    // Print ego trajectory
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] COLLISION_CHECK_FAILED ego_traj_size="
      << scenario->ego_trajectory_size();
    }
    if (FLAGS_enable_eudm_debug_print) {
      // Ego box dimensions: if trailer is jointed, include trailer length.
      const double ego_length =
          pnc::TruckConfigProvider::GetConfig().tractor_config().length() +
          (pnc::TruckStateProvider::is_trailer_jointed()
               ? pnc::TruckConfigProvider::GetConfig().trailer_config().length()
               : 0.0);
      const double ego_width =
          pnc::TruckConfigProvider::GetConfig().tractor_config().width();
      AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_START ego";
        for (int k = 0; k < scenario->ego_trajectory_size(); ++k) {
          const auto& pt = scenario->ego_trajectory(k);
          AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ ego ego "
          << pt.path_point().x() << " " << pt.path_point().y() << " "
          << pt.path_point().theta() << " " << pt.v() << " "
          << pt.a() << " " << pt.relative_time() << " "
          << ego_length << " " << ego_width;
         }
      AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_END ego";
    }
    if (FLAGS_enable_eudm_debug_print) {
      // Print all obstacle trajectories
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        const auto& obs = scenario->key_obstacles(i);
        const auto& obst_traj = obs.trajectory();
        AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_START obs " << obs.id()
              << " traj_size=" << obst_traj.size();
        const double obs_length = obs.obstacle().length();
        const double obs_width = obs.obstacle().width();
        for (int k = 0; k < obst_traj.size(); ++k) {
          const auto& pt = obst_traj[k];
          AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ obs " << obs.id() << " "
                << pt.path_point().x() << " " << pt.path_point().y() << " "
                << pt.path_point().theta() << " " << pt.v() << " "
                << pt.a() << " " << pt.relative_time() << " "
                << obs_length << " " << obs_width;
        }
        AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_END obs " << obs.id();
      }
    }
    return false;
  }
  if (FLAGS_enable_eudm_debug_print) {
    ADEBUG << "StrictSafetyCheck end";
  }
  return true;
}

bool ForwardSimulation::IsLatLonSequence(
    const ActionSequence& action_sequence, EudmLatAction lat_action,
    EudmLonAction lon_action) {
  const int num_actions = action_sequence.dcp_actions_size();
  if (num_actions < 2) {
    return false;
  }
  // Layer 0 is the ongoing action; layers 1..N-1 define the sequence.
  for (int i = 1; i < num_actions; ++i) {
    const auto& action = action_sequence.dcp_actions(i);
    if (action.lat_action() != lat_action ||
        action.lon_action() != lon_action) {
      return false;
    }
  }
  return true;
}

void ForwardSimulation::RecordPlatoonCollision(const int obst_index,
                                               const int step_index,
                                               EudmScenario* const scenario) {
  if (scenario == nullptr || obst_index < 0 ||
      obst_index >= scenario->key_obstacles_size()) {
    return;
  }
  const auto& key_obstacle = scenario->key_obstacles(obst_index);
  const auto& obst_traj = key_obstacle.trajectory();
  if (obst_traj.empty()) {
    return;
  }
  int obst_j = step_index;
  if (obst_j < 0 || obst_j >= static_cast<int>(obst_traj.size())) {
    obst_j = static_cast<int>(obst_traj.size()) - 1;
  }
  const auto& ego_traj = scenario->ego_trajectory();
  int ego_j = step_index;
  if (ego_j < 0 || ego_j >= static_cast<int>(ego_traj.size())) {
    ego_j = static_cast<int>(ego_traj.size()) - 1;
  }
  const double t_collision =
      ego_j >= 0 ? ego_traj[ego_j].relative_time() : 0.0;
  // Keep only the earliest collision.
  if (platoon_moderate_collision_.valid &&
      platoon_moderate_collision_.t_collision <= t_collision) {
    return;
  }

  PlatoonCollisionRecord record;
  record.valid = true;
  record.obst_id = key_obstacle.id();
  record.collision_idx = obst_j;
  record.t_collision = t_collision;
  const auto& obst_pt = obst_traj[obst_j];
  record.x = obst_pt.path_point().x();
  record.y = obst_pt.path_point().y();
  record.theta = obst_pt.path_point().theta();
  record.length = key_obstacle.obstacle().length();
  record.width = key_obstacle.obstacle().width();
  record.v = obst_pt.v();
  record.a = obst_pt.a();
  record.obs_traj.assign(obst_traj.begin(), obst_traj.end());
  platoon_moderate_collision_ = record;

  AINFO << "[EUDM/VirtualObs] record obst_id=" << record.obst_id
        << " t_collision=" << record.t_collision
        << " idx=" << record.collision_idx
        << " x=" << record.x << " y=" << record.y
        << " theta=" << record.theta
        << " v=" << record.v << " a=" << record.a
        << " length=" << record.length << " width=" << record.width;
}

void ForwardSimulation::BuildVirtualObstacle() {
  active_virtual_obstacle_ = VirtualObstacle();
  if (!platoon_moderate_collision_.valid) {
    return;
  }
  const auto& record = platoon_moderate_collision_;
  VirtualObstacle& virtual_obstacle = active_virtual_obstacle_;
  virtual_obstacle.valid = true;
  virtual_obstacle.obst_id = record.obst_id;
  virtual_obstacle.x = record.x;
  virtual_obstacle.y = record.y;
  virtual_obstacle.theta = record.theta;
  virtual_obstacle.length = record.length;
  virtual_obstacle.width = record.width;
  // Keep the speed of the recorded trajectory point: the virtual obstacle is
  // not static.
  virtual_obstacle.v = record.v;
  virtual_obstacle.a = record.a;
  virtual_obstacle.t_active_until = record.t_collision;

  AINFO << "[EUDM/VirtualObs] build obst_id=" << virtual_obstacle.obst_id
        << " t_active_until=" << virtual_obstacle.t_active_until
        << " x=" << virtual_obstacle.x << " y=" << virtual_obstacle.y
        << " v=" << virtual_obstacle.v << " a=" << virtual_obstacle.a;
}

void ForwardSimulation::ApplyVirtualObstacle(
    const DcpAction& action, const CandidateTrajectoryPoint& ego_pt,
    Frame* const frame,
    std::pair<std::string, LonState>* leading_vehicle) {
  // The virtual obstacle only affects the ego, only under PLATOON_FOLLOWING
  // and only while the longitudinal behavior is CONSERVATIVE.
  if (leading_vehicle == nullptr || !active_virtual_obstacle_.valid ||
      action.lat_action() != EudmLatAction::PLATOON_FOLLOWING ||
      action.lon_action() != EudmLonAction::CONSERVATIVE) {
    return;
  }
  const VirtualObstacle& virtual_obstacle = active_virtual_obstacle_;
  const double t_now = ego_pt.relative_time();
  // The virtual obstacle is considered only before the recorded collision
  // time; afterwards it is dropped.
  if (t_now >= virtual_obstacle.t_active_until) {
    return;
  }
  // Measure the gap from the ego's front bumper (tractor box).
  const pnc::Box2d ego_box =
      pnc::TruckHelper::TractorBox(ego_pt.path_point());
  const pnc::Box2d vobs_box(virtual_obstacle.x, virtual_obstacle.y,
                            virtual_obstacle.theta, virtual_obstacle.length,
                            virtual_obstacle.width);
  // if (!IsObstacleInFront(ego_box, vobs_box, 1.0)) {
  //   if (FLAGS_enable_eudm_debug_print) {
  //     AINFO << "[EUDM/VirtualObs] ApplyVirtualObstacle: skip, vobs not in front"
  //           << " t_now=" << t_now
  //           << " vobs_id=" << virtual_obstacle.obst_id;
  //   }
  //   return;
  // }
  // Project both boxes onto the platoon leader reference line to get the
  // longitudinal gap there, which is more relevant than the ego-heading-based
  // FrontDistanceAlongHeading when the ego and the obstacle follow different
  // paths (e.g. the obstacle is on a lane the leader is changing into).
  double gap = std::numeric_limits<double>::max();
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    planning::SLBoundary ego_sl, vobs_sl;
    if (platoon_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl) &&
        platoon_ref_line->reference_line().GetSLBoundaryFast(vobs_box, &vobs_sl)) {
      gap = vobs_sl.start_s() - ego_sl.end_s();
    }
  }
  if (gap >= std::numeric_limits<double>::max() * 0.5) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/VirtualObs] ApplyVirtualObstacle: skip, gap=" << gap
            << " vobs_id=" << virtual_obstacle.obst_id;
    }
    return;
  }
  gap = gap - 3;
  // Compute the CACC-like desired acceleration for each leading-vehicle
  // candidate.  The ego would need to decelerate (or accelerate) to follow
  // each one; the candidate that demands smaller acceleration (more
  // restrictive) wins and becomes the ego's effective leading vehicle.
  const double ego_v = ego_pt.v();
  // Project the virtual obstacle's recorded speed onto the ego's heading, so
  // that the CACC-like desired-acceleration comparison uses only the component
  // that actually influences the ego's longitudinal following (a side-slipping
  // vehicle, for example, would have little effect).
  const double ego_heading = ego_pt.path_point().theta();
  const double vobs_proj_v = virtual_obstacle.v * std::cos(
      pnc::NormalizeAngle(virtual_obstacle.theta - ego_heading));
  const double vobs_proj_a = virtual_obstacle.a < 0.0
      ? virtual_obstacle.a
      : virtual_obstacle.a * std::cos(
          pnc::NormalizeAngle(virtual_obstacle.theta - ego_heading));
  double platoon_thw;
  if (LeadVehicle::Instance()->is_valided() &&
      !(*leading_vehicle).first.empty() &&
      (*leading_vehicle).first == LeadVehicle::Instance()->obstacle_ptr()->id()) {
    platoon_thw = PlatoonInstruction::Instance()->command().time_headway();
  } else {
    platoon_thw = 1.0;
  }
  const double platoon_safe_dist =
      PlatoonInstruction::Instance()->command().min_safe_following_distance();
  auto compute_lead_desired_acc = [&](double gap, double lead_v, double lead_a,
                                     double ego_v) -> double {
    constexpr double kPGap = 0.1;          // position error gain (kP)
    constexpr double kDVel = 0.4;          // speed-difference gain (kV)
    constexpr double kFFAcc = 0.9;         // leader acceleration feed-forward (kA)
    const double s_desired =
        platoon_safe_dist + std::fmax(0.0, ego_v * platoon_thw);
    return kPGap * (gap - s_desired) + kDVel * (lead_v - ego_v) +
           kFFAcc * lead_a;
  };
  // Virtual obstacle: conditional gains for more conservative response
  //   kDVel = 0.5 if ego faster than vobs, else 0.4
  //   kPGap = 0.1 if gap > s_desired, else 0.2
  const double vobs_s_desired =
      platoon_safe_dist + std::fmax(0.0, ego_v * 1.0);
  const double vobs_kP = (gap > vobs_s_desired) ? 0.1 : 0.2;
  const double vobs_kV = (ego_v > vobs_proj_v) ? 0.5 : 0.4;
  const double vobs_desired_acc =
      vobs_kP * (gap - vobs_s_desired) + vobs_kV * (vobs_proj_v - ego_v) +
      0.9 * vobs_proj_a;
  const double lead_desired_acc = compute_lead_desired_acc(
      (*leading_vehicle).second(0), (*leading_vehicle).second(1),
      (*leading_vehicle).second(2), ego_v);
  if (vobs_desired_acc >= lead_desired_acc) {
    return;
  }
  leading_vehicle->first =
      "vobs_" + virtual_obstacle.obst_id;
  leading_vehicle->second =
      LonState(gap, vobs_proj_v, vobs_proj_a);
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/VirtualObs] apply ego leading <- "
          << leading_vehicle->first << " t_now=" << t_now
          << " t_active_until=" << virtual_obstacle.t_active_until
          << " gap=" << gap << " v_proj=" << vobs_proj_v
          << " a=" << virtual_obstacle.a;
  }
}

void ForwardSimulation::ApplyGapBasedPlanning(
    const std::string& gap_front_id, const std::string& gap_rear_id,
    const std::string& gap_lane_id,
    const std::vector<pnc::PathPoint>& target_path,
    const State& init_state,
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
    const DcpAction& action, EudmScenario* const scenario,
    Frame* const frame,
    const std::vector<pnc::PathPoint>** path_ptr,
    double* lat_track_offset,
    const std::pair<std::string, LonState>& ego_leading_vehicle) {

  *path_ptr = &target_path;

  // 领航车所在车道为右转道时，清除 lat_track_offset，跳过 gap 横向偏移
  if (!lead_vehicle_target_lane_id_.empty()) {
    auto lead_lane_ref_line = frame->FindReferenceLineInfoById(lead_vehicle_target_lane_id_);
    if (lead_lane_ref_line != nullptr &&
        lead_lane_ref_line->reference_line().is_right_turn_lane()) {
      lat_track_offset_ = 0.0;
      *lat_track_offset = 0.0;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] ApplyGap: lead on right-turn lane ("
              << lead_vehicle_target_lane_id_ << "), skip gap offset";
      }
      return;
    }
  }

  // If a non-zero offset was computed in a previous step, reuse it directly.
  if (lat_track_offset_ != 0.0) {
    const std::string& target_lane_id = gap_lane_id.empty() ? lead_vehicle_target_lane_id_ : gap_lane_id;
    auto target_lane_ref_line = frame->FindReferenceLineInfoById(target_lane_id);
    if (target_lane_ref_line != nullptr) {
      *path_ptr = &target_lane_ref_line->reference_line().reference_points();
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: using persisted lat_track_offset_="
            << lat_track_offset_;
    }
    return;
  }

  if (gap_front_id.empty() && gap_rear_id.empty()) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: no gap vehicles, return";
    }
    return;
  }

  const std::string& target_lane_id = gap_lane_id.empty() ? lead_vehicle_target_lane_id_ : gap_lane_id;

  pnc::SLPoint ego_sl_platoon;
  bool acquire_platoon_ref_line = true;
  if (LeadVehicle::Instance()->is_valided() &&
      action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (!platoon_ref_line->reference_line().XYToSL(
          pnc::Vec2d(init_state(0), init_state(1)), &ego_sl_platoon)) {
     acquire_platoon_ref_line = false;
    }
  } else {
    acquire_platoon_ref_line = false;
  }
  // Get the reference line for the gap (target) lane, so that ego_sl and
  // ego_sl_boundary are computed in the same coordinate system as the gap
  // vehicles.
  auto target_lane_ref_line = frame->FindReferenceLineInfoById(target_lane_id);
  if (target_lane_ref_line == nullptr) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: target_lane_ref_line is null, return";
    }
    return;
  }
  // If lead vehicle and ego are on the same lane (nearest non-platoon ref line),
  // no gap check needed.
  std::string ego_lane_id =
      FindEgoLaneId(frame, pnc::Vec2d(init_state(0), init_state(1)));
  if (!ego_lane_id.empty() && (ego_lane_id == target_lane_id 
        || RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id, target_lane_id))) {
     AINFO << "[EUDM/ForwardSim] ApplyGap: lead and ego on same lane, return";
    return;
  }
  // Look up gap vehicles by ID across ALL obstacle groups (may be on a
  // different lane from the ego).  Track which lane each is in so that SL
  // values used in gap calculations can be projected onto the target lane
  // reference line if needed.
  const ObstacleInfo* front_obst = nullptr;
  const ObstacleInfo* rear_obst = nullptr;
  std::string rear_obst_lane_id;
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (!gap_front_id.empty() && obs.obst_id == gap_front_id) {
        front_obst = &obs;
      }
      if (!gap_rear_id.empty() && obs.obst_id == gap_rear_id) {
        rear_obst = &obs;
        rear_obst_lane_id = kv.first;
      }
    }
  }

  // If rear_obst is on a different lane from the target lane, project its
  // bounding box onto target_lane_ref_line to get SL values in the target
  // lane's coordinate system.
  SLBoundary rear_obst_sl_on_target;
  SLBoundary rear_obst_init_sl_on_target;
  bool rear_obst_on_different_lane = false;
  if (rear_obst != nullptr && !rear_obst_lane_id.empty() &&
      rear_obst_lane_id != target_lane_id &&
      target_lane_ref_line != nullptr) {
    if (target_lane_ref_line->reference_line().GetSLBoundaryFast(
            rear_obst->bounding_box, &rear_obst_sl_on_target) &&
        target_lane_ref_line->reference_line().GetSLBoundaryFast(
            rear_obst->init_box, &rear_obst_init_sl_on_target)) {
      rear_obst_on_different_lane = true;
    }
  }

  // Look up the ego's leading vehicle across ALL obstacle groups (may be on a
  // different lane from the gap vehicles).
  const ObstacleInfo* ego_lead_obst = nullptr;
  if (!ego_leading_vehicle.first.empty()) {
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.obst_id == ego_leading_vehicle.first) {
          ego_lead_obst = &obs;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] ApplyGap: ego_lead_obst found in lane="
                << kv.first << " id=" << obs.obst_id;
          }
          break;
        }
      }
      if (ego_lead_obst != nullptr) break;
    }
  }

  // Get ego's SL on the target lane (same coordinate system as gap vehicles)
  pnc::SLPoint ego_sl;
  if (!target_lane_ref_line->reference_line().XYToSL(
          pnc::Vec2d(init_state(0), init_state(1)), &ego_sl)) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: XYToSL failed, ego=("
      << init_state(0) << ", " << init_state(1) << "), return";
    }
    return;
  }

  const double ego_s = ego_sl.s();
  const double ego_v = init_state(3);
  const double s_dot_pref = scenario->desired_speed();

  // Get ego's SL boundary (start_s, end_s) on the target lane
  pnc::PathPoint ego_pp;
  ego_pp.set_x(init_state(0));
  ego_pp.set_y(init_state(1));
  ego_pp.set_theta(init_state(2));
  pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(ego_pp)
          : pnc::TruckHelper::TractorBox(ego_pp);
  SLBoundary ego_sl_boundary;
  double ego_start_s = ego_sl.s();
  double ego_end_s = ego_sl.s();
  if (target_lane_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_boundary, ego_s)) {
    ego_start_s = ego_sl_boundary.start_s();
    ego_end_s = ego_sl_boundary.end_s();
  }

  double s_r = -std::numeric_limits<double>::max();
  double s_dot_r = 0.0;
  if (rear_obst) {
    s_r = rear_obst_on_different_lane ? rear_obst_sl_on_target.end_s()
                                      : rear_obst->sl_boundary.end_s();
    s_dot_r = rear_obst->pt.v();
  }

  double s_f = std::numeric_limits<double>::max();
  double s_dot_f = std::numeric_limits<double>::max();
  if (front_obst) {
    s_f = front_obst->sl_boundary.start_s();
    s_dot_f = front_obst->pt.v();
  }

  constexpr double s_min = 5.0;
  constexpr double Tr_safe = 0.5;
  // Rear gap headway on the rear vehicle's own speed, so the gap grows with speed.
  constexpr double Tr_headway = 0.3;
  constexpr double Tf_safe = 0.8;
  constexpr double T_ttc = 0.8;
  constexpr double eps = 2;
  constexpr double eps_l = 0.1;
  //double s_dot_des = std::min(std::max(s_dot_r, s_dot_pref), s_dot_f);

  // For lane change actions, also check gap feasibility
  bool is_lane_change =
      (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
       action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT || 
       (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING && acquire_platoon_ref_line ));
  //AINFO << "[EUDM/ForwardSim] ApplyGap: is_lane_change = " << is_lane_change;
  if (is_lane_change) {
    double v_rel = s_dot_r - ego_v;
    v_rel = std::max(v_rel, -5.0);
    // Get rear obstacle's first trajectory point speed from key_obstacles
    double rear_init_v = 0.0;
    double rear_init_end_s = 0.0;
    for (int ki = 0; ki < scenario->key_obstacles_size(); ++ki) {
      const auto& key_obs = scenario->key_obstacles(ki);
      if (key_obs.id() == gap_rear_id && key_obs.trajectory_size() > 0) {
        rear_init_v = key_obs.trajectory(0).v();
        if (rear_obst != nullptr) {
          rear_init_end_s = rear_obst_on_different_lane
              ? rear_obst_init_sl_on_target.end_s() : rear_obst->init_sl_boundary.end_s();
        }
        break;
      }
    }
    double init_speed_error = rear_init_v - plannig_start_point_.v();
    double init_pos_error = 0.0;
    {
      // Build ego box from plannig_start_point_ xy and project onto the
      // target reference line to get its start_s.
      pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(plannig_start_point_.path_point())
              : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
      SLBoundary ego_sl_on_target;
      if (target_lane_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_on_target)) {
        init_pos_error = ego_sl_on_target.start_s() - rear_init_end_s;
      }
    }
    double s_safe_init = 0.0;
    const double s_safe_base = s_min + Tr_headway * rear_init_v + Tr_safe * init_speed_error;
    if (rear_init_v <= 0.1) {
      s_safe_init = std::max(s_safe_base, s_min / 2);
    } else {
      s_safe_init = std::max(s_safe_base, s_min * 0.8);
    }

    double s_tr = 0.0;
    const double s_tr_base = s_r + s_min + Tr_headway * s_dot_r + Tr_safe * v_rel;
    if (s_dot_r <= 0.1) {
      s_tr = std::max(s_tr_base, s_r + s_min / 2);
    } else {
      s_tr = std::max(s_tr_base, s_r + s_min * 0.8);
    }
    double s_tf = s_f - Tf_safe * ego_v;

    double ego_length = pnc::TruckConfigProvider::GetConfig().tractor_config().length();
    if (pnc::TruckStateProvider::is_trailer_jointed()) {
      ego_length += pnc::TruckConfigProvider::GetConfig().trailer_config().length();
    }

    double ego_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width();

    bool gap_too_small = (s_f - s_r < ego_length + eps);

    // If the ego has already entered the target lane by 0.2m (i.e. lane half
    // width minus the ego's distance to the lane centerline is greater than
    // 0.2m), the lateral track offset is no longer needed.
    double lane_left_width = 0.0;
    double lane_right_width = 0.0;
    double lane_half_width = 0.0;
    double ego_lane_half_width = 0.0;
    lane_half_width = target_lane_ref_line->reference_line().lane_width() * 0.5;
    if (!ego_lane_id.empty())
    {
      auto ego_lane_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
      ego_lane_half_width = ego_lane_ref_line->reference_line().lane_width() * 0.5;
    } else {
      ego_lane_half_width = std::abs(ego_sl.l()) - lane_half_width;
    }

    constexpr double kEnteredLaneOffset = 0.2;
    const bool ego_entered_target_lane =
        lane_half_width - std::fabs(ego_sl.l()) > kEnteredLaneOffset;

    // Check if rear obstacle's predicted trajectory drifts away from ego's side
    auto rear_obst_drifting_away = [&]() -> bool {
      if (rear_obst == nullptr || target_lane_ref_line == nullptr ||
          rear_obst->prediction_traj.empty()) {
        return false;
      }

      auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
      if (platoon_ref_line == nullptr) {
        return false;
      }

      const auto& ref_points = platoon_ref_line->reference_line().reference_points();
      const double lane_hw = target_lane_ref_line->reference_line().lane_width() * 0.5;

      // Find first point on platoon ref line that projects into target lane
      pnc::SLPoint cross_sl;
      auto cross_it = std::find_if(ref_points.begin(), ref_points.end(),
          [&](const pnc::PathPoint& pt) {
            pnc::SLPoint sl;
            if (target_lane_ref_line->reference_line().XYToSL(
                       pnc::Vec2d(pt.x(), pt.y()), &sl) &&
                   sl.s() > ego_s && std::fabs(sl.l()) <= lane_hw) {
              cross_sl = sl;
              return true;
            }
            return false;
          });
      
      // Find obstacle's future position: use cross_time if available, else last point
      const auto& pred_traj = rear_obst->prediction_traj;
      auto obst_it = pred_traj.end();
      double dist_to_cross = -1.0;
      double cross_time = -1.0;
      
      if (cross_it != ref_points.end() && ego_v > 1) {
        // cross_sl.s() > ego_s is guaranteed by find_if condition
        dist_to_cross = cross_sl.s() - ego_s;
        cross_time = dist_to_cross / ego_v;
        const double target_time = pred_traj.front().relative_time() + cross_time;
        obst_it = std::lower_bound(pred_traj.begin(), pred_traj.end(),
            target_time,
            [](const CandidateTrajectoryPoint& pt, double t) {
              return pt.relative_time() < t;
            });
      }
      if (obst_it == pred_traj.end()) {
        obst_it = std::prev(pred_traj.end());
      }

      pnc::SLPoint init_sl_platoon;
      pnc::SLPoint future_sl_platoon;
      bool future_clear_of_ego_lane = false;
      bool drifting_away = false;
      double init_l_platoon = std::numeric_limits<double>::max();
      double future_l_platoon = std::numeric_limits<double>::max();
      const bool platoon_projection_ok =
          platoon_ref_line->reference_line().XYToSL(rear_obst->init_box.center(), &init_sl_platoon) &&
          platoon_ref_line->reference_line().XYToSL(pnc::Vec2d(obst_it->path_point().x(), 
                                                               obst_it->path_point().y()), &future_sl_platoon);
      if (platoon_projection_ok) {
        init_l_platoon = init_sl_platoon.l();
        future_l_platoon = future_sl_platoon.l();
        const double ego_half_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() * 0.5;
        constexpr double kEgoLaneClearance = 1.0;  // m
        constexpr double kLateralDriftThreshold = 2.0;  // m
        const double lc_side = ego_sl.l() >= 0.0 ? -1.0 : 1.0;
        future_clear_of_ego_lane = lc_side * future_l_platoon > ego_half_width + kEgoLaneClearance;
        drifting_away = lc_side * (future_l_platoon - init_l_platoon) > kLateralDriftThreshold;
      }
      const bool result = future_clear_of_ego_lane || drifting_away;

      if (FLAGS_enable_eudm_debug_print) {
        const int obst_idx = static_cast<int>(std::distance(pred_traj.begin(), obst_it));
        AINFO << "[EUDM/ForwardSim] ApplyGap: rear obstacle trajectory"
              << " ego_l=" << ego_sl.l()
              << " dist_to_cross=" << dist_to_cross
              << " cross_time=" << cross_time
              << " pred_traj_idx=" << obst_idx
              << " divergence check(9999): init_l_platoon=" << init_l_platoon
              << " future_l_platoon=" << future_l_platoon
              << " future_clear_of_ego_lane=" << future_clear_of_ego_lane
              << " drifting_away=" << drifting_away
              << " result=" << result;
      }
      return result;
    };

    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: ego_start_s=" << ego_start_s
      << " s_r=" << s_r
      << " s_tr=" << s_tr
      << " init_pos_error=" << init_pos_error
      << " s_r + 5 * Tr_safe * init_speed_error=" << s_r + 5 * Tr_safe * init_speed_error
      << " init_speed_error=" << init_speed_error
      << " rear_l=[" << (rear_obst ? std::to_string(rear_obst_on_different_lane ? rear_obst_sl_on_target.start_l() : rear_obst->sl_boundary.start_l()) : "null")
      << "," << (rear_obst ? std::to_string(rear_obst_on_different_lane ? rear_obst_sl_on_target.end_l() : rear_obst->sl_boundary.end_l()) : "null") << "]"
      << " ego_l=[" << ego_sl_boundary.start_l() << ","
      << ego_sl_boundary.end_l() << "]";
    }

    // Determine whether rear_obst is longitudinally ahead of ego.
    const bool rear_obst_ahead = rear_obst != nullptr &&
        (rear_obst_on_different_lane ? rear_obst_sl_on_target.end_s()
                                     : rear_obst->sl_boundary.end_s()) > ego_start_s;
    const double lat_offset_large = rear_obst_ahead
            ? (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_lane_half_width - 0.2)
            : (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_width / 2 + 0.4);
    const double lat_offset_small = rear_obst_ahead
            ? (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_lane_half_width - 0.4)
            : (ego_sl.l() > 0 ? 1.0 : -1.0) * (lane_half_width + ego_width / 2 + 0.2);

    if (!ego_entered_target_lane && rear_obst != nullptr && !rear_obst_drifting_away() &&
        (s_tr > ego_start_s || gap_too_small || ego_end_s > s_tf || 
            (init_pos_error < 2 * Tr_safe * init_speed_error && init_speed_error > 2) || init_pos_error < s_safe_init)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] ApplyGap:lat_track_offset = start"
              << " rear_obst_ahead=" << rear_obst_ahead;
      }
      if ((rear_obst_on_different_lane ? rear_obst_sl_on_target.start_l() : rear_obst->sl_boundary.start_l()) - eps_l > ego_sl_boundary.end_l() &&
          ego_sl_boundary.end_l() < 0 && ego_start_s > s_r) {
        const double rear_obst_start_l = rear_obst_on_different_lane ? rear_obst_sl_on_target.start_l() : rear_obst->sl_boundary.start_l();
        const double lateral_gap =rear_obst_start_l - ego_sl_boundary.end_l();
        if (lateral_gap > 0.7) {
          *lat_track_offset = lat_offset_small;
        } else {
          *lat_track_offset = lat_offset_large;
        }
      } else if ((rear_obst_on_different_lane ? rear_obst_sl_on_target.end_l() : rear_obst->sl_boundary.end_l()) + eps_l <
                     ego_sl_boundary.start_l() &&
                 ego_sl_boundary.start_l() > 0 && ego_start_s > s_r) {
        const double rear_obst_end_l = rear_obst_on_different_lane ? rear_obst_sl_on_target.end_l() : rear_obst->sl_boundary.end_l();
        const double lateral_gap = ego_sl_boundary.start_l() - rear_obst_end_l;
        if (lateral_gap > 0.7) {
          *lat_track_offset = lat_offset_small;
        } else {
          *lat_track_offset = lat_offset_large;
        }
      } else if (ego_start_s <= s_tr) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] ApplyGap:lat_track_offset = start 2";
        }
        *lat_track_offset = lat_offset_large;
      } else if ((init_pos_error < 2 * Tr_safe * init_speed_error && init_speed_error > 2) || init_pos_error < s_safe_init) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] ApplyGap:lat_track_offset = start 3";
        }
        *lat_track_offset = lat_offset_large;
      } else {
        *lat_track_offset = 0.0;
      }
    } 

    // If lat_track_offset is assigned (non-zero), switch the follow path to
    // the target lane's reference line so that the lateral controller tracks
    // the target lane center instead of the action's original reference line.
    if (lat_track_offset != nullptr && *lat_track_offset != 0.0) {
      *path_ptr = &target_lane_ref_line->reference_line().reference_points();
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyGap: lat_track_offset="
      << (lat_track_offset != nullptr ? *lat_track_offset : 0.0)
      << " lane_half_width=" << lane_half_width
      << " ego_lane_half_width=" << ego_lane_half_width
      << " [EUDM/ForwardSim] ApplyGap: ego_s=" << ego_sl.l();
    }
  }
}

bool ForwardSimulation::EgoAgentForwardSimOneStep(
    double dt, Frame* const frame, const IdmConfigs& idm_params,
    const PurePursuitConfigs& pp_params,
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
    const DcpAction& action,
    EudmScenario* const scenario,
    const std::string& gap_front_id, const std::string& gap_rear_id,
    const std::string& gap_lane_id,
    std::string* ego_leading_id) {

  const auto& initial_point =
      scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  // LonState 是 Eigen::Vector3d，默认构造不会被初始化。两个查找都失败时这份
  // 状态会原样进 IDM，所以先置成“无前车”的状态。
  std::pair<std::string, LonState> leading_vehicle;
  leading_vehicle.second = LonState(1e6, 0.0, 0.0);
  // 大曲率弯道（半径 < 50m）下 GetSLBoundary 投影误差大，只依赖领航参考线找前车
  const double kappa = plannig_start_point_.path_point().kappa();
  const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon
                                 ? 1.0 / std::abs(kappa)
                                 : std::numeric_limits<double>::max();
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] EgoAgentForwardSimOneStep: turn_radius="
          << turn_radius << " kappa=" << kappa;
  }
  // Compute platoon_only flag and the side obstacle (target_obs) early,
  // before the leading vehicle search.  Used by FindLeadVehicleOnLeaderRefLine
  // to skip obstacles that are not actually in front of the ego.
  bool platoon_only =
      FLAGS_enable_eudm_lc_steer_avoidance &&
      (frame->eudm_data()->action_sequences_size() <= 2) &&
      (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING);
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/LCSteer] platoon_only=" << platoon_only
          << " lat=" << EudmLatAction_Name(action.lat_action())
          << " sequences=" << frame->eudm_data()->action_sequences_size();
  }
  std::string lc_avoid_target_id;
  if (platoon_only && !sharp_turn_active_ && turn_radius >= 100.0) {
    // Turn direction: latched leader turn signal (evaluated once per planning
    // cycle in ClosedLoopSimulate, retained for a hold after the signal is
    // switched off).  When no signal is latched, fall back to the ego's
    // lateral offset on the platoon leader reference line (ego right ->
    // leader turned left).
    pnc::TurnSignal lc_dir = lc_turn_dir_;
    if (lc_dir != pnc::TurnSignal::TURN_LEFT &&
        lc_dir != pnc::TurnSignal::TURN_RIGHT) {
      if (std::fabs(ego_platoon_l_) > 0.8) {
        lc_dir = (ego_platoon_l_ > 0.0) ? pnc::TurnSignal::TURN_RIGHT
                                        : pnc::TurnSignal::TURN_LEFT;
      }
    }
    if (lc_dir == pnc::TurnSignal::TURN_LEFT ||
        lc_dir == pnc::TurnSignal::TURN_RIGHT) {
      const double side_sign =
          (lc_dir == pnc::TurnSignal::TURN_LEFT) ? 1.0 : -1.0;
      const pnc::Box2d ego_box =
          pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(
                    plannig_start_point_.path_point())
              : pnc::TruckHelper::TractorBox(
                    plannig_start_point_.path_point());
      double best_dist = 0.0;
      const ObstacleInfo* target_obs = FindNearestLcSideObstacle(
          ego_box, side_sign, &best_dist);
      if (target_obs != nullptr && best_dist < 1.5) {
        lc_avoid_target_id = target_obs->obst_id;
      }
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/LCSteer] lc_avoid_target: obs="
              << (target_obs ? target_obs->obst_id : "none")
              << " dist=" << best_dist
              << " recorded=" << (lc_avoid_target_id.empty() ? "none"
                                                             : lc_avoid_target_id);
      }
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/LCSteer] lc_avoid_target_id="
          << (lc_avoid_target_id.empty() ? "none" : lc_avoid_target_id);
  }

  if (turn_radius < 50.0 && action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    if (!FindLeadVehicleOnLeaderRefLine(frame, initial_point, &leading_vehicle,
                                        lc_avoid_target_id, platoon_only)) {
      leading_vehicle.first.clear();
      leading_vehicle.second = LonState(1e6, 0.0, 0.0);
    }
  } else {
    if (!FindEgosLeadingVehicle(frame, initial_point, target_ref_line,
                                action, &leading_vehicle, scenario)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: false";
      }
      if (!FindLeadVehicleOnLeaderRefLine(frame, initial_point, &leading_vehicle,
                                          lc_avoid_target_id, platoon_only)) {
        leading_vehicle.first.clear();
        leading_vehicle.second = LonState(1e6, 0.0, 0.0);
      }
    }
  }

  // Output the ego's leading vehicle id for OtherAgentsForwardSimOneStep.
  if (ego_leading_id != nullptr) {
    *ego_leading_id = leading_vehicle.first;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] EgoAgentForwardSimOneStep: leading_vehicle id="
    << leading_vehicle.first
    << " s=" << leading_vehicle.second(0)
    << " v=" << leading_vehicle.second(1)
    << " a=" << leading_vehicle.second(2);
  }
  // 若当前 leading_vehicle 是行人，标记 pedestrian_ahead_，后续该 future 不允许加速
  if (!leading_vehicle.first.empty()) {
    for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
      if (scenario->key_obstacles(i).id() == leading_vehicle.first) {
        if (scenario->key_obstacles(i).obstacle().sub_type() ==
            pnc::PerceptionObstacle::ST_PEDESTRIAN) {
          pedestrian_ahead_ = true;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] pedestrian_ahead_=true, leading_id="
                  << leading_vehicle.first;
          }
        }
        break;
      }
    }
  }

  if (scenario->ego_trajectory_size() == 1) {
    const int lat_key = static_cast<int>(action.lat_action());
    const std::string prev_id = last_lay1_first_step_leading_id_[lat_key];
    const double prev_s = last_lay1_first_step_leading_s_[lat_key];
    // First-step cut-in: leading id changed vs the previous forward sim's
    // first step.  State persists per lateral behavior with a ~3s timer:
    // keep active, advance the timer by one dt, carry it into cut_in_duration_
    // (reset every frame) so recovery spans frames; clear after 3s.
    constexpr double kFirstStepCutInRecoveryTime = 3.6;  // s
    const bool first_step_cutin =
        !prev_id.empty() && !leading_vehicle.first.empty() &&
        prev_id != leading_vehicle.first && prev_s > leading_vehicle.second(0) + 3.0;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN lat="
          << EudmLatAction_Name(action.lat_action())
          << " prev_id=" << prev_id << " cur_id=" << leading_vehicle.first
          << " prev_s=" << prev_s << " cur_s=" << leading_vehicle.second(0);
        }
    if (first_step_cut_in_active_[lat_key]) {
      // 每个规划周期内同一横向行为的首步持续时间只在第一次进入时累加一次：
      // first_step_processed_[lat_key] 由 SimulationInit 每周期重置为 false，
      // 首次累加后置 true，后续共享该横向行为的 future 不再重复累加。
      if (!first_step_processed_[lat_key]) {
        first_step_cut_in_duration_[lat_key] += (1.0 / FLAGS_planning_loop_rate);
        first_step_processed_[lat_key] = true;
      }
      if (first_step_cut_in_duration_[lat_key] >
          kFirstStepCutInRecoveryTime) {
        first_step_cut_in_active_[lat_key] = false;
        first_step_cut_in_duration_[lat_key] = 0.0;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN_CLEAR lat="
          << EudmLatAction_Name(action.lat_action())
          << " duration>=3s, clear first_step state";
        }
      } else {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN_CONT lat="
          << EudmLatAction_Name(action.lat_action())
          << " first_step_cut_in_duration="
          << first_step_cut_in_duration_[lat_key];
        }
      }
      if (prev_id != leading_vehicle.first && prev_s < leading_vehicle.second(0)) {
        first_step_cut_in_active_[lat_key] = false;
        first_step_cut_in_duration_[lat_key] = 0.0;
      }
      // Already active: keep it, advance the timer by one dt, seed the
      // shared clock so the ~3s recovery spans frames.
      cut_in_active_ = first_step_cut_in_active_[lat_key];
      cut_in_duration_ = first_step_cut_in_duration_[lat_key];
    } else if (first_step_cutin) {
      // New first-step cut-in: activate the shared mechanism and start the
      // per-behavior timer from 0 (ApplyCutInAdaptation would miss it here
      // as last_leading_* are at reset on this first step).
      first_step_cut_in_active_[lat_key] = true;
      first_step_cut_in_duration_[lat_key] = 0.0;
      cut_in_active_ = true;
      cut_in_duration_ = 0.0;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN lat="
        << EudmLatAction_Name(action.lat_action())
        << " prev_id=" << prev_id << " cur_id=" << leading_vehicle.first
        << " prev_s=" << prev_s << " cur_s=" << leading_vehicle.second(0)
        << " -> first_step_cut_in_active_[lat]="
        << first_step_cut_in_active_[lat_key]
        << ", cut_in_active_=true";
      }
    }
    last_lay1_first_step_leading_id_[lat_key] = leading_vehicle.first;
    last_lay1_first_step_leading_s_[lat_key] = leading_vehicle.second(0);
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_RECORD lat="
      << EudmLatAction_Name(action.lat_action())
      << " leading_id=" << leading_vehicle.first
      << " leading_s=" << leading_vehicle.second(0)
      << " first_step_cut_in_active_[lat_key]=" << first_step_cut_in_active_[lat_key]
      << " first_step_cut_in_duration_[lat_key]=" << first_step_cut_in_duration_[lat_key]
      << " cut_in_active_=" << cut_in_active_
      << " cut_in_duration_=" << cut_in_duration_;
    }

  }

  // Platoon conservative forward simulation: merge the virtual obstacle
  // recorded from the platoon-moderate forward simulation as the ego's
  // (possibly new) leading vehicle.  It only affects the ego - it is never
  // added to obstacle_groups_/key_obstacles - and is active only before the
  // recorded collision time.  It is applied after the cut-in judgement and the
  // per-lateral-behavior first-step memory above, so the virtual obstacle is
  // never seen by the cut-in logic.
  ApplyVirtualObstacle(action, initial_point, frame, &leading_vehicle);

  // Check if ego is following the lead vehicle → use CACC instead of IDM
  bool use_cacc = true;

  const std::vector<pnc::PathPoint>& target_path =
      target_ref_line->reference_line().reference_points();

  State init_state(initial_point.path_point().x(),
                   initial_point.path_point().y(),
                   initial_point.path_point().theta(), initial_point.v());
  Control last_control(
      initial_point.a(),
      initial_point.delta());
  State next_state;
  
  const std::vector<pnc::PathPoint>* path_ptr = nullptr;
  IdmConfigs local_idm_params = idm_params;
  PurePursuitConfigs local_pp_params = pp_params;
  ApplyGapBasedPlanning(gap_front_id, gap_rear_id, gap_lane_id, target_path,
                        init_state, target_ref_line, action, scenario, frame,
                        &path_ptr, &lat_track_offset_,
                        leading_vehicle);

  // // PLATOON_FOLLOWING+CONSERVATIVE at low speed: if leader is lane-changing
  // // or gap front exists, cap the leading vehicle speed at >= 1 m/s and
  // // force IDM desired velocity to 1 m/s to avoid creeping.
  // if (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING &&
  //     action.lon_action() == EudmLonAction::CONSERVATIVE &&
  //     lat_track_offset == 0.0 &&
  //     initial_point.v() < 3.0 &&
  //     (LeadVehicle::Instance()->is_valided() &&
  //     LeadVehicle::Instance()->is_lane_change() || !gap_front_id.empty())) {
  //   local_idm_params.set_desired_velocity(1.0);
  //   // Smaller lookahead for more aggressive steering at low speed.
  //   if (leading_vehicle.second(1) < 1.0) {
  //     leading_vehicle.second(1) = 1.0;
  //   }
  //   if (FLAGS_enable_eudm_debug_print) {
  //     AINFO << "[EUDM/ForwardSim] EgoAgent: clamp desired_velocity=1.0, leading v="
  //           << leading_vehicle.second(1)
  //           << " lookahead_ratio=" << local_pp_params.lookahead_dist_ratio();
  //   }
  // } 

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] EgoAgent: local_idm_params"
    << " v_des=" << local_idm_params.desired_velocity()
    << " thw=" << local_idm_params.desired_time_headway()
    << " a_max=" << local_idm_params.max_acceleration()
    << " b_comf=" << local_idm_params.comfortable_deceleration()
    << " s0=" << local_idm_params.min_safe_distance()
    << " delta=" << local_idm_params.acceleration_exponent();
  }
  // The ego's path is a reference line (target ref line or the gap lane's
  // reference line), whose theta is the tangent of the smoothed reference
  // line, i.e. a trustworthy heading: let the lateral controller use it
  // directly instead of estimating it from the point positions.
  if (!PropagateOneStep(dt, local_idm_params, local_pp_params, wheel_base_,
                        init_state, *path_ptr, leading_vehicle.second,
                        &last_control, &next_state, use_cacc,
                        lat_track_offset_,
                        leading_vehicle.first,
                        /*perception_acc=*/0.0,
                        /*protection_collision=*/false,
                        /*is_rear=*/false,
                        /*is_cacc_forward=*/false,
                        /*use_path_theta=*/true,
                        /*platoon_only=*/platoon_only,
                        /*lc_avoid_target_id=*/lc_avoid_target_id)) {
    if (FLAGS_enable_eudm_debug_print) {
      ADEBUG << "Ego propagate one step failed";
    }
    return false;
  }

  CandidateTrajectoryPoint next_point;
  auto* path_pt = next_point.mutable_path_point();
  path_pt->set_x(next_state(0));
  path_pt->set_y(next_state(1));
  path_pt->set_theta(next_state(2));
  path_pt->set_kappa(std::tan(last_control(1)) /
                     wheel_base_);
  next_point.set_is_lead(false);
  next_point.set_v(next_state(3));
  next_point.set_a(last_control(0));
  next_point.set_delta(last_control(1));
  next_point.set_relative_time(initial_point.relative_time() + dt);
  path_pt->set_s(
      initial_point.path_point().s() +
      std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1)));

  // Update the current (initial) point's acceleration and delta as well
  auto* mutable_last_pt = scenario->mutable_ego_trajectory(
      scenario->ego_trajectory_size() - 1);
  mutable_last_pt->set_a(last_control(0));
  mutable_last_pt->set_delta(last_control(1));
  scenario->add_ego_trajectory()->Swap(&next_point);
  return true;
}

bool ForwardSimulation::OtherAgentsForwardSimOneStep(
    double sim_dt, Frame* const frame, EudmScenario* const scenario,
    const std::string& ego_leading_id,
    const std::string& gap_rear_id) {

  IdmConfigs idm_params = config_.obst_idm_params(); // need to refine
  idm_params.set_desired_velocity(25.0);
  // idm_params.set_desired_time_headway(1.2);
  // idm_params.set_max_acceleration(0.8);
  // idm_params.set_comfortable_deceleration(6.0);
  // idm_params.set_min_safe_distance(6.0);
  idm_params.set_desired_time_headway(1.5);
  idm_params.set_max_acceleration(3.0);
  idm_params.set_comfortable_deceleration(4.0);
  idm_params.set_min_safe_distance(9.0);
  idm_params.set_acceleration_exponent(4.0);
  PurePursuitConfigs pp_params = config_.pp_params();

  // Pre-build obstacle_id → key_obstacles index map to avoid O(N) linear
  // searches in the inner obstacle loop (perception_acc lookup,
  // add_trajectory, etc.).
  std::unordered_map<std::string, int> obstacle_key_index_map;
  {
    const int num_key_obs = scenario->key_obstacles_size();
    obstacle_key_index_map.reserve(num_key_obs);
    for (int ki = 0; ki < num_key_obs; ++ki) {
      obstacle_key_index_map[scenario->key_obstacles(ki).id()] = ki;
    }
  }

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

    // Cache the ego obstacle pointer once per step (no position change
    // during OtherAgentsForwardSimOneStep), avoiding a full-group scan
    // for every obstacle in the ri loop.
    const ObstacleInfo* ego_obst = nullptr;
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.is_ego) {
          ego_obst = &obs;
          break;
        }
      }
      if (ego_obst != nullptr) break;
    }

    // Pre-compute the ego's SL boundary on this lane's reference line once
    // per group (ego_obst->bounding_box doesn't change during this function),
    // avoiding redundant GetSLBoundary calls for every obstacle in the ri loop.
    SLBoundary cached_ego_sl_boundary;
    bool cached_ego_sl_valid = false;
    if (ego_obst != nullptr) {
      cached_ego_sl_valid = target_ref_line->reference_line().GetSLBoundaryFast(
          ego_obst->bounding_box, &cached_ego_sl_boundary);
    }

    // Iterate in reverse (highest s first) so that front vehicles (truck)
    // are simulated before rear vehicles (trailer).  This way the trailer
    // can reference its truck's already-updated state in the same dt step.
    for (size_t ri = 0; ri < obst_vec.size(); ++ri) {
      size_t i = obst_vec.size() - 1 - ri;
      ObstacleInfo& obst_info = obst_vec[i];
      if (obst_info.is_ego) {
        continue;
      }

      // If the obstacle is static, keep it at its initial position without
      // any forward simulation.
      if (obst_info.is_static) {
        obst_info.bounding_box = obst_info.init_box;
        obst_info.sl_boundary = obst_info.init_sl_boundary;

        CandidateTrajectoryPoint static_point = obst_info.pt;
        static_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
        obst_info.pt = static_point;

        auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
        if (map_it != obstacle_key_index_map.end()) {
          scenario->mutable_key_obstacles(map_it->second)
              ->add_trajectory()->Swap(&static_point);
        }
        continue;
      }

      // Pedestrians: advance directly along the prediction trajectory by
      // time interpolation, bypassing the vehicle-model based branches
      // below (a pedestrian's motion is not well represented by IDM/CACC).
      // Beyond the prediction horizon, keep going straight at the last
      // predicted speed.
      if (obst_info.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN &&
          !obst_info.prediction_traj.empty()) {
        const auto& traj = obst_info.prediction_traj;
        const double t_next = obst_info.pt.relative_time() + sim_dt;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: enter pedestrian branch, "
                << "obst_id=" << obst_info.obst_id;
        }
        double x = 0.0, y = 0.0, theta = 0.0, v = 0.0, a = 0.0, kappa = 0.0;
        if (t_next <= traj.front().relative_time()) {
          // Before the prediction starts: interpolate between the current
          // point and the first prediction point.
          const auto& p0 = obst_info.pt;
          const auto& p1 = traj.front();
          const double t0 = p0.relative_time();
          const double t1 = p1.relative_time();
          const double ratio =
              (t1 - t0 > pnc::kMathEpsilon) ? (t_next - t0) / (t1 - t0) : 1.0;
          x = p0.path_point().x() +
              ratio * (p1.path_point().x() - p0.path_point().x());
          y = p0.path_point().y() +
              ratio * (p1.path_point().y() - p0.path_point().y());
          theta = p0.path_point().theta() +
                  ratio * pnc::NormalizeAngle(p1.path_point().theta() -
                                              p0.path_point().theta());
          kappa = p0.path_point().kappa() +
                  ratio * (p1.path_point().kappa() - p0.path_point().kappa());
          v = p0.v() + ratio * (p1.v() - p0.v());
          a = p0.a() + ratio * (p1.a() - p0.a());
        } else if (t_next >= traj.back().relative_time()) {
          const auto& p1 = traj.back();
          const double dt_extra = t_next - p1.relative_time();
          theta = p1.path_point().theta();
          v = p1.v();
          a = p1.a();
          x = p1.path_point().x() + std::cos(theta) * v * dt_extra;
          y = p1.path_point().y() + std::sin(theta) * v * dt_extra;
        } else {
          const auto it = std::lower_bound(
              traj.begin(), traj.end(), t_next,
              [](const CandidateTrajectoryPoint& pt, double t) {
                return pt.relative_time() < t;
              });
          const auto& p1 = *it;
          const auto& p0 = *(it - 1);
          const double t0 = p0.relative_time();
          const double t1 = p1.relative_time();
          const double ratio =
              (t1 - t0 > pnc::kMathEpsilon) ? (t_next - t0) / (t1 - t0) : 0.0;
          x = p0.path_point().x() +
              ratio * (p1.path_point().x() - p0.path_point().x());
          y = p0.path_point().y() +
              ratio * (p1.path_point().y() - p0.path_point().y());
          theta = p0.path_point().theta() +
                  ratio * pnc::NormalizeAngle(p1.path_point().theta() -
                                              p0.path_point().theta());
          kappa = p0.path_point().kappa() +
                  ratio * (p1.path_point().kappa() - p0.path_point().kappa());
          v = p0.v() + ratio * (p1.v() - p0.v());
          a = p0.a() + ratio * (p1.a() - p0.a());
        }

        CandidateTrajectoryPoint next_point;
        auto* path_pt = next_point.mutable_path_point();
        path_pt->set_x(x);
        path_pt->set_y(y);
        path_pt->set_theta(theta);
        path_pt->set_kappa(kappa);
        next_point.set_is_lead(false);
        next_point.set_v(v);
        next_point.set_a(a);
        next_point.set_delta(0.0);
        next_point.set_relative_time(t_next);
        path_pt->set_s(
            obst_info.pt.path_point().s() +
            std::hypot(x - obst_info.pt.path_point().x(),
                       y - obst_info.pt.path_point().y()));
        obst_info.pt = next_point;

        {
          auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
          if (map_it != obstacle_key_index_map.end()) {
            scenario->mutable_key_obstacles(map_it->second)
                ->add_trajectory()
                ->Swap(&next_point);
          }
        }

        pnc::Box2d bounding_box(x, y, theta, obst_info.length,
                                obst_info.width);
        SLBoundary sl_boundary;
        if (!target_ref_line->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
                (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0)) {
          if (FLAGS_enable_eudm_debug_print) {
            ADEBUG << "get obst[" << obst_info.obst_id
                   << "]'s sl boundary failed";
          }
          return false;
        }
        obst_info.sl_boundary = sl_boundary;
        obst_info.bounding_box = bounding_box;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id="
                << obst_info.obst_id
                << " pedestrian follows prediction trajectory by time"
                << " interpolation x=" << x << " y=" << y
                << " theta=" << theta << " v=" << v << " a=" << a
                << " t=" << t_next;
        }
        continue;
      }

      double obst_s = (obst_info.sl_boundary.start_s() +
                       obst_info.sl_boundary.end_s()) / 2.0;

      // The lead vehicle (or the ego's leading vehicle) follows its predicted
      // path, while its speed is propagated with a uniform acceleration
      // (uniformly accelerated motion along the predicted trajectory).
      const bool is_ego_leading = (obst_info.obst_id == ego_leading_id);
      if ((obst_info.is_lead_vehicle &&
           LeadVehicle::Instance()->is_valided()) ||
          (is_ego_leading && !obst_info.is_truck_trailer_pair)) {
        if (obst_info.is_lead_vehicle && lead_precomputed_ &&
            lead_precomputed_step_index_ <
                static_cast<int>(lead_precomputed_steps_.size())) {
          const auto& pre =
              lead_precomputed_steps_[lead_precomputed_step_index_++];
          // Apply precomputed data directly to obst_info and scenario,
          // skipping the expensive PurePursuit + VehicleModel simulation.
          CandidateTrajectoryPoint pre_pt = pre.pt;
          if (is_ego_leading) {
            pre_pt.set_is_lead(true);
          }
          obst_info.pt = pre_pt;
          {
            auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
            if (map_it != obstacle_key_index_map.end()) {
              scenario->mutable_key_obstacles(map_it->second)
                  ->add_trajectory()->Swap(&pre_pt);
            }
          }
          obst_info.sl_boundary = pre.sl_boundary;
          obst_info.bounding_box = pre.bounding_box;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] OtherAgents: precomputed lead vehicle="
                  << obst_info.obst_id
                  << " x=" << pre.pt.path_point().x()
                  << " y=" << pre.pt.path_point().y()
                  << " theta=" << pre.pt.path_point().theta()
                  << " v=" << pre.pt.v()
                  << " a=" << pre.pt.a()
                  << " delta=" << pre.pt.delta()
                  << " t=" << pre.pt.relative_time()
                  << " s=" << pre.pt.path_point().s()
                  << " sl_s=" << pre.sl_boundary.start_s()
                  << "," << pre.sl_boundary.end_s()
                  << " sl_l=" << pre.sl_boundary.start_l()
                  << "," << pre.sl_boundary.end_l()
                  << " box_cx=" << pre.bounding_box.center().x()
                  << " box_cy=" << pre.bounding_box.center().y()
                  << " box_h=" << pre.bounding_box.heading()
                  << " box_l=" << pre.bounding_box.length()
                  << " box_w=" << pre.bounding_box.width();
          }
          continue;
        }
        // Pick the predicted trajectory and uniform acceleration source:
        //   - real lead vehicle: use the LeadVehicle prediction + platoon
        //     acceleration (bounded by the platoon target speed);
        //   - ego's leading vehicle (social): use its own saved prediction
        //     trajectory + its current acceleration.
        std::vector<pnc::PathPoint> follow_path;
        double follow_acc = 0.0;
        if (obst_info.is_lead_vehicle) {
          const auto& lead_prediction =
              LeadVehicle::Instance()->prediction_trajectroy();
          if (!lead_prediction.empty()) {
            const double lead_acceleration =
                LeadVehicle::Instance()->acceleration();
            const double target_speed =
                PlatoonInstruction::Instance()->command().target_speed();
            follow_acc = std::min(
                lead_acceleration,
                std::max(0.0, (target_speed - obst_info.pt.v()) / sim_dt));
            follow_path.reserve(lead_prediction.size());
            for (const auto& prediction_point : lead_prediction) {
              follow_path.push_back(prediction_point.path_point());
            }
          }
        } else {
          if (!obst_info.cached_path.empty()) {
            follow_acc = obst_info.pt.a();
            follow_path = obst_info.cached_path;
            // If the obstacle was (nearly) stationary at the start of the
            // simulation, it must not be accelerated in the forward
            // simulation: clamp the acceleration at 0 while still allowing
            // deceleration.
            if (obst_info.init_v < 0.1) {
              follow_acc = std::min(follow_acc, 0.0);
            }
          }
        }
        if (!follow_path.empty()) {
          State init_state(obst_info.pt.path_point().x(),
                   obst_info.pt.path_point().y(),
                   obst_info.pt.path_point().theta(), obst_info.pt.v());
          PurePursuitController pure_pursuit;
          pure_pursuit.Init(obst_info.wheel_base,
                  pp_params.lookahead_dist_ratio(),
                  pp_params.min_lookahead_dist());
          double steer_angle = obst_info.pt.delta();
          pure_pursuit.ComputeControlCommandWithShift(
            follow_path, init_state, 0.0, &steer_angle);

          Control control(follow_acc, steer_angle);
          VehicleModel vehicle_model;
          vehicle_model.Init(obst_info.wheel_base);
          State next_state =
            vehicle_model.UpdateState(init_state, control, sim_dt);

          CandidateTrajectoryPoint next_point;
          auto* path_pt = next_point.mutable_path_point();
          path_pt->set_x(next_state(0));
          path_pt->set_y(next_state(1));
          path_pt->set_theta(next_state(2));
          path_pt->set_kappa(
            std::tan(steer_angle) / obst_info.wheel_base);
          next_point.set_v(next_state(3));
          if (is_ego_leading) {
            next_point.set_is_lead(true);            
          } else {
            next_point.set_is_lead(false);
          }
          next_point.set_a(follow_acc);
          next_point.set_delta(steer_angle);
          next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
          path_pt->set_s(
            obst_info.pt.path_point().s() +
            std::hypot(next_state(0) - init_state(0),
                 next_state(1) - init_state(1)));
          obst_info.pt = next_point;
          pnc::Box2d bounding_box(
              next_point.path_point().x(), next_point.path_point().y(),
              next_point.path_point().theta(), obst_info.length,
              obst_info.width);

          {
            auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
            if (map_it != obstacle_key_index_map.end()) {
              scenario->mutable_key_obstacles(map_it->second)
                  ->add_trajectory()->Swap(&next_point);
            }
          }

          SLBoundary sl_boundary;
          if (!target_ref_line->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
                  (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0)) {
            if (FLAGS_enable_eudm_debug_print) {
              ADEBUG << "get lead vehicle[" << obst_info.obst_id
              << "]'s sl boundary failed";
            }
            return false;
          }
          obst_info.sl_boundary = sl_boundary;
          obst_info.bounding_box = bounding_box;
          if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: "
            << (obst_info.is_lead_vehicle ? "lead vehicle"
            : "ego leading vehicle")
            << "=" << obst_info.obst_id
            << (is_ego_leading ? " (ego_leading_id)" : "")
            << " follows prediction trajectory"
            << " x=" << obst_info.pt.path_point().x()
            << " y=" << obst_info.pt.path_point().y()
            << " theta=" << obst_info.pt.path_point().theta()
            << " v=" << obst_info.pt.v()
            << " a=" << follow_acc
            << " steer=" << steer_angle
            << " t=" << obst_info.pt.relative_time()
            << " s=" << obst_info.pt.path_point().s()
            << " sl_s=" << obst_info.sl_boundary.start_s()
            << "," << obst_info.sl_boundary.end_s()
            << " sl_l=" << obst_info.sl_boundary.start_l()
            << "," << obst_info.sl_boundary.end_l()
            << " box_cx=" << obst_info.bounding_box.center().x()
            << " box_cy=" << obst_info.bounding_box.center().y()
            << " box_h=" << obst_info.bounding_box.heading()
            << " box_l=" << obst_info.bounding_box.length()
            << " box_w=" << obst_info.bounding_box.width();
          }
          continue;
        }
      }

      // Find leading vehicle first, then decide: prediction trajectory or IDM+PP
      LonState leading_lon_state;
      std::string leading_id;
      FindObstsLeadingVehicle(i, obst_vec, target_ref_line,
                                     &leading_lon_state, &leading_id);
      // Check if this obstacle (trailer) and its leading vehicle (truck) are
      // a coupled truck-trailer pair (gap < 0.7m, speed diff < 0.5 m/s).
      // Once detected (obst_info.is_truck_trailer_pair set to true), the flag
      // persists across all subsequent simulation steps within this scenario.
      double truck_trailer_acc = 0.0;
      std::vector<pnc::PathPoint> truck_trailer_path;
      if (!obst_info.is_truck_trailer_pair && !leading_id.empty()) {
        // Search obstacle_groups_ for the leading vehicle's bounding box
        // to compute pair_gap via FrontDistanceAlongHeading.
        const ObstacleInfo* leading_obst = nullptr;
        for (const auto& group_kv : obstacle_groups_) {
          for (const auto& obs : group_kv.second) {
            if (!obs.is_ego && obs.obst_id == leading_id) {
              leading_obst = &obs;
              break;
            }
          }
          if (leading_obst != nullptr) break;
        }
        if (leading_obst != nullptr) {
          double pair_gap = FrontDistanceAlongHeading(
              obst_info.init_box, leading_obst->init_box);
          double pair_speed_diff =
              std::abs(obst_info.pt.v() - leading_obst->pt.v());
          bool is_truck_type =
              obst_info.sub_type == pnc::PerceptionObstacle::ST_FREIGHT_HAULER;
          // 配对间隙阈值：前车是挂车（ST_TRAILER=4）时放宽到 3.0，
          // 否则用 1.5。
          const double pair_gap_threshold =
              leading_obst->sub_type == pnc::PerceptionObstacle::ST_TRAILER
                  ? 3.0
                  : 1.5;
          // 配对速度差阈值：前车是挂车（ST_TRAILER=4）时放宽到 2.2，
          // 否则用 0.8。
          const double pair_speed_diff_threshold =
              leading_obst->sub_type == pnc::PerceptionObstacle::ST_TRAILER
                  ? 2.2
                  : 0.8;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id="
                      << obst_info.obst_id << " is_truck_type=" << is_truck_type << 
                        " pair_speed_diff = " << pair_speed_diff << " leading_id = " << leading_id << " pair_gap = " << pair_gap
                        << " pair_gap_threshold = " << pair_gap_threshold
                        << " pair_speed_diff_threshold = " << pair_speed_diff_threshold
                        << " leading_sub_type = " << leading_obst->sub_type;
          }
          if (pair_gap < pair_gap_threshold && pair_speed_diff < pair_speed_diff_threshold && is_truck_type) {
              obst_info.is_truck_trailer_pair = true;
              obst_info.truck_trailer_leading_id = leading_id;
              // 按 planning 帧去重计数（间隔 >=0.04s 才算新帧），满 4 次永久绑定。
              auto& binding = g_truck_trailer_pair_bindings[obst_info.obst_id];
              if (binding.leading_id != leading_id) {
                binding = {leading_id, 0, -1.0};  // leading 变化，重新计数
              }
              const double frame_time = frame->planning_start_time();
              if (binding.success_count < 4 &&
                  frame_time >= binding.last_count_time + 0.04) {
                binding.last_count_time = frame_time;                
              }
              if (FLAGS_enable_eudm_debug_print) {
                AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id="
                      << obst_info.obst_id
                      << " truck-trailer pair with leading_id=" << leading_id
                      << " gap=" << pair_gap
                      << " speed_diff=" << pair_speed_diff;
              }
          }
        }
      }
      // When the persistent flag is set, fetch the current acc and path from
      // the leading vehicle on every step (the flag remains true once set).
      if (obst_info.is_truck_trailer_pair) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] obs_info: obst_id=" << obst_info.obst_id
                << " s=" << (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0
                << " l=" << (obst_info.sl_boundary.start_l() + obst_info.sl_boundary.end_l()) / 2.0
                << " v=" << obst_info.pt.v()
                << " a=" << obst_info.pt.a()
                << " length=" << obst_info.length
                << " width=" << obst_info.width
                << " is_lead=" << obst_info.is_lead_vehicle
                << " is_truck_trailer=" << obst_info.is_truck_trailer_pair;
        }
        // Search obstacle_groups_ for the leading vehicle by the preserved
        // truck_trailer_leading_id (saved when the pair was first detected).
        const ObstacleInfo* leading_obst = nullptr;
        for (const auto& group_kv : obstacle_groups_) {
          for (const auto& obs : group_kv.second) {
            if (!obs.is_ego &&
                obs.obst_id == obst_info.truck_trailer_leading_id) {
              leading_obst = &obs;
              break;
            }
          }
          if (leading_obst != nullptr) break;
        }
        if (leading_obst != nullptr) {
          truck_trailer_acc = leading_obst->pt.a();
          truck_trailer_path = leading_obst->cached_path;
        }
      }
      // If FindObstsLeadingVehicle found the ego as this obstacle's leading
      // vehicle (leading_id == "ego"), skip protection.
      bool leading_is_ego = (leading_id == "ego");
      bool protection_collision = false;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindObstsLeadingVehicle: obst_id=" << obst_info.obst_id
        << "leading_id" << leading_id
        << " leading_lon_state s=" << leading_lon_state(0)
        << " v=" << leading_lon_state(1)
        << " a=" << leading_lon_state(2)
        << " protection_collision=" << protection_collision;
      }
      
      // Convert leading_lon_state(0) from absolute start_s to relative gap
      // (front bumper of obstacle to rear bumper of leading vehicle).
      if (leading_lon_state(0) < 1e5) {
        leading_lon_state(0) -= obst_info.sl_boundary.end_s();
      }

      
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] OtherAgents: leading_id=" << leading_id
              << " obst_id=" << obst_info.obst_id;
      }

      
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
        << " leading_id=" << leading_id
        << " leading_lon_state s=" << leading_lon_state(0)
        << " v=" << leading_lon_state(1)
        << " a=" << leading_lon_state(2);
      }

      // If no leading vehicle ahead, prediction trajectory is available, and
      // no protection collision detected, track the predicted trajectory with
      // the PurePursuit lateral controller at a constant speed (uniform motion).
      // When protection_collision is true, the obstacle should follow the lane
      // reference line instead, so skip this branch and fall through to IDM+PP.
      if (leading_lon_state(0) >= 1e3 && !obst_info.prediction_traj.empty() &&
          !obst_info.is_truck_trailer_pair) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
          << " using PP tracking prediction trajectory, traj_size="
          << obst_info.prediction_traj.size();
        }
        const std::vector<pnc::PathPoint>& follow_path = obst_info.cached_path;
        State init_state(obst_info.pt.path_point().x(),
                         obst_info.pt.path_point().y(),
                         obst_info.pt.path_point().theta(), obst_info.pt.v());
        PurePursuitController pure_pursuit;
        pure_pursuit.Init(obst_info.wheel_base,
                          pp_params.lookahead_dist_ratio(),
                          pp_params.min_lookahead_dist());
        double steer_angle = obst_info.pt.delta();
        pure_pursuit.ComputeControlCommandWithShift(
            follow_path, init_state, 0.0, &steer_angle);
        // Uniform motion: keep the predicted speed constant (a = 0).
        const double follow_acc = 0.0;
        Control control(follow_acc, steer_angle);
        VehicleModel vehicle_model;
        vehicle_model.Init(obst_info.wheel_base);
        State next_state =
            vehicle_model.UpdateState(init_state, control, sim_dt);

        CandidateTrajectoryPoint next_point;
        auto* path_pt = next_point.mutable_path_point();
        path_pt->set_x(next_state(0));
        path_pt->set_y(next_state(1));
        path_pt->set_theta(next_state(2));
        path_pt->set_kappa(
            std::tan(steer_angle) / obst_info.wheel_base);
        next_point.set_is_lead(false);
        next_point.set_v(next_state(3));
        next_point.set_a(follow_acc);
        next_point.set_delta(steer_angle);
        next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
        path_pt->set_s(
            obst_info.pt.path_point().s() +
            std::hypot(next_state(0) - init_state(0),
                       next_state(1) - init_state(1)));
        obst_info.pt = next_point;

        {
          auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
          if (map_it != obstacle_key_index_map.end()) {
            scenario->mutable_key_obstacles(map_it->second)
                ->add_trajectory()->Swap(&next_point);
          }
        }

        pnc::Box2d bounding_box(obst_info.pt.path_point().x(),
                                obst_info.pt.path_point().y(),
                                obst_info.pt.path_point().theta(),
                                obst_info.length, obst_info.width);
        SLBoundary sl_boundary;
        if (!target_ref_line->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
                (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0)) {
          if (FLAGS_enable_eudm_debug_print) {
            ADEBUG << "get obst[" << obst_info.obst_id
            << "]'s sl boundary failed";
          }
          return false;
        }
        obst_info.sl_boundary = sl_boundary;
        obst_info.bounding_box = bounding_box;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
          << " PP tracking prediction trajectory (uniform motion)"
          << " v=" << obst_info.pt.v()
          << " a=" << follow_acc
          << " steer=" << steer_angle
          << " t=" << obst_info.pt.relative_time();
        }
        continue;
      }

      // If this obstacle and its leading vehicle form a truck-trailer pair,
      // propagate with the truck's acceleration directly (no IDM deceleration
      // relative to its own tractor).
      if (obst_info.is_truck_trailer_pair) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
          << " truck-trailer pair, propagating with truck acceleration="
          << truck_trailer_acc;
        }
        State init_state(obst_info.pt.path_point().x(),
                         obst_info.pt.path_point().y(),
                         obst_info.pt.path_point().theta(), obst_info.pt.v());
        PurePursuitController pure_pursuit;
        pure_pursuit.Init(obst_info.wheel_base,
                          pp_params.lookahead_dist_ratio(),
                          pp_params.min_lookahead_dist());
        double steer_angle = obst_info.pt.delta();
        pure_pursuit.ComputeControlCommandWithShift(
            truck_trailer_path, init_state, 0.0, &steer_angle);
        Control control(truck_trailer_acc, steer_angle);
        VehicleModel vehicle_model;
        vehicle_model.Init(obst_info.wheel_base);
        State next_state =
            vehicle_model.UpdateState(init_state, control, sim_dt);

        CandidateTrajectoryPoint next_point;
        auto* path_pt = next_point.mutable_path_point();
        path_pt->set_x(next_state(0));
        path_pt->set_y(next_state(1));
        path_pt->set_theta(next_state(2));
        path_pt->set_kappa(
            std::tan(steer_angle) / obst_info.wheel_base);
        next_point.set_is_lead(false);
        next_point.set_v(next_state(3));
        next_point.set_a(truck_trailer_acc);
        next_point.set_delta(steer_angle);
        next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
        path_pt->set_s(
            obst_info.pt.path_point().s() +
            std::hypot(next_state(0) - init_state(0),
                       next_state(1) - init_state(1)));
        obst_info.pt = next_point;

        {
          auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
          if (map_it != obstacle_key_index_map.end()) {
            scenario->mutable_key_obstacles(map_it->second)
                ->add_trajectory()->Swap(&next_point);
          }
        }

        pnc::Box2d bounding_box(obst_info.pt.path_point().x(),
                                obst_info.pt.path_point().y(),
                                obst_info.pt.path_point().theta(),
                                obst_info.length, obst_info.width);
        SLBoundary sl_boundary;
        if (!target_ref_line->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
                (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0)) {
          if (FLAGS_enable_eudm_debug_print) {
            ADEBUG << "get obst[" << obst_info.obst_id
            << "]'s sl boundary failed";
          }
          return false;
        }
        obst_info.sl_boundary = sl_boundary;
        obst_info.bounding_box = bounding_box;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
          << " truck-trailer pair propagation"
          << " v=" << obst_info.pt.v()
          << " a=" << truck_trailer_acc
          << " steer=" << steer_angle
          << " t=" << obst_info.pt.relative_time();
        }
        continue;
      }

      // Normal IDM+PP simulation for obstacles behind ego
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
        << " using IDM+PP (not prediction trajectory)";
      }

      {
        std::string obst_ids;
        for (size_t k = 0; k < obst_vec.size(); ++k) {
          if (!obst_ids.empty()) obst_ids += ", ";
          obst_ids += obst_vec[k].obst_id;
        }
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: obst_vec ids=[" << obst_ids << "]";
        }
      }

      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] OtherAgents: idm_params"
        << " v_des=" << idm_params.desired_velocity()
        << " thw=" << idm_params.desired_time_headway()
        << " a_max=" << idm_params.max_acceleration()
        << " b_comf=" << idm_params.comfortable_deceleration()
        << " s0=" << idm_params.min_safe_distance()
        << " delta=" << idm_params.acceleration_exponent();
      }
      State init_state(obst_info.pt.path_point().x(),
                       obst_info.pt.path_point().y(),
                       obst_info.pt.path_point().theta(), obst_info.pt.v());
      Control last_control(
          obst_info.pt.a(),
          std::atan(obst_info.pt.path_point().kappa() * obst_info.wheel_base));
      // Signed longitudinal acceleration along the obstacle heading. It caps
      // social vehicle acceleration in PropagateOneStep: a decelerating vehicle
      // must not speed up. The old magnitude let such vehicles accelerate.
      double perception_acc = obst_info.pt.a();
      {
        auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
        if (map_it != obstacle_key_index_map.end()) {
          const auto& key_obs = scenario->key_obstacles(map_it->second);
          const auto& pov = key_obs.obstacle();
          perception_acc = pov.acceleration().x() * std::cos(pov.heading()) +
                           pov.acceleration().y() * std::sin(pov.heading());
        }
      }
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
        << " perception_acc=" << perception_acc;
      }
      // Lateral PurePursuit path: if the obstacle has a prediction trajectory
      // and no protection collision, use the predicted trajectory laterally.
      // Otherwise (protection collision or no prediction), fall back to the
      // lane reference line so that the obstacle follows the lane center.
      const std::vector<pnc::PathPoint>* obst_target_path = &target_path;
      if (!obst_info.cached_path.empty()) {
        obst_target_path = &obst_info.cached_path;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
          << " lateral follows prediction trajectory, pts="
          << obst_info.cached_path.size();
        }
      }
      // 前车不是自车时，采用CACC模型（与gap后车相同的纵向控制逻辑）。
      
      const bool is_cacc_forward = leading_id != "ego";
      State next_state;
      if (!PropagateOneStep(sim_dt, idm_params, pp_params, obst_info.wheel_base,
                            init_state, *obst_target_path, leading_lon_state,
                            &last_control, &next_state,
                            /*use_cacc=*/false,
                            /*lat_track_offset=*/0.0,
                            leading_id,
                            perception_acc,
                            protection_collision,
                            obst_info.obst_id == gap_rear_id,
                            is_cacc_forward,
                            /*use_path_theta=*/false,
                            /*platoon_only=*/false,
                            /*lc_avoid_target_id=*/"")) {
        if (FLAGS_enable_eudm_debug_print) {
          ADEBUG << "obst[" << obst_info.obst_id << "] propagate one step failed";
        }
        return false;
      }

      CandidateTrajectoryPoint next_point;
      auto* path_pt = next_point.mutable_path_point();
      path_pt->set_x(next_state(0));
      path_pt->set_y(next_state(1));
      path_pt->set_theta(next_state(2));
      path_pt->set_kappa(std::tan(last_control(1)) /
                         obst_info.wheel_base);
      next_point.set_is_lead(false);
      next_point.set_v(next_state(3));
      next_point.set_a(last_control(0));
      next_point.set_delta(last_control(1));
      next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
      path_pt->set_s(
          obst_info.pt.path_point().s() +
          std::hypot(next_state(0) - init_state(0),
                     next_state(1) - init_state(1)));
      obst_info.pt = next_point;

      {
        auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
        if (map_it != obstacle_key_index_map.end()) {
          scenario->mutable_key_obstacles(map_it->second)
              ->add_trajectory()->Swap(&next_point);
        }
      }

      pnc::Box2d bounding_box(
          obst_info.pt.path_point().x(), obst_info.pt.path_point().y(),
          obst_info.pt.path_point().theta(), obst_info.length, obst_info.width);
      SLBoundary sl_boundary;
      if (!target_ref_line->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
                  (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0)) {
        if (FLAGS_enable_eudm_debug_print) {
          ADEBUG << "get obst[" << obst_info.obst_id << "]'s sl boundary failed";
        }
        return false;
      }
      obst_info.sl_boundary = sl_boundary;
      obst_info.bounding_box = bounding_box;
    }
  }
  return true;
}

bool ForwardSimulation::PropagateOneStep(
    double sim_dt, IdmConfigs& idm_params,
    const PurePursuitConfigs& pp_params, double wheel_base,
    const State& init_state, const std::vector<pnc::PathPoint>& target_path,
    const LonState& leading_state, Control* const last_control,
    State* const next_state, bool use_cacc,
    double lat_track_offset, const std::string& leading_id,
    double perception_acc, bool protection_collision, bool is_rear,
    bool is_cacc_forward, bool use_path_theta,
    bool platoon_only,
    const std::string& lc_avoid_target_id) {

  double desired_acc = 0.0;
  // Cache ego speed to avoid repeated Eigen element access.
  const double v = init_state(3);
  // Cut-in detection and parameter adaptation.  Only the ego (use_cacc) feeds
  // the shared cross-frame cut-in state; obstacles pass an empty id so their
  // simulations do not pollute the ego's cut-in tracking.
  double min_jerk = 0.0, min_acc = 0.0, thw_factor = 1.0, safe_dist_factor = 1.0;
  ApplyCutInAdaptation(sim_dt, leading_state, init_state, &thw_factor,
                       &safe_dist_factor, &min_jerk, &min_acc,
                       use_cacc ? leading_id : std::string(""));
  
  auto compute_idm_acc = [&](const LonState& ls) {
    IntelligentDriverModel idm;
    IDMParameters idm_params_struct{
        idm_params.desired_velocity(),  idm_params.desired_time_headway(),
        idm_params.max_acceleration(),  idm_params.comfortable_deceleration(),
        idm_params.min_safe_distance(), idm_params.acceleration_exponent()};
    idm.Init(idm_params_struct);
    double ff_acc = ls(2) < 0.0 ? ls(2) : 0.0;
    double acc = idm.ComputeAcceleration(init_state(3), ls(1), ls(0), ff_acc);

    return acc;
  };

  if (use_cacc) {
    CACCController cacc;
    CACCParameters cacc_params;
    cacc_params.desired_velocity = std::min(idm_params.desired_velocity(), leading_state(1));
    cacc_params.desired_time_gap = 1.0;
    cacc_params.min_safe_distance = idm_params.min_safe_distance();
    // 虚拟前车时增强参数响应
    if (leading_id.rfind("vobs_", 0) == 0) {
      if (v > leading_state(1)) {
        cacc_params.kV += 0.1;  // 自车比前车快时增强速度差增益
      }
      double vobs_safe_dist = PlatoonInstruction::Instance()->command().min_safe_following_distance() * safe_dist_factor;
      double vobs_thw = cacc_params.desired_time_gap * thw_factor;
      double vobs_s_desired = vobs_safe_dist + std::fmax(0.0, v * vobs_thw);
      if (leading_state(0) < vobs_s_desired) {
        cacc_params.kP += 0.1;  // 自车小于安全距离时增强位置增益
      }
    }
    cacc.Init(cacc_params);
    double thw = 0;
    double safe_distance = 0;
    if (!leading_id.empty() && leading_id != LeadVehicle::Instance()->obstacle_ptr()->id()) {
      thw = cacc_params.desired_time_gap * thw_factor;
    } else {
      thw = PlatoonInstruction::Instance()->command().time_headway() * thw_factor;     
    }
    safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance() * safe_dist_factor;
    double s_desired = safe_distance + std::fmax(0.0, v * thw);
    // 前方有行人时额外增加 1.5m 期望跟车距离，保证安全余量
    if (pedestrian_ahead_) {
      s_desired += 1.5;
      // 若实际跟车间距小于期望间距，强化 CACC 位置误差增益，使跟车响应更积极
      if (leading_state(0) < s_desired) {
        cacc_params.kP = 0.25;
      }
    }
    desired_acc = cacc.ComputeAcceleration(
        v, leading_state(1), 0.0,
        leading_state(0), s_desired, leading_state(2), cacc_params.desired_velocity);
    // Anti-second-start
    if (leading_state(1) < 0.1 && leading_state(2) < 0.0001 &&
        leading_state(0) <= safe_distance) {
      desired_acc = std::min(desired_acc, 0.0);
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] CACC: leading vehicle almost stopped and "
        << "gap <= safe_distance, cap desired_acc at 0, desired_acc="
        << desired_acc;
      }
    }
    //Optimize follow-to-stop braking comfort
    if (v < 1 && leading_state(1) <= 0.01 && leading_state(2) <= 0.001 &&
        desired_acc < 0.0 && !pedestrian_ahead_)
    {
      if (leading_state(0) > 4.0 || braking_comfort_) {
        braking_comfort_ = true;
        if (- v * v * 0.5 > desired_acc) {
          desired_acc = std::min((desired_acc - v * v * 0.5) * 0.5 , - v * v * 0.5);
        }
        desired_acc = std::min(desired_acc, -0.15);
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "follow-to-stop braking comfort=" << desired_acc << " " << - v * v * 0.5;
        }
      } 
      if (v <= 0.0) {
        braking_comfort_ = false;
      }
    } else {
      braking_comfort_ = false;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] CACC: thw=" << thw
      << " safe_distance=" << safe_distance
      << " init_state=(" << init_state(0) << "," << init_state(1) << "," << init_state(2) << "," << v << ")"
      << " leading_s=" << leading_state(0)
      << " leading_v=" << leading_state(1)
      << " leading_a=" << leading_state(2)
      << " desired_vel=" << cacc_params.desired_velocity
      << " desired_acc=" << desired_acc;
    }
    // 若 pedestrian_ahead_ 置位（该 future 前方有行人），禁止加速
    if (pedestrian_ahead_ && desired_acc > 0.0) {
      desired_acc = 0.0;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] PropagateOneStep: pedestrian_ahead_, cap desired_acc to 0";
      }
    }
  } else if (is_rear) {
    CACCController cacc;
    CACCParameters cacc_params;
    cacc_params.desired_velocity = leading_state(1);
    cacc.Init(cacc_params);
    double s_desired;
    if (leading_id != "ego" && v > leading_state(1)) {
      // obs 前车不是自车且 obs 比前车快，期望距离 = 当前距离
      s_desired = leading_state(0);
    } else if (leading_id == "ego") {
      // 否则期望距离 = 当前距离 + v * 0.5
      s_desired = leading_state(0) + v * 0.5;
    } else {
      s_desired = leading_state(0);
    }
    desired_acc = cacc.ComputeAcceleration(
        v, leading_state(1), 0.0,
        leading_state(0), s_desired, leading_state(2),
        cacc_params.desired_velocity);
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] RearCACC: leading_id=" << leading_id
            << " gap=" << leading_state(0)
            << " lead_v=" << leading_state(1)
            << " obs_v=" << v
            << " s_desired=" << s_desired
            << " desired_acc=" << desired_acc;
    }
    // CaccForward 用于社会车辆：若 CACC 计算出的期望加速度 > 0，
    // 则根据 obs 自身感知加速度限制，避免不合理加速。
    if (desired_acc > 0.0) {
      if (perception_acc < 0.0) {
        desired_acc = 0.0;
      } else {
        desired_acc = std::min(desired_acc, perception_acc);
      }
    }
  } else if (is_cacc_forward) {
    CACCController cacc;
    CACCParameters cacc_params;
    cacc_params.desired_velocity = leading_state(1);
    cacc.Init(cacc_params);
    double s_desired;
    s_desired = leading_state(0);
    desired_acc = cacc.ComputeAcceleration(
        v, leading_state(1), 0.0,
        leading_state(0), s_desired, leading_state(2),
        cacc_params.desired_velocity);
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] CaccForward: leading_id=" << leading_id
            << " gap=" << leading_state(0)
            << " lead_v=" << leading_state(1)
            << " obs_v=" << v
            << " s_desired=" << s_desired
            << " desired_acc=" << desired_acc;
    }
    // CaccForward 用于社会车辆：若 CACC 计算出的期望加速度 > 0，
    // 则根据 obs 自身感知加速度限制，避免不合理加速。
    if (desired_acc > 0.0) {
      if (perception_acc < 0.0) {
        desired_acc = 0.0;
      } else {
        desired_acc = std::min(desired_acc, perception_acc);
      }
    }
    } else {
    desired_acc = compute_idm_acc(leading_state);
   
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] IDM: "
      << " leading_s=" << leading_state(0)
      << " leading_v=" << leading_state(1)
      << " leading_a=" << leading_state(2)
      << " desired_acc=" << desired_acc
      << " perception_acc=" << perception_acc
      << "min_safe_distance=" << idm_params.min_safe_distance()
      << " leading_id=" << leading_id;
    }
  }

  // TODO: if an obstacle is initially static, set desired_acc is zero

  PurePursuitController pure_pursuit;
  pure_pursuit.Init(wheel_base, pp_params.lookahead_dist_ratio(),
                    pp_params.min_lookahead_dist(), use_path_theta);
  double steer_angle = 0.0;
  pure_pursuit.ComputeControlCommandWithShift(target_path, init_state, lat_track_offset, &steer_angle);
  // Lane-change obstacle avoidance: override the steer angle with a more
  // conservative value when a social vehicle is dangerously close on the
  // lane-change side.
  // Lane-change obstacle avoidance: only when the DCP tree has at most 2
  // action sequences and the current lateral action is PLATOON_FOLLOWING.
  // Uses the flag set in EgoAgentForwardSimOneStep.
  if (platoon_only) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/LCSteer] platoon_only active, calling ComputeLcObstacleAvoidanceSteerAndAcc";
    }
    steer_angle = ComputeLcObstacleAvoidanceSteerAndAcc(
        init_state, steer_angle, wheel_base, pp_params, &desired_acc,
        lc_avoid_target_id);
  }
  if (use_cacc) {
    LimitLateralControl(sim_dt, v, (*last_control)(1), &steer_angle);
  } else {
    LimitLateralControlNoRate(sim_dt, v, (*last_control)(1),
                              &steer_angle);
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateOneStep: limited_steer_angle=" << steer_angle;
  }
  if (!protection_collision) {
    if (is_rear && leading_id == "ego") {
      LimitLongitudinalControl(sim_dt, v, steer_angle, wheel_base,
                           (*last_control)(0), &desired_acc,
                           min_jerk*0.8, min_acc*0.8);
    } else {
      LimitLongitudinalControl(sim_dt, v, steer_angle, wheel_base,
                           (*last_control)(0), &desired_acc,
                           min_jerk, min_acc);
    }
  } else {
      LimitLongitudinalControl(sim_dt, v, steer_angle, wheel_base,
                           (*last_control)(0), &desired_acc,
                           min_jerk * 1.25, min_acc * 1.25);    
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateOneStep: final desired_acc=" << desired_acc;
  }

  Control control_vector(desired_acc, steer_angle);
  VehicleModel vehicle_model;
  vehicle_model.Init(wheel_base);
  *next_state = vehicle_model.UpdateState(init_state, control_vector, sim_dt);

  *last_control= control_vector;
  return true;
}

const ForwardSimulation::ObstacleInfo*
ForwardSimulation::FindNearestLcSideObstacle(
    const pnc::Box2d& ego_box, double side_sign,
    double* best_dist) const {
  const double ego_heading = ego_box.heading();
  const double cos_h = std::cos(ego_heading);
  const double sin_h = std::sin(ego_heading);
  const pnc::Vec2d ego_center = ego_box.center();
  const double ego_half_width = ego_box.width() * 0.5;
  const double ego_half_length = ego_box.length() * 0.5;
  const double ego_v = plannig_start_point_.v();

  const ObstacleInfo* target_obs = nullptr;
  *best_dist = std::numeric_limits<double>::max();
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.is_ego || obs.is_lead_vehicle) continue;
      // Skip pedestrians, traffic cones, other cones, and static obstacles.
      if (obs.is_static ||
          obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN ||
          obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
          obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
        continue;
      }
      // Skip obstacles with heading differing from ego by more than 45°
      // (crossing traffic, stationary objects facing sideways, etc.).
      {
        const double obs_heading = obs.pt.path_point().theta();
        const double heading_diff =
            std::fabs(pnc::NormalizeAngle(obs_heading - ego_heading));
        if (heading_diff > M_PI_4) {
          continue;
        }
      }
      const pnc::Vec2d rel(obs.init_box.center().x() - ego_center.x(),
                           obs.init_box.center().y() - ego_center.y());
      const double lat = -rel.x() * sin_h + rel.y() * cos_h;
      // Only vehicles on the lane-change side and outside the ego body.
      if (lat * side_sign <= 0.0) continue;
      if (std::fabs(lat) <= ego_half_width) continue;
      // Longitudinal overlap check: the social vehicle's longitudinal
      // projection must overlap with or be within a dynamic range of the
      // ego's longitudinal extent.  The front range is fixed at 1m; the
      // rear range follows the same form as s_safe_init in
      // ApplyGapBasedPlanning (s_min + headway * v + Tr_safe * speed_error),
      // so a social vehicle approaching from behind is still considered as a
      // side obstacle from that safe distance behind the ego.  The range
      // grows with the social vehicle's own speed and the closing speed.
      {
        constexpr double kFrontRange = 1.0;  // m
        // Same form as in ApplyGapBasedPlanning: s_min and Tr_safe are equal,
        // the headway here is 0.2 (0.3 there), and obst_v is the social
        // vehicle's speed at the current simulation step instead of its
        // speed at the scenario start.
        constexpr double kSRangeMin = 5.0;   // s_min
        constexpr double kTrHeadway = 0.2;   // Tr_headway
        constexpr double kTrSafe = 0.5;      // Tr_safe
        const double obst_v = obs.pt.v();
        const double init_speed_error = obst_v - ego_v;
        const double s_safe_base =
            kSRangeMin + kTrHeadway * obst_v + kTrSafe * init_speed_error;
        const double rear_range = (obst_v <= 0.1)
            ? std::max(s_safe_base, kSRangeMin / 2)
            : std::max(s_safe_base, kSRangeMin * 0.8);
        double min_lon = std::numeric_limits<double>::max();
        double max_lon = -std::numeric_limits<double>::max();
        for (const auto& corner : obs.init_box.corners()) {
          const pnc::Vec2d v = corner - ego_center;
          const double lon = v.x() * cos_h + v.y() * sin_h;
          min_lon = std::min(min_lon, lon);
          max_lon = std::max(max_lon, lon);
        }
        const double ego_rear = -ego_half_length - rear_range;
        const double ego_front = ego_half_length + kFrontRange;
        if (max_lon < ego_rear || min_lon > ego_front) {
          continue;
        }
      }
      const double dist =
          pnc::Box2d::ApproximateDistance(ego_box, obs.init_box);
      if (dist < *best_dist) {
        *best_dist = dist;
        target_obs = &obs;
      }
    }
  }
  return target_obs;
}

double ForwardSimulation::ComputeLcObstacleAvoidanceSteerAndAcc(
    const State& init_state,
    double original_steer_angle,
    double wheel_base,
    const PurePursuitConfigs& pp_params,
    double* desired_acc,
    const std::string& lc_avoid_target_id) const {

  if (lc_avoid_target_id.empty()) {
    return original_steer_angle;
  }

  // Turn direction: latched leader turn signal (evaluated once per planning
  // cycle in ClosedLoopSimulate, retained for a hold after the signal is
  // switched off).  When no signal is latched, fall back to the ego's lateral
  // offset on the platoon leader reference line (ego right -> leader turned
  // left).
  pnc::TurnSignal lc_dir = lc_turn_dir_;
  if (lc_dir != pnc::TurnSignal::TURN_LEFT &&
      lc_dir != pnc::TurnSignal::TURN_RIGHT) {
    if (std::fabs(ego_platoon_l_) > 0.8) {
      lc_dir = (ego_platoon_l_ > 0.0) ? pnc::TurnSignal::TURN_RIGHT
                                      : pnc::TurnSignal::TURN_LEFT;
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/LCSteer] lc_turn_dir=" << static_cast<int>(lc_turn_dir_)
          << " lc_dir=" << static_cast<int>(lc_dir)
          << " current_turn_signal()="
          << LeadVehicle::Instance()->current_turn_signal()
          << " ego_platoon_l=" << ego_platoon_l_;
  }
  if (lc_dir != pnc::TurnSignal::TURN_LEFT &&
      lc_dir != pnc::TurnSignal::TURN_RIGHT) {
    return original_steer_angle;
  }
  const double side_sign =
      (lc_dir == pnc::TurnSignal::TURN_LEFT) ? 1.0 : -1.0;

  // Build ego box from the planning start point, consistent with the
  // obstacle's init_box used in FindNearestLcSideObstacle.
  const pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(
                plannig_start_point_.path_point())
          : pnc::TruckHelper::TractorBox(
                plannig_start_point_.path_point());
  const double ego_half_width = ego_box.width() * 0.5;
  const ObstacleInfo* target_obs = nullptr;
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.obst_id == lc_avoid_target_id) {
        target_obs = &obs;
        break;
      }
    }
    if (target_obs != nullptr) break;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/LCSteer] target_obs="
          << (target_obs ? target_obs->obst_id : "none");
  }
  if (target_obs == nullptr) {
    return original_steer_angle;
  }

  // Construct a straight-line path along the social vehicle's heading.
  // Clamp the obstacle heading relative to the ego heading to within ±20°
  // to prevent the PurePursuit lateral offset from pointing the ego in a
  // drastically different direction.
  const double ego_heading = init_state(2);
  double obs_heading = target_obs->bounding_box.heading();
  {
    const double heading_diff =
        pnc::NormalizeAngle(obs_heading - ego_heading);
    constexpr double kMaxObsHeadingDiff = 20.0 * M_PI / 180.0;
    if (heading_diff > kMaxObsHeadingDiff) {
      obs_heading = ego_heading + kMaxObsHeadingDiff;
    } else if (heading_diff < -kMaxObsHeadingDiff) {
      obs_heading = ego_heading - kMaxObsHeadingDiff;
    }
  }
  const pnc::Vec2d obs_center = target_obs->bounding_box.center();
  constexpr double kPathLength = 20.0;  // m
  constexpr int kNumPoints = 20;
  std::vector<pnc::PathPoint> obs_path;
  obs_path.reserve(kNumPoints);
  for (int i = 0; i < kNumPoints; ++i) {
    const double s = i * kPathLength / kNumPoints;
    pnc::PathPoint pt;
    pt.set_x(obs_center.x() + s * std::cos(obs_heading));
    pt.set_y(obs_center.y() + s * std::sin(obs_heading));
    pt.set_theta(obs_heading);
    pt.set_s(s);
    obs_path.push_back(pt);
  }

  // // Log obs_path for visualization in the Python plotting script.
  // if (FLAGS_enable_eudm_debug_print) {
  //   for (const auto& obs_pt : obs_path) {
  //     AINFO << "[EUDM/LCSteer] OBS_PATH " << target_obs->obst_id << " "
  //           << obs_pt.x() << " " << obs_pt.y() << " "
  //           << obs_pt.theta() << " " << obs_pt.s();
  //   }
  // }

  // Lateral offset: keep the ego at a safe distance from the obstacle.
  const double obs_half_width = target_obs->bounding_box.width() * 0.5;
  const double avoidance_offset = obs_half_width + ego_half_width + 1.0;
  const double signed_offset = -side_sign * avoidance_offset;

  // Compute the avoidance steer angle via PurePursuit.
  PurePursuitController avoidance_pp;
  avoidance_pp.Init(wheel_base, pp_params.lookahead_dist_ratio(),
                    pp_params.min_lookahead_dist(), /*use_path_theta=*/true);
  double avoidance_steer = 0.0;
  avoidance_pp.ComputeControlCommandWithShift(obs_path, init_state,
                                               signed_offset, &avoidance_steer);

  // Take the steer angle that steers least toward the obstacle: when the
  // social vehicle is on the left (side_sign > 0), choose the smaller angle
  // (less left turn); when on the right, choose the larger angle (less right
  // turn).
  const double final_steer = (side_sign > 0.0)
      ? std::min(original_steer_angle, avoidance_steer)
      : std::max(original_steer_angle, avoidance_steer);
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/LCSteer] obs=" << target_obs->obst_id
          << " orig=" << original_steer_angle
          << " avoid=" << avoidance_steer
          << " final=" << final_steer;
  }
  // If a side obstacle exists (guaranteed here) and ego's lateral offset on
  // the platoon leader reference line exceeds 4 m, force deceleration of at
  // least 0.5 m/s^2 to keep the lane-change avoidance safe.
  if (desired_acc != nullptr && std::fabs(ego_platoon_l_) > 4.0) {
    *desired_acc = std::min(*desired_acc, -0.5);
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/LCSteer] ego_platoon_l=" << ego_platoon_l_
            << " > 4m, clamp desired_acc=" << *desired_acc;
    }
  }
  return final_steer;
}

void ForwardSimulation::ApplyCutInAdaptation(
    double sim_dt, const LonState& leading_state,
    const State& init_state, double *thw_factor, double *safe_dist_factor,
    double* min_jerk, double* min_acc,
    const std::string& leading_id) {
  constexpr double kCutInThreshold = 3.0;       // m, sudden drop threshold
  constexpr double kCutInRecoveryTime = 3.6;    // s, linear recovery
  constexpr double kCutInThwFactor = 0.5;       // time-headway multiplier (reduce)
  constexpr double kCutInSafeDistFactor = 0.5;   // safe-distance multiplier (reduce)
  constexpr double kJerkRelaxFactor = 0.5;       // min_jerk relax factor
  constexpr double kAccRelaxFactor = 0.7;        // min_acc relax factor
  *thw_factor = 1.0;
  *safe_dist_factor = 1.0;
  // Compute min_jerk / min_acc with relaxation and recovery.
  // Default: use the flag values.
  *min_jerk = FLAGS_longitudinal_jerk_lower_bound;
  *min_acc = FLAGS_longitudinal_acceleration_lower_bound;

  // A virtual obstacle (id prefixed with "vobs_") is not a
  // real leading vehicle: it must not take part in the cut-in judgement nor be
  // stored into the cross-frame cut-in memory.
  const bool is_virtual_obstacle =
      leading_id.rfind("vobs_", 0) == 0;
  const std::string cut_in_leading_id =
      is_virtual_obstacle ? std::string() : leading_id;

  // Detect cut-in: leading vehicle distance drops by more than 5 m, or the
  // leading vehicle id changes (a different vehicle became the leader, e.g. a
  // car merged into the lane ahead of ego).
  const bool leading_id_changed = !cut_in_active_ &&
      !cut_in_leading_id.empty() && !last_leading_id_.empty() &&
      cut_in_leading_id != last_leading_id_;
  if ((leading_state(0) < 1e5 && last_leading_s_ < 1e5 &&
       last_leading_s_ - leading_state(0) > kCutInThreshold) &&
      leading_id_changed) {
    cut_in_active_ = true;
    cut_in_duration_ = 0.0;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyCutInAdaptation: cut-in detected, "
      << "last_leading_s=" << last_leading_s_
      << " leading_s=" << leading_state(0)
      << " id_changed=" << leading_id_changed
      << " last_leading_id=" << last_leading_id_
      << " leading_id=" << leading_id;
    }
  }

  if (cut_in_active_ && !cut_in_leading_id.empty() &&
                  !last_leading_id_.empty() &&
                  leading_id != last_leading_id_ && 
                  last_leading_s_ - leading_state(0) < 0.0) {
        cut_in_active_ = false;
        leading_vehicle_faster_ = false;
        cut_in_duration_ = 0.0;
  }

  // The virtual obstacle's distance / id are not stored, so that the cut-in
  // memory only ever reflects real leading vehicles.
  if (!is_virtual_obstacle) {
    last_leading_s_ = leading_state(0);
    if (!cut_in_leading_id.empty()) {
      last_leading_id_ = cut_in_leading_id;
    }
  }

  // If no leading vehicle, reset cut-in state
  if (leading_state(0) >= 1e5) {
    last_leading_s_ = std::numeric_limits<double>::max();
    last_leading_id_.clear();
    cut_in_active_ = false;
    cut_in_duration_ = 0.0;
    leading_vehicle_faster_ = false;
  }

  // Always compute speed comparison for LimitLongitudinalControl usage
  double lead_speed = leading_state(1);
  double platoon_speed = std::numeric_limits<double>::max();
  if (LeadVehicle::Instance()->is_valided()) {
    platoon_speed = LeadVehicle::Instance()->speed();
  }
  double safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
  const double min_lead_speed = std::min(lead_speed, platoon_speed);
  const double ego_speed = init_state(3);
  constexpr double kSpeedTolerance = 0.15;  // m/s, treat as "faster" if within tolerance

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] ApplyCutInAdaptation: active, " << cut_in_active_;
  }
  // Apply cut-in parameter adaptation
  if (cut_in_active_) {
    cut_in_duration_ += sim_dt;
    // Relax min_jerk / min_acc to allow smoother deceleration behind a
    // faster vehicle.  During cut-in, linearly recover from the relaxed
    // values back to nominal over kCutInRecoveryTime.   
    const double recovery =
        std::min(cut_in_duration_ / kCutInRecoveryTime, 1.0);
    const double jerk_factor =
        1.0 + (kJerkRelaxFactor - 1.0) * (1.0 - recovery);
    const double acc_factor =
        1.0 + (kAccRelaxFactor - 1.0) * (1.0 - recovery);

    double min_dec = acc_factor * FLAGS_longitudinal_acceleration_lower_bound;
    /// finalGap = S0 - (v1²/(2|a1|) - v2²/(2|a2|)) > safe_distance means safe
    double dec_finalGap = leading_state(0) - (ego_speed * ego_speed / 2 / std::fabs(min_dec) - lead_speed * lead_speed / 2 / std::fabs(leading_state(2)));
    double teq = (ego_speed - lead_speed) / (leading_state(2) - min_dec);
    double acc_finalGap = leading_state(0) - (ego_speed * teq + 0.5 * FLAGS_longitudinal_acceleration_lower_bound * teq * teq 
              - lead_speed* teq + leading_state(2) * teq * teq / 2);

    if ((leading_state(2) < 0.0 && dec_finalGap > safe_distance) || (leading_state(2) > 0.0 && acc_finalGap > safe_distance)) {
      leading_vehicle_faster_ = true;
    } else {
      leading_vehicle_faster_ = false;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ApplyCutInAdaptation: leading_vehicle_faster_, " << leading_vehicle_faster_
      << " dec_finalGap=" << dec_finalGap
      << " teq=" << teq
      << " acc_finalGap=" << acc_finalGap
      << " min_dec=" << min_dec
      << " ego_speed=" << ego_speed
      << " lead_speed=" << lead_speed
      << " lead_dec=" << leading_state(2);
    }
    if (leading_vehicle_faster_) {
      *min_jerk *= jerk_factor;
      *min_acc *= acc_factor;
    } else {
      *min_jerk = FLAGS_longitudinal_jerk_lower_bound;
      *min_acc = FLAGS_longitudinal_acceleration_lower_bound;
    }

    if (leading_vehicle_faster_) {
      // Linear recovery: factor goes from kCutInXxxFactor to 1.0
      const double recovery =
          std::min(cut_in_duration_ / kCutInRecoveryTime, 1.0);
      *thw_factor =
          1.0 + (kCutInThwFactor - 1.0) * (1.0 - recovery);
      double current_thw = (leading_state(0) - safe_distance) / ego_speed;
      if (current_thw > *thw_factor) {
        if (current_thw > 1.0) {
          *thw_factor = 1.0;
        } else {
          *thw_factor = current_thw;
        }
      }
      if (leading_state(0) < 1.0) {
        *thw_factor = std::max(*thw_factor, 0.9);
      }
      *safe_dist_factor = 1.0;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] ApplyCutInAdaptation: active, "
        << "duration=" << cut_in_duration_
        << " thw_factor=" << *thw_factor
        << " current_thw=" << current_thw
        << " min_jerk=" << *min_jerk
        << " min_acc=" << *min_acc;
      }
    } else {
      *thw_factor = 1.0;
      *safe_dist_factor = 1.0;
    }
    
    // Reset cut-in flag after recovery
    if (cut_in_duration_ >= kCutInRecoveryTime) {
      cut_in_active_ = false;
      cut_in_duration_ = 0.0;
      *thw_factor = 1.0;
      *safe_dist_factor = 1.0;
    }
  }
}

void ForwardSimulation::LimitLongitudinalControl(double dt, double velocity,
                                                 double steer_angle,
                                                 double wheel_base,
                                                 double last_acc,
                                                 double* const desired_acc,
                                                 double min_jerk,
                                                 double min_acc) {
  const double max_acc = FLAGS_longitudinal_acceleration_upper_bound;
  const double max_jerk = FLAGS_longitudinal_jerk_upper_bound;

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] LimitLongitudinalControl: max_acc=" << max_acc
    << " min_acc=" << min_acc << " max_jerk=" << max_jerk
    << " min_jerk=" << min_jerk << " last_acc=" << last_acc
    << " desired_acc_in=" << *desired_acc;
  }

  double desired_jerk = (*desired_acc - last_acc) / dt;
  desired_jerk = pnc::Clamp(desired_jerk, min_jerk, max_jerk);
  *desired_acc = last_acc + desired_jerk * dt;
  *desired_acc = pnc::Clamp(*desired_acc, min_acc, max_acc);
}

double ForwardSimulation::SteerAngleRateLimit(double velocity,
                                              double steer_ratio) const {
  const double v = std::fabs(velocity);
  double at_wheel = kSteerRateAtWheel[kSteerRateSize - 1];
  if (v <= kSteerRateSpeed[0]) {
    at_wheel = kSteerRateAtWheel[0];
  } else {
    for (int i = 1; i < kSteerRateSize; ++i) {
      if (v <= kSteerRateSpeed[i]) {
        const double ratio = (v - kSteerRateSpeed[i - 1]) /
                             (kSteerRateSpeed[i] - kSteerRateSpeed[i - 1]);
        at_wheel = kSteerRateAtWheel[i - 1] +
                   ratio * (kSteerRateAtWheel[i] - kSteerRateAtWheel[i - 1]);
        break;
      }
    }
  }
  return at_wheel / steer_ratio / 180.0 * M_PI;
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
  const double steer_angle_rate_limit =
      SteerAngleRateLimit(velocity, truck_param.steer_ratio());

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

void ForwardSimulation::LimitLateralControlNoRate(
    double dt, double velocity, double last_steer_angle,
    double* const steer_angle) {
  // Enlarge the max/min bounds by 2x compared to LimitLateralControl so that
  // the IDM/social-vehicle simulation is not unnecessarily constrained by the
  // same lateral limits used for CACC (leader-follow) mode.
  constexpr double kScaleFactor = 1.5;
  const double max_lateral_acc = FLAGS_lateral_acceleration_bound * kScaleFactor;
  const double min_lateral_acc = -FLAGS_lateral_acceleration_bound * kScaleFactor;
  const double max_lateral_jerk = FLAGS_lateral_jerk_bound * kScaleFactor;
  const double min_lateral_jerk = -FLAGS_lateral_jerk_bound * kScaleFactor;

  const auto truck_param =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double steer_angle_limit =
      truck_param.max_steer_angle() / truck_param.steer_ratio() / 180.0 * M_PI;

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

  // No steer_angle_rate clamping: the rate limit (SteerAngleRateLimit) is
  // intentionally omitted for this variant.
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
    // idm_params->set_desired_velocity(
    //     scenario->ego_trajectory(scenario->ego_trajectory_size() - 1).v() * 0.7);
    idm_params->set_desired_velocity(scenario->desired_speed() * 0.9);
  }
  *pp_params = config_.pp_params();
}

void ForwardSimulation::InsertEgoToObstGroups(
    Frame* const frame, EudmScenario* const scenario) {
  const auto& ego_pt = scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  // Insert ego into its nearest reference line group (excluding the following/path
  // trajectory reference line, e.g. 9999), so that obstacle_groups_ indexed by
  // the ego's nearest lane contains the ego.
  pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
          : pnc::TruckHelper::TractorBox(ego_pt.path_point());
  std::string ego_lane_id =
      FindEgoLaneId(frame, pnc::Vec2d(ego_pt.path_point().x(), ego_pt.path_point().y()));
  if (ego_lane_id.empty() && LeadVehicle::Instance()->is_valided()) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) {
      ego_lane_id = platoon_ref_line->reference_line().id();
    }
  }
  auto ego_nearest_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
  if (ego_nearest_ref_line == nullptr) {
    return;
  }
  // Remove ego from ALL reference line groups first, so that when the ego's
  // nearest lane jumps, the old lane's ego entry is cleaned up (no stale ego).
  for (auto& kv : obstacle_groups_) {
    auto& obst_vec = kv.second;
    for (auto iter = obst_vec.begin(); iter != obst_vec.end();) {
      if (iter->is_ego) {
        iter = obst_vec.erase(iter);
      } else {
        ++iter;
      }
    }
  }
  auto& ego_lane_obst_group =
      obstacle_groups_[ego_nearest_ref_line->reference_line().id()];

  // insert ego
  SLBoundary sl_boundary;
  if (!ego_nearest_ref_line->reference_line().GetSLBoundaryFast(ego_box, &sl_boundary)) {
    return;
  }
  ego_lane_obst_group.emplace_back(ObstacleInfo(
      "ego", sl_boundary, ego_box, true,
      pnc::TruckConfigProvider::GetConfig().tractor_config().length(),
      pnc::TruckConfigProvider::GetConfig().tractor_config().width(),
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base(),
      ego_pt));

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
    const DcpAction& action,
    std::pair<std::string, LonState>* const leading_vehicle,
    EudmScenario* const scenario) {
  // const double lateral_range = config_.lateral_range();
  const double lateral_range = 0.8;
  // Build ego bounding box
  pnc::Vec2d ego_xy(initial_point.path_point().x(),
                    initial_point.path_point().y());
  pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
          : pnc::TruckHelper::TractorBox(initial_point.path_point());
  // Find ego's nearest reference line, excluding platoon leader's ref line
  std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
  auto ego_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
  if (ego_ref_line == nullptr) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: return false (ego_ref_line is null)";
    }
    return false;
  }

  // Check if target reference line heading differs significantly from ego
  // reference line heading (> 40°), using the lead vehicle's position as the
  // projection point.
  if (LeadVehicle::Instance()->is_valided()) {
    pnc::Vec2d lv_xy(LeadVehicle::Instance()->current_path_point().x(),
                     LeadVehicle::Instance()->current_path_point().y());
    pnc::SLPoint target_sl, ego_sl;
    double target_heading = 0.0;
    double ego_heading = 0.0;
    if (target_ref_line->reference_line().XYToSL(lv_xy, &target_sl)) {
      target_heading =
          target_ref_line->reference_line().GetReferencePoint(target_sl.s()).theta();
    }
    if (ego_ref_line->reference_line().XYToSL(lv_xy, &ego_sl)) {
      ego_heading =
          ego_ref_line->reference_line().GetReferencePoint(ego_sl.s()).theta();
    }
    constexpr double kMaxHeadingDiff = 40.0 * M_PI / 180.0;
    double heading_diff =
        std::fabs(pnc::NormalizeAngle(target_heading - ego_heading));
    if (heading_diff > kMaxHeadingDiff) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: return false "
        << "(heading_diff=" << heading_diff * 180.0 / M_PI << " deg > 40 deg)";
      }
      return false;
    }
  }

  // Pre-compute ego SL boundary on ego reference line once, reused both in
  // find_leading_on_lane and step 2 to avoid redundant GetSLBoundary(ego_box).
  SLBoundary cached_ego_boundary;
  bool cached_ego_boundary_valid = ego_ref_line->reference_line().GetSLBoundaryFast(
      ego_box, &cached_ego_boundary);

  // Helper: find closest vehicle ahead on a given lane (uses cached_ego_boundary).
  auto find_leading_on_lane = [&](const std::string& lane_id,
                                   std::pair<std::string, LonState>* result) -> bool {
    // Project ego onto this lane's reference line
    auto lane_ref_line = frame->FindReferenceLineInfoById(lane_id);
    if (lane_ref_line == nullptr) return false;
    if (!cached_ego_boundary_valid) {
      return false;
    }
    const auto& ego_sl_boundary = cached_ego_boundary;

    const double lane_half_width =
        lane_ref_line->reference_line().lane_width() * 0.5;
    // Minimum lateral speed (m/s) to consider an obstacle as cutting in,
    // instead of a fixed heading-angle threshold (a slow vehicle with a
    // large yaw would otherwise be wrongly classified as cutting in).
    constexpr double kMinLateralSpeed = 0.0;
    constexpr double kEpsL = -0.05;

    bool found = false;
    double min_longi_dist = std::numeric_limits<double>::max();
    std::string min_obst_id;
    LonState min_lon_state;

    // Scan all obstacles across every lane group.
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.is_ego) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=is_ego";
          }
          continue;
        }
        double in_front_tol = 0.3;
        if (obs.pt.v() < 0.1) {
          in_front_tol = 0.05;
        } else if (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
                   obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
          in_front_tol = -0.25;
        } else if (obs.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN) {
          // 行人：放宽“在前方”判定
          in_front_tol = 0.4;
        }
        if (!IsObstacleInFront(ego_box, obs.bounding_box, in_front_tol)) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id="
                  << obs.obst_id << " reason=box_not_in_front";
          }
          continue;
        }
        // 锥桶：自车已贴近领航车历史轨迹参考线（|l|<0.2m）时，前方锥桶多是
        // 领航车刚绕开的施工/占道锥桶，沿参考线还会投影在自车前面，不能把
        // 它当自车前车，直接跳过。
        if (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
            obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE) {
          auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
          if (platoon_ref_line != nullptr) {
            pnc::SLPoint ego_platoon_sl;
            if (platoon_ref_line->reference_line().XYToSL(ego_xy,
                                                          &ego_platoon_sl) &&
                std::fabs(ego_platoon_sl.l()) < 0.2) {
              if (FLAGS_enable_eudm_debug_print) {
                AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip cone "
                      << "obs_id=" << obs.obst_id
                      << " reason=near_platoon_leader_ref_line l="
                      << ego_platoon_sl.l();
              }
              continue;
            }
          }
        }
        // Project the obstacle's bounding box onto this lane's reference line.
        // Same-lane obstacles already have sl_boundary on this line;
        // cross-lane obstacles need GetSLBoundary.
        SLBoundary obs_sl_on_lane;
        if (kv.first == lane_ref_line->reference_line().id()) {
          obs_sl_on_lane = obs.sl_boundary;
        } else if (!lane_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_lane)) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=GetSLBoundary_failed";
          }
          continue;
        }

        const double obs_l_min = obs_sl_on_lane.start_l();
        const double obs_l_max = obs_sl_on_lane.end_l();
        bool No_inlane = obs_l_min >= lane_half_width - kEpsL || obs_l_max <= -lane_half_width + kEpsL;
        // Only consider obstacles ahead of the ego.
        double longi_dist = obs_sl_on_lane.start_s() - ego_sl_boundary.end_s();
        
        // 后方容差随目标车长缩放：允许 obs 前缘落后自车前缘至多 obs.length
        if (longi_dist <= -obs.length) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=longi_dist_too_small"
                  << " longi_dist=" << longi_dist << " thresh=" << -obs.length;
          }
          continue;
        }
        // Obstacle must have its rear edge ahead of ego's rear edge, so
        // vehicles that are fully behind the ego are excluded.
        if (obs_sl_on_lane.end_s() < ego_sl_boundary.end_s()) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=fully_behind_ego";
          }
          continue;
        }
        if ((obs_sl_on_lane.start_l() >= ego_sl_boundary.end_l() + lateral_range ||
          obs_sl_on_lane.end_l() <= ego_sl_boundary.start_l() - lateral_range) && 
          obs_sl_on_lane.start_s() >= ego_sl_boundary.end_s()) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=no_lateral_overlap";
          }
          continue;
        }
        if (kv.first != lane_id) {
          // Cross-lane obstacle: treat it as a leading vehicle only if it has
          // a tendency to cut into this lane. Besides intruding into the lane
          // (edge distance to the reference line < lane half width), the
          // relative position between the obstacle and this lane/ego must be
          // considered:
          //   1. travel in the same general direction as the lane/ego
          //      (|signed heading vs lane direction| < 90°), so oncoming
          //      vehicles / cross traffic are excluded;
          //   2. its heading lateral component points toward the lane
          //      centerline, judged by which side of the lane center the
          //      obstacle is on (a drifting-away vehicle is not counted).
          if (No_inlane) {
            // 若自车仍在车道边缘内且当前道路曲率半径 > 50m，则滤过该目标；
            // 大曲率弯道（半径 ≤ 50m）下 GetSLBoundary 投影误差大，不滤过。
            const double kappa = plannig_start_point_.path_point().kappa();
            const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon
                                           ? 1.0 / std::abs(kappa)
                                           : std::numeric_limits<double>::max();
            if (turn_radius > 80.0 &&
                ego_sl_boundary.start_l() > -lane_half_width &&
                ego_sl_boundary.end_l() < lane_half_width) {
              if (FLAGS_enable_eudm_debug_print) {
                AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=not_intruding_lane";
              }
              continue;
            }
          }

          // Obstacle's lateral center relative to the lane centerline.
          const double obs_l_center = (obs_l_min + obs_l_max) / 2.0;
          // Lane heading at the obstacle's projection, as the reference
          // direction of the lane the obstacle may cut into.
          const double lane_heading = lane_ref_line->reference_line()
              .GetReferencePoint(obs_sl_on_lane.start_s()).theta();
          // Signed angle of the obstacle's heading relative to the lane
          // direction: > 0 -> heading toward +l (left), < 0 -> toward -l.
          const double signed_angle = pnc::NormalizeAngle(
              obs.pt.path_point().theta() - lane_heading);

          // Exclude oncoming / cross traffic (heading opposite to lane).
          if (std::fabs(signed_angle) >= M_PI / 2.0) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=oncoming_cross_traffic";
            }
            continue;
          }
          // Lateral velocity of the obstacle relative to the lane direction.
          const double lat_vel = obs.pt.v() * std::sin(signed_angle);
          // Cutting-in tendency: the lateral velocity must be large enough
          // (so slow / parallel-but-straddling vehicles are not counted) and
          // must point from the obstacle's side toward the lane centerline,
          // i.e. obs_l_center and signed_angle have opposite signs.
          if (std::fabs(lat_vel) <= kMinLateralSpeed ||
              (obs_l_center * signed_angle) >= 0.0) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] find_leading_on_lane: skip obs_id=" << obs.obst_id << " reason=no_cutting_in_tendency";
            }
            continue;
          }
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: cross-lane leading "
            << "obst_id=" << obs.obst_id << " from_lane=" << kv.first
            << " longi_dist=" << longi_dist
            << " l_center=" << obs_l_center
            << " l=[" << obs_l_min << "," << obs_l_max << "]"
            << " signed_angle=" << signed_angle * 180.0 / M_PI << " deg"
            << " lat_vel=" << lat_vel;
          }
        }

        if (longi_dist < min_longi_dist) {
          min_longi_dist = longi_dist;
          min_obst_id = obs.obst_id;
          // 若障碍物航向与自车航向差 > 70°，将其速度投影到车道参考线切线方向
          // （与 FindLeadVehicleOnLeaderRefLine 保持一致，加速度不投影）。
          double leading_v = obs.pt.v();
          const double heading_diff = std::fabs(pnc::NormalizeAngle(
              obs.pt.path_point().theta() - initial_point.path_point().theta()));
          if (heading_diff > 70.0 * M_PI / 180.0) {
            const double lane_heading = lane_ref_line->reference_line()
                .GetReferencePoint(obs_sl_on_lane.start_s()).theta();
            const double proj = std::cos(
                pnc::NormalizeAngle(obs.pt.path_point().theta() - lane_heading));
            leading_v *= proj;
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] find_leading_on_lane: heading-diff "
                    << heading_diff * 180.0 / M_PI << " deg, obs_id="
                    << obs.obst_id << " v proj factor=" << proj;
            }
          }
          min_lon_state = LonState(longi_dist, leading_v, obs.pt.a());
          found = true;
        }
      }
    }

    if (found) {
      result->first = min_obst_id;
      result->second = min_lon_state;
      return true;
    }
    return false;
  };
  // 1. Find leading vehicle on ego lane (nearest ref line excluding platoon ref)
  std::pair<std::string, LonState> ego_lane_leading;
  bool found_ego_lane = find_leading_on_lane(ego_lane_id, &ego_lane_leading);

  // If PLATOON_FOLLOWING + CONSERVATIVE + leader is lane-changing,
  // ignore the vehicle directly ahead in the ego lane.
  if (found_ego_lane &&
      action.lat_action() == EudmLatAction::PLATOON_FOLLOWING &&
      action.lon_action() == EudmLonAction::CONSERVATIVE &&
      LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->is_lane_change()) {
    found_ego_lane = false;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: ignoring ego lane vehicle "
      << ego_lane_leading.first
      << " (PLATOON_FOLLOWING+CONSERVATIVE+leader lane-changing)";
    }
  }
  //If ego lane leading vehicle is the lead vehicle, return immediately
  if (found_ego_lane && LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr &&
      ego_lane_leading.first == LeadVehicle::Instance()->obstacle_ptr()->id() &&
      !LeadVehicle::Instance()->is_lane_change()) {
    *leading_vehicle = ego_lane_leading;
    return true;
  }

  // 2. If ego is on a different lane from the leader, compare ego_lane_leading
  //    with the leader's longitudinal distance and pick the smaller one.
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->obstacle_ptr() != nullptr) {

    // Find lead vehicle's latest simulated position and bounding box from obstacle_groups_
    pnc::Vec2d lead_pos;
    pnc::Box2d lead_bounding_box;
    double lead_v = 0.0;
    double lead_a = 0.0;
    bool found_lead_sim = false;
    std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (obs.is_lead_vehicle && !obs.is_ego && obs.obst_id == lead_id) {
          lead_pos = pnc::Vec2d(obs.pt.path_point().x(), obs.pt.path_point().y());
          lead_bounding_box = obs.bounding_box;
          lead_v = obs.pt.v();
          lead_a = obs.pt.a();
          found_lead_sim = true;
          break;
        }
      }
      if (found_lead_sim) break;
    }
    if (!found_lead_sim) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: return false (found_lead_sim is false)";
      }
      return false;
    }
    
    // ego_box projection already done in find_leading_on_lane (same ref line
    // since always called with ego_lane_id). Use the cached result.
    SLBoundary lead_sl_boundary;
    double leader_longi_dist = std::numeric_limits<double>::max();
    if (!ego_ref_line->reference_line().GetSLBoundaryFast(lead_bounding_box, &lead_sl_boundary)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: return false (no lead vehicle)";
      }
      return false;
    }

    if (!cached_ego_boundary_valid) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: return false (no lead vehicle)";
      }
      return false;
    }
    leader_longi_dist = lead_sl_boundary.start_s() - cached_ego_boundary.end_s();
    leader_longi_dist = std::max(0.0, leader_longi_dist);
    if (found_ego_lane && lead_vehicle_target_lane_id_ != ego_lane_id) {
      if (ego_lane_leading.second(0) < leader_longi_dist) {
        *leading_vehicle = ego_lane_leading;
      } else {
        leading_vehicle->first =
            LeadVehicle::Instance()->obstacle_ptr()->id();
        leading_vehicle->second = LonState(
            leader_longi_dist, lead_v, lead_a);
      }
      return true;
    } 
    if (found_ego_lane) {
      *leading_vehicle = ego_lane_leading;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: return true (found_ego_lane)";
      }
      return true;
    } else {
      leading_vehicle->first =
            LeadVehicle::Instance()->obstacle_ptr()->id();
      leading_vehicle->second = LonState(
            leader_longi_dist, lead_v, lead_a);
      return true;
    }
    return true;
  } else {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindEgosLeadingVehicle: return false (no lead vehicle)";
    }
    return false;
  }
}

bool ForwardSimulation::FindLeadVehicleOnLeaderRefLine(
    Frame* const frame, const CandidateTrajectoryPoint& initial_point,
    std::pair<std::string, LonState>* const leading_vehicle,
    const std::string& lc_avoid_target_id,
    bool platoon_only) {
  auto leader_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (leader_ref_line == nullptr) {
    return false;
  }

  // Project ego onto the leader's reference line
  pnc::Vec2d ego_xy(initial_point.path_point().x(),
                    initial_point.path_point().y());
  SLBoundary ego_sl_boundary;
  pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
          : pnc::TruckHelper::TractorBox(initial_point.path_point());
  if (!leader_ref_line->reference_line().GetSLBoundaryFast(ego_box, &ego_sl_boundary)) {
    return false;
  }

  // Find the closest vehicle ahead across all obstacle groups,
  // projecting each obstacle's bounding box onto the leader's reference line.
  double kLatRange = 0.2;

  double min_longi_dist = std::numeric_limits<double>::max();
  bool found = false;
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.is_ego) continue;
      // Project obstacle's bounding box onto leader's reference line.
      // Same-lane obstacles already have sl_boundary on this line;
      // cross-lane obstacles need GetSLBoundary.
      SLBoundary obs_sl_on_leader;
      if (kv.first == leader_ref_line->reference_line().id()) {
        obs_sl_on_leader = obs.sl_boundary;
      } else if (!leader_ref_line->reference_line().GetSLBoundaryFast(obs.bounding_box, &obs_sl_on_leader)) {
        continue;
      }
      double longi_dist =
          obs_sl_on_leader.start_s() - ego_sl_boundary.end_s();
      double longi_dist_end = obs_sl_on_leader.end_s() - ego_sl_boundary.end_s();
      if (!obs.is_lead_vehicle && longi_dist_end <= 0.3) continue;
      // Check lateral overlap
      double overlap = std::min(obs_sl_on_leader.end_l(), ego_sl_boundary.end_l()) -
                 std::max(obs_sl_on_leader.start_l(), ego_sl_boundary.start_l());
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: obs="
        << obs.obst_id << " longi_dist=" << longi_dist
        << " overlap=" << overlap;
      }
      // if (overlap < -2.0) continue;
      // 自车中心已走在领航参考线上（ego_sl_boundary 中心横向偏移 < 20cm）时，
      // 锥桶多是领航刚绕开的施工/占道锥桶，不应选作前车。
      const double ego_center_l =
          0.5 * (ego_sl_boundary.start_l() + ego_sl_boundary.end_l());
      if (std::fabs(ego_center_l) < 0.2 &&
          (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
           obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE)) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: skip"
                << " cone obs_id=" << obs.obst_id
                << " ego_center_l=" << ego_center_l;
        }
        continue;
      }
      double lateral_gap = overlap > 0.0 ? 0.0 : -overlap;   // 0=重叠，>0=边缘间隙
      // 锥桶容忍 -0.3m（放宽横向重叠判定），其余仍为 0.2m
      const double obs_lat_range =
          (obs.sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
           obs.sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE)
              ? -0.4 : kLatRange;
      // 领航车不做横向 overlap 判定：领航变道时其在领航参考线上居中，
      // 自车边界投影还在旧车道一侧，lateral_gap 必然超限而被漏选。
      if (!obs.is_lead_vehicle && lateral_gap > obs_lat_range) continue;
      // Skip if this obstacle is the side obstacle (target_obs) found by
      // FindNearestLcSideObstacle and it is not actually in front of the
      // ego (beside or behind).  Uses IsObstacleInFront with tolerance
      // 0.3m to account for small longitudinal overlap.
      if (platoon_only && !lc_avoid_target_id.empty() &&
          obs.obst_id == lc_avoid_target_id) {
        if (!IsObstacleInFront(ego_box, obs.bounding_box, 0.3)) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: skip"
                  << " target_obs=" << obs.obst_id << " (not in front)";
          }
          continue;
        }
      }
      if (longi_dist < min_longi_dist) {
        min_longi_dist = longi_dist;
        leading_vehicle->first = obs.obst_id;
        double leading_v = obs.pt.v();
        const double heading_diff = std::fabs(pnc::NormalizeAngle(
            obs.pt.path_point().theta() - initial_point.path_point().theta()));
        if (heading_diff > 70.0 * M_PI / 180.0) {
          const double lane_heading = leader_ref_line->reference_line()
              .GetReferencePoint(obs_sl_on_leader.start_s()).theta();
          leading_v = obs.pt.v() * std::cos(
              pnc::NormalizeAngle(obs.pt.path_point().theta() - lane_heading));
        }
        leading_vehicle->second = LonState(longi_dist, leading_v, obs.pt.a());
        found = true;
      }
    }
  }

  if (found) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: found obst="
      << leading_vehicle->first << " dist=" << min_longi_dist;
    }
  } else {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] FindLeadVehicleOnLeaderRefLine: no found";
    }
  }
  return found;
}

void ForwardSimulation::FindObstsLeadingVehicle(
    size_t index, const std::vector<ObstacleInfo>& obst_vec,
    const std::shared_ptr<ReferenceLineInfo>& current_ref_line,
    LonState* const leading_lon_state,
    std::string* const leading_id) {
  // 1. Default: use the next vehicle in the same lane (existing behavior).
  (*leading_lon_state)(0) = 1e6;
  (*leading_lon_state)(1) = 0.0;
  (*leading_lon_state)(2) = 0.0;
  if (leading_id != nullptr) leading_id->clear();

  if (current_ref_line == nullptr) return;

  const auto& current_obst = obst_vec[index];
  const std::string& current_lane_id = current_ref_line->reference_line().id();

  // Hoist invariants that depend only on current_obst / current_ref_line.
  const double lane_half_width =
      current_ref_line->reference_line().lane_width() * 0.5;
  constexpr double kEpsL = 0.1;
  const bool cur_fully_in_lane =
      current_obst.sl_boundary.start_l() > -lane_half_width + kEpsL &&
      current_obst.sl_boundary.end_l() < lane_half_width - kEpsL;
  const double cur_l_min = current_obst.sl_boundary.start_l();
  const double cur_l_max = current_obst.sl_boundary.end_l();
  const double cur_end_s = current_obst.sl_boundary.end_s();

  // Rough XY heading filter (for cross-lane obstacles before GetSLBoundary).
  const double ref_heading = current_ref_line->reference_line()
      .GetReferencePoint(current_obst.sl_boundary.start_s()).theta();
  const pnc::Vec2d heading_dir(std::cos(ref_heading), std::sin(ref_heading));
  const pnc::Vec2d cur_xy(current_obst.pt.path_point().x(),
                           current_obst.pt.path_point().y());

  // 2. Scan ALL lanes in obstacle_groups_ for leading obstacles.
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      if (obs.obst_id == current_obst.obst_id) {
        continue;
      }

      // Project the obstacle onto the current lane's reference line.
      // Same-lane obstacles already have sl_boundary on this line;
      // cross-lane obstacles need GetSLBoundary.
      SLBoundary obs_sl_on_current;
      if (kv.first == current_lane_id) {
        obs_sl_on_current = obs.sl_boundary;
      } else {
        // Quick XY-based pre-filter before expensive GetSLBoundary.
        const pnc::Vec2d obs_xy(obs.pt.path_point().x(),
                                obs.pt.path_point().y());
        const pnc::Vec2d rel = obs_xy - cur_xy;
        const double rough_longi = rel.x() * heading_dir.x() +
                                   rel.y() * heading_dir.y();
        if (rough_longi < -3.0) {
          continue;
        }
        if (!current_ref_line->reference_line().GetSLBoundaryFast(
                obs.bounding_box, &obs_sl_on_current)) {
          continue;
        }
      }

      // Check if the obstacle is ahead of the current obstacle.
      // const double longi_dist = obs_sl_on_current.start_s() - cur_end_s;
      // if (longi_dist <= -1.0) continue;
      if (obs_sl_on_current.end_s() < cur_end_s - 1.0) {
        continue;
      }
      // Check lateral overlap: the obstacle's edge must intrude into the
      // current lane (i.e. its lateral extent overlaps with the lane
      // boundaries [-half_width, +half_width]).
      const double obs_l_min = obs_sl_on_current.start_l();
      const double obs_l_max = obs_sl_on_current.end_l();
      if (cur_fully_in_lane &&
          (obs_l_min >= lane_half_width - kEpsL ||
           obs_l_max <= -lane_half_width + kEpsL)) {
        continue;
      }
      // The cross-lane obstacle must also overlap the current obstacle
      // laterally (same lateral corridor on the current lane); otherwise it
      // should not be treated as the current obstacle's leading vehicle.
      if (obs_l_min >= cur_l_max + 0.2 || obs_l_max <= cur_l_min - 0.2) {
        // 仅当本车是 FREIGHT_HAULER 时：横向虽不交叠，但 obs 在其航向正前方
        // 且沿航向距离 < 2.5m 仍保留为前车候选（卡车纵向错位场景）。
        const bool ahead_on_heading =
            current_obst.sub_type ==
                pnc::PerceptionObstacle::ST_FREIGHT_HAULER &&
            IsObstacleInFront(current_obst.bounding_box, obs.bounding_box,
                              -0.3) &&
            FrontDistanceAlongHeading(current_obst.bounding_box,
                                      obs.bounding_box) < 2.5;
        if (!ahead_on_heading) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] FindObstsLeadingVehicle: skip obs="
                  << obs.obst_id << " reason=no_lateral_overlap";
          }
          continue;
        }
      }

      // If the candidate leading vehicle is the ego, only treat it as a
      // leader if the obstacle is at least 2 m ahead of the ego's rear edge
      // in the ego's heading direction at the initial moment.
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] FindObstsLeadingVehicle: IsObstacleAheadOfEgoRear="
              << IsObstacleAheadOfEgoRear(current_obst.init_box, obs.init_box, 2.0)
              << " obst_id=" << obs.obst_id;
      }
      if (obs.obst_id == "ego") {
        double lon_dist, lat_dist;
        pnc::Box2d::ComputeLonLatGap(obs.init_box, current_obst.init_box,
                                     &lon_dist, &lat_dist);
        if (IsObstacleAheadOfEgoRear(current_obst.init_box, obs.init_box, 2.0) &&
            lat_dist < 1.4 && !IsObstacleInFront(current_obst.init_box, obs.init_box, 0.05)) {
          continue;
        }
      }

      // Compare absolute start_s (consistent with the same-lane path).
      // The caller will convert to relative gap later.
      const double obs_start_s = obs_sl_on_current.start_s();
      if (obs_start_s < (*leading_lon_state)(0)) {
        (*leading_lon_state)(0) = obs_start_s;
        (*leading_lon_state)(1) = obs.pt.v();
        (*leading_lon_state)(2) = obs.pt.a();
        if (leading_id != nullptr) *leading_id = obs.obst_id;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] FindObstsLeadingVehicle: cross-lane obst="
          << obs.obst_id << " from_lane=" << kv.first
          << " start_s=" << obs_start_s
          << " v=" << obs.pt.v() << " a=" << obs.pt.a();
        }
      }
    }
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

void ForwardSimulation::GenerateBackupFuture(Frame* const frame) {
  auto* eudm_data = frame->mutable_eudm_data();
  eudm_data->clear_backup_future();

  Future* backup = eudm_data->mutable_backup_future();
  backup->set_id(-1);
  backup->set_cost(std::numeric_limits<double>::infinity());

  // Action: LANE_KEEPING or PLATOON_FOLLOWING depending on reference line
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  const bool is_platoon_ref = (platoon_ref_line != nullptr);
  const auto& ref_line =
      is_platoon_ref
          ? platoon_ref_line->reference_line()
          : frame->GetCurrentReferenceLineInfo()->reference_line();
  const EudmLatAction lat_action = is_platoon_ref
      ? EudmLatAction::PLATOON_FOLLOWING
      : EudmLatAction::LANE_KEEPING;

  auto* action_seq = backup->mutable_action_sequence();
  action_seq->set_main_lat_action(lat_action);
  action_seq->set_main_lon_action(EudmLonAction::CONSERVATIVE);
  action_seq->set_target_lane_id(ref_line.id());

  auto* dcp = action_seq->add_dcp_actions();
  dcp->set_lat_action(lat_action);
  dcp->set_lon_action(EudmLonAction::CONSERVATIVE);
  dcp->set_during_time(6.0);

  // Scenario with deceleration-to-stop trajectory
  auto* scenario = backup->add_realized_scenarios();
  scenario->set_id(0);
  scenario->set_ego_policy_label(lat_action);
  scenario->set_desired_speed(0.0);

  const auto& pnc_start = frame->planning_start_point();
  const double wheel_base =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  const double max_decel = FLAGS_comfortable_longitudinal_acceleration_lower_bound;
  const double max_neg_jerk = FLAGS_comfortable_longitudinal_jerk_lower_bound;
  const double dt = 0.2;
  const double max_duration = 6.0;

  // Reference path for PurePursuit lateral control
  const std::vector<pnc::PathPoint>& target_path =
      ref_line.reference_points();

  // Compute initial s on the reference line once, then track incrementally.
  // This avoids an expensive XYToSL projection for every trajectory point
  // (especially wasteful in the stopped-point fill phase).
  pnc::SLPoint start_sl;
  double current_s = 0.0;
  if (ref_line.XYToSL(
          pnc::Vec2d(pnc_start.path_point().x(), pnc_start.path_point().y()),
          &start_sl)) {
    current_s = start_sl.s();
  }

  // Initialize lateral controller (PurePursuit) and vehicle model.
  // The backup trajectory follows a reference line, whose theta is a
  // trustworthy heading, so the controller uses it directly.
  PurePursuitController pp;
  pp.Init(wheel_base, /*lookahead_dist_ratio=*/1.0,
          /*min_lookahead_dist=*/5.0, /*use_path_theta=*/true);
  VehicleModel vehicle_model;
  vehicle_model.Init(wheel_base);

  // Initial state: [x, y, theta, v]
  Eigen::Vector4d current_state(pnc_start.path_point().x(),
                                pnc_start.path_point().y(),
                                pnc_start.path_point().theta(),
                                pnc_start.v());
  double init_delta =
      std::atan(pnc_start.path_point().kappa() * wheel_base);
  Eigen::Vector2d last_control(pnc_start.a(), init_delta);
  double current_a = std::min(0.0, pnc_start.a() + max_neg_jerk * dt);
  double t = pnc_start.relative_time();

  // Helper: add a trajectory point from the current vehicle state.
  // Uses the incrementally tracked current_s instead of calling XYToSL.
  auto add_pt = [&](const Eigen::Vector4d& state, double a_, double delta_,
                    double t_) {
    auto* pt = scenario->add_ego_trajectory();
    auto* path_pt = pt->mutable_path_point();
    path_pt->set_x(state(0));
    path_pt->set_y(state(1));
    path_pt->set_theta(state(2));
    path_pt->set_kappa(std::tan(delta_) / wheel_base);
    path_pt->set_s(current_s);
    pt->set_is_lead(false);
    pt->set_v(state(3));
    pt->set_a(a_);
    pt->set_delta(delta_);
    pt->set_relative_time(t_);
  };

  // Initial point
  add_pt(current_state, current_a, last_control(1), t);

  // Jerk-limited deceleration to stop, lateral by PurePursuit
  while (current_state(3) > 1e-3 &&
         t - pnc_start.relative_time() < max_duration) {
    // Lateral: compute steering angle via PurePursuit
    double steer_angle = 0.0;
    pp.ComputeControlCommandWithShift(target_path, current_state,
                                      /*lat_track_offset=*/0.0, &steer_angle);

    // Longitudinal: apply max jerk to reach max deceleration
    double desired_acc = current_a + max_neg_jerk * dt;
    desired_acc = pnc::Clamp(desired_acc, max_decel, 0.0);

    // Update state via vehicle dynamics model
    const double prev_x = current_state(0);
    const double prev_y = current_state(1);
    Eigen::Vector2d control(desired_acc, steer_angle);
    current_state = vehicle_model.UpdateState(current_state, control, dt);
    current_a = desired_acc;
    last_control = control;
    // Track s incrementally (avoids expensive XYToSL at every step)
    current_s += std::hypot(current_state(0) - prev_x,
                            current_state(1) - prev_y);
    t += dt;

    add_pt(current_state, current_a, steer_angle, t);
  }

  // Continue filling stopped points for the full duration.
  // current_s is unchanged since the vehicle position does not change.
  if (current_state(3) <= 1e-3) {
    current_state(3) = 0.0;
    current_a = max_decel;
  }
  while (t - pnc_start.relative_time() < max_duration) {
    t += dt;
    add_pt(current_state, current_a, last_control(1), t);
  }
}

bool ForwardSimulation::PrecomputeLeadVehicle(
    Frame* const frame, EudmScenario* const scenario) {
  // Find the lead vehicle in obstacle_groups_ using the LeadVehicle singleton.
  const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
  if (lead_id.empty()) return false;

  ObstacleInfo* lead_obs = nullptr;
  std::string lead_lane_id;
  for (auto& kv : obstacle_groups_) {
    for (auto& obs : kv.second) {
      if (obs.is_lead_vehicle && !obs.is_ego && obs.obst_id == lead_id) {
        lead_obs = &obs;
        lead_lane_id = kv.first;
        break;
      }
    }
    if (lead_obs != nullptr) break;
  }
  if (lead_obs == nullptr || lead_lane_id.empty()) return false;

  auto lead_ref_line_info = frame->FindReferenceLineInfoById(lead_lane_id);
  if (lead_ref_line_info == nullptr) return false;
  const auto& target_path =
      lead_ref_line_info->reference_line().reference_points();

  const auto& lead_prediction =
      LeadVehicle::Instance()->prediction_trajectroy();
  if (lead_prediction.empty()) return false;

  const PurePursuitConfigs pp_params = config_.pp_params();
  const double target_speed =
      PlatoonInstruction::Instance()->command().target_speed();
  const double dt = config_.sim_time_step();
  constexpr int kNumPrecomputeSteps = 30;

  lead_precomputed_steps_.clear();
  lead_precomputed_steps_.reserve(kNumPrecomputeSteps);

  // Start from the lead vehicle's initial state.
  State current_state(lead_obs->pt.path_point().x(),
                      lead_obs->pt.path_point().y(),
                      lead_obs->pt.path_point().theta(),
                      lead_obs->pt.v());
  double current_s = lead_obs->pt.path_point().s();
  SLBoundary sl_boundary_pre(lead_obs->init_sl_boundary);
  CandidateTrajectoryPoint current_pt = lead_obs->pt;

  for (int step = 0; step < kNumPrecomputeSteps; ++step) {
    // Build the follow path (same as in OtherAgentsForwardSimOneStep).
    std::vector<pnc::PathPoint> follow_path;
    follow_path.reserve(lead_prediction.size());
    for (const auto& prediction_point : lead_prediction) {
      follow_path.push_back(prediction_point.path_point());
    }

    // Uniform acceleration bounded by target speed.  A (nearly) stationary
    // lead vehicle must not be accelerated in the forward simulation, i.e.
    // its acceleration is clamped at 0 while deceleration is still allowed.
    const double lead_acceleration =
        LeadVehicle::Instance()->acceleration();
    double follow_acc = std::min(
        lead_acceleration,
        std::max(0.0, (target_speed - current_state(3)) / dt));
    if (lead_obs->init_v < 0.1) {
      follow_acc = std::min(follow_acc, 0.0);
    }

    // PurePursuit lateral control.
    State init_state = current_state;
    PurePursuitController pure_pursuit;
    pure_pursuit.Init(lead_obs->wheel_base,
                      pp_params.lookahead_dist_ratio(),
                      pp_params.min_lookahead_dist());
    double steer_angle = current_pt.delta();
    pure_pursuit.ComputeControlCommandWithShift(
        follow_path, init_state, 0.0, &steer_angle);

    // Vehicle model forward simulation.
    Control control(follow_acc, steer_angle);
    VehicleModel vehicle_model;
    vehicle_model.Init(lead_obs->wheel_base);
    State next_state =
        vehicle_model.UpdateState(init_state, control, dt);

    // Build the next CandidateTrajectoryPoint.
    CandidateTrajectoryPoint next_pt;
    auto* path_pt = next_pt.mutable_path_point();
    path_pt->set_x(next_state(0));
    path_pt->set_y(next_state(1));
    path_pt->set_theta(next_state(2));
    path_pt->set_kappa(std::tan(steer_angle) / lead_obs->wheel_base);
    next_pt.set_v(next_state(3));
    next_pt.set_is_lead(false);
    next_pt.set_a(follow_acc);
    next_pt.set_delta(steer_angle);
    next_pt.set_relative_time(current_pt.relative_time() + dt);
    current_s += std::hypot(next_state(0) - init_state(0),
                            next_state(1) - init_state(1));
    path_pt->set_s(current_s);

    // Compute bounding_box and SL boundary.
    pnc::Box2d bounding_box(next_state(0), next_state(1), next_state(2),
                            lead_obs->length, lead_obs->width);
    SLBoundary sl_boundary;
    if (!lead_ref_line_info->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
            (sl_boundary_pre.start_s() + sl_boundary_pre.end_s()) / 2.0)) {
      AWARN << "[EUDM/ForwardSim] PrecomputeLeadVehicle: GetSLBoundary "
               "failed at step " << step;
      break;
    }    
    // Store the precomputed step (lightweight copy with only the fields
    // needed for applying the cached data).
    lead_precomputed_steps_.emplace_back(sl_boundary, bounding_box, next_pt);

    // Advance for the next iteration.
    current_state = next_state;
    sl_boundary_pre = sl_boundary;
  //   current_pt = next_pt;
  }
  AINFO << "[EUDM/ForwardSim] PrecomputeLeadVehicle: "
        << lead_precomputed_steps_.size() << " steps for lead vehicle "
        << lead_id;
  if (FLAGS_enable_eudm_debug_print) {
    for (size_t pi = 0; pi < lead_precomputed_steps_.size(); ++pi) {
      const auto& step = lead_precomputed_steps_[pi];
      AINFO << "[EUDM/ForwardSim] PRECOMPUTED_LEAD_TRAJ " << lead_id << " "
            << step.pt.path_point().x() << " "
            << step.pt.path_point().y() << " "
            << step.pt.path_point().theta() << " "
            << step.pt.v() << " "
            << step.pt.a() << " "
            << step.pt.delta() << " "
            << step.pt.relative_time() << " "
            << step.pt.path_point().s()
            << " box_cx=" << step.bounding_box.center().x()
            << " box_cy=" << step.bounding_box.center().y()
            << " box_h=" << step.bounding_box.heading()
            << " box_l=" << step.bounding_box.length()
            << " box_w=" << step.bounding_box.width()
            << " sl_s=" << step.sl_boundary.start_s()
            << "," << step.sl_boundary.end_s()
            << " sl_l=" << step.sl_boundary.start_l()
            << "," << step.sl_boundary.end_l()
            << " step=" << pi;
    }
  }
  return !lead_precomputed_steps_.empty();
}
// Compute the minimum distance from the front two corners of box1 to the
// edges of box2, measured along box1's heading direction.  For each front
// corner of box1, a ray is cast along box1's heading; the intersection of
// each ray with each edge of box2 is computed, and the minimum distance
// (t >= 0) is returned.  Also computes the distance from box2's corners to
// box1's front edge so that even when the ray misses, a meaningful distance
// is returned.  Returns +infinity if no intersection is found.
double FrontDistanceAlongHeading(const pnc::Box2d& box1,
                                 const pnc::Box2d& box2) {
  const double heading = box1.heading();
  const pnc::Vec2d dir(std::cos(heading), std::sin(heading));

  // Front two corners of box1: indices 0 (front-right) and 3 (front-left)
  const auto& corners1 = box1.corners();
  const pnc::Vec2d front_corners[2] = {corners1[0], corners1[3]};

  // All four corners of box2
  const auto& corners2 = box2.corners();

  double min_dist = std::numeric_limits<double>::infinity();

  for (const auto& corner : front_corners) {
    for (size_t i = 0; i < 4; ++i) {
      const pnc::Vec2d& A = corners2[i];
      const pnc::Vec2d& B = corners2[(i + 1) % 4];
      const pnc::Vec2d e = B - A;       // edge vector
      const pnc::Vec2d w = A - corner;  // vector from corner to edge start

      // Solve: corner + t * dir = A + s * e  (t >= 0, s in [0, 1])
      // Using Cramer's rule:
      //   t = cross(e, w) / cross(e, dir)
      //   s = cross(dir, w) / cross(e, dir)
      const double cross_e_dir = e.x() * dir.y() - e.y() * dir.x();
      if (std::abs(cross_e_dir) < pnc::kMathEpsilon) {
        continue;  // ray and edge are parallel, skip
      }

      const double cross_e_w = e.x() * w.y() - e.y() * w.x();
      const double cross_dir_w = dir.x() * w.y() - dir.y() * w.x();

      const double t = cross_e_w / cross_e_dir;
      const double s = cross_dir_w / cross_e_dir;

      if (t >= 0.0 && s >= 0.0 && s <= 1.0) {
        min_dist = std::min(min_dist, t);
      }
    }
  }

  // Also compute the distance from box2's corners to box1's front edge
  // (the edge between corners[0] and corners[3]), so that even when the
  // ray from box1's front corners misses box2, we still get a meaningful
  // distance from the other direction.
  const pnc::Vec2d front_edge = corners1[3] - corners1[0];  // front edge vector
  const double front_edge_len = front_edge.Length();
  const pnc::Vec2d lat_dir = pnc::Vec2d(-dir.y(), dir.x());  // lateral dir
  const double half_width = front_edge_len * 0.5;
  const pnc::Vec2d front_mid = (corners1[0] + corners1[3]) * 0.5;
  for (const auto& corner : corners2) {
    const pnc::Vec2d v = corner - front_mid;
    const double t = v.x() * dir.x() + v.y() * dir.y();
    if (t >= 0.0) {
      min_dist = std::min(min_dist, t);
    }
  }

  return min_dist;
}

// Check if the obstacle's initial bounding box has at least one corner that
// projects at least min_dist ahead of the ego's rear edge in the ego's
// heading direction.  Used to determine whether the ego should be treated as
// the obstacle's leading vehicle.
bool IsObstacleAheadOfEgoRear(const pnc::Box2d& obst_init_box,
                               const pnc::Box2d& ego_init_box,
                               double min_dist) {
  const pnc::Vec2d ego_center = ego_init_box.center();
  const double ego_heading = ego_init_box.heading();
  const double ego_half_length = ego_init_box.length() * 0.5;
  const pnc::Vec2d ego_dir(std::cos(ego_heading), std::sin(ego_heading));
  for (const auto& corner : obst_init_box.corners()) {
    const pnc::Vec2d rel = corner - ego_center;
    const double proj = rel.x() * ego_dir.x() + rel.y() * ego_dir.y();
    if (proj > -ego_half_length + min_dist) {
      return true;
    }
  }
  return false;
}

// Check if box2 is directly in front of box1 along box1's heading direction.
// Checks both lateral and longitudinal conditions:
//   1. Lateral: the minimum absolute lateral projection of box2's corners
//      onto the axis perpendicular to box1's heading is less than half of
//      box1's width + tolerance (box2 is within box1's lateral extent).
//   2. Longitudinal: the maximum forward projection of box2's corners onto
//      box1's heading direction is positive (at least part of box2 is ahead
//      of box1's center).
bool IsObstacleInFront(const pnc::Box2d& box1,
                        const pnc::Box2d& box2,
                        double tolerance) {
  const double heading = box1.heading();
  const pnc::Vec2d dir(std::cos(heading), std::sin(heading));
  const pnc::Vec2d lat_dir(-std::sin(heading), std::cos(heading));
  const pnc::Vec2d center = box1.center();
  const double half_width = box1.width() * 0.5;
  const double half_length = box1.length() * 0.5;
  const auto& corners2 = box2.corners();

  double min_lat = std::numeric_limits<double>::infinity();
  double max_lon = -std::numeric_limits<double>::infinity();
  double max_lat_signed = -std::numeric_limits<double>::infinity();
  double min_lat_signed = std::numeric_limits<double>::infinity();
  for (const auto& corner : corners2) {
    const pnc::Vec2d v = corner - center;
    const double lat_signed = v.x() * lat_dir.x() + v.y() * lat_dir.y();
    const double lat = std::fabs(lat_signed);
    const double lon = v.x() * dir.x() + v.y() * dir.y();
    min_lat = std::min(min_lat, lat);
    max_lon = std::max(max_lon, lon);
    max_lat_signed = std::max(max_lat_signed, lat_signed);
    min_lat_signed = std::min(min_lat_signed, lat_signed);
  }

  bool lateral_overlap = min_lat < half_width + tolerance;
  // Straddle check: corners on both sides beyond half_width → overlap.
  if (!lateral_overlap &&
      max_lat_signed > half_width && min_lat_signed < -half_width) {
    lateral_overlap = true;
  }

  return lateral_overlap && max_lon > half_length;
}

// Check if box2 is longitudinally ahead of box1 along box1's heading
// direction, ignoring lateral position.
bool IsObstacleAhead(const pnc::Box2d& box1,
                      const pnc::Box2d& box2) {
  const double heading = box1.heading();
  const pnc::Vec2d dir(std::cos(heading), std::sin(heading));
  const pnc::Vec2d center = box1.center();
  const double half_length = box1.length() * 0.5;

  const auto& corners2 = box2.corners();

  double max_lon = -std::numeric_limits<double>::infinity();
  for (const auto& corner : corners2) {
    const pnc::Vec2d v = corner - center;
    const double lon = v.x() * dir.x() + v.y() * dir.y();
    max_lon = std::max(max_lon, lon);
  }

  return max_lon > half_length;
}

} // namespace planning
} // namespace deepway
