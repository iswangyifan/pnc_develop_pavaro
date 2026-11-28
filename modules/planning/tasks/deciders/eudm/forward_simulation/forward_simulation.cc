/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

#include <limits>
#include <cmath>
#include <set>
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
// Platoon moderate -> conservative virtual obstacle: when enabled, a collision found in the
// platoon-moderate forward sim becomes an ego-only virtual obstacle for the conservative sim.
DEFINE_bool(enable_platoon_collision_virtual_obstacle, true, "enable platoon moderate collision virtual obstacle");

namespace {
// 卡车-挂车全局绑定表：trailer obst_id -> (leading_id, 成功帧计数)。 计数满 2 即永久绑定（同帧只计一次）； trailer 不在 frame->obstacles() 或 leading 不在 key_scenarios 关键障碍物中即删除。
struct TruckTrailerPairBinding {
  std::string leading_id;
  int success_count = 0;
  double last_count_time = -1.0;  // 最近计数的 planning_start_time
};
std::unordered_map<std::string, TruckTrailerPairBinding>
    g_truck_trailer_pair_bindings;

// 卡车-挂车全局绑定清理：trailer id 不在 frame->obstacles()（感知全量）或 leading id 不在
// frame->eudm_data()->key_scenarios() 的关键障碍物集合中即删除。每 planning 帧在 SimulationInit 调用一次。
void CleanTruckTrailerBindings(Frame* const frame) {
  const auto in_key_obs = [&](const std::string& id) {
    for (const auto& scenario : frame->eudm_data()->key_scenarios()) {
      for (const auto& obst : scenario.key_obstacles()) { if (obst.id() == id) return true; }
    }
    return false;
  };
  // trailer 常因非关键目标被 key_scenarios 过滤掉，其存在性以感知全量障碍物为准。
  const auto in_all_obs = [&](const std::string& id) {
    for (const auto* frame_obst : frame->obstacles()) {
      if (frame_obst != nullptr && frame_obst->id() == id) return true;
    }
    return false;
  };
  for (auto it = g_truck_trailer_pair_bindings.begin(); it != g_truck_trailer_pair_bindings.end();) {
    if (!in_all_obs(it->first) || !in_key_obs(it->second.leading_id)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] TruckTrailerBinding: removing binding for obst_id=" << it->first;
      }
      it = g_truck_trailer_pair_bindings.erase(it);
    } else { ++it; }
  }
  if (FLAGS_enable_eudm_debug_print) {
    std::string dump;
    for (const auto& kv : g_truck_trailer_pair_bindings) {
      dump += kv.first + "->{leading=" + kv.second.leading_id +
              ",cnt=" + std::to_string(kv.second.success_count) +
              ",last_t=" + std::to_string(kv.second.last_count_time) + "} ";
    }
    AINFO << "[EUDM/ForwardSim] TruckTrailerBinding: after clean size=" << g_truck_trailer_pair_bindings.size() << " [" << dump << "]";
  }
}
}  // namespace

std::unordered_map<std::string, std::vector<ForwardSimulation::ObstacleInfo>> ForwardSimulation::obstacle_groups_;
double ForwardSimulation::last_leading_s_ = std::numeric_limits<double>::max();
bool ForwardSimulation::cut_in_active_ = false;
bool ForwardSimulation::braking_comfort_ = false;
bool ForwardSimulation::pedestrian_ahead_ = false;
double ForwardSimulation::lat_track_offset_ = 0.0;
double ForwardSimulation::ego_platoon_l_ = 0.0;
pnc::TurnSignal ForwardSimulation::lc_turn_dir_ = pnc::TurnSignal::TURN_NONE;
double ForwardSimulation::lc_turn_dir_last_seen_time_ = -std::numeric_limits<double>::max();
double ForwardSimulation::cut_in_duration_ = 0.0;
bool ForwardSimulation::leading_vehicle_faster_ = false;
bool ForwardSimulation::sharp_turn_active_ = false;
int ForwardSimulation::sharp_turn_recovery_counter_ = 0;
std::string ForwardSimulation::last_leading_id_;
std::unordered_map<std::string, bool> ForwardSimulation::obs_is_static_;
std::string ForwardSimulation::lead_vehicle_target_lane_id_;
std::unordered_map<int, bool> ForwardSimulation::first_step_cut_in_active_;
std::unordered_map<int, double> ForwardSimulation::first_step_cut_in_duration_;
std::unordered_map<int, std::string> ForwardSimulation::last_lay1_first_step_leading_id_;
std::unordered_map<int, double> ForwardSimulation::last_lay1_first_step_leading_s_;
std::unordered_map<int, bool> ForwardSimulation::first_step_processed_;

// Lead vehicle precomputation: 30 steps of leader trajectory, shared by all futures.
bool ForwardSimulation::lead_precomputed_ = false;
std::vector<ForwardSimulation::LightObstacleInfo> ForwardSimulation::lead_precomputed_steps_;
int ForwardSimulation::lead_precomputed_step_index_ = 0;

//Borrow
std::vector<pnc::PathPoint> ForwardSimulation::borrow_path_;
std::vector<pnc::Vec2d> ForwardSimulation::borrow_bezier_pts_;
pnc::LocalizePose ForwardSimulation::borrow_path_localize_pose_;
pnc::Box2d ForwardSimulation::borrow_path_target_box_;
const ForwardSimulation::ObstacleInfo*
    ForwardSimulation::borrow_target_ = nullptr;
std::string ForwardSimulation::borrow_target_id_;
std::string ForwardSimulation::borrow_lane_id_;
ForwardSimulation::BorrowSide ForwardSimulation::borrow_side_ =
    ForwardSimulation::BorrowSide::kDirectlyBehind;
int ForwardSimulation::borrow_lane_mod_ = 0;

ForwardSimulation::ForwardSimulation(const ForwardSimulationConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : config_(config), internal_(internal) {
  // 这两个是按横向行为（lat_key）存储的全局跨帧状态，初始化应在 eudm 建立时（EUDM::Init 里构造本对象）完成，而不是每帧的 SimulationInit 里重置。
  first_step_cut_in_active_.clear();
  first_step_cut_in_duration_.clear();
  borrow_path_.clear();
  borrow_bezier_pts_.clear();
  borrow_path_localize_pose_ = pnc::LocalizePose();
  borrow_path_target_box_ = pnc::Box2d();
  borrow_target_id_.clear();
  borrow_lane_id_.clear();
  borrow_side_ = BorrowSide::kDirectlyBehind;
  borrow_lane_mod_ = 0;

}

bool ForwardSimulation::ClosedLoopSimulate(Frame* const frame) {
  // AINFO << "[EUDM/ForwardSim] ClosedLoopSimulate start";
  const double t_start = pnc::Time::WallNowInSeconds();

  if (!SimulationInit(frame)) {
    AERROR << "Closed loop simulation init failed";
    return false;
  }

  const double t_init = pnc::Time::WallNowInSeconds();

  // Build obstacle id -> is_static flag map from frame obstacles, shared across all futures and scenarios in this
  // planning cycle.
  obs_is_static_.clear();
  obs_is_static_.reserve(frame->obstacles().size());
  for (const auto* frame_obst : frame->obstacles()) {
    obs_is_static_[frame_obst->id()] = frame_obst->is_static();
  }

  // 队列一致性状态每帧清零：moderate 未在本帧推演成功前，borrow 的目标一致性
  // 校验不生效（否则会用到上一帧的残留值）。
  platoon_moderate_leading_id_.clear();
  platoon_moderate_ok_ = false;

  if (!ConstructFutures(frame)) {
    AERROR << "Construct Futures Failed.";
    return false;
  }

  all_sequences_platoon_ = true;
  for (const auto& seq : frame->eudm_data()->action_sequences()) {
    if (seq.dcp_actions_size() < 2 ||
        seq.dcp_actions(1).lat_action() != EudmLatAction::PLATOON_FOLLOWING) {
      all_sequences_platoon_ = false;
      break;
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] all_sequences_platoon=" << all_sequences_platoon_
          << " action_sequences=" << frame->eudm_data()->action_sequences_size();
  }

  // Compute ego's lateral position on the platoon leader reference line.
  // Used by the lane-change side avoidance to infer the leader's turn direction when no turn signal is latched.
  ego_platoon_l_ = 0.0;
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    pnc::SLPoint ego_sl;
    if (platoon_ref_line->reference_line().XYToSL(pnc::Vec2d(plannig_start_point_.path_point().x(),
                                                             plannig_start_point_.path_point().y()), &ego_sl)) {
      ego_platoon_l_ = ego_sl.l();
    }
  }

  // Leader turn / lane-change direction for this planning cycle.
  // The direction is latched from the leader's turn signal and, once a signal has been seen, kept for
  // kLcTurnDirHoldTime even after the signal is switched off ("领航灯" 熄灭后仍保留), so the lane-change side avoidance is
  // not dropped mid-manoeuvre. The ego-lateral-offset fallback is applied at the point of use, not here.
  {
    constexpr double kLcTurnDirHoldTime = 10.0;  // s
    const double now = pnc::Time::WallNowInSeconds();
    const pnc::TurnSignal signal = LeadVehicle::Instance()->current_turn_signal();
    if (signal == pnc::TurnSignal::TURN_LEFT || signal == pnc::TurnSignal::TURN_RIGHT) {
      lc_turn_dir_ = signal;
      lc_turn_dir_last_seen_time_ = now;
    } else if (now - lc_turn_dir_last_seen_time_ > kLcTurnDirHoldTime) {
      // Signal off for longer than the hold: clear the latched direction.
      lc_turn_dir_ = pnc::TurnSignal::TURN_NONE;
    }
  }

  const double t_construct = pnc::Time::WallNowInSeconds();

  // 队列推演成功标志（均默认 false，仅对应队列 SimulateOneFuture 成功后置
  // true；任一成功即说明已有可用方案，lanekeeping 的 conservative/aggressive
  // 队列不再推演，见 Phase 2）。platoon-moderate 的成功标志用成员
  // platoon_moderate_ok_（每帧在本函数开头清零），供 borrow 门控跨函数读取。
  bool lanekeeping_moderate_ok = false;
  bool platoon_borrow_ok = false;
  auto simulate_future = [&](Future* const future) {
    const double t_future_start = pnc::Time::WallNowInSeconds();
    if (SimulateOneFuture(frame, future)) {
      if (IsLatLonSequence(future->action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE)) {
        platoon_moderate_ok_ = true;
      } else if (IsLatLonSequence(future->action_sequence(), EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE)) {
        lanekeeping_moderate_ok = true;
      } else if (IsLatLonSequence(future->action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW)) {
        platoon_borrow_ok = true;
      }
    } else {
      future->set_cost(std::numeric_limits<double>::infinity());
    }
    const double t_future_end = pnc::Time::WallNowInSeconds();
  };

  if (FLAGS_enable_platoon_collision_virtual_obstacle) {
    // Phase 1: simulate the platoon-moderate action sequence first so a collision it hits can be recorded. 是否推演成功由
    // simulate_future 里的 platoon_moderate_ok_ / lanekeeping_moderate_ok / platoon_borrow_ok 统一记录。
    for (auto& future : futures_) {
      if (IsLatLonSequence(future.action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE)) {
        simulate_future(&future);
      }
    }
    // Turn the recorded collision into an extra, ego-only virtual obstacle.
    BuildVirtualObstacle();
    for (auto& future : futures_) {
      if (IsLatLonSequence(future.action_sequence(),
                           EudmLatAction::PLATOON_FOLLOWING,
                           EudmLonAction::BORROW)) {
        simulate_future(&future);
      }
    }

    // Phase 2: simulate the remaining futures in the original order.
    // The platoon-conservative action sequences use the virtual obstacle.
    for (auto& future : futures_) {
      if (IsLatLonSequence(future.action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE)) continue;
      if (IsLatLonSequence(future.action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::BORROW)) continue;
      // platoon-moderate / lanekeeping-moderate / platoon-borrow 任一队列推演成功时，
      // 跟车/保持车道/借道方案已可用，lanekeeping 的 conservative/aggressive 队列不再
      // 推演；置成 inf 让下面按 cost 收集 simulated_futures 的循环直接把它剔除。
      if ((platoon_moderate_ok_ || lanekeeping_moderate_ok || platoon_borrow_ok) &&
          (IsLatLonSequence(future.action_sequence(), EudmLatAction::LANE_KEEPING, EudmLonAction::CONSERVATIVE) ||
           IsLatLonSequence(future.action_sequence(), EudmLatAction::LANE_KEEPING, EudmLonAction::AGGRESSIVE))) {
        future.set_cost(std::numeric_limits<double>::infinity());
        continue;
      }
      simulate_future(&future);
    }
  } else {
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
  // Always generate a default backup future: deceleration-to-stop along the platoon leader's reference line with
  // max jerk and deceleration.
  GenerateBackupFuture(frame);
  const double t_backup = pnc::Time::WallNowInSeconds();

  AINFO << "[EUDM/ForwardSim] ClosedLoopSimulate timing: init=" << (t_init - t_start) * 1000.0 << "ms construct="
        << (t_construct - t_init) * 1000.0 << "ms simulate=" << (t_simulate - t_construct) * 1000.0 << "ms (futures="
        << futures_.size() << ")" << " update=" << (t_update - t_simulate) * 1000.0 << "ms backup="
        << (t_backup - t_update) * 1000.0 << "ms total=" << (t_backup - t_start) * 1000.0 << "ms";

  return true;
}

bool ForwardSimulation::SimulationInit(Frame* const frame) {
  CleanTruckTrailerBindings(frame);
  const auto& pnc_start = frame->planning_start_point();
  wheel_base_ = pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  plannig_start_point_.mutable_path_point()->CopyFrom(pnc_start.path_point());
  plannig_start_point_.set_v(pnc_start.v());
  plannig_start_point_.set_is_lead(false);
  plannig_start_point_.set_a(pnc_start.a());
  plannig_start_point_.set_relative_time(pnc_start.relative_time());
  plannig_start_point_.set_delta(std::atan(pnc_start.path_point().kappa() * wheel_base_));
  safety_checker_ptr_ = std::make_unique<SafetyChecker>(config_.safety_checker_config(), frame);
  lead_precomputed_ = false;
  lead_precomputed_step_index_ = 0;
  last_leading_s_ = std::numeric_limits<double>::max();
  cut_in_active_ = false;
  cut_in_duration_ = 0.0;
  leading_vehicle_faster_ = false;
  pedestrian_ahead_ = false;
  lat_track_offset_ = 0.0;
  merge_away_excluded_ = false;
  borrow_target_ = nullptr;
  // Reset the per-lateral-behavior first-step processed flags so that each lateral behavior runs the if
  // (ego_trajectory_size() == 1) logic at most once in this planning cycle.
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
    const double ego_heading = frame->planning_start_point().path_point().theta();

    // Condition 1: lead vehicle heading diff > 80 deg AND speed < 5 m/s
    if (LeadVehicle::Instance()->is_valided() && ego_v < 5.0) {
      const double lead_heading = LeadVehicle::Instance()->current_path_point().theta();
      const double heading_diff = std::fabs(pnc::NormalizeAngle(ego_heading - lead_heading));
      if (heading_diff > 70.0 * M_PI / 180.0) {
        should_lock = true;
      }
    }

    // Condition 2: curvature radius < 100 m AND speed < 5 m/s
    if (!should_lock && ego_v < 5.0) {
      const double kappa = frame->planning_start_point().path_point().kappa();
      const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon ? 1.0 / std::abs(kappa) : std::numeric_limits<double>::max();
      if (turn_radius < 50.0) { should_lock = true; }
    }

    if (should_lock) {
      sharp_turn_active_ = true;
      sharp_turn_recovery_counter_ = 0;
      if (FLAGS_enable_eudm_debug_print) { AINFO << "[EUDM/ForwardSim] SharpTurn: LOCKED"; }
    }
    return;
  }

  // === Recovery ===
  constexpr double kRecoveryHeadingThreshold = 10.0 * M_PI / 180.0;  // 15 deg
  constexpr double kRecoveryLateralDist = 0.4;  // m
  constexpr int kRecoveryFrames = 10;

  double heading_error = std::numeric_limits<double>::max();
  if (LeadVehicle::Instance()->is_valided()) {
    const double ego_heading = frame->planning_start_point().path_point().theta();
    const double lead_heading = LeadVehicle::Instance()->current_path_point().theta();
    heading_error = std::fabs(pnc::NormalizeAngle(ego_heading - lead_heading));
  }

  double ego_l_dist = std::numeric_limits<double>::max();
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  if (platoon_ref_line != nullptr) {
    pnc::SLPoint ego_sl;
    pnc::Vec2d ego_xy(frame->planning_start_point().path_point().x(), frame->planning_start_point().path_point().y());
    if (platoon_ref_line->reference_line().XYToSL(ego_xy, &ego_sl)) { ego_l_dist = std::fabs(ego_sl.l()); }
  }

  if (heading_error < kRecoveryHeadingThreshold && ego_l_dist < kRecoveryLateralDist) {
    ++sharp_turn_recovery_counter_;
  } else { sharp_turn_recovery_counter_ = 0; }

  if (sharp_turn_recovery_counter_ >= kRecoveryFrames) {
    sharp_turn_active_ = false;
    sharp_turn_recovery_counter_ = 0;
    if (FLAGS_enable_eudm_debug_print) { AINFO << "[EUDM/ForwardSim] SharpTurn: UNLOCKED"; }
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
          AINFO << "[EUDM/ForwardSim] ConstructFutures: pair id=" << id << " main_lat="
                << EudmLatAction_Name(action_sequence.main_lat_action()) << " scenario_label="
                << EudmLatAction_Name(key_scenario.ego_policy_label()) << " actions=[" << actions_str << "]";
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

  // Clean up stale lay1-first-step records for lateral behaviors absent from this frame's
  // action sequences, so a reappearing behavior does not falsely trigger a first-step cut-in.
  {
    std::vector<int> stale_lat_keys;
    // Collect all lat keys recorded across the per-behavior maps.
    std::vector<int> recorded_keys;
    recorded_keys.reserve(last_lay1_first_step_leading_id_.size() + first_step_cut_in_active_.size() + first_step_cut_in_duration_.size());
    for (const auto& kv : last_lay1_first_step_leading_id_) { recorded_keys.push_back(kv.first); }
    for (const auto& kv : first_step_cut_in_active_) { recorded_keys.push_back(kv.first); }
    for (const auto& kv : first_step_cut_in_duration_) { recorded_keys.push_back(kv.first); }
    std::sort(recorded_keys.begin(), recorded_keys.end());
    recorded_keys.erase(std::unique(recorded_keys.begin(), recorded_keys.end()), recorded_keys.end());
    for (const int lat_key : recorded_keys) {
      bool present = false;
      for (const auto& action_sequence : frame->eudm_data()->action_sequences()) {
        if (action_sequence.dcp_actions_size() > 1 && static_cast<int>(action_sequence.dcp_actions(1).lat_action()) == lat_key) {
          present = true;
          break;
        }
      }
      if (!present) { stale_lat_keys.push_back(lat_key); }
    }
    for (const int lat_key : stale_lat_keys) {
      last_lay1_first_step_leading_id_.erase(lat_key);
      last_lay1_first_step_leading_s_.erase(lat_key);
      first_step_cut_in_active_.erase(lat_key);
      first_step_cut_in_duration_.erase(lat_key);
    }
    // Print the remaining elements of last_lay1_first_step_leading_id_ (keyed by lateral behavior) after the stale
    // cleanup.
    for (const auto& kv : last_lay1_first_step_leading_id_) {
      const double prev_s = last_lay1_first_step_leading_s_[kv.first];
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] ConstructFutures: last_lay1_leading_id["
              << EudmLatAction_Name(static_cast<EudmLatAction>(kv.first)) << "]=" << kv.second << " s=" << prev_s;
      }
    }
  }

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] ConstructFutures: action_sequences=" << frame->eudm_data()->action_sequences_size()
          << " key_scenarios=" << frame->eudm_data()->key_scenarios_size() << " futures=" << futures_.size();
  }

  return !futures_.empty();
}

bool ForwardSimulation::PrepareSimScenario(Frame* const frame, EudmScenario* const scenario) {
  scenario->clear_ego_trajectory();
  scenario->add_ego_trajectory()->CopyFrom(plannig_start_point_);

  obstacle_groups_.clear();
  lead_vehicle_target_lane_id_.clear();
  for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
    KeyObstacle* obst = scenario->mutable_key_obstacles(i);
    const auto& perception_obst = obst->obstacle();
    // Save prediction trajectory before clearing
    std::vector<CandidateTrajectoryPoint> pred_traj;
    for (const auto& tp : obst->trajectory()) {
      pred_traj.push_back(tp);
    }

    obst->clear_trajectory();
    bool is_lead_obstacle = (LeadVehicle::Instance()->is_valided() &&
                             obst->id() == LeadVehicle::Instance()->obstacle_ptr()->id());
    if (is_lead_obstacle) {
      // Record the lead vehicle obstacle's target lane id.
      lead_vehicle_target_lane_id_ = obst->target_lane_id();
    }
    CandidateTrajectoryPoint ct;

    // 感知位置是规划时刻 t=0 的，推演从拼接起点时刻开始，按预测挪过去。 领航车、带 V2V 的目标和静止目标不挪。
    double init_x = perception_obst.position().x();
    double init_y = perception_obst.position().y();
    if (FLAGS_enable_obstacle_time_alignment && !is_lead_obstacle && perception_obst.message_source() == 0 &&
        std::hypot(perception_obst.velocity().x(), perception_obst.velocity().y()) >= 0.5) {
      PredictionXYAt(pred_traj, plannig_start_point_.relative_time(), &init_x, &init_y);
    }
    auto* pp = ct.mutable_path_point();
    pp->set_x(init_x);
    pp->set_y(init_y);
    // 感知 heading 存在 180° 歧义（小目标朝向翻转/倒行等）：用 pred_traj 前两个点的位置差分推初始航向
    // （同 PurePursuit 由点序取横向基准的做法），与感知 heading 相差 >50° 时改用预测推得航向。
    // 前两点间距 <0.5m 视为方向不可信（静止退化预测的重复点），维持感知 heading。
    // 静止目标不进此逻辑：其预测轨迹多为退化重复点，由位置差分推航向不可信。
    double init_theta = perception_obst.heading();
    const auto static_it = obs_is_static_.find(obst->id());
    const bool obst_is_static = (static_it != obs_is_static_.end() && static_it->second);
    if (!obst_is_static && pred_traj.size() >= 2) {
      const auto& pred_p0 = pred_traj[0].path_point();
      const auto& pred_p1 = pred_traj[1].path_point();
      const double pred_dx = pred_p1.x() - pred_p0.x();
      const double pred_dy = pred_p1.y() - pred_p0.y();
      if (std::hypot(pred_dx, pred_dy) > 0.5) {
        const double pred_theta = std::atan2(pred_dy, pred_dx);
        if (std::fabs(pnc::NormalizeAngle(perception_obst.heading() - pred_theta)) > 50.0 * M_PI / 180.0) {
          init_theta = pred_theta;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] OBST_HEADING_FLIP obs=" << obst->id()
                  << " perc_heading=" << perception_obst.heading() << " pred_heading=" << pred_theta;
          }
        }
      }
    }
    pp->set_theta(init_theta);
    ct.set_is_lead(false);
    ct.set_v(std::hypot(perception_obst.velocity().x(), perception_obst.velocity().y()));
    ct.set_a(perception_obst.acceleration().x() * std::cos(perception_obst.heading()) +
             perception_obst.acceleration().y() * std::sin(perception_obst.heading()));
    ct.set_relative_time(plannig_start_point_.relative_time());
    pp->set_s(0.0);
    ct.set_delta(0.0);

    obst->add_trajectory()->CopyFrom(ct);

    pnc::Box2d bounding_box(init_x, init_y, perception_obst.heading(), perception_obst.length(), perception_obst.width());

    for (const auto& ref_line_info : frame->GetReferenceLineInfos()) {
      if (ref_line_info->reference_line().id() != obst->target_lane_id()) continue;
      SLBoundary sl_boundary;
      if (!ref_line_info->reference_line().GetSLBoundary(bounding_box, &sl_boundary)) break;

      obstacle_groups_[obst->target_lane_id()].emplace_back(ObstacleInfo(obst->id(), sl_boundary, bounding_box, false,
                       perception_obst.length(), perception_obst.width(), WheelBaseEstimation(perception_obst.length()), ct,
                       (LeadVehicle::Instance()->is_valided() && obst->id() == LeadVehicle::Instance()->obstacle_ptr()->id()),
                       pred_traj, perception_obst.sub_type()));
      obstacle_groups_[obst->target_lane_id()].back().init_sl_boundary = sl_boundary;
      obstacle_groups_[obst->target_lane_id()].back().init_box = bounding_box;
      obstacle_groups_[obst->target_lane_id()].back().is_static = (obs_is_static_[obst->id()] || ct.v() < 0.1) ||
          perception_obst.sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
          perception_obst.sub_type() == pnc::PerceptionObstacle::ST_OTHER_CONE;
      if (is_lead_obstacle && LeadVehicle::Instance()->is_trailer_valided() &&
          LeadVehicle::Instance()->trailer_obstacle_ptr() != nullptr) {
        auto& lead_info = obstacle_groups_[obst->target_lane_id()].back();
        lead_info.has_trailer = true;
        lead_info.trailer_box = LeadVehicle::Instance()->trailer_obstacle_ptr()->bounding_box();
      }
      // 已永久绑定：构建时直接恢复配对标志。
      const auto bound_it = g_truck_trailer_pair_bindings.find(obst->id());
      if (bound_it != g_truck_trailer_pair_bindings.end() && bound_it->second.success_count >= 2) {
        auto& new_obs = obstacle_groups_[obst->target_lane_id()].back();
        new_obs.is_truck_trailer_pair = true;
        new_obs.truck_trailer_leading_id = bound_it->second.leading_id;
      }
      break;
    }
  }
  SortObstaclesOnEachLane();
  // Add ego to the nearest reference line group (excluding the following/path trajectory reference line, e.g.
  // 9999), so that obstacle_groups_ indexed by the ego's nearest lane contains the ego.
  const auto& ego_pt = plannig_start_point_;
  pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
          : pnc::TruckHelper::TractorBox(ego_pt.path_point());
  std::string ego_lane_id = FindEgoLaneId(frame, pnc::Vec2d(ego_pt.path_point().x(), ego_pt.path_point().y()));
  if (ego_lane_id.empty() && LeadVehicle::Instance()->is_valided()) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) { ego_lane_id = platoon_ref_line->reference_line().id(); }
  }
  auto ego_nearest_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
  if (ego_nearest_ref_line != nullptr) {
    SLBoundary ego_sl_boundary;
    if (ego_nearest_ref_line->reference_line().GetSLBoundary(ego_box, &ego_sl_boundary)) {
      obstacle_groups_[ego_nearest_ref_line->reference_line().id()].emplace_back(
              ObstacleInfo("ego", ego_sl_boundary, ego_box, true,
                           pnc::TruckConfigProvider::GetConfig().tractor_config().length(),
                           pnc::TruckConfigProvider::GetConfig().tractor_config().width(),
                           pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base(), ego_pt));
      obstacle_groups_[ego_nearest_ref_line->reference_line().id()].back().init_sl_boundary = ego_sl_boundary;
      obstacle_groups_[ego_nearest_ref_line->reference_line().id()].back().init_box = ego_box;
    }
  }
  lead_precomputed_step_index_ = 0;
  if (!lead_precomputed_ && LeadVehicle::Instance()->is_valided()) {
    if (FLAGS_enable_eudm_debug_print) { AINFO << "[EUDM/ForwardSim] lead_precomputed_ true"; }
    PrecomputeLeadVehicle(frame, scenario);
    lead_precomputed_ = true;
  }
  return true;
}

bool ForwardSimulation::SimulateOneFuture(Frame* const frame, Future* const future) {
  pedestrian_ahead_ = false;
  lat_track_offset_ = 0.0;
  merge_away_excluded_ = false;
  braking_comfort_ = false;
  cut_in_active_ = false;
  cut_in_duration_ = 0.0;
  leading_vehicle_faster_ = false;
  last_leading_id_.clear();
  last_leading_s_ = std::numeric_limits<double>::max();
  // 整个动作序列（第 1 层起，第 0 层是正在执行的动作）仿真结束时的相对时刻，供追及门控换算剩余仿真时间。
  {
    double total_duration = 0.0;
    for (int ai = 1; ai < future->action_sequence().dcp_actions_size(); ++ai) {
      total_duration += future->action_sequence().dcp_actions(ai).during_time();
    }
    sim_horizon_end_time_ = plannig_start_point_.relative_time() + total_duration;
  }
  for (int i = 0; i < future->realized_scenarios_size(); ++i) {
    EudmScenario* scenario = future->mutable_realized_scenarios(i);

    PrepareSimScenario(frame, scenario);
    // Log prediction trajectories (EUDM_PRED) for the first future only, since prediction_traj is identical across
    // all futures. Used by plot_obstacle_comparison.py to compare with EUDM_TRAJ.
    if (FLAGS_enable_eudm_debug_print) {
      if (future->id() == 0) {
        for (const auto& kv : obstacle_groups_) {
          for (const auto& obs : kv.second) {
            if (obs.is_ego || obs.prediction_traj.empty()) continue;
            for (const auto& pt : obs.prediction_traj) {
              AINFO << "[EUDM/ForwardSim] EUDM_PRED " << obs.obst_id << " " << pt.path_point().x() << " "
                    << pt.path_point().y() << " " << pt.path_point().theta() << " " << pt.v() << " "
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
        AINFO << "[EUDM/ForwardSim] CurDcp: action_sequence=[" << actions_str << "]";
      }
    }

    // 动作序列含 BORROW（借道）时，先做借道前置门控并准备借道轨迹：
    // PrepareBorrowTargetAndPath 封装了原 EgoAgentForwardSimForBorrow 内差异
    // 7/6/5/9/8/11 的门控逻辑，每个 scenario 检查一次，失败则本 future 直接
    // 判无效；通过后 borrow_target_id_/borrow_path_ 供各仿真步使用。
    const bool has_borrow_action = HasBorrowAction(future->action_sequence());
    if (has_borrow_action) {
      if (!PrepareBorrowTargetAndPath(frame)) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] SimulateOneFuture: borrow gate failed, "
                << "future id=" << future->id() << " marked invalid";
        }
        return false;
      }
    }

    std::vector<std::string> front_continue_skip_ids;
    // For the platoon-moderate action sequence, record any collision so that a virtual obstacle can be built for the
    // platoon-conservative sequences.
    const bool record_platoon_collision = FLAGS_enable_platoon_collision_virtual_obstacle &&
        IsLatLonSequence(future->action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE);
    for (int ai = 1; ai < future->action_sequence().dcp_actions_size(); ++ai) {
      const auto& action = future->action_sequence().dcp_actions(ai);
      std::vector<double> dt_steps;
      GetSimTimeSteps(action, &dt_steps);
      if (!PropagateOneAction(dt_steps, frame, action, scenario, &front_continue_skip_ids, 
                              record_platoon_collision, ai)) return false;
    }
  }

  return true;
}


bool ForwardSimulation::CanMergeAwayStaticLeading(
    const CandidateTrajectoryPoint& initial_point, const ObstacleInfo* obs,
    const std::vector<pnc::PathPoint>* path_ptr) const {
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] CanMergeAwayStaticLeading= 1";
  }
  if (obs == nullptr) return false;
  if (obs->sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN) return false;
  const double v0 = initial_point.v();
  if (v0 >= 10.0) return false;  // 仅自车速度 < 10m/s 时启用
  if (LeadVehicle::Instance()->is_valided() && LeadVehicle::Instance()->obstacle_ptr() != nullptr &&
      obs->obst_id == LeadVehicle::Instance()->obstacle_ptr()->id()) return false;  // 领航永不忽略
  const pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                                  ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
                                  : pnc::TruckHelper::TractorBox(initial_point.path_point());
  const double ch = std::cos(ego_box.heading());
  const double sh = std::sin(ego_box.heading());
  double lmin = std::numeric_limits<double>::max();
  double lmax = -std::numeric_limits<double>::max();
  // 障碍沿自车前进方向的最远突出量(用于探针覆盖里程估计)。不使用参考线上的
  // 投影距离差:那是沿参考线的投影,自车与目标车横向错开时可能为负,不能
  // 作为覆盖里程/判别的依据。
  double lon_ahead_max = -std::numeric_limits<double>::max();
  for (const auto& pt : obs->bounding_box.corners()) {
    const double lat = -(pt.x() - ego_box.center().x()) * sh + (pt.y() - ego_box.center().y()) * ch;
    lmin = std::min(lmin, lat);
    lmax = std::max(lmax, lat);
    const double lon = (pt.x() - ego_box.center().x()) * ch + (pt.y() - ego_box.center().y()) * sh;
    lon_ahead_max = std::max(lon_ahead_max, lon);
  }
  const double half_w = ego_box.width() * 0.5;
  const double ov = std::max(0.0, std::min(half_w, lmax) - std::max(-half_w, lmin));
  // 横向需脱离量:当前横向重叠宽度 + 判据裕度(仅用于调试/覆盖里程估计)。
  const double dy_req = ov + 0.3;
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] CanMergeAwayStaticLeading= 2";
  }
  // 期望路径扫掠检验:PP 沿 path_ptr 跟踪,路径上任一自车位姿与障碍 box 的净距
  // 小于 margin 即判不可绕(静止障碍下碰撞仅取决于路径几何,时间变量消去)。
  // path_ptr 由 ApplyGapBasedPlanning 生成,已含实际横移形状与曲率限制。
  if (path_ptr == nullptr || path_ptr->size() < 2) return false;
  const std::vector<pnc::PathPoint>& path = *path_ptr;

  // 路径弧长表 + 路径曲率(用航向差/弧长差估计,与 PathPoint::theta 一致)。
  std::vector<double> sacc(path.size(), 0.0);
  for (size_t i = 1; i < path.size(); ++i) {
    sacc[i] = sacc[i - 1] + std::hypot(path[i].x() - path[i - 1].x(),
                                       path[i].y() - path[i - 1].y());
  }
  auto path_kappa = [&](const size_t idx) {
    const size_t i0 = (idx == 0) ? 0 : idx - 1;
    const size_t i1 = std::min(idx + 1, path.size() - 1);
    const double ds = sacc[i1] - sacc[i0];
    if (ds <= pnc::kMathEpsilon) return 0.0;
    return pnc::NormalizeAngle(path[i1].theta() - path[i0].theta()) / ds;
  };

  // 探针推演:与真实推演(PropagateOneStep -> PurePursuitController +
  // VehicleModel)同源的控制律,保证"预迭代轨迹"尽量贴近后续真实轨迹:
  //   lookahead = ratio*v + min  (取 config_.pp_params(),与真实推演同一份配置;
  //                              原实现写死 3v/20,与配置 1.5v/10 不一致)
  //   delta     = atan(wb*k_ref) + atan((2*wb*sin(alpha-alpha_ref)) / d_look)
  //               k_ref 为路径在投影点的曲率(前馈,去掉纯追踪的稳态内偏),
  //               d_look 为到前视点的真实距离(原实现用标称 la 作分母)
  //   theta    += v*tan(delta)/wb*dt   (运动学自行车,原实现直接积分曲率,
  //                                      隐含无穷大转向速率)
  // delta 限幅到车轮最大转角(tractor_config.max_steer_angle/steer_ratio)。
  const PurePursuitConfigs& pp = config_.pp_params();
  const pnc::TruckConfig& truck_config = pnc::TruckConfigProvider::GetConfig();
  const double wb = wheel_base_ > pnc::kMathEpsilon
                        ? wheel_base_
                        : truck_config.tractor_config().wheel_base();
  const double steer_ratio = truck_config.tractor_config().steer_ratio();
  const double kMaxDelta =
      (steer_ratio > pnc::kMathEpsilon)
          ? std::min(0.7, truck_config.tractor_config().max_steer_angle() /
                              steer_ratio * M_PI / 180.0)
          : 0.63;
  constexpr double kProbeMargin = 0.2;  // 自车 box 与障碍 box 的最小要求净距 (m)
  const double v_probe = std::max(v0, 1.0);  // 静止起步工况同样能得出有效扫掠
  const double dt_p = 0.2;                   // 与真实仿真同粒度(sim_time_step)

  // 覆盖里程:必须越过静止障碍(障碍沿自车前进方向的最远突出量 + 自车自身长度),
  // 否则探针"看不到"障碍会把冲突漏判成可绕。原实现固定 6s * 1m/s = 6m,远小于
  // 13.5m 的组合车与约 20m 的变道里程,障碍较远时全部漏判。这里按几何里程收敛
  // 并留 45m 上限。注意不使用参考线上的投影距离差(横向错开时可能为负)。
  const double s_cover = std::min(sacc.back() + 2.0,
                                  std::max(12.0, std::max(0.0, lon_ahead_max) + ego_box.length()));
  const int max_steps = std::min(400, static_cast<int>(s_cover / (v_probe * dt_p)) + 8);

  auto proj_pts = [](const std::vector<pnc::Vec2d>& pts, double ux, double uy, double* lo, double* hi) {
    *lo = std::numeric_limits<double>::max();
    *hi = -std::numeric_limits<double>::max();
    for (const auto& p : pts) {
      const double q = p.x() * ux + p.y() * uy;
      *lo = std::min(*lo, q);
      *hi = std::max(*hi, q);
    }
  };
  const double hl = ego_box.length() * 0.5, hw = ego_box.width() * 0.5;
  const double th0 = initial_point.path_point().theta();
  const pnc::Vec2d ref0(initial_point.path_point().x(), initial_point.path_point().y());
  const pnc::Vec2d off0 = ego_box.center() - ref0;  // 参考点(后轴心)->组合 box 中心
  const std::vector<pnc::Vec2d>& oc = obs->bounding_box.corners();
  const double ob_h = obs->bounding_box.heading();
  const bool probe_log = FLAGS_enable_eudm_debug_print;
  double x = ref0.x(), y = ref0.y(), th = th0, s_e = 0.0;
  size_t j = 0;   // 前视点索引
  size_t j0 = 0;  // 投影点索引(基线,前馈/alpha_ref 用)
  bool mergeable = true;
  double min_gap = std::numeric_limits<double>::max();
  for (int st = 0; st < max_steps && mergeable; ++st) {
    const double la = std::max(pp.lookahead_dist_ratio() * v_probe,
                               pp.min_lookahead_dist());
    while (j0 + 1 < path.size() && sacc[j0 + 1] < s_e) ++j0;
    j = std::max(j, j0);
    while (j + 1 < path.size() && sacc[j + 1] < s_e + la) ++j;
    const double dxp = path[j].x() - x;
    const double dyp = path[j].y() - y;
    const double d_look = std::hypot(dxp, dyp);
    const double alpha = std::atan2(dyp, dxp) - th;
    const double alpha_ref =
        std::atan2(path[j].y() - path[j0].y(), path[j].x() - path[j0].x()) - path[j0].theta();
    const double k_ref = path_kappa(j0);
    double delta = std::atan(wb * k_ref);
    if (d_look > pnc::kMathEpsilon) {
      delta += std::atan2(2.0 * wb * std::sin(alpha - alpha_ref), d_look);
    }
    delta = pnc::Clamp(delta, -kMaxDelta, kMaxDelta);
    th += v_probe * std::tan(delta) / wb * dt_p;
    x += v_probe * std::cos(th) * dt_p;
    y += v_probe * std::sin(th) * dt_p;
    s_e += v_probe * dt_p;
    const double ca = std::cos(th - th0), sa = std::sin(th - th0);
    const double cx = x + off0.x() * ca - off0.y() * sa;
    const double cy = y + off0.x() * sa + off0.y() * ca;
    const double cc = std::cos(th), sst = std::sin(th);
    std::vector<pnc::Vec2d> ec;
    ec.reserve(4);
    for (int q = 0; q < 4; ++q) {
      const double sl = (q < 2) ? hl : -hl, sw = (q % 2 == 0) ? hw : -hw;
      ec.emplace_back(cx + sl * cc - sw * sst, cy + sl * sst + sw * cc);
    }
    // SAT(带裕度):任一分离轴上净距 >= kProbeMargin 即认为安全;四轴都没有该
    // 净距则判为冲突。注意原实现是"四轴侵入深度都 >0.2 才算碰撞",等价于把
    // 0.2m 以内的间隙也当成安全,对 13.5m 的组合车过于乐观。
    bool separated = false;
    for (int ax = 0; ax < 4 && !separated; ++ax) {
      const double base = (ax < 2) ? th : ob_h;
      const double ux = (ax % 2 == 0) ? std::cos(base) : -std::sin(base);
      const double uy = (ax % 2 == 0) ? std::sin(base) : std::cos(base);
      double alo, ahi, blo, bhi;
      proj_pts(ec, ux, uy, &alo, &ahi);
      proj_pts(oc, ux, uy, &blo, &bhi);
      const double gap = std::max(alo - bhi, blo - ahi);
      min_gap = std::min(min_gap, gap);
      separated = gap >= kProbeMargin;
    }
    if (!separated) { mergeable = false; break; }
    if (probe_log) {
      AINFO << "[EUDM/ForwardSim] STATIC_MERGE_PROBE " << x << " " << y << " "
            << th << " " << s_e << " " << delta;
    }
    if (s_e > s_cover) break;  // 已覆盖所需里程,检验完成
  }

  if (mergeable && FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] STATIC_LEADING_MERGE_AWAY obs=" << obs->obst_id
          << " dy_req=" << dy_req << " probe_s=" << s_e
          << " min_gap=" << min_gap << " v0=" << v0;
  }
  return mergeable;
}

void ForwardSimulation::GetSimTimeSteps(const DcpAction& action, std::vector<double>* const dt_steps) {
  double time_step = config_.sim_time_step();
  double time_total = action.during_time();
  int num = static_cast<int>(std::floor(time_total / time_step));
  double dt_remain = time_total - num * time_step;
  std::vector<double> steps(num, time_step);
  if (dt_remain > pnc::kMathEpsilon) { steps.emplace_back(dt_remain); }
  *dt_steps = steps;
}

// 刹车行程取 [0, collide-1] 全窗口（非本动作窗口），使动作衔接帧才首次可见的重叠也能参与让行假定。
// ego/障碍轨迹按仿真步索引时间对齐，这里只重排几何位置/v/a，不改 relative_time 与数组长度。
bool ForwardSimulation::RewriteObstacleYieldTrajectory(EudmScenario* const scenario, const int obst_index,
                                                       const int base_index, const int collide_index,
                                                       std::string* const reject_reason) {
  constexpr double kMaxYieldDecel = 1.0;  // m/s^2
  auto reject = [&](const std::string& why) {
    if (reject_reason != nullptr) *reject_reason = why;
    return false;
  };
  if (scenario == nullptr || obst_index < 0 || obst_index >= scenario->key_obstacles_size()) {
    return reject("bad_obst_index");
  }
  auto* traj = scenario->mutable_key_obstacles(obst_index)->mutable_trajectory();
  const int n = static_cast<int>(traj->size());
  const int stop_index = collide_index - 1;
  if (base_index < 0 || stop_index <= base_index || stop_index >= n) {
    return reject("collide_too_early_or_out_of_range");
  }
  const double v0 = (*traj)[base_index].v();
  if (v0 < 0.1) {
    return reject("nearly_stopped");
  }
  // 原几何快照 + 累积弧长表。改写循环会就地覆盖 traj 中 k>=base+1 的点，插值必须读改写前的路径，
  // 否则会读到已被覆盖的点导致几何漂移。
  const size_t path_size = static_cast<size_t>(stop_index - base_index) + 1;
  std::vector<pnc::PathPoint> path_pts(path_size);
  for (int k = base_index; k <= stop_index; ++k) {
    path_pts[k - base_index] = (*traj)[k].path_point();
  }
  std::vector<double> arc(path_size, 0.0);
  for (size_t m = 1; m < path_size; ++m) {
    arc[m] = arc[m - 1] + std::hypot(path_pts[m].x() - path_pts[m - 1].x(),
                                     path_pts[m].y() - path_pts[m - 1].y());
  }
  const double dist = arc.back();
  if (dist < 0.5) {
    return reject("no_braking_room");
  }
  const double a_req = -(v0 * v0) / (2.0 * dist);
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] SOCIAL_YIELD_CALC obs="
          << scenario->key_obstacles(obst_index).id() << " v0=" << v0 << " dist=" << dist
          << " a_req=" << a_req << " limit=" << -kMaxYieldDecel;
  }
  if (a_req < -kMaxYieldDecel) {
    return reject("harsh_decel a_req=" + std::to_string(a_req));
  }
  // 轨迹统一按 -kMaxYieldDecel 匀减速生成（而非反算的 a_req）：刹停距离 v0²/2 <= dist，
  // 障碍会更早停在碰前帧后方的路径点上，让行假定更保守。
  const double a_gen = -kMaxYieldDecel;
  const double dist_stop = std::min(v0 * v0 / (2.0 * kMaxYieldDecel), dist);
  const double t_base = (*traj)[base_index].relative_time();
  const double t_stop = v0 / kMaxYieldDecel;
  for (int k = base_index + 1; k < n; ++k) {
    const double dt = (*traj)[k].relative_time() - t_base;
    const bool moving = dt < t_stop;
    const double s = moving ? std::min(v0 * dt + 0.5 * a_gen * dt * dt, dist_stop) : dist_stop;
    const double v = moving ? std::max(0.0, v0 + a_gen * dt) : 0.0;
    int seg = 0;
    while (seg + 1 < static_cast<int>(arc.size()) && arc[seg + 1] < s) {
      ++seg;
    }
    const double seg_len = arc[seg + 1] - arc[seg];
    const double alpha = seg_len > pnc::kMathEpsilon ? (s - arc[seg]) / seg_len : 0.0;
    const auto& p0 = path_pts[seg];
    const auto& p1 = path_pts[seg + 1];
    auto* pt = traj->Mutable(k);
    pt->mutable_path_point()->set_x(p0.x() + alpha * (p1.x() - p0.x()));
    pt->mutable_path_point()->set_y(p0.y() + alpha * (p1.y() - p0.y()));
    if (seg_len > pnc::kMathEpsilon) {
      pt->mutable_path_point()->set_theta(std::atan2(p1.y() - p0.y(), p1.x() - p0.x()));
    }
    pt->mutable_path_point()->set_s(p0.s() + (s - arc[seg]));
    pt->set_v(v);
    pt->set_a(moving ? a_gen : 0.0);
  }
  return true;
}

bool ForwardSimulation::PropagateOneAction(std::vector<double>& dt_steps, Frame* const frame, const DcpAction& action,
                                           EudmScenario* const scenario,
                                           std::vector<std::string>* front_continue_skip_ids,
                                           bool record_platoon_collision, int action_layer) {
  const bool is_lane_change = (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
                               action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT);
  if (scenario->ego_trajectory_size() < 1) return false;
  auto ego_target_ref_line = GetTargetRefLine(action, frame);
  if (ego_target_ref_line == nullptr) return false;

  // Find the gap front/rear vehicles once per action.
  std::string gap_front_id;
  std::string gap_rear_id;
  std::string gap_target_lane_id;
  double gap_pressure = 0.0;  // 断头/静止车压力：每动作算一次，本动作内各仿真步复用。
  FindGapVehicles(frame, scenario, action, &gap_front_id, &gap_rear_id, &gap_target_lane_id, &gap_pressure, action_layer);

  IdmConfigs ego_idm_params;
  PurePursuitConfigs ego_pp_params;
  SetEgoSimulationParams(scenario, action, &ego_idm_params, &ego_pp_params);
  int start_index = scenario->ego_trajectory_size();
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateOneAction: lat=" << EudmLatAction_Name(action.lat_action())
          << " lon=" << EudmLonAction_Name(action.lon_action()) << " start_index=" << start_index;
  }

  // BORROW（借道）动作序列走专用的 EgoAgentForwardSimForBorrow，
  // 其余动作照旧走 EgoAgentForwardSimOneStep。
  const bool borrow_lon = action.lon_action() == EudmLonAction::BORROW;

  for (size_t i = 0; i < dt_steps.size(); ++i) {
    std::string ego_leading_id;
    std::string ego_second_leading_id;
    const bool ego_step_ok =
          borrow_lon
              ? EgoAgentForwardSimForBorrow(
                    dt_steps[i], frame, ego_idm_params, ego_pp_params,
                    ego_target_ref_line, action, scenario, gap_front_id,
                    gap_rear_id, gap_target_lane_id, &ego_leading_id)
              : EgoAgentForwardSimOneStep(dt_steps[i], frame, ego_idm_params, ego_pp_params,
                                     ego_target_ref_line, action, scenario, gap_front_id,
                                     gap_rear_id, gap_target_lane_id, gap_pressure, &ego_leading_id,
                                     &ego_second_leading_id);
      if (!ego_step_ok) return false;
      // 记录本 future 第一步（动作层 1 的第 0 步）算出的前车目标。
      // 只记录 platoon-moderate 队列：该队列的动作层 1..N-1 均为
      // PLATOON_FOLLOWING/MODERATE，层 0（正在执行的动作）不在本循环内。
      if (action_layer == 1 && i == 0 &&
          action.lat_action() == EudmLatAction::PLATOON_FOLLOWING &&
          action.lon_action() == EudmLonAction::MODERATE) {
        platoon_moderate_leading_id_ = ego_leading_id;
      }
      if (!OtherAgentsForwardSimOneStep(dt_steps[i], frame, scenario, ego_leading_id, gap_rear_id,
                                        ego_second_leading_id)) {
          if (FLAGS_enable_eudm_debug_print) { ADEBUG << "other agents forward simulation one step failed"; }
        return false;
      }
    // Insert ego into nearest reference line's obstacle group
    InsertEgoToObstGroups(frame, scenario);
    SortObstaclesOnEachLane();
  }
  int end_index = scenario->ego_trajectory_size() - 1;
  // DCP 树中所有动作序列都是 platoon 行为且当前横向行为是 PLATOON_FOLLOWING 时，
  // 置位让 StrictSafetyCheck 内部忽略最后 0.5s 的碰撞。
  bool skip_last_half_second = all_sequences_platoon_ &&
                               action.lat_action() == EudmLatAction::PLATOON_FOLLOWING;
  std::vector<SafetyCollisionHit> collision_hits;
  // Overlaps beyond a social vehicle's predicted path (extrapolated part) are not hard collisions.
  // The lead vehicle and obstacles without prediction are checked as before.
  std::unordered_map<std::string, double> pred_path_lengths;
  for (const auto& group : obstacle_groups_) {
    for (const auto& obs : group.second) {
      if (!obs.is_ego && !obs.is_lead_vehicle && obs.pred_path_length > 0.0) {
        pred_path_lengths[obs.obst_id] = obs.pred_path_length;
      }
    }
  }
  // 挂车与车头刚性连接、速度一致：挂车自身预测常缺尾或偏短，配对(车头-挂车)时改用配对车头的预测长度。
  for (const auto& group : obstacle_groups_) {
    for (const auto& obs : group.second) {
      if (!obs.is_truck_trailer_pair || obs.truck_trailer_leading_id.empty()) continue;
      for (const auto& lead_group : obstacle_groups_) {
        bool replaced = false;
        for (const auto& lead : lead_group.second) {
          if (lead.obst_id == obs.truck_trailer_leading_id && lead.pred_path_length > 0.0) {
            pred_path_lengths[obs.obst_id] = lead.pred_path_length;
            replaced = true;
            break;
          }
        }
        if (replaced) break;
      }
    }
  }
  if (!safety_checker_ptr_->StrictSafetyCheck(start_index, end_index, scenario, gap_rear_id,
                                              front_continue_skip_ids, &collision_hits,
                                              skip_last_half_second, &pred_path_lengths)) {
    // // 社会车让行假定：碰撞对象非锥桶、非领航时，若它能沿原轨迹以不超过 1 m/s² 的匀减速恰停在
    // // 碰撞前一帧位置，默认其让行：改写该轨迹后重新进入 StrictSafetyCheck 判定。
    // // 只对 platoon-moderate 队列生效（当前动作为 PF/MODERATE）：其它候选队列（conservative/lanekeeping）
    // // 不改写社会车轨迹，判碰即按真碰处理，走原失败路径。
    // const std::string platoon_lead_id = (LeadVehicle::Instance()->is_valided() &&
    //                                      LeadVehicle::Instance()->obstacle_ptr() != nullptr)
    //     ? LeadVehicle::Instance()->obstacle_ptr()->id() : std::string();
    // bool yield_rewrote = false;
    // if (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING && action.lon_action() == EudmLonAction::MODERATE) {
    //   for (const auto& hit : collision_hits) {
    //     if (hit.obst_index < 0 || hit.obst_index >= scenario->key_obstacles_size()) continue;
    //     const auto& ko = scenario->key_obstacles(hit.obst_index);
    //     const auto sub_type = ko.obstacle().sub_type();
    //     if (sub_type == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
    //         sub_type == pnc::PerceptionObstacle::ST_OTHER_CONE ||
    //         (!platoon_lead_id.empty() && ko.id() == platoon_lead_id)) {
    //       continue;
    //     }
    //     std::string reject_reason;
    //     // 匀减速起点 = 该障碍轨迹的第一个点（整条推演窗口都有刹车行程），不是本动作窗口的 start_index。
    //     if (RewriteObstacleYieldTrajectory(scenario, hit.obst_index, /*base_index=*/0,
    //                                        hit.first_overlap_index, &reject_reason)) {
    //       yield_rewrote = true;
    //       if (FLAGS_enable_eudm_debug_print) {
    //         AINFO << "[EUDM/ForwardSim] SOCIAL_YIELD_ASSUMPTION obs=" << ko.id()
    //               << " collide_index=" << hit.first_overlap_index
    //               << " ego_hits_obs=" << hit.ego_hits_obs;
    //       }
    //     } else if (FLAGS_enable_eudm_debug_print) {
    //       AINFO << "[EUDM/ForwardSim] SOCIAL_YIELD_REJECT obs=" << ko.id()
    //             << " collide_index=" << hit.first_overlap_index
    //             << " ego_hits_obs=" << hit.ego_hits_obs << " why=" << reject_reason;
    //     }
    //   }
    // }
    // yield_rewrote = false;
    // if (yield_rewrote) {
    //   collision_hits.clear();
    //   if (safety_checker_ptr_->StrictSafetyCheck(0, end_index, scenario, gap_rear_id,
    //                                              front_continue_skip_ids, &collision_hits,
    //                                              skip_last_half_second, &pred_path_lengths)) {
    //     if (FLAGS_enable_eudm_debug_print) {
    //       AINFO << "[EUDM/ForwardSim] SOCIAL_YIELD_RECHECK_PASS lat="
    //             << EudmLatAction_Name(action.lat_action());
    //     }
    //     return true;
    //   }
    //   if (FLAGS_enable_eudm_debug_print) {
    //     AINFO << "[EUDM/ForwardSim] SOCIAL_YIELD_RECHECK_FAIL";
    //   }
    //   // 重检仍碰撞：按下面原有失败路径处理（记录编队碰撞/打印轨迹/返回 false）。
    // }
    if (record_platoon_collision) {
      for (const auto& hit : collision_hits) {
        // Only record collisions where the ego runs into the social vehicle.
        if (!hit.ego_hits_obs) continue;
        RecordPlatoonCollision(hit.obst_index, hit.first_overlap_index, scenario);
      }
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] COLLISION_CHECK_FAILED ego_traj_size=" << scenario->ego_trajectory_size();
    }
    if (FLAGS_enable_eudm_debug_print) {
      // Ego box dimensions: if trailer is jointed, include trailer length.
      const double ego_length = pnc::TruckConfigProvider::GetConfig().tractor_config().length() +
                                (pnc::TruckStateProvider::is_trailer_jointed() ? 
                                 pnc::TruckConfigProvider::GetConfig().trailer_config().length() : 0.0);
      const double ego_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width();
      AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_START ego";
        for (int k = 0; k < scenario->ego_trajectory_size(); ++k) {
          const auto& pt = scenario->ego_trajectory(k);
          AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ ego ego " << pt.path_point().x() << " " << pt.path_point().y()
                << " " << pt.path_point().theta() << " " << pt.v() << " " << pt.a() << " " << pt.relative_time()
                << " " << ego_length << " " << ego_width;
         }
      AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_END ego";
    }
    if (FLAGS_enable_eudm_debug_print) {
      // Print all obstacle trajectories
      for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
        const auto& obs = scenario->key_obstacles(i);
        const auto& obst_traj = obs.trajectory();
        AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_START obs " << obs.id() << " traj_size=" << obst_traj.size();
        const double obs_length = obs.obstacle().length();
        const double obs_width = obs.obstacle().width();
        for (int k = 0; k < obst_traj.size(); ++k) {
          const auto& pt = obst_traj[k];
          AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ obs " << obs.id() << " " << pt.path_point().x() << " "
                << pt.path_point().y() << " " << pt.path_point().theta() << " " << pt.v() << " " << pt.a() << " "
                << pt.relative_time() << " " << obs_length << " " << obs_width;
        }
        AINFO << "[EUDM/ForwardSim] COLLISION_TRAJ_END obs " << obs.id();
      }
    }
    return false;
  }
  return true;
}

void ForwardSimulation::RecordPlatoonCollision(const int obst_index, const int step_index,
                                               EudmScenario* const scenario) {
  if (scenario == nullptr || obst_index < 0 || obst_index >= scenario->key_obstacles_size()) return;
  const auto& key_obstacle = scenario->key_obstacles(obst_index);
  const auto& obst_traj = key_obstacle.trajectory();
  if (obst_traj.empty()) return;
  int obst_j = step_index;
  if (obst_j < 0 || obst_j >= static_cast<int>(obst_traj.size())) {
    obst_j = static_cast<int>(obst_traj.size()) - 1;
  }
  const auto& ego_traj = scenario->ego_trajectory();
  int ego_j = step_index;
  if (ego_j < 0 || ego_j >= static_cast<int>(ego_traj.size())) {
    ego_j = static_cast<int>(ego_traj.size()) - 1;
  }
  const double t_collision = ego_j >= 0 ? ego_traj[ego_j].relative_time() : 0.0;
  // Keep only the earliest collision.
  if (platoon_moderate_collision_.valid && platoon_moderate_collision_.t_collision <= t_collision) return;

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
  // v 在这里（碰撞步）用同一时刻 ego_j 点的自车航向投影成沿自车纵向的分量后定稿。
  // 原先放在 ApplyVirtualObstacle 里逐步投影：theta 是碰撞时刻快照、ego 航向随推演步变化，
  // 拐弯时两者时间错位使 cos(Δθ) 可能变负，虚拟前车速度成负值，导致提前重刹。
  const double vobs_proj_cos =
      (ego_j >= 0 && ego_j < static_cast<int>(ego_traj.size()))
          ? std::cos(pnc::NormalizeAngle(obst_pt.path_point().theta() - ego_traj[ego_j].path_point().theta()))
          : 1.0;
  // 投影纵向速度下限限幅（-0.5 m/s）放在 ApplyVirtualObstacle 消费处。
  record.v = obst_pt.v() * vobs_proj_cos;
  record.a = obst_pt.a();
  record.obs_traj.assign(obst_traj.begin(), obst_traj.end());
  platoon_moderate_collision_ = record;

  AINFO << "[EUDM/VirtualObs] record obst_id=" << record.obst_id << " t_collision=" << record.t_collision
        << " idx=" << record.collision_idx << " x=" << record.x << " y=" << record.y << " theta=" << record.theta
        << " v=" << record.v << " a=" << record.a << " length=" << record.length << " width=" << record.width;
}

void ForwardSimulation::BuildVirtualObstacle() {
  active_virtual_obstacle_ = VirtualObstacle();
  if (!platoon_moderate_collision_.valid) return;
  const auto& record = platoon_moderate_collision_;
  VirtualObstacle& virtual_obstacle = active_virtual_obstacle_;
  virtual_obstacle.valid = true;
  virtual_obstacle.obst_id = record.obst_id;
  virtual_obstacle.x = record.x;
  virtual_obstacle.y = record.y;
  virtual_obstacle.theta = record.theta;
  virtual_obstacle.length = record.length;
  virtual_obstacle.width = record.width;
  // Keep the speed of the recorded trajectory point: the virtual obstacle is not static.
  virtual_obstacle.v = record.v;
  virtual_obstacle.a = record.a;
  virtual_obstacle.t_active_until = record.t_collision;

  AINFO << "[EUDM/VirtualObs] build obst_id=" << virtual_obstacle.obst_id << " t_active_until="
        << virtual_obstacle.t_active_until << " x=" << virtual_obstacle.x << " y=" << virtual_obstacle.y
        << " v=" << virtual_obstacle.v << " a=" << virtual_obstacle.a;
}

bool ForwardSimulation::EgoAgentForwardSimOneStep(double dt, Frame* const frame, const IdmConfigs& idm_params,
                                                  const PurePursuitConfigs& pp_params,
                                                  const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
                                                  const DcpAction& action, EudmScenario* const scenario,
                                                  const std::string& gap_front_id, const std::string& gap_rear_id,
                                                  const std::string& gap_lane_id, double gap_pressure,
                                                  std::string* ego_leading_id,
                                                  std::string* ego_second_leading_id) {
  const auto& initial_point = scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  // LonState 是 Eigen::Vector3d，默认构造不会被初始化。两个查找都失败时这份状态会原样进 IDM，所以先置成“无前车”的状态。
  std::pair<std::string, LonState> leading_vehicle;
  leading_vehicle.second = LonState(1e6, 0.0, 0.0);
  // 大曲率弯道（半径 < 50m）下 GetSLBoundary 投影误差大，只依赖领航参考线找前车
  const double kappa = plannig_start_point_.path_point().kappa();
  const double turn_radius = std::abs(kappa) > pnc::kMathEpsilon ? 1.0 / std::abs(kappa) : std::numeric_limits<double>::max();
  // Compute platoon_only flag and the side obstacle (target_obs) early, before the leading vehicle search.
  // Used by FindLeadVehicleOnLeaderRefLine to skip obstacles that are not actually in front of the ego.
  bool platoon_only = all_sequences_platoon_ &&
                      (action.lat_action() == EudmLatAction::PLATOON_FOLLOWING);
  std::string lc_avoid_target_id;
  if (platoon_only && !sharp_turn_active_ && turn_radius >= 100.0) {
    // Turn direction: latched leader turn signal (evaluated once per planning cycle in ClosedLoopSimulate, retained
    // for a hold after the signal is switched off).
    // When no signal is latched, fall back to the ego's lateral offset on the platoon leader reference line (ego
    // right -> leader turned left).
    pnc::TurnSignal lc_dir = lc_turn_dir_;
    if (lc_dir != pnc::TurnSignal::TURN_LEFT && lc_dir != pnc::TurnSignal::TURN_RIGHT) {
      if (std::fabs(ego_platoon_l_) > 0.8) {
        lc_dir = (ego_platoon_l_ > 0.0) ? pnc::TurnSignal::TURN_RIGHT : pnc::TurnSignal::TURN_LEFT;
      }
    }
    if (lc_dir == pnc::TurnSignal::TURN_LEFT || lc_dir == pnc::TurnSignal::TURN_RIGHT) {
      const double side_sign = (lc_dir == pnc::TurnSignal::TURN_LEFT) ? 1.0 : -1.0;
      const pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                               ? pnc::TruckHelper::TractorTrailerBox(plannig_start_point_.path_point())
                               : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
      double best_dist = 0.0;
      const ObstacleInfo* target_obs = FindNearestLcSideObstacle(ego_box, side_sign, &best_dist, false);
      if (target_obs != nullptr && best_dist < 1.5) { lc_avoid_target_id = target_obs->obst_id; }
    }
  }

  // 距自车第二近的前车候选：由前车查找函数出参填充；有值时随 PropagateOneStep 参与 CACC 加速度取 min。
  std::pair<std::string, LonState> second_lead;
  second_lead.first.clear();
  second_lead.second = LonState(1e6, 0.0, 0.0);

  // 先算 gap 横向贴边路径：ApplyGapBasedPlanning 只依赖 target_ref_line/scenario/自车初始状态，
  // 与找前车无相互依赖，前移不改变任何决策结果（找前车函数不读 path_ptr/lat_track_offset_）。
  // 前移的意义：后续（及将来扩展的前车判定）可以直接使用自车实际要走的路径。
  const std::vector<pnc::PathPoint>& target_path = target_ref_line->reference_line().reference_points();
  State init_state(initial_point.path_point().x(), initial_point.path_point().y(),
                   initial_point.path_point().theta(), initial_point.v());
  const std::vector<pnc::PathPoint>* path_ptr = nullptr;
  ApplyGapBasedPlanning(gap_front_id, gap_rear_id, gap_lane_id, target_path, init_state, target_ref_line, action,
                        scenario, frame, &path_ptr, &lat_track_offset_, gap_pressure);

  if (turn_radius < 50.0 && action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    if (!FindLeadVehicleOnLeaderRefLine(frame, initial_point, &leading_vehicle, lc_avoid_target_id, platoon_only,
                                        &second_lead, path_ptr)) {
      leading_vehicle.first.clear();
      leading_vehicle.second = LonState(1e6, 0.0, 0.0);
    }
  } else {
    if (!FindEgosLeadingVehicle(frame, initial_point, target_ref_line, action, &leading_vehicle, scenario,
                                &second_lead, gap_front_id, gap_rear_id, path_ptr)) {
      if (!FindLeadVehicleOnLeaderRefLine(frame, initial_point, &leading_vehicle, lc_avoid_target_id, platoon_only,
                                          &second_lead, path_ptr)) {
        leading_vehicle.first.clear();
        leading_vehicle.second = LonState(1e6, 0.0, 0.0);
      }
    }
  }

  // Output the ego's leading vehicle id for OtherAgentsForwardSimOneStep.
  if (ego_leading_id != nullptr) { *ego_leading_id = leading_vehicle.first; }
  // 次近前车 id 输出：与主目标同 id 时置空（防御），供 OtherAgentsForwardSimOneStep 施与自车前车同款跟走待遇。
  if (ego_second_leading_id != nullptr) {
    *ego_second_leading_id =
        (second_lead.first == leading_vehicle.first) ? std::string() : second_lead.first;
  }
  // 若当前 leading_vehicle 是行人，标记 pedestrian_ahead_，后续该 future 不允许加速
  if (!leading_vehicle.first.empty()) {
    for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
      if (scenario->key_obstacles(i).id() == leading_vehicle.first) {
        if (scenario->key_obstacles(i).obstacle().sub_type() == pnc::PerceptionObstacle::ST_PEDESTRIAN) {
          pedestrian_ahead_ = true;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] pedestrian_ahead_=true, leading_id=" << leading_vehicle.first;
          }
        }
        break;
      }
    }
  }

  // Cap the followed social vehicle's feed-forward acc by the lead speed, same as OtherAgents propagates it
  // (the first step still holds the uncapped estimate).
  const double lead_sim_v = LeadSimSpeed();
  if (lead_sim_v >= 0.0) {
    const std::string lead_id = LeadVehicle::Instance()->obstacle_ptr()->id();
    for (auto* lead_pair : {&leading_vehicle, &second_lead}) {
      if (lead_pair->first.empty() || lead_pair->first == lead_id) continue;
      const double capped_acc = CapAccByLeadSpeed(lead_pair->second(1), lead_pair->second(2), lead_sim_v, dt);
      if (FLAGS_enable_eudm_debug_print && capped_acc < lead_pair->second(2)) {
        AINFO << "[EUDM/ForwardSim] CAP_BY_LEAD id=" << lead_pair->first << " v=" << lead_pair->second(1)
              << " acc=" << lead_pair->second(2) << " -> " << capped_acc << " lead_v=" << lead_sim_v;
      }
      lead_pair->second(2) = capped_acc;
    }
  }

  // First forward-sim step of this scenario: the ego trajectory holds only the stitching point (the push happens
  // at the end of this function), so this is also "the first CACC solve from planning_start_point".
  const bool is_ego_first_step = scenario->ego_trajectory_size() == 1;

  if (is_ego_first_step) {
    const int lat_key = static_cast<int>(action.lat_action());
    const std::string prev_id = last_lay1_first_step_leading_id_[lat_key];
    const double prev_s = last_lay1_first_step_leading_s_[lat_key];
    // First-step cut-in: leading id changed vs the previous forward sim's first step.
    // State persists per lateral behavior with a ~3.6s timer, carried into
    // cut_in_duration_ (reset every frame) so recovery spans frames.
    constexpr double kFirstStepCutInRecoveryTime = 3.6;  // s
    const bool first_step_cutin = !prev_id.empty() && !leading_vehicle.first.empty() &&
                                  prev_id != leading_vehicle.first && prev_s > leading_vehicle.second(0) + 3.0;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN lat=" << EudmLatAction_Name(action.lat_action())
            << " prev_id=" << prev_id << " cur_id=" << leading_vehicle.first << " prev_s=" << prev_s << " cur_s="
            << leading_vehicle.second(0);
    }
    if (first_step_cut_in_active_[lat_key]) {
      // 每个规划周期内同一横向行为的首步持续时间只在第一次进入时累加一次： first_step_processed_[lat_key] 由 SimulationInit 每周期重置为 false，首次累加后置
      // true，后续共享该横向行为的 future 不再重复累加。
      if (!first_step_processed_[lat_key]) {
        first_step_cut_in_duration_[lat_key] += (1.0 / FLAGS_planning_loop_rate);
        first_step_processed_[lat_key] = true;
      }
      if (first_step_cut_in_duration_[lat_key] > kFirstStepCutInRecoveryTime) {
        first_step_cut_in_active_[lat_key] = false;
        first_step_cut_in_duration_[lat_key] = 0.0;
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN_CLEAR lat=" << EudmLatAction_Name(action.lat_action())
                << " duration>=3s, clear first_step state";
        }
      } else {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN_CONT lat=" << EudmLatAction_Name(action.lat_action())
                << " first_step_cut_in_duration=" << first_step_cut_in_duration_[lat_key];
        }
      }
      if (prev_id != leading_vehicle.first && prev_s < leading_vehicle.second(0)) {
        first_step_cut_in_active_[lat_key] = false;
        first_step_cut_in_duration_[lat_key] = 0.0;
      }
      // Already active: keep it, advance the timer by one dt, seed the shared clock so the ~3s recovery spans frames.
      cut_in_active_ = first_step_cut_in_active_[lat_key];
      cut_in_duration_ = first_step_cut_in_duration_[lat_key];
    } else if (first_step_cutin) {
      // New first-step cut-in: activate the shared mechanism and start the per-behavior timer from 0
      // (ApplyCutInAdaptation would miss it here as last_leading_* are at reset on this first step).
      first_step_cut_in_active_[lat_key] = true;
      first_step_cut_in_duration_[lat_key] = 0.0;
      cut_in_active_ = true;
      cut_in_duration_ = 0.0;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_CUTIN lat=" << EudmLatAction_Name(action.lat_action())
              << " prev_id=" << prev_id << " cur_id=" << leading_vehicle.first << " prev_s=" << prev_s << " cur_s="
              << leading_vehicle.second(0) << " -> first_step_cut_in_active_[lat]="
              << first_step_cut_in_active_[lat_key] << ", cut_in_active_=true";
      }
    }
    last_lay1_first_step_leading_id_[lat_key] = leading_vehicle.first;
    last_lay1_first_step_leading_s_[lat_key] = leading_vehicle.second(0);
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] LAY1_FIRST_STEP_RECORD lat=" << EudmLatAction_Name(action.lat_action())
            << " leading_id=" << leading_vehicle.first << " leading_s=" << leading_vehicle.second(0)
            << " first_step_cut_in_active_[lat_key]=" << first_step_cut_in_active_[lat_key]
            << " first_step_cut_in_duration_[lat_key]=" << first_step_cut_in_duration_[lat_key] << " cut_in_active_="
            << cut_in_active_ << " cut_in_duration_=" << cut_in_duration_;
    }
  }

  // Merge the virtual obstacle into the ego leading vehicle (ego-only, active before the
  // collision time).  Applied after the cut-in judgement and lay1 first-step memory above,
  // so the cut-in logic never sees the virtual obstacle.
  ApplyVirtualObstacle(action, initial_point, frame, &leading_vehicle);

  // Check if ego is following the lead vehicle → use CACC instead of IDM
  bool use_cacc = true;

  Control last_control(initial_point.a(), initial_point.delta());
  State next_state;

  IdmConfigs local_idm_params = idm_params;
  PurePursuitConfigs local_pp_params = pp_params;

  // gap front 为社会车（非领航车）时：把该车投影到领航车目标车道参考线(lead_vehicle_target_lane_id_)上，
  // 构成“类 second_leading”的前车态(s=该车前缘到自车后缘的纵向距离, v/a=该车当前值)，交给 ego CACC
  // 额外取 min —— 编队在领航车道走廊内纵向不越过该 gap 前车。
  std::pair<std::string, LonState> gap_front_on_lead_line;
  {
    const std::string gf_lead_id = (LeadVehicle::Instance()->is_valided() &&
                                    LeadVehicle::Instance()->obstacle_ptr() != nullptr)
        ? LeadVehicle::Instance()->obstacle_ptr()->id() : std::string();
    // gap front 已是 ego 主前车或次近前车时，其约束已由主/次近 CACC 项（含取 min）覆盖，不再重复构建第三条；
    // 领航车本身同理（gf_lead_id）。
    const std::string gf_second_id = (ego_second_leading_id != nullptr) ? *ego_second_leading_id : std::string();
    if (!gap_front_id.empty() && gap_front_id != gf_lead_id &&
        gap_front_id != leading_vehicle.first && gap_front_id != gf_second_id &&
        !lead_vehicle_target_lane_id_.empty()) {
      auto lead_lane_ref_line = frame->FindReferenceLineInfoById(lead_vehicle_target_lane_id_);
      const ObstacleInfo* gf_obs = nullptr;
      for (const auto& gf_kv : obstacle_groups_) {
        for (const auto& obs : gf_kv.second) {
          if (!obs.is_ego && obs.obst_id == gap_front_id) { gf_obs = &obs; break; }
        }
        if (gf_obs != nullptr) break;
      }
      if (lead_lane_ref_line != nullptr && gf_obs != nullptr) {
        const pnc::Box2d gf_ego_box = pnc::TruckStateProvider::is_trailer_jointed()
            ? pnc::TruckHelper::TractorTrailerBox(initial_point.path_point())
            : pnc::TruckHelper::TractorBox(initial_point.path_point());
        SLBoundary gf_ego_sl;
        SLBoundary gf_sl;
        if (lead_lane_ref_line->reference_line().GetSLBoundaryFast(gf_ego_box, &gf_ego_sl) &&
            lead_lane_ref_line->reference_line().GetSLBoundaryFast(gf_obs->bounding_box, &gf_sl)) {
          const double gf_longi = std::max(0.0, gf_sl.start_s() - gf_ego_sl.end_s());
          gap_front_on_lead_line = std::make_pair(gap_front_id, LonState(gf_longi, gf_obs->pt.v(), gf_obs->pt.a()));
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] GAP_FRONT_ON_LEAD_LINE id=" << gap_front_id << " lane="
                  << lead_vehicle_target_lane_id_ << " (s,v,a)=" << gf_longi << "," << gf_obs->pt.v()
                  << "," << gf_obs->pt.a();
          }
        }
      }
    }
  }

  // Platoon-following: decide whether the second nearest leading vehicle is considered at all. When the ego hugs
  // the leader's history trajectory (|l| < 0.4m at the init point, no gap lateral offset applied) and the second
  // leader's box projection on that trajectory (its |start_l|/|end_l| interval's nearest distance to l=0: 0 when
  // the box straddles the line, else the nearer edge) is still outside the ego's half-width + 0.1m, the whole
  // vehicle is not in the lane the ego follows -> drop it for this step.
  if (!second_lead.first.empty() && second_lead.first != leading_vehicle.first &&
      action.lat_action() == EudmLatAction::PLATOON_FOLLOWING && std::fabs(lat_track_offset_) < 1e-6) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) {
      pnc::SLPoint ego_sl_on_leader;
      const pnc::Vec2d ego_xy(initial_point.path_point().x(), initial_point.path_point().y());
      if (platoon_ref_line->reference_line().XYToSL(ego_xy, &ego_sl_on_leader) &&
          std::fabs(ego_sl_on_leader.l()) < 0.4) {
        const ObstacleInfo* second_obs = nullptr;
        for (const auto& kv : obstacle_groups_) {
          for (const auto& obs : kv.second) {
            if (obs.obst_id == second_lead.first && !obs.is_ego) { second_obs = &obs; break; }
          }
          if (second_obs != nullptr) break;
        }
        SLBoundary second_sl_on_leader;
        if (second_obs != nullptr &&
            platoon_ref_line->reference_line().GetSLBoundaryFast(second_obs->bounding_box, &second_sl_on_leader)) {
          const double ego_half_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;
          // Nearest lateral distance from the projected interval [start_l, end_l] to the leader line (l = 0).
          const double lat_lo = second_sl_on_leader.start_l();
          const double lat_hi = second_sl_on_leader.end_l();
          const double second_lat = (lat_lo <= 0.0 && lat_hi >= 0.0)
                                        ? 0.0
                                        : std::fmin(std::fabs(lat_lo), std::fabs(lat_hi));
          if (second_lat > ego_half_width + 0.1) {
            if (FLAGS_enable_eudm_debug_print) {
              AINFO << "[EUDM/ForwardSim] SecondLeadingDrop id=" << second_lead.first
                    << " why=off_leader_line ego_l=" << ego_sl_on_leader.l() << " second_lat=" << second_lat
                    << " half_w+0.1=" << ego_half_width + 0.1;
            }
            second_lead.first.clear();
            second_lead.second = LonState(1e6, 0.0, 0.0);
            if (ego_second_leading_id != nullptr) ego_second_leading_id->clear();
          }
        }
      }
    }
  }

  // // PLATOON_FOLLOWING+CONSERVATIVE at low speed: if leader is lane-changing

  // The ego's path is a reference line (target ref line or the gap lane's reference line), whose theta is the
  // tangent of the smoothed reference line, i.e. a trustworthy heading: let the lateral controller use it directly
  // instead of estimating it from the point positions.
  if (!PropagateOneStep(dt, local_idm_params, local_pp_params, wheel_base_, init_state, *path_ptr,
                        leading_vehicle.second, &last_control, &next_state, use_cacc, lat_track_offset_,
                        leading_vehicle.first, /*perception_acc=*/0.0,
                        /*is_rear=*/false, /*is_cacc_forward=*/false, /*use_path_theta=*/true,
                        /*platoon_only=*/platoon_only, /*lc_avoid_target_id=*/lc_avoid_target_id,
                        /*second_leading=*/&second_lead,
                        /*gap_front_on_lead_line=*/&gap_front_on_lead_line,
                        /*speed_cap=*/scenario->desired_speed())) return false;

  CandidateTrajectoryPoint next_point;
  auto* path_pt = next_point.mutable_path_point();
  path_pt->set_x(next_state(0));
  path_pt->set_y(next_state(1));
  path_pt->set_theta(next_state(2));
  path_pt->set_kappa(std::tan(last_control(1)) / wheel_base_);
  next_point.set_is_lead(false);
  next_point.set_v(next_state(3));
  next_point.set_a(last_control(0));
  next_point.set_delta(last_control(1));
  next_point.set_relative_time(initial_point.relative_time() + dt);
  path_pt->set_s(initial_point.path_point().s() + std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1)));

  // Update the current (initial) point's acceleration and delta as well
  auto* mutable_last_pt = scenario->mutable_ego_trajectory(scenario->ego_trajectory_size() - 1);
  mutable_last_pt->set_a(last_control(0));
  mutable_last_pt->set_delta(last_control(1));
  scenario->add_ego_trajectory()->Swap(&next_point);
  return true;
}

bool ForwardSimulation::OtherAgentsForwardSimOneStep(double sim_dt, Frame* const frame, EudmScenario* const scenario,
                                                     const std::string& ego_leading_id, const std::string& gap_rear_id,
                                                     const std::string& second_leading_id) {
  IdmConfigs idm_params = config_.obst_idm_params();  // need to refine
  idm_params.set_desired_velocity(25.0);
  idm_params.set_desired_time_headway(1.5);
  idm_params.set_max_acceleration(3.0);
  idm_params.set_comfortable_deceleration(4.0);
  idm_params.set_min_safe_distance(9.0);
  idm_params.set_acceleration_exponent(4.0);
  PurePursuitConfigs pp_params = config_.pp_params();
  // Read the lead speed before any agent moves, so the update order below does not matter.
  const double lead_sim_v = LeadSimSpeed();

  // Pre-build obstacle_id → key_obstacles index map to avoid O(N) linear searches in the inner obstacle loop
  // (perception_acc lookup,add_trajectory, etc.).
  std::unordered_map<std::string, int> obstacle_key_index_map;
  {
    const int num_key_obs = scenario->key_obstacles_size();
    obstacle_key_index_map.reserve(num_key_obs);
    for (int ki = 0; ki < num_key_obs; ++ki) { obstacle_key_index_map[scenario->key_obstacles(ki).id()] = ki; }
  }

  // 感知失真后方目标筛查上下文。
  const auto& ego_now_pt = scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  const pnc::Box2d ego_now_box = pnc::TruckStateProvider::is_trailer_jointed()
      ? pnc::TruckHelper::TractorTrailerBox(ego_now_pt.path_point())
      : pnc::TruckHelper::TractorBox(ego_now_pt.path_point());
  std::vector<std::string> bad_perception_ids;

  // 感知失真后方目标判定（各推演分支写完本步轨迹点后调用）：仅"前车是自车"的后方跟车可命中（gap 后车除外）。
  // 判碰窗口：默认前 3 步（第 k 步时 ego_trajectory 长度 k+1）；目标与自车航向差<20°放宽到前 5 步。
  // 轨迹首点(自车首点 x 目标首点)与本步推演点(自车当前 box x 目标当前 box)两组都判碰，任一命中即标记：
  //  a) 该组速度差 obst.v-ego.v>4 且盒体重叠；b) 交叠多边形全部顶点"它头 obs_lon>-1 x 我尾 ego_lon<-1"，
  //    或交叠面积>其车体面积 50% 且全部交叠顶点 ego_lon<0（大面积穿入我后半即失真，不要求头对尾）；
  //  c) 其轨迹首点至少一角在自车首点尾边界之后（来源佐证：来自后方，允许已部分侵入）。
  const auto rear_screen_bad_perception = [&](const ObstacleInfo& oi, bool leading_is_ego) -> bool {
    const bool heading_aligned = std::fabs(pnc::NormalizeAngle(oi.pt.path_point().theta() -
        ego_now_pt.path_point().theta())) < 20.0 * M_PI / 180.0; 
    if (!leading_is_ego || oi.obst_id == gap_rear_id ||
        scenario->ego_trajectory_size() > (heading_aligned ? 6 : 4)) {
      return false;
    }
    const auto idx_it = obstacle_key_index_map.find(oi.obst_id);
    if (idx_it == obstacle_key_index_map.end() ||
        scenario->key_obstacles(idx_it->second).trajectory_size() == 0) {
      return false;
    }
    const auto& ko = scenario->key_obstacles(idx_it->second);
    const auto& ego0 = scenario->ego_trajectory(0);
    const auto& obs0 = ko.trajectory(0);
    const pnc::Box2d ego_box0 = pnc::TruckStateProvider::is_trailer_jointed()
        ? pnc::TruckHelper::TractorTrailerBox(ego0.path_point()) : pnc::TruckHelper::TractorBox(ego0.path_point());
    const pnc::Box2d obs_box0(obs0.path_point().x(), obs0.path_point().y(), obs0.path_point().theta(),
                              ko.obstacle().length(), ko.obstacle().width());
    const pnc::Vec2d e0_h = pnc::Vec2d::CreateUnitVec2d(ego_box0.heading());
    bool first_pt_behind = false;  // c) 首点盒至少一角在自车尾边界之后
    for (const auto& c : obs_box0.corners()) {
      if ((c - ego_box0.center()).InnerProd(e0_h) < -ego_box0.half_length()) {
        first_pt_behind = true;
        break;
      }
    }
    if (!first_pt_behind) {
      return false;
    }
    const auto contact_hit = [&](const pnc::Box2d& eb, const pnc::Box2d& ob, double dv) -> bool {
      if (dv <= 4.0 || !eb.IsOverlap(ob)) {
        return false;
      }
      std::vector<pnc::Vec2d> poly;
      if (!BoxOverlapPolygon(eb, ob, &poly)) {
        return false;
      }
      const pnc::Vec2d eh = pnc::Vec2d::CreateUnitVec2d(eb.heading());
      const pnc::Vec2d oh = pnc::Vec2d::CreateUnitVec2d(ob.heading());
      bool head_to_tail = true;
      bool in_ego_rear = true;
      double twice_area = 0.0;
      for (size_t i = 0; i < poly.size(); ++i) {
        const auto& q = poly[i];
        const auto& qn = poly[(i + 1) % poly.size()];
        twice_area += q.x() * qn.y() - q.y() * qn.x();
        const double ego_lon = (q - eb.center()).InnerProd(eh);
        if (ego_lon >= -1.0 || (q - ob.center()).InnerProd(oh) <= -1.0) {
          head_to_tail = false;
        }
        if (ego_lon >= 0.0) {
          in_ego_rear = false;
        }
      }
      const double ratio = std::fabs(twice_area) * 0.5 / std::max(ob.length() * ob.width(), pnc::kMathEpsilon);
      if (!head_to_tail && !(ratio > 0.5 && in_ego_rear)) {
        return false;
      }
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] rear-screen hit id=" << oi.obst_id
              << " by=" << (head_to_tail ? "head_to_tail" : "area") << " ratio=" << ratio;
      }
      return true;
    };
    // 首点组判据（ego_box0/obs_box0/dv0）整条队列逐步不变，仅第一步（ego_trajectory 长度 2）判一次。
    const bool first_step = scenario->ego_trajectory_size() == 2;
    if ((!first_step || !contact_hit(ego_box0, obs_box0, obs0.v() - ego0.v())) &&
        !contact_hit(ego_now_box, oi.bounding_box, oi.pt.v() - ego_now_pt.v())) {
      return false;
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] OtherAgents: bad-perception rear obs id=" << oi.obst_id
            << " dv=" << oi.pt.v() - ego_now_pt.v() << " marked for removal";
    }
    bad_perception_ids.push_back(oi.obst_id);
    return true;
  };

  // simulated_obs 记录本步已推演过的 id：趟 0 中被翻成配对的未配对目标不再进趟 1 重复推演。
  std::set<std::string> simulated_obs;
  for (int pair_pass = 0; pair_pass < 2; ++pair_pass) {
  for (auto& group : obstacle_groups_) {
    auto target_ref_line = frame->FindReferenceLineInfoById(group.first);
    const std::vector<pnc::PathPoint>& target_path = target_ref_line->reference_line().reference_points();
    auto& obst_vec = group.second;

    // Find ego's s in this lane group to determine ahead/behind
    double ego_s = -1.0;
    for (const auto& obs : obst_vec) {
      if (obs.is_ego) {
        ego_s = (obs.sl_boundary.start_s() + obs.sl_boundary.end_s()) / 2.0;
        break;
      }
    }

    // Cache the ego obstacle pointer once per step (no position change during OtherAgentsForwardSimOneStep), avoiding
    // a full-group scan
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

    // Pre-compute the ego's SL boundary on this lane's reference line once per group (ego_obst->bounding_box doesn't
    // change during this function), avoiding redundant GetSLBoundary calls for every obstacle in the ri loop.
    SLBoundary cached_ego_sl_boundary;
    bool cached_ego_sl_valid = false;
    if (ego_obst != nullptr) {
      cached_ego_sl_valid = target_ref_line->reference_line().GetSLBoundaryFast(ego_obst->bounding_box, &cached_ego_sl_boundary);
    }

    // Iterate in reverse (highest s first) so that front vehicles (truck) are simulated before rear vehicles
    // (trailer). This way the trailer can reference its truck's already-updated state in the same dt step.
    for (size_t ri = 0; ri < obst_vec.size(); ++ri) {
      size_t i = obst_vec.size() - 1 - ri;
      ObstacleInfo& obst_info = obst_vec[i];
      if (obst_info.is_ego) continue;
      // 趟 0 只仿真非配对、趟 1 只仿真配对（组循环已被 pair_pass 包了两层）。
      if (obst_info.is_truck_trailer_pair == (pair_pass == 0)) continue;
      if (simulated_obs.count(obst_info.obst_id) != 0) continue;  // 本步已推演过（如趟 0 翻正为配对）
      simulated_obs.insert(obst_info.obst_id);

      // If the obstacle is static, keep it at its initial position without any forward simulation.
      if (obst_info.is_static) {
        obst_info.bounding_box = obst_info.init_box;
        obst_info.sl_boundary = obst_info.init_sl_boundary;

        CandidateTrajectoryPoint static_point = obst_info.pt;
        static_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
        obst_info.pt = static_point;

        auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
        if (map_it != obstacle_key_index_map.end()) {
          scenario->mutable_key_obstacles(map_it->second)->add_trajectory()->Swap(&static_point);
        }
        continue;
      }

      // Pedestrians: advance directly along the prediction trajectory by time interpolation, bypassing the
      // vehicle-model based branches below (a pedestrian's motion is not well represented by IDM/CACC).
      // Beyond the prediction horizon, keep going straight at the last predicted speed.
      if (obst_info.sub_type == pnc::PerceptionObstacle::ST_PEDESTRIAN && !obst_info.prediction_traj.empty()) {
        const auto& traj = obst_info.prediction_traj;
        const double t_next = obst_info.pt.relative_time() + sim_dt;
        double x = 0.0, y = 0.0, theta = 0.0, v = 0.0, a = 0.0, kappa = 0.0;
        if (t_next <= traj.front().relative_time()) {
          // Before the prediction starts: interpolate between the current point and the first prediction point.
          const auto& p0 = obst_info.pt;
          const auto& p1 = traj.front();
          const double t0 = p0.relative_time();
          const double t1 = p1.relative_time();
          const double ratio = (t1 - t0 > pnc::kMathEpsilon) ? (t_next - t0) / (t1 - t0) : 1.0;
          x = p0.path_point().x() + ratio * (p1.path_point().x() - p0.path_point().x());
          y = p0.path_point().y() + ratio * (p1.path_point().y() - p0.path_point().y());
          theta = p0.path_point().theta() + ratio * pnc::NormalizeAngle(p1.path_point().theta() - p0.path_point().theta());
          kappa = p0.path_point().kappa() + ratio * (p1.path_point().kappa() - p0.path_point().kappa());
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
          const auto it = std::lower_bound(traj.begin(), traj.end(), t_next, [](const CandidateTrajectoryPoint& pt, double t) {
                return pt.relative_time() < t;
              });
          const auto& p1 = *it;
          const auto& p0 = *(it - 1);
          const double t0 = p0.relative_time();
          const double t1 = p1.relative_time();
          const double ratio = (t1 - t0 > pnc::kMathEpsilon) ? (t_next - t0) / (t1 - t0) : 0.0;
          x = p0.path_point().x() + ratio * (p1.path_point().x() - p0.path_point().x());
          y = p0.path_point().y() + ratio * (p1.path_point().y() - p0.path_point().y());
          theta = p0.path_point().theta() + ratio * pnc::NormalizeAngle(p1.path_point().theta() - p0.path_point().theta());
          kappa = p0.path_point().kappa() + ratio * (p1.path_point().kappa() - p0.path_point().kappa());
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
        path_pt->set_s(obst_info.pt.path_point().s() + std::hypot(x - obst_info.pt.path_point().x(), y - obst_info.pt.path_point().y()));
        obst_info.pt = next_point;

        {
          auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
          if (map_it != obstacle_key_index_map.end()) {
            scenario->mutable_key_obstacles(map_it->second)->add_trajectory()->Swap(&next_point);
          }
        }

        pnc::Box2d bounding_box(x, y, theta, obst_info.length, obst_info.width);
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
        continue;
      }

      double obst_s = (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0;

      // The lead vehicle (or the ego's leading vehicle) follows its predicted path, while its speed is propagated with
      // a uniform acceleration (uniformly accelerated motion along the predicted trajectory).
      const bool is_ego_leading = (obst_info.obst_id == ego_leading_id);
      // 次近目标与自车前车同款队列跟走待遇：沿自身预测轨迹(cached_path)匀加速，不自行 FindObsts/IDM/CACC 交互推演。
      // 注意 is_lead 标记仍只给主前车（下方 set_is_lead 判断不变），次近仅复用"跟预测路径"这一纵向待遇。
      const bool is_second_leading = !second_leading_id.empty() && obst_info.obst_id == second_leading_id;
      if ((obst_info.is_lead_vehicle && LeadVehicle::Instance()->is_valided()) || 
          ((is_ego_leading || is_second_leading) && !obst_info.is_truck_trailer_pair)) {
        if (obst_info.is_lead_vehicle && lead_precomputed_ && 
            lead_precomputed_step_index_ < static_cast<int>(lead_precomputed_steps_.size())) {
          const auto& pre = lead_precomputed_steps_[lead_precomputed_step_index_++];
          // Apply precomputed data directly to obst_info and scenario, skipping the expensive PurePursuit + VehicleModel
          // simulation.
          CandidateTrajectoryPoint pre_pt = pre.pt;
          if (is_ego_leading) {
            pre_pt.set_is_lead(true);
          }
          obst_info.pt = pre_pt;
          {
            auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
            if (map_it != obstacle_key_index_map.end()) {
              scenario->mutable_key_obstacles(map_it->second)->add_trajectory()->Swap(&pre_pt);
            }
          }
          obst_info.sl_boundary = pre.sl_boundary;
          obst_info.bounding_box = pre.bounding_box;
          obst_info.has_trailer = pre.has_trailer;
          obst_info.trailer_box = pre.trailer_box;
          continue;
        }
        // Pick the predicted trajectory and uniform acceleration source:
        // - real lead vehicle: use the LeadVehicle prediction + platoon
        // acceleration (bounded by the platoon target speed);
        // - ego's leading vehicle (social): use its own saved prediction
        // trajectory + its current acceleration.
        std::vector<pnc::PathPoint> follow_path;
        double follow_acc = 0.0;
        if (obst_info.is_lead_vehicle) {
          const auto& lead_prediction = LeadVehicle::Instance()->prediction_trajectroy();
          if (!lead_prediction.empty()) {
            const double lead_acceleration = LeadVehicle::Instance()->acceleration();
            const double target_speed = PlatoonInstruction::Instance()->command().target_speed();
            follow_acc = std::min(lead_acceleration, std::max(0.0, (target_speed - obst_info.pt.v()) / sim_dt));
            follow_path.reserve(lead_prediction.size());
            for (const auto& prediction_point : lead_prediction) {
              follow_path.push_back(prediction_point.path_point());
            }
          }
        } else {
          if (!obst_info.cached_path.empty()) {
            follow_acc = obst_info.pt.a();
            follow_path = obst_info.cached_path;
            // If the obstacle was (nearly) stationary at the start of the simulation, it must not be accelerated in the
            // forward simulation: clamp the acceleration at 0 while still allowing deceleration.
            if (obst_info.init_v < 0.1) { follow_acc = std::min(follow_acc, 0.0); }
            // Do not extrapolate a brief speed-up over the whole horizon: stay within the lead speed.
            follow_acc = CapAccByLeadSpeed(obst_info.pt.v(), follow_acc, lead_sim_v, sim_dt);
          }
        }
        if (!follow_path.empty()) {
          State init_state(obst_info.pt.path_point().x(), obst_info.pt.path_point().y(),
                           obst_info.pt.path_point().theta(), obst_info.pt.v());
          PurePursuitController pure_pursuit;
          pure_pursuit.Init(obst_info.wheel_base, pp_params.lookahead_dist_ratio(), pp_params.min_lookahead_dist());
          double steer_angle = obst_info.pt.delta();
          pure_pursuit.ComputeControlCommandWithShift(follow_path, init_state, 0.0, &steer_angle);

          Control control(follow_acc, steer_angle);
          VehicleModel vehicle_model;
          vehicle_model.Init(obst_info.wheel_base);
          State next_state = vehicle_model.UpdateState(init_state, control, sim_dt);

          CandidateTrajectoryPoint next_point;
          auto* path_pt = next_point.mutable_path_point();
          path_pt->set_x(next_state(0));
          path_pt->set_y(next_state(1));
          path_pt->set_theta(next_state(2));
          path_pt->set_kappa(std::tan(steer_angle) / obst_info.wheel_base);
          next_point.set_v(next_state(3));
          if (is_ego_leading) {
            next_point.set_is_lead(true);
          } else {
            next_point.set_is_lead(false);
          }
          next_point.set_a(follow_acc);
          next_point.set_delta(steer_angle);
          next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
          path_pt->set_s(obst_info.pt.path_point().s() + std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1)));
          obst_info.pt = next_point;
          pnc::Box2d bounding_box(next_point.path_point().x(), next_point.path_point().y(),
                                  next_point.path_point().theta(), obst_info.length, obst_info.width);
          {
            auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
            if (map_it != obstacle_key_index_map.end()) {
              scenario->mutable_key_obstacles(map_it->second)->add_trajectory()->Swap(&next_point);
            }
          }

          SLBoundary sl_boundary;
          if (!target_ref_line->reference_line().GetSLBoundaryFast(bounding_box, &sl_boundary,
              (obst_info.sl_boundary.start_s() + obst_info.sl_boundary.end_s()) / 2.0)) {
            if (FLAGS_enable_eudm_debug_print) {
              ADEBUG << "get lead vehicle[" << obst_info.obst_id << "]'s sl boundary failed";
            }
            return false;
          }
          obst_info.sl_boundary = sl_boundary;
          obst_info.bounding_box = bounding_box;
          // The trailer is only propagated in PrecomputeLeadVehicle
          obst_info.has_trailer = false;
          continue;
        }
        // 次近目标无预测路径可跟（follow_path 空）→ 落入下方普通推演，打点便于回放定位。
        if (is_second_leading && FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] OtherAgents second_leading id=" << obst_info.obst_id
                << " no follow_path, fall back to normal sim";
        }
      }

      LonState leading_lon_state;
      std::string leading_id;
      FindObstsLeadingVehicle(i, obst_vec, target_ref_line, &leading_lon_state, &leading_id);
      // Detect a coupled truck-trailer pair (small gap & speed diff); once set, the
      // is_truck_trailer_pair flag persists for all later steps in this scenario.
      double truck_trailer_acc = 0.0;
      std::vector<pnc::PathPoint> truck_trailer_path;
      double truck_trailer_wheel_base = -1.0;  // 配对前车的轴距，<0 表示未取到
      double truck_trailer_speed = -1.0;  // 配对牵引车头速度，<0 表示未取到
      if (!obst_info.is_truck_trailer_pair && !leading_id.empty()) {
        // Search obstacle_groups_ for the leading vehicle's bounding box to compute pair_gap via FrontDistanceAlongHeading.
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
          double pair_gap = FrontDistanceAlongHeading(obst_info.init_box, leading_obst->init_box);
          double pair_speed_diff = std::abs(obst_info.pt.v() - leading_obst->pt.v());
          // 前车必须落在本车横向范围内、且探过本车中心：用 IsObstacleInFrontOfCenter 判，
          // tol=-0.3 表示横向范围在本车半宽基础上再收 0.3 m。铰接组合的车头与挂车横向基本重合；
          // 间距接近但横向错开的是邻车道车辆，不能当成这套组合的车头。领航车由编队跟车单独处理，
          // 不参与挂车配对，避免后车被强行约束到领航车的预测路径上。
          const bool pair_laterally_aligned =
              IsObstacleInFrontOfCenter(obst_info.init_box, leading_obst->init_box, -0.3);
          bool is_truck_type = obst_info.sub_type == pnc::PerceptionObstacle::ST_FREIGHT_HAULER;
          // 配对间隙阈值：前车是挂车（ST_TRAILER=4）时放宽到 3.0，否则用 1.5。
          const double pair_gap_threshold = leading_obst->sub_type == pnc::PerceptionObstacle::ST_TRAILER ? 3.0 : 1.5;
          // 配对速度差阈值：前车是挂车（ST_TRAILER=4）时放宽到 2.2，否则用 0.8。
          const double pair_speed_diff_threshold = leading_obst->sub_type == pnc::PerceptionObstacle::ST_TRAILER ? 2.2 : 0.8;
          if (pair_gap < pair_gap_threshold && pair_speed_diff < pair_speed_diff_threshold && is_truck_type &&
              pair_laterally_aligned && !leading_obst->is_lead_vehicle) {
              obst_info.is_truck_trailer_pair = true;
              obst_info.truck_trailer_leading_id = leading_id;
              // 按 planning 帧去重计数（间隔 >=0.04s 才算新帧），满 2 次永久绑定。
              auto& binding = g_truck_trailer_pair_bindings[obst_info.obst_id];
              if (binding.leading_id != leading_id) { binding = {leading_id, 0, -1.0}; }  // leading 变化，重新计数
              const double frame_time = frame->planning_start_time();
              if (binding.success_count < 2 && frame_time >= binding.last_count_time + 0.04) {
                binding.last_count_time = frame_time;
                if (++binding.success_count == 2) {
                  if (FLAGS_enable_eudm_debug_print) { AINFO << "[EUDM/ForwardSim] TruckTrailerBinding: PERMANENT bind trailer_id=" << obst_info.obst_id << " leading_id=" << leading_id; }
                }
              }
              if (FLAGS_enable_eudm_debug_print) {
                AINFO << "[EUDM/ForwardSim] OtherAgents: obst_id=" << obst_info.obst_id
                      << " truck-trailer pair with leading_id=" << leading_id << " gap=" << pair_gap 
                      << " speed_diff=" << pair_speed_diff;
              }
          }
        }
      }
      // When the persistent flag is set, fetch the current acc and path from the leading vehicle on every step (the
      // flag remains true once set).
      if (obst_info.is_truck_trailer_pair) {
        // Search obstacle_groups_ for the leading vehicle by the preserved truck_trailer_leading_id (saved when the pair
        // was first detected).
        const ObstacleInfo* leading_obst = nullptr;
        for (const auto& group_kv : obstacle_groups_) {
          for (const auto& obs : group_kv.second) {
            if (!obs.is_ego && obs.obst_id == obst_info.truck_trailer_leading_id) {
              leading_obst = &obs;
              break;
            }
          }
          if (leading_obst != nullptr) break;
        }
        if (leading_obst != nullptr) {
          truck_trailer_acc = leading_obst->pt.a();
          truck_trailer_path = leading_obst->cached_path;
          truck_trailer_wheel_base = leading_obst->wheel_base;
          truck_trailer_speed = leading_obst->pt.v();
        }
      }
      // 该障碍物前车是否为自车：供感知失真后方目标筛查使用。
      bool leading_is_ego = (leading_id == "ego");

      // Convert leading_lon_state(0) from absolute start_s to relative gap (front bumper of obstacle to rear bumper of
      // leading vehicle).
      if (leading_lon_state(0) < 1e5) {
        leading_lon_state(0) -= obst_info.sl_boundary.end_s();
      }

      // No leader ahead & prediction available: track the prediction trajectory with PurePursuit at constant speed.
      // With a protection collision, fall through to IDM+PP on the lane reference line instead.
      if (leading_lon_state(0) >= 1e3 && !obst_info.prediction_traj.empty() && !obst_info.is_truck_trailer_pair) {
        const std::vector<pnc::PathPoint>& follow_path = obst_info.cached_path;
        State init_state(obst_info.pt.path_point().x(), obst_info.pt.path_point().y(),
                         obst_info.pt.path_point().theta(), obst_info.pt.v());
        PurePursuitController pure_pursuit;
        pure_pursuit.Init(obst_info.wheel_base, pp_params.lookahead_dist_ratio(), pp_params.min_lookahead_dist());
        double steer_angle = obst_info.pt.delta();
        pure_pursuit.ComputeControlCommandWithShift(follow_path, init_state, 0.0, &steer_angle);
        // Uniform motion: keep the predicted speed constant (a = 0).
        const double follow_acc = 0.0;
        Control control(follow_acc, steer_angle);
        VehicleModel vehicle_model;
        vehicle_model.Init(obst_info.wheel_base);
        State next_state = vehicle_model.UpdateState(init_state, control, sim_dt);

        CandidateTrajectoryPoint next_point;
        auto* path_pt = next_point.mutable_path_point();
        path_pt->set_x(next_state(0));
        path_pt->set_y(next_state(1));
        path_pt->set_theta(next_state(2));
        path_pt->set_kappa(std::tan(steer_angle) / obst_info.wheel_base);
        next_point.set_is_lead(false);
        next_point.set_v(next_state(3));
        next_point.set_a(follow_acc);
        next_point.set_delta(steer_angle);
        next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
        path_pt->set_s(obst_info.pt.path_point().s() + std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1)));
        obst_info.pt = next_point;

        {
          auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
          if (map_it != obstacle_key_index_map.end()) {
            scenario->mutable_key_obstacles(map_it->second)->add_trajectory()->Swap(&next_point);
          }
        }

        pnc::Box2d bounding_box(obst_info.pt.path_point().x(), obst_info.pt.path_point().y(),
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
        continue;
      }

      // If this obstacle and its leading vehicle form a truck-trailer pair, propagate with the truck's acceleration
      // directly (no IDM deceleration relative to its own tractor).
      if (obst_info.is_truck_trailer_pair) {
        // 横向跟踪的是前车预测路径，运动学参数与之匹配：用前车轴距（未取到时回退本车轴距）。
        const double pair_wheel_base = truck_trailer_wheel_base > 0.0 ? truck_trailer_wheel_base : obst_info.wheel_base;
        State init_state(obst_info.pt.path_point().x(), obst_info.pt.path_point().y(), obst_info.pt.path_point().theta(), obst_info.pt.v());
        PurePursuitController pure_pursuit;
        pure_pursuit.Init(pair_wheel_base, pp_params.lookahead_dist_ratio(), pp_params.min_lookahead_dist());
        double steer_angle = obst_info.pt.delta();
        pure_pursuit.ComputeControlCommandWithShift(truck_trailer_path, init_state, 0.0, &steer_angle);
        // 配对本车(挂车侧)车速快于牵引车头时,立即一步减速对齐车头速度,防止对被拉大、配对失真。
        double pair_acc = truck_trailer_acc;
        // 若该挂车正是自车前车或第二目标,pair_acc 保持车头前馈值,不做车速同步钳(避免污染 ego 跟车约束)。
        if (!is_ego_leading && !is_second_leading && truck_trailer_speed >= 0.0 &&
            obst_info.pt.v() > truck_trailer_speed) {
          // 一步对齐的等效加速度可能过大,套 -3m/s^2 制动下限分步收敛:下一步车速仍高于车头会继续压,
          // 追平即停钳,不震荡。min 的另一侧保留车头自身制动(acc 更负时仍按车头)不被动放宽。
          const double a_sync = std::max((truck_trailer_speed - obst_info.pt.v()) / sim_dt, -5.0);
          pair_acc = std::min(truck_trailer_acc, a_sync);
        }
        Control control(pair_acc, steer_angle);
        VehicleModel vehicle_model;
        vehicle_model.Init(pair_wheel_base);
        State next_state = vehicle_model.UpdateState(init_state, control, sim_dt);

        CandidateTrajectoryPoint next_point;
        auto* path_pt = next_point.mutable_path_point();
        path_pt->set_x(next_state(0));
        path_pt->set_y(next_state(1));
        path_pt->set_theta(next_state(2));
        path_pt->set_kappa(std::tan(steer_angle) / pair_wheel_base);
        next_point.set_is_lead(false);
        next_point.set_v(next_state(3));
        next_point.set_a(pair_acc);
        next_point.set_delta(steer_angle);
        next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
        path_pt->set_s(obst_info.pt.path_point().s() + std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1)));
        obst_info.pt = next_point;

        {
          auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
          if (map_it != obstacle_key_index_map.end()) {
            scenario->mutable_key_obstacles(map_it->second)->add_trajectory()->Swap(&next_point);
          }
        }

        pnc::Box2d bounding_box(obst_info.pt.path_point().x(), obst_info.pt.path_point().y(),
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
        continue;
      }

      // Normal IDM+PP simulation for obstacles behind ego
      {
        std::string obst_ids;
        for (size_t k = 0; k < obst_vec.size(); ++k) {
          if (!obst_ids.empty()) obst_ids += ", ";
          obst_ids += obst_vec[k].obst_id;
        }
      }

      State init_state(obst_info.pt.path_point().x(), obst_info.pt.path_point().y(),
                       obst_info.pt.path_point().theta(), obst_info.pt.v());
      Control last_control(obst_info.pt.a(), std::atan(obst_info.pt.path_point().kappa() * obst_info.wheel_base));
      // Signed longitudinal acceleration along the obstacle heading.
      // It caps social vehicle acceleration in PropagateOneStep: a decelerating vehicle must not speed up.
      // The old magnitude let such vehicles accelerate.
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
      // Lateral PurePursuit path: if the obstacle has a prediction trajectory and no protection collision,
      // use the predicted trajectory laterally.
      // Otherwise (protection collision or no prediction), fall back to the lane reference line so that
      // the obstacle follows the lane center.
      const std::vector<pnc::PathPoint>* obst_target_path = &target_path;
      if (!obst_info.cached_path.empty()) { obst_target_path = &obst_info.cached_path; }
      // 前车不是自车时，采用CACC模型（与gap后车相同的纵向控制逻辑）。

      const bool is_cacc_forward = leading_id != "ego";
      State next_state;
      if (!PropagateOneStep(sim_dt, idm_params, pp_params, obst_info.wheel_base, init_state,
                            *obst_target_path, leading_lon_state, &last_control, &next_state,
                            /*use_cacc=*/false, /*lat_track_offset=*/0.0, leading_id, perception_acc,
                            obst_info.obst_id == gap_rear_id, is_cacc_forward,
                            /*use_path_theta=*/false, /*platoon_only=*/false, /*lc_avoid_target_id=*/"")) {
        return false;
      }

      CandidateTrajectoryPoint next_point;
      auto* path_pt = next_point.mutable_path_point();
      path_pt->set_x(next_state(0));
      path_pt->set_y(next_state(1));
      path_pt->set_theta(next_state(2));
      path_pt->set_kappa(std::tan(last_control(1)) / obst_info.wheel_base);
      next_point.set_is_lead(false);
      next_point.set_v(next_state(3));
      next_point.set_a(last_control(0));
      next_point.set_delta(last_control(1));
      next_point.set_relative_time(obst_info.pt.relative_time() + sim_dt);
      path_pt->set_s(obst_info.pt.path_point().s() + std::hypot(next_state(0) - init_state(0), next_state(1) - init_state(1)));
      obst_info.pt = next_point;

      {
        auto map_it = obstacle_key_index_map.find(obst_info.obst_id);
        if (map_it != obstacle_key_index_map.end()) {
          scenario->mutable_key_obstacles(map_it->second)->add_trajectory()->Swap(&next_point);
        }
      }

      pnc::Box2d bounding_box(obst_info.pt.path_point().x(), obst_info.pt.path_point().y(),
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
      rear_screen_bad_perception(obst_info, leading_is_ego);
    }
  }
  }  // pair_pass

  // 感知失真目标统一删除：后续步骤不再推演/判碰，也不会被选作 leading。
  for (const auto& bad_id : bad_perception_ids) {
    for (int k = scenario->key_obstacles_size() - 1; k >= 0; --k) {
      if (scenario->key_obstacles(k).id() == bad_id) {
        scenario->mutable_key_obstacles()->DeleteSubrange(k, 1);
        break;
      }
    }
    for (auto& kv : obstacle_groups_) {
      auto& vec = kv.second;
      vec.erase(std::remove_if(vec.begin(), vec.end(),
                               [&bad_id](const ObstacleInfo& o) { return o.obst_id == bad_id; }), vec.end());
    }
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] OtherAgents: removed bad-perception rear obs id=" << bad_id;
    }
  }
  return true;
}

void ForwardSimulation::InsertEgoToObstGroups(Frame* const frame, EudmScenario* const scenario) {
  const auto& ego_pt = scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  // Insert ego into its nearest reference line group (excluding the following/path trajectory reference line, e.g.
  // 9999), so that obstacle_groups_ indexed by the ego's nearest lane contains the ego.
  pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                     ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
                     : pnc::TruckHelper::TractorBox(ego_pt.path_point());
  std::string ego_lane_id = FindEgoLaneId(frame, pnc::Vec2d(ego_pt.path_point().x(), ego_pt.path_point().y()));
  if (ego_lane_id.empty() && LeadVehicle::Instance()->is_valided()) {
    auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
    if (platoon_ref_line != nullptr) {
      ego_lane_id = platoon_ref_line->reference_line().id();
    }
  }
  auto ego_nearest_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
  if (ego_nearest_ref_line == nullptr) return;
  // Remove ego from ALL reference line groups first, so that when the ego's nearest lane jumps,
  // the old lane's ego entry is cleaned up (no stale ego).
  for (auto& kv : obstacle_groups_) {
    auto& obst_vec = kv.second;
    for (auto iter = obst_vec.begin(); iter != obst_vec.end();) {
      if (iter->is_ego) {
        iter = obst_vec.erase(iter);
      } else {++iter; }
    }
  }
  auto& ego_lane_obst_group = obstacle_groups_[ego_nearest_ref_line->reference_line().id()];

  SLBoundary sl_boundary;
  if (!ego_nearest_ref_line->reference_line().GetSLBoundaryFast(ego_box, &sl_boundary)) return;
  ego_lane_obst_group.emplace_back(ObstacleInfo("ego", sl_boundary, ego_box, true,
      pnc::TruckConfigProvider::GetConfig().tractor_config().length(),
      pnc::TruckConfigProvider::GetConfig().tractor_config().width(),
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base(),
      ego_pt));
}

void ForwardSimulation::SortObstaclesOnEachLane() {
  for (auto& it : obstacle_groups_) {
    auto& obst_vec = it.second;
    std::sort(obst_vec.begin(), obst_vec.end(), [](const ObstacleInfo& a, const ObstacleInfo& b) {
                return a.sl_boundary.start_s() < b.sl_boundary.start_s();
              });
  }
}

bool ForwardSimulation::ConfirmBorrowTargetVehicle(
    Frame* const frame, const ObstacleInfo** borrow_target) const {
  if (borrow_target != nullptr) {
    *borrow_target = nullptr;
  }
  // 以本帧规划起点 plannig_start_point_ 构造自车 box（各仿真步统一基准）。
  const pnc::Box2d ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(
                plannig_start_point_.path_point())
          : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
  double min_front_dist = std::numeric_limits<double>::max();
  bool found = false;
  const ObstacleInfo* nearest = nullptr;
  const auto lead_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  for (const auto& kv : obstacle_groups_) {
    for (const auto& obs : kv.second) {
      // 自车与领航车均不作为待 borrow 的目标，直接跳过。
      if (obs.is_ego || obs.is_lead_vehicle) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: skip obs_id="
                << obs.obst_id << " reason=ego_or_lead is_ego=" << obs.is_ego
                << " is_lead=" << obs.is_lead_vehicle;
        }
        continue;
      }
      // 只筛选速度小于 1 m/s 的目标（借道针对低速/停滞车辆）。
      if (obs.pt.v() >= 1.0) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: skip obs_id="
                << obs.obst_id << " reason=too_fast v=" << obs.pt.v();
        }
        continue;
      }
      // 候选目标必须位于自车 box 正前方（含 0.3 m 容差）。
      if (!IsObstacleInFront(ego_box, obs.bounding_box, 0.3)) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: skip obs_id="
                << obs.obst_id << " reason=not_in_front";
        }
        continue;
      }
      // 横向重叠率（重叠宽度/两者较小车宽）须 >= 10%，避免把邻道车辆
      // 误选为待 borrow 目标。
      {
        const double ec = std::cos(ego_box.heading());
        const double es = std::sin(ego_box.heading());
        const pnc::Vec2d ego_c = ego_box.center();
        std::vector<pnc::Vec2d> obs_corners;
        obs.bounding_box.GetAllCorners(&obs_corners);
        double obs_l_min = std::numeric_limits<double>::max();
        double obs_l_max = -std::numeric_limits<double>::max();
        for (const auto& corner : obs_corners) {
          const double dx = corner.x() - ego_c.x();
          const double dy = corner.y() - ego_c.y();
          const double lat = -es * dx + ec * dy;
          obs_l_min = std::min(obs_l_min, lat);
          obs_l_max = std::max(obs_l_max, lat);
        }
        const double ego_half_w = ego_box.width() * 0.5;
        const double overlap = std::min(ego_half_w, obs_l_max) -
                               std::max(-ego_half_w, obs_l_min);
        const double min_width =
            std::min(ego_box.width(), obs.bounding_box.width());
        constexpr double kMinLateralOverlapRatio = 0.1;
        if (min_width > pnc::kMathEpsilon &&
            overlap < kMinLateralOverlapRatio * min_width) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: skip"
                  << " obs_id=" << obs.obst_id
                  << " reason=lateral_overlap_low ratio="
                  << (overlap / min_width);
          }
          continue;
        }
      }
      if (lead_ref_line == nullptr) {
        continue;
      }
      SLBoundary obs_sl_on_lead;
      if (lead_ref_line->reference_line().GetSLBoundary(
              obs.bounding_box, &obs_sl_on_lead)) {
        const double ego_half_width =
            pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;
        const double lead_corridor_half = ego_half_width + 0.1;
        const double obs_edge_l =
            std::fmin(std::fabs(obs_sl_on_lead.start_l()),
                      std::fabs(obs_sl_on_lead.end_l()));
        const double obs_overlap_l =
            std::fmin(obs_sl_on_lead.end_l(), lead_corridor_half) -
            std::fmax(obs_sl_on_lead.start_l(), -lead_corridor_half);
        if (obs_edge_l <= lead_corridor_half || obs_overlap_l > 0.0) {
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: skip"
                  << " obs_id=" << obs.obst_id
                  << " reason=on_lead_ref_line edge_l=" << obs_edge_l
                  << " overlap_l=" << obs_overlap_l
                  << " thr=" << lead_corridor_half;
          }
          continue;
        }
      } else continue;
      // 取沿自车朝向方向前方距离最小者，即离自车前方最近的待 borrow 目标。
      const double front_dist =
          FrontDistanceAlongHeading(ego_box, obs.bounding_box);
      if (!std::isfinite(front_dist)) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: skip obs_id="
                << obs.obst_id << " reason=bad_front_dist front_dist="
                << front_dist;
        }
        continue;
      }
      if (!found || front_dist < min_front_dist) {
        found = true;
        min_front_dist = front_dist;
        nearest = &obs;
      }
    }
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: found=" << found
          << " nearest_id=" << (nearest != nullptr ? nearest->obst_id : "none")
          << " front_dist=" << min_front_dist;
  }
  // 与 platoon-moderate 队列第一步选出的前车目标不一致时拒掉 borrow：
  // moderate 已推演成功说明"该跟谁"已有结论，borrow 不应绕另一辆车。
  // moderate 未在本帧成功推演（platoon_moderate_ok_ 为 false，含未启用
  // 虚拟障碍 Phase 1、borrow 先于 moderate 推演的情形）时不生效。
  if (found && nearest != nullptr && platoon_moderate_ok_ &&
      !platoon_moderate_leading_id_.empty() &&
      nearest->obst_id != platoon_moderate_leading_id_) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] ConfirmBorrowTargetVehicle: reject, "
            << "reason=borrow_target_mismatch borrow_target=" << nearest->obst_id
            << " platoon_moderate_leading=" << platoon_moderate_leading_id_;
    }
    return false;
  }
  if (borrow_target != nullptr) {
    *borrow_target = nearest;
  }
  return found;
}

// 借道（BORROW）相关：DetermineBorrowSide 选借道车道；PickBorrowEndPoint 选轨迹
// 终点；GenerateBorrowTrajectory 生成借道轨迹（两段五次 Bezier，曲率连续）后由
// EgoAgentForwardSimForBorrow 在 FindLeadVehicleOnBorrowPath 之前调用。
std::string ForwardSimulation::DetermineBorrowSide(
    const pnc::Box2d& target_box, Frame* const frame) {
  // borrow_lane_mod_ == 1（领航车车道与自车道不同）：要 borrow 的道即
  // 领航车所在车道。
  if (borrow_lane_mod_ == 1) {
    return lead_vehicle_target_lane_id_;
  }
  if (borrow_lane_mod_ != 2) {
    return "";
  }

  // mod==2（自车道场景）：在左右邻道参考线中选出要 borrow 的道。
  const auto left_ref_line = frame->GetLeftReferenceLineInfo();
  const auto right_ref_line = frame->GetRightReferenceLineInfo();
  if (left_ref_line == nullptr && right_ref_line == nullptr) {
    return "";
  }
  if (left_ref_line == nullptr) {
    return right_ref_line->path_id();
  }
  if (right_ref_line == nullptr) {
    return left_ref_line->path_id();
  }

  // 两侧都有参考线：待 borrow 车辆离哪条参考线远就往哪侧（远的一侧
  // 空间大）。按目标车体系并排区段内的线点统计最近横向间距。
  const double c = std::cos(target_box.heading());
  const double s = std::sin(target_box.heading());
  const pnc::Vec2d t_center = target_box.center();
  const double half_l = target_box.length() * 0.5;
  const double lon_lo = -half_l - 3.0;
  const double lon_hi = half_l + 3.0;
  double gap_left = std::numeric_limits<double>::max();
  double gap_right = std::numeric_limits<double>::max();
  const auto scan_gap =
      [&](const std::shared_ptr<ReferenceLineInfo>& info, bool left_side,
          double* gap) {
        for (const auto& rp : info->reference_line().reference_points()) {
          const double dx = rp.x() - t_center.x();
          const double dy = rp.y() - t_center.y();
          const double lon = c * dx + s * dy;
          const double lat = -s * dx + c * dy;
          if (lon < lon_lo || lon > lon_hi) {
            continue;
          }
          *gap = std::min(*gap, left_side ? lat : -lat);
        }
      };
  scan_gap(left_ref_line, true, &gap_left);
  scan_gap(right_ref_line, false, &gap_right);
  // 目标车不在任一参考线纵向覆盖区内时 gap 同为极大值，等值取左。
  return (gap_left >= gap_right) ? left_ref_line->path_id()
                                 : right_ref_line->path_id();
}

pnc::Vec2d ForwardSimulation::PickBorrowEndPoint(const pnc::Box2d& target_box,
                                                 const pnc::Box2d& ego_box,
                                                 BorrowSide side) {
  // 在自车坐标系(u=航向, n=左法向)下取目标 box 的支撑点：沿 u 取最前端、
  // 沿借道方向取最外端。支撑函数对目标航向连续，斜置/对向不会像逐角点比较
  // 那样跳变；同向直行时退化为此前的远侧角点。
  const double c = std::cos(target_box.heading());
  const double s = std::sin(target_box.heading());
  const pnc::Vec2d t_center = target_box.center();
  const double half_l = target_box.length() * 0.5;
  const double half_w = target_box.width() * 0.5;
  const double ec = std::cos(ego_box.heading());
  const double es = std::sin(ego_box.heading());
  const pnc::Vec2d ego_dir(ec, es);
  const pnc::Vec2d ego_lat(-es, ec);
  const double sg = (side == BorrowSide::kLeft) ? 1.0
                    : (side == BorrowSide::kRight) ? -1.0
                                                   : 0.0;

  double lon_fwd = -std::numeric_limits<double>::max();
  double lon_bwd = -std::numeric_limits<double>::max();
  double lat_ext = -std::numeric_limits<double>::max();
  for (int i = 0; i < 4; ++i) {
    const double bx = (i % 2 == 0) ? half_l : -half_l;
    const double by = (i < 2) ? half_w : -half_w;
    const pnc::Vec2d d(c * bx - s * by, s * bx + c * by);  // 角点 - 目标中心
    const double lon = d.InnerProd(ego_dir);
    lon_fwd = std::max(lon_fwd, lon);
    lon_bwd = std::max(lon_bwd, -lon);
    lat_ext = std::max(lat_ext, sg * d.InnerProd(ego_lat));
  }

  pnc::Vec2d end_pt;
  if (sg == 0.0) {
    // 正对目标后方：取自车前进方向的尾端(同向时即车尾中点)。
    end_pt = t_center - ego_dir * lon_bwd;
  } else {
    // 借道：最前端 + 借道方向最外端，使终点处目标 box 已让开借道侧。
    end_pt = t_center + ego_dir * lon_fwd + ego_lat * (sg * lat_ext);
  }

  // 兜底:终点必须明确位于自车车头之前。斜置/对向目标上得到的支撑点可能落在
  // 车头侧后方,投影到借道道参考线会得到"在自车之后"的 s,后续生成倒退/打圈
  // 的借道曲线(曲率爆掉)。此时沿自车前进方向前推一个最小前伸量。
  constexpr double kMinAheadOfEgoFront = 1.0;  // m
  const double d_ahead =
      (end_pt - ego_box.center()).InnerProd(ego_dir) - ego_box.length() * 0.5;
  if (d_ahead < kMinAheadOfEgoFront) {
    end_pt += ego_dir * (kMinAheadOfEgoFront - d_ahead);
  }
  return end_pt;
}

bool ForwardSimulation::GenerateBorrowTrajectory(
    Frame* const frame, const ObstacleInfo* borrow_target,
    const std::string& borrow_lane_id,
    std::vector<pnc::PathPoint>* const borrow_path) const {
  borrow_path->clear();
  // 目标车由 ConfirmBorrowTargetVehicle 传入，不再搜索。
  if (borrow_target == nullptr) {
    return false;
  }

  // 借道车道参考线由调用方经 DetermineBorrowSide 选定后传入。
  if (borrow_lane_id.empty()) {
    return false;
  }
  auto borrow_lane_ref_line = frame->FindReferenceLineInfoById(borrow_lane_id);
  if (borrow_lane_ref_line == nullptr) {
    return false;
  }
  const auto& leader_ref_line = borrow_lane_ref_line->reference_line();

  // end_point：PickBorrowEndPoint 的选点投影到借道车道参考线，取该点位置/航向。
  const pnc::Box2d borrow_ego_box =
      pnc::TruckStateProvider::is_trailer_jointed()
          ? pnc::TruckHelper::TractorTrailerBox(plannig_start_point_.path_point())
          : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
  // 借道方向：自车在借道道上 l<0 则向左 borrow，否则向右；投影失败按正后方。
  // 结果存 borrow_side_，侧向来车搜索同用。
  borrow_side_ = BorrowSide::kDirectlyBehind;
  pnc::SLPoint ego_on_borrow_sl;
  if (leader_ref_line.XYToSL(
          pnc::Vec2d(plannig_start_point_.path_point().x(),
                     plannig_start_point_.path_point().y()),
          &ego_on_borrow_sl)) {
    borrow_side_ = ego_on_borrow_sl.l() < 0.0 ? BorrowSide::kLeft
                                              : BorrowSide::kRight;
  }
  const pnc::Vec2d end_point_src = PickBorrowEndPoint(
      borrow_target->bounding_box, borrow_ego_box, borrow_side_);
  pnc::SLPoint end_sl;
  if (!leader_ref_line.XYToSL(end_point_src, &end_sl)) {
    return false;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] GenerateBorrowTrajectory: end_point_src=("
          << end_point_src.x() << ", " << end_point_src.y() << ") target=("
          << borrow_target->bounding_box.center().x() << ", "
          << borrow_target->bounding_box.center().y() << ")";
  }
  const double end_s = pnc::Clamp(end_sl.s(), 0.0, leader_ref_line.length());
  // 第二段（mid->end）终点锚沿借道道参考线前移量 (m)。
  // mid 为让障被外推后，该段"起终点连线方向"与两端航向的夹角（弦角）远大于两端航向
  // 差，航向必须先冲高再回落，曲率因此做成完整 S 形双峰（实测 +0.096 / -0.098，
  // |dκ/ds| 0.121）。终点锚沿参考线前移可压低弦角并拉长该段，峰值曲率与曲率变化率
  // 同时下降（实测 1m: max|κ| -10%、|dκ/ds| -16%；2m: -19%/-28%；3m: -27%/-38%）。
  // 航向/曲率仍取参考线，故与拼接的尾部点保持 G2 连续。前移后过障碍并回中心线更晚
  // 更缓，该段中后段（横向余量最大处）与目标的间距略降，最近点（mid 锚）不受影响。
  // 调大该值收益更大但并线更晚；置 0 即恢复原行为。
  constexpr double kBorrowSeg2EndExt = 3.0;
  // 前移量受参考线余量限制：尾部至少留 2m 供拼接，且前移后必须仍有参考线点。
  double seg2_end_ext = std::min(
      kBorrowSeg2EndExt,
      std::max(0.0, leader_ref_line.length() - end_s - 2.0));
  if (seg2_end_ext > 1e-6) {
    bool has_tail_after_ext = false;
    for (const auto& ref_pt : leader_ref_line.reference_points()) {
      if (ref_pt.s() > end_s + seg2_end_ext + 1e-9) {
        has_tail_after_ext = true;
        break;
      }
    }
    if (!has_tail_after_ext) {
      seg2_end_ext = 0.0;
    }
  }
  const double end_s_b = end_s + seg2_end_ext;
  const pnc::PathPoint end_point = leader_ref_line.GetReferencePoint(end_s_b);

  // 三锚点：start = 规划起点，end = 投影点，mid = 弦中点沿借道方向外推（量见下）。
  const pnc::PathPoint& start_point = plannig_start_point_.path_point();
  const pnc::Vec2d p_start(start_point.x(), start_point.y());
  const pnc::Vec2d p_end(end_point.x(), end_point.y());
  const double theta_start = start_point.theta();
  const double theta_end = end_point.theta();
  const pnc::Vec2d chord = p_end - p_start;
  const double chord_len = chord.Length();
  if (chord_len < 0.5) {
    // 起终点几乎重合（自车已到投影点），没有绕行空间。
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] GenerateBorrowTrajectory: chord too short, "
            << "chord_len=" << chord_len;
    }
    return false;
  }
  const pnc::Vec2d dir_chord = chord * (1.0 / chord_len);
  const pnc::Vec2d dir_start(std::cos(theta_start), std::sin(theta_start));
  const pnc::Vec2d dir_end(std::cos(theta_end), std::sin(theta_end));
  // mid 切向取两端航向的角平分线（两段共用，避免钉死弦向造成曲率尖峰）；
  // 两端接近反向时角平分线退化，回退弦向。
  constexpr double kBisectMinLen = 0.2;  // |dir_start+dir_end|=2cos(dTheta/2)
  const pnc::Vec2d dir_sum = dir_start + dir_end;
  const double sum_len = dir_sum.Length();
  const pnc::Vec2d dir_mid =
      sum_len > kBisectMinLen ? dir_sum * (1.0 / sum_len) : dir_chord;

  // 借道方向单位法向：弦向左侧为 +nrm，向右 borrow / 方位未定时取反。
  constexpr double kMathEps = pnc::kMathEpsilon;
  const pnc::Vec2d nrm(-chord.y() / chord_len, chord.x() / chord_len);
  const pnc::Vec2d out = (borrow_side_ == BorrowSide::kLeft)
                             ? nrm
                             : pnc::Vec2d(-nrm.x(), -nrm.y());
  const pnc::Vec2d p_center = (p_start + p_end) * 0.5;

  // 端点曲率边界条件：起点取规划起点曲率（与上一帧轨迹连续）、终点取参考线
  // 曲率（与拼接的参考线点连续）、mid 取 0（S 弯拱顶为拐点，两段共用即连续）。
  // 起点/终点曲率夹到 ±0.2 防野值。
  constexpr double kMaxAnchorKappa = 0.2;
  constexpr double kappa_mid = 0.0;
  const double kappa_start = pnc::Clamp(
      start_point.kappa(), -kMaxAnchorKappa, kMaxAnchorKappa);
  const double kappa_end = pnc::Clamp(
      end_point.kappa(), -kMaxAnchorKappa, kMaxAnchorKappa);

  // 两段五次 Bezier（start->mid、mid->end）：6 个控制点由两端「位置+切向+
  // 曲率」唯一确定（G2 Hermite）：
  //   P0=Q0, P1=Q0+T0/5, P2=Q0+2·T0/5+D0/20,
  //   P5=Q1, P4=Q1-T1/5, P3=Q1-2·T1/5+D1/20,
  // T=a·u、D=κ·a²·n。端点曲率精确成立，两段在 mid 共享切向与曲率 0，故整条
  // 曲线曲率连续（G2）。臂长 a 取弦向在切向上的投影并夹在 [0.7,1.0]×弦长。
  struct QuinticSegment {
    pnc::Vec2d c[6];  // P0..P5
  };
  auto make_quintic = [](const pnc::Vec2d& q0, const pnc::Vec2d& u0,
                         const double k0, const pnc::Vec2d& q1,
                         const pnc::Vec2d& u1, const double k1,
                         QuinticSegment* const seg) {
    const pnc::Vec2d cv = q1 - q0;
    const double cv_len = cv.Length();
    const double arm_lo = std::max(0.7 * cv_len, 1e-3);
    const double arm_hi = std::max(cv_len, arm_lo);
    const double a0 = pnc::Clamp(cv.InnerProd(u0), arm_lo, arm_hi);
    const double a1 = pnc::Clamp(cv.InnerProd(u1), arm_lo, arm_hi);
    const pnc::Vec2d t0 = u0 * a0;
    const pnc::Vec2d t1 = u1 * a1;
    const pnc::Vec2d d0 = pnc::Vec2d(-u0.y(), u0.x()) * (k0 * a0 * a0);
    const pnc::Vec2d d1 = pnc::Vec2d(-u1.y(), u1.x()) * (k1 * a1 * a1);
    seg->c[0] = q0;
    seg->c[1] = q0 + t0 * 0.2;
    seg->c[2] = q0 + t0 * 0.4 + d0 * 0.05;
    seg->c[3] = q1 - t1 * 0.4 + d1 * 0.05;
    seg->c[4] = q1 - t1 * 0.2;
    seg->c[5] = q1;
  };

  // 五次 Bezier 求值：位置、一阶导（切向）、二阶导（曲率用）。
  auto quintic_eval = [](const QuinticSegment& seg, const double t,
                         pnc::Vec2d* const pos, pnc::Vec2d* const d1,
                         pnc::Vec2d* const d2) {
    const double u = 1.0 - t;
    const double b0 = u * u * u * u * u;
    const double b1 = 5.0 * u * u * u * u * t;
    const double b2 = 10.0 * u * u * u * t * t;
    const double b3 = 10.0 * u * u * t * t * t;
    const double b4 = 5.0 * u * t * t * t * t;
    const double b5 = t * t * t * t * t;
    *pos = seg.c[0] * b0 + seg.c[1] * b1 + seg.c[2] * b2 + seg.c[3] * b3 +
           seg.c[4] * b4 + seg.c[5] * b5;
    *d1 = (seg.c[1] - seg.c[0]) * (5.0 * u * u * u * u) +
          (seg.c[2] - seg.c[1]) * (20.0 * u * u * u * t) +
          (seg.c[3] - seg.c[2]) * (30.0 * u * u * t * t) +
          (seg.c[4] - seg.c[3]) * (20.0 * u * t * t * t) +
          (seg.c[5] - seg.c[4]) * (5.0 * t * t * t * t);
    *d2 = (seg.c[2] - seg.c[1] * 2.0 + seg.c[0]) * (20.0 * u * u * u) +
          (seg.c[3] - seg.c[2] * 2.0 + seg.c[1]) * (60.0 * u * u * t) +
          (seg.c[4] - seg.c[3] * 2.0 + seg.c[2]) * (60.0 * u * t * t) +
          (seg.c[5] - seg.c[4] * 2.0 + seg.c[3]) * (20.0 * t * t * t);
  };

  QuinticSegment segs[2];
  // 全局参数 u∈[0,1]：u<=0.5 为 A 段（局部参数 2u），否则 B 段（局部
  // 2(u-0.5)）。
  auto eval_global = [&](const double u, pnc::Vec2d* const pos,
                         pnc::Vec2d* const d1, pnc::Vec2d* const d2) {
    if (u <= 0.5) {
      quintic_eval(segs[0], u * 2.0, pos, d1, d2);
    } else {
      quintic_eval(segs[1], (u - 0.5) * 2.0, pos, d1, d2);
    }
  };

  // 按弧长等分取点（0.5m/点、至少 6 点）：稠密采样建弧长-参数表后插值求值。
  // mid 外推量作入参便于按间距迭代修正。返回曲线总弧长。
  pnc::Vec2d p_mid = p_center;
  auto build_curve = [&](const double mid_push,
                         std::vector<pnc::PathPoint>* const pts) {
    p_mid = p_center + out * mid_push;
    make_quintic(p_start, dir_start, kappa_start, p_mid, dir_mid, kappa_mid,
                 &segs[0]);
    make_quintic(p_mid, dir_mid, kappa_mid, p_end, dir_end, kappa_end,
                 &segs[1]);
    pts->clear();
    constexpr int kArcStepsPerSeg = 200;
    std::vector<double> arc_u;
    std::vector<double> arc_s;
    arc_u.reserve(2 * kArcStepsPerSeg + 1);
    arc_s.reserve(2 * kArcStepsPerSeg + 1);
    pnc::Vec2d pos;
    pnc::Vec2d d1;
    pnc::Vec2d d2;
    eval_global(0.0, &pos, &d1, &d2);
    pnc::Vec2d prev = pos;
    arc_u.push_back(0.0);
    arc_s.push_back(0.0);
    for (int k = 1; k <= 2 * kArcStepsPerSeg; ++k) {
      const double u = static_cast<double>(k) / (2 * kArcStepsPerSeg);
      eval_global(u, &pos, &d1, &d2);
      arc_u.push_back(u);
      arc_s.push_back(arc_s.back() + (pos - prev).Length());
      prev = pos;
    }
    const double curve_len = arc_s.back();
    // 段数 = max(5, ceil(L/0.5m))，曲线短时靠最少 6 点保采样密度。
    constexpr double kPointSpacing = 0.5;  // m
    const int intervals =
        std::max(5, static_cast<int>(std::ceil(curve_len / kPointSpacing)));
    const int num_pts = intervals + 1;
    const double arc_spacing = curve_len / static_cast<double>(intervals);
    size_t seg_idx = 0;
    for (int i = 0; i < num_pts; ++i) {
      // 目标弧长；末点直接取全弧长，避免累积舍入使终点偏离 p_end。
      const double target_s =
          (i == num_pts - 1) ? curve_len : arc_spacing * i;
      while (seg_idx + 2 < arc_s.size() && arc_s[seg_idx + 1] < target_s) {
        ++seg_idx;
      }
      const double interval = arc_s[seg_idx + 1] - arc_s[seg_idx];
      const double frac = interval > kMathEps
          ? pnc::Clamp((target_s - arc_s[seg_idx]) / interval, 0.0, 1.0)
          : 0.0;
      const double u =
          arc_u[seg_idx] + (arc_u[seg_idx + 1] - arc_u[seg_idx]) * frac;
      eval_global(u, &pos, &d1, &d2);
      pnc::PathPoint pt;
      pt.set_x(pos.x());
      pt.set_y(pos.y());
      pt.set_theta(std::atan2(d1.y(), d1.x()));
      const double speed_sq = d1.x() * d1.x() + d1.y() * d1.y();
      if (speed_sq > kMathEps * kMathEps) {
        pt.set_kappa((d1.x() * d2.y() - d1.y() * d2.x()) /
                     std::pow(speed_sq, 1.5));
      }
      // s 即弧长目标（沿整条轨迹从 0 起算）；领航尾部从 curve_len 续接。
      pt.set_s(target_s);
      pts->emplace_back(pt);
    }
    return curve_len;
  };

  // 自车 box 到目标 box 的净距（车体系 lon/lat 合成），并给出横向需补足量，
  // 用于满足下游 MCTO 需要的 0.7m buffer。
  constexpr double kBorrowBoxBuffer = 0.7;  // m，硬性下限
  // 求解按“下限 + 余量”：模型为刚性组合车 box（未含挂车铰接摆动）。
  constexpr double kSolveBoxBuffer = kBorrowBoxBuffer + 0.6;  // m
  auto clearance_at = [&](const pnc::PathPoint& pp, const double buffer,
                          double* const lat_deficit) {
    const pnc::Box2d ego_box =
        pnc::TruckStateProvider::is_trailer_jointed()
            ? pnc::TruckHelper::TractorTrailerBox(pp)
            : pnc::TruckHelper::TractorBox(pp);
    double lon_gap = 0.0;
    double lat_gap = 0.0;
    pnc::Box2d::ComputeLonLatGap(ego_box, borrow_target->bounding_box,
                                 &lon_gap, &lat_gap);
    // 纵向间隙已足够大时不再要求横向间隙，否则要求横向补足到
    // hypot(lon_gap, lat_gap) >= kBorrowBoxBuffer。
    const double need_lat =
        lon_gap < buffer
            ? std::sqrt(buffer * buffer - lon_gap * lon_gap)
            : 0.0;
    *lat_deficit = std::max(0.0, need_lat - lat_gap);
    return std::hypot(lon_gap, lat_gap);
  };

  // mid 外推量由“自车 box 距目标 box ≥ kBorrowBoxBuffer”反解：外推越小曲率
  // 越小（下游转角→限速表给的限速越高），但外推不足会让长组合车贴得过近，
  // 故取刚好满足间距的最小值。逐点按整条组合车 box 判定（车头先于后轴参考点
  // 到达目标侧方），首点不参与。递增试探 + 二分收紧，非优化求解。
  constexpr double kMaxMidPush = 3.0;     // mid 外推上限 (m)，防曲率过大
  constexpr double kClearanceTol = 0.02;  // 间距收敛容差 (m)
  constexpr int kMaxPushGrow = 5;         // 递增试探次数上限
  constexpr int kMaxPushBisect = 3;       // 二分收紧次数上限
  std::vector<pnc::PathPoint> curve_pts;
  std::vector<pnc::PathPoint> best_pts;
  // 返回该外推量下的最大横向不足量（<= kClearanceTol 即处处满足）。
  // 间距优先：曲率不作阻断——借道段很短时压曲率会把间距压到 0.2~0.3m，导致
  // 下游 MCTO 贴太近不敢起步。
  auto eval_push = [&](const double push, std::vector<pnc::PathPoint>* const pts) {
    build_curve(push, pts);
    double max_deficit = 0.0;
    for (size_t i = 1; i < pts->size(); ++i) {
      double lat_deficit = 0.0;
      clearance_at((*pts)[i], kSolveBoxBuffer, &lat_deficit);
      max_deficit = std::max(max_deficit, lat_deficit);
    }
    return max_deficit;
  };
  double mid_push = 0.0;
  double best_push = 0.0;
  double best_deficit = std::numeric_limits<double>::max();
  double push_lo = 0.0;   // 已知不满足的最小外推量
  double push_hi = -1.0;  // 已知满足的最小外推量（<0 表示尚未找到可行解）
  double deficit = eval_push(0.0, &curve_pts);
  best_deficit = deficit;
  best_pts = curve_pts;
  if (deficit <= kClearanceTol) {
    push_hi = 0.0;
  } else {
    for (int iter = 0; iter < kMaxPushGrow && push_hi < 0.0; ++iter) {
      mid_push = std::min(mid_push + deficit + 0.05, kMaxMidPush);
      deficit = eval_push(mid_push, &curve_pts);
      if (deficit < best_deficit) {
        best_deficit = deficit;
        best_push = mid_push;
        best_pts = curve_pts;
      }
      if (deficit <= kClearanceTol) {
        push_hi = mid_push;
      } else {
        push_lo = mid_push;
        if (mid_push >= kMaxMidPush - 1e-9) break;
      }
    }
    // 二分收紧到“刚好满足”，减小外推量即减小曲率。
    for (int iter = 0; iter < kMaxPushBisect && push_hi >= 0.0; ++iter) {
      const double push_mid = 0.5 * (push_lo + push_hi);
      if (push_hi - push_lo < 0.02) break;
      deficit = eval_push(push_mid, &curve_pts);
      if (deficit <= kClearanceTol) {
        push_hi = push_mid;
        best_deficit = deficit;
        best_push = push_mid;
        best_pts = curve_pts;
      } else {
        push_lo = push_mid;
      }
    }
  }
  mid_push = best_push;
  // 用选定外推量重建最终曲线，保证打印的 mid/弧长/峰值曲率与输出轨迹一致。
  const double curve_len = build_curve(mid_push, &curve_pts);
  double max_abs_kappa = 0.0;
  for (const auto& pp : curve_pts) {
    max_abs_kappa = std::max(max_abs_kappa, std::fabs(pp.kappa()));
  }
  borrow_path->assign(curve_pts.begin(), curve_pts.end());
  const int bezier_pts = static_cast<int>(borrow_path->size());

  // 拼接 end_point 沿前方的领航车目标车道轨迹点（s > end_s_b，最多 20 个），
  // 位置/航向/曲率取参考线点，s 沿用整条轨迹的累计值。终点锚前移时从新锚点续接。
  constexpr int kLeaderTailPoints = 20;
  double last_x = borrow_path->back().x();
  double last_y = borrow_path->back().y();
  double cumulative_s = borrow_path->back().s();
  int appended = 0;
  for (const auto& ref_pt : leader_ref_line.reference_points()) {
    if (ref_pt.s() <= end_s_b) {
      continue;
    }
    if (appended >= kLeaderTailPoints) {
      break;
    }
    pnc::PathPoint pt = ref_pt;
    cumulative_s += std::hypot(pt.x() - last_x, pt.y() - last_y);
    pt.set_s(cumulative_s);
    last_x = pt.x();
    last_y = pt.y();
    borrow_path->emplace_back(pt);
    ++appended;
  }
  if (appended == 0) {
    // 投影点已位于领航车目标车道参考线末端，无前方段可拼接，生成失败。
    return false;
  }

  if (FLAGS_enable_eudm_debug_print) {
    // 整条轨迹上自车 box 到目标 box 的最小间距。
    double min_clearance = std::numeric_limits<double>::max();
    for (const auto& bp : *borrow_path) {
      double lat_deficit = 0.0;
      min_clearance =
          std::min(min_clearance, clearance_at(bp, kBorrowBoxBuffer, &lat_deficit));
    }
    AINFO << "[EUDM/ForwardSim] GenerateBorrowTrajectory: target="
          << borrow_target->obst_id << " end_s=" << end_s
          << " bezier_pts=" << bezier_pts
          << " leader_tail_pts=" << appended
          << " mid_push=" << mid_push << " curve_len=" << curve_len
          << " max_abs_kappa=" << max_abs_kappa
          << " min_clearance=" << min_clearance
          << " seg2_end_ext=" << seg2_end_ext;
    // 曲线上 5 个点（start/A 中点/mid/B 中点/end），供 plot 脚本逼近绘制。
    pnc::Vec2d a_half;
    pnc::Vec2d b_half;
    pnc::Vec2d dt1;
    pnc::Vec2d dt2;
    eval_global(0.25, &a_half, &dt1, &dt2);
    eval_global(0.75, &b_half, &dt1, &dt2);
    // 缓存 5 点供复用帧重打 BORROW_BEZIER（日志轮转后脚本仍能解析）。
    borrow_bezier_pts_ = {p_start, a_half, p_mid, b_half, p_end};
    AINFO << "[EUDM/ForwardSim] BORROW_BEZIER "
          << p_start.x() << " " << p_start.y() << " "
          << a_half.x() << " " << a_half.y() << " "
          << p_mid.x() << " " << p_mid.y() << " "
          << b_half.x() << " " << b_half.y() << " "
          << p_end.x() << " " << p_end.y();
    // 逐点打印（上方 target= 摘要行为分组标记）。
    for (const auto& bp : *borrow_path) {
      AINFO << "[EUDM/ForwardSim] BORROW_PATH " << bp.x() << " " << bp.y()
            << " " << bp.theta() << " " << bp.kappa() << " " << bp.s();
    }
  }
  return true;
}

// 把缓存的借道轨迹由"生成/上次变换时的坐标系"刚体变换到当帧坐标系。
// 背景：planning 在 --use_utm_coordinate=false 下，每周期把所有输入按当帧定位位姿
// 重新表达（坐标系原点 = 当帧定位位姿，见 PathPointPropagate），而 borrow_path_ 是
// 跨 planning 周期复用的静态缓存，若不处理就会相对真实空间整体漂移（平移 v·Δt
// 累积 + 航向旋转）。这里按"生成时位姿 → 当帧位姿"做一次刚体变换：x/y 平移 + 航向
// 旋转，kappa 与 s 在刚体变换下不变，故轨迹形状完全保持。轨迹首点位于车身后方是
// 正常的（与参考线向后延伸同理）：前向仿真起点取自车当前推演状态、PurePursuit 以
// 自车位置找最近点预瞄、前车搜索用同一折线上的相对 s 差，都不依赖首点位置。
// 返回 false 表示缓存不可用（位姿无效 / 单帧位移或航向跳变过大 / 目标车已明显移动），
// 调用方应清空缓存重新生成。
bool ForwardSimulation::PropagateBorrowPathToCurrentFrame() {
  if (borrow_path_.empty()) {
    return false;
  }
  // UTM 坐标下坐标全局一致，跨帧无需变换。
  if (FLAGS_use_utm_coordinate) {
    return true;
  }
  const pnc::LocalizePose cur_pose = pnc::TruckStateProvider::localize_pose();
  if (!borrow_path_localize_pose_.is_valid || !cur_pose.is_valid) {
    return false;
  }
  const double dx = cur_pose.x - borrow_path_localize_pose_.x;
  const double dy = cur_pose.y - borrow_path_localize_pose_.y;
  const double dxy = std::hypot(dx, dy);
  const double dtheta = pnc::NormalizeAngle(cur_pose.heading -
                                            borrow_path_localize_pose_.heading);
  // 定位重置 / 回放跳帧：位移或航向跳变过大时纯刚体变换会失真，交给重生成。
  constexpr double kMaxPropagateShift = 3.0;  // m，单帧允许的最大位移
  constexpr double kMaxPropagateYaw = 0.35;   // rad，单帧允许的最大航向变化
  if (dxy > kMaxPropagateShift || std::fabs(dtheta) > kMaxPropagateYaw) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] PropagateBorrowPath: drop cache, pose jump "
            << "dxy=" << dxy << " dtheta=" << dtheta;
    }
    return false;
  }
  // 目标车 box 与轨迹同步变换到当帧坐标系后再比较位移，避免跨坐标系直接比较。
  pnc::Box2d target_box_in_cur = borrow_path_target_box_;
  if (borrow_path_target_box_.length() > 1e-6) {
    pnc::PathPoint box_pt;
    box_pt.set_x(borrow_path_target_box_.center().x());
    box_pt.set_y(borrow_path_target_box_.center().y());
    box_pt.set_theta(borrow_path_target_box_.heading());
    pnc::PathPointPropagate(borrow_path_localize_pose_, cur_pose, &box_pt);
    target_box_in_cur =
        pnc::Box2d(box_pt.x(), box_pt.y(), box_pt.theta(),
                   borrow_path_target_box_.length(),
                   borrow_path_target_box_.width());
    // 目标车已明显移动时，绕行几何不再成立（轨迹只保证绕开生成时的目标车位置）。
    constexpr double kMaxTargetShift = 1.0;  // m
    if (borrow_target_ != nullptr) {
      const double target_shift =
          (borrow_target_->bounding_box.center() - target_box_in_cur.center())
              .Length();
      if (target_shift > kMaxTargetShift) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] PropagateBorrowPath: drop cache, target "
                << "moved " << target_shift << " target="
                << borrow_target_->obst_id;
        }
        return false;
      }
    }
  }
  for (auto& pt : borrow_path_) {
    pnc::PathPointPropagate(borrow_path_localize_pose_, cur_pose, &pt);
  }
  for (auto& v : borrow_bezier_pts_) {
    double x = v.x();
    double y = v.y();
    pnc::PathPointPropagate(borrow_path_localize_pose_, cur_pose, &x, &y);
    v = pnc::Vec2d(x, y);
  }
  // 基准位姿同步为当帧，避免下一帧重复叠加本次变换。
  borrow_path_localize_pose_ = cur_pose;
  borrow_path_target_box_ = target_box_in_cur;
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateBorrowPath: dxy=" << dxy
          << " dtheta=" << dtheta << " pts=" << borrow_path_.size();
  }
  return true;
}

// 借道前置门控 + 借道轨迹准备：原 EgoAgentForwardSimForBorrow 中差异 7/6/5/
// 9/8/11 的门控逻辑封装于此，由 SimulateOneFuture 在动作序列含 BORROW 时每
// 个 scenario 调用一次（此时 obstacle_groups_ 已由 PrepareSimScenario 重建）。
// 检查基准统一取本帧规划起点 plannig_start_point_。通过后直接写入成员
// borrow_target_/borrow_target_id_/borrow_path_ 供 EgoAgentForwardSimForBorrow
// 各仿真步复用；任一检查不过返回
// false 并清零 borrow_target_/borrow_target_id_（差异 11 拒绝时同时清空
// borrow_path_）。
bool ForwardSimulation::PrepareBorrowTargetAndPath(Frame* const frame) {
  // 差异 7：仅当 borrow_target_id_ 为空（无缓存目标）才做前提门控，已有缓存
  // 目标车时跳过。
  if (borrow_target_id_.empty()) {
    // 前提门控合并，任一不满足即判该序列无效：
    //   1) platoon-moderate 队列本帧推演成功（有跟车结论，借道才有依据）；
    //   2) 自车规划起点速度 <= 1 m/s（否则来不及完成借道）；
    //   3) DCP 树中存在非 platoon 的横向备选（即允许横向决策）。DCP 树全是
    //      platoon 序列时说明是纯编队跟车场景，静止障碍应由领航车绕行、自车
    //      跟随，禁止借道。
    if (!platoon_moderate_ok_ || plannig_start_point_.v() > 1.0 ||
        all_sequences_platoon_) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
              << "reason=premise_gate platoon_moderate_ok=" << platoon_moderate_ok_
              << " v=" << plannig_start_point_.v()
              << " all_sequences_platoon=" << all_sequences_platoon_;
      }
      borrow_target_ = nullptr;
      borrow_target_id_.clear();
      return false;
    }
    // 自车起始点与领航车航向差 >45°：二者不在同一行驶方向（对向、掉头或定位
    // 异常），此时按静止车绕行没有意义，直接判该序列无效。
    if (LeadVehicle::Instance()->is_valided()) {
      const double ego_heading = plannig_start_point_.path_point().theta();
      const double lead_heading =
          LeadVehicle::Instance()->current_path_point().theta();
      const double heading_diff =
          std::fabs(pnc::NormalizeAngle(ego_heading - lead_heading));
      if (heading_diff > 45.0 * M_PI / 180.0) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
                << "reason=lead_heading_diff ego_heading=" << ego_heading
                << " lead_heading=" << lead_heading
                << " diff_deg=" << heading_diff * 180.0 / M_PI;
        }
        borrow_target_ = nullptr;
        borrow_target_id_.clear();
        return false;
      }
    }
  }
  // 缓存刷新：本函数每 scenario 在 PrepareSimScenario 重建 obstacle_groups_
  // 之后被调用，上一 future 缓存的 borrow_target_ 指向已销毁的旧存储（悬垂），
  // 故只要已缓存 borrow_target_id_，就按 id 在当前组中重找并刷新
  // borrow_target_（找不到置空，后续门控/确认按空值重新判定）。
  if (!borrow_target_id_.empty()) {
    const ObstacleInfo* cached_target = nullptr;
    for (const auto& kv : obstacle_groups_) {
      for (const auto& obs : kv.second) {
        if (!obs.is_ego && obs.obst_id == borrow_target_id_) {
          cached_target = &obs;
          break;
        }
      }
      if (cached_target != nullptr) break;
    }
    borrow_target_ = cached_target;
  }

  // 差异 5：仅当 borrow_target_ 为空才做目标车确认（上面的缓存刷新已命中
  // 时直接使用）。调用 ConfirmBorrowTargetVehicle 重新搜索（以自车 box 遍历
  // obstacle_groups_，IsObstacleInFront + FrontDistanceAlongHeading 找最近
  // 前车）。自车前方无目标车辆时，借道动作没有对象，该序列无效，直接返回
  // false。确认到的目标车指针写入成员 borrow_target_，供下方
  // GenerateBorrowTrajectory 直接使用。
  if (borrow_target_ == nullptr) {
    if (!ConfirmBorrowTargetVehicle(frame, &borrow_target_)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
              << "reason=no_borrow_target";
      }
      borrow_target_ = nullptr;
      borrow_target_id_.clear();
      borrow_path_.clear();
      borrow_bezier_pts_.clear();
      borrow_lane_id_.clear();
      return false;
    }
    borrow_target_id_ = borrow_target_->obst_id;
  }
  // 差异 9：确认待 borrow 目标后，检查自车在领航车历史轨迹所在侧有无侧方
  // 车辆：自车相对轨迹的侧向由 ego_platoon_l_ 判定（l > 0 自车在轨迹左侧，
  // 检查自车左侧；否则检查右侧）。该侧存在 ≤4m 的侧方车辆说明借道空间被占，
  // 借道动作不成立，直接返回 false（无侧方车或车在 4m 外则放行）。基准 box
  // 与 ConfirmBorrowTargetVehicle 一致，取本帧规划起点自车 box（挂车连接时
  // 为牵引车+挂车组合 box）。
  {
    const pnc::Box2d borrow_ego_box =
        pnc::TruckStateProvider::is_trailer_jointed()
            ? pnc::TruckHelper::TractorTrailerBox(
                  plannig_start_point_.path_point())
            : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
    const double side_sign = (ego_platoon_l_ > 0.0) ? -1.0 : 1.0;
    double best_dist = 0.0;
    const ObstacleInfo* side_obs = FindNearestLcSideObstacle(
        borrow_ego_box, side_sign, &best_dist, true);
    if (side_obs != nullptr && best_dist <= 4.0) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
              << "side obs=" << side_obs->obst_id
              << " on ego side of leader traj, side_sign=" << side_sign
              << " ego_platoon_l=" << ego_platoon_l_
              << " dist=" << best_dist;
      }
      borrow_target_ = nullptr;
      borrow_target_id_.clear();
      return false;
    }
  }
  // 缓存命中（或刚确认）的目标车若速度已大于 1 m/s——借道只针对 <1 m/s 的
  // 低速/停滞车辆，阈值与 ConfirmBorrowTargetVehicle 的筛选一致——目标车已
  // 驶离、不再成立：清空 borrow_target_/borrow_target_id_，该序列直接返回
  // false（差异 11 会解引用 borrow_target_，此处不能只清空不返回）。
  if (borrow_target_ != nullptr && borrow_target_->pt.v() > 1.0) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
            << "reason=target_speed_up, target=" << borrow_target_->obst_id
            << " v=" << borrow_target_->pt.v();
    }
    borrow_target_ = nullptr;
    borrow_target_id_.clear();
    return false;
  }

  // 差异 6：仅当 borrow_target_id_ 为空（无缓存目标 id）才做车道场景判定，
  // 已有缓存目标车时跳过。领航车目标车道与自车所在车道不一致时
  // borrow_lane_mod_ 置 1（变道邻车道场景），一致时置 2（自车道场景），
  // 不再据此返回 false。自车车道以本帧规划起点查询（FindEgoLaneId 已排除
  // 领航历史轨迹参考线），与 ConfirmBorrowTargetVehicle 的统一基准一致。
  if (!borrow_target_id_.empty()) {
    const pnc::Vec2d ego_xy(plannig_start_point_.path_point().x(),
                            plannig_start_point_.path_point().y());
    const std::string ego_lane_id = FindEgoLaneId(frame, ego_xy);
    borrow_lane_mod_ =
        (lead_vehicle_target_lane_id_ != ego_lane_id) ? 1 : 2;
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: borrow_lane_mod="
            << borrow_lane_mod_ << " lead_target_lane="
            << lead_vehicle_target_lane_id_ << " ego_lane=" << ego_lane_id;
    }

    // 自车道场景（mod==2）：领航车须在待 borrow 目标车前方足够远处（沿
    // 自车车道参考线的纵向投影距离 > 自车全长 + 5m），绕开目标车后才有
    // 并回领航车后方的车位空间；不满足（含领航失效/投影失败）则不触发
    // borrow，直接判该序列无效。
    if (borrow_lane_mod_ == 2) {
      // 自车道场景（mod==2）只针对"静止"的待 borrow 车：目标车若还有速度
      // （> 0.01 m/s），说明它在动、或会自行驶离，按静止车绕行会生成过时的
      // 借道轨迹，直接判该序列无效。
      borrow_target_ = nullptr;
      borrow_target_id_.clear();
      return false;
      const auto* lead = LeadVehicle::Instance();
      auto ego_lane_ref_line = frame->FindReferenceLineInfoById(ego_lane_id);
      pnc::SLPoint lead_sl;
      pnc::SLPoint target_sl;
      const pnc::Box2d gate_ego_box =
          pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(
                    plannig_start_point_.path_point())
              : pnc::TruckHelper::TractorBox(plannig_start_point_.path_point());
      bool lead_far_enough = false;
      double lead_to_target_longi = 0.0;
      if (lead->is_valided() && ego_lane_ref_line != nullptr &&
          ego_lane_ref_line->reference_line().XYToSL(
              pnc::Vec2d(lead->current_path_point().x(),
                         lead->current_path_point().y()),
              &lead_sl) &&
          ego_lane_ref_line->reference_line().XYToSL(
              borrow_target_->bounding_box.center(), &target_sl)) {
        lead_to_target_longi = lead_sl.s() - target_sl.s();
        lead_far_enough =
            lead_to_target_longi > gate_ego_box.length() + 5.0;
      }
      if (!lead_far_enough) {
        if (FLAGS_enable_eudm_debug_print) {
          AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
                << "reason=lead_too_close_to_target, longi="
                << lead_to_target_longi << " ego_len="
                << gate_ego_box.length() << " (need > ego_len+5)";
        }
        borrow_target_ = nullptr;
        borrow_target_id_.clear();
        return false;
      }
    }
  }

  // 差异 8：borrow_lane_mod_ 为 1（变道邻车道）或 2（自车道）且 borrow_path_
  // 为空时调用 GenerateBorrowTrajectory 生成借道轨迹（Bezier 段 + borrow
  // 道前方段）存入 borrow_path_；非空直接复用（构造时清空一次、拒绝路径
  // 清空），保证同一前向仿真序列各步的借道轨迹一致；生成失败则该序列无效，
  // 直接返回 false。要 borrow 的道由 DetermineBorrowSide 在本函数之前选出：
  // mod==1 为领航车所在车道，mod==2 为选出的邻道；选不出道同样视为失败。
  //
  // 复用前先做帧间坐标变换：坐标系原点每 planning 周期重建（--use_utm_coordinate
  // =false），缓存的轨迹必须由"生成时/上次变换的位姿"刚体变换到当帧位姿，否则会
  // 相对真实空间整体漂移。变换失败（位姿无效、跳变过大、目标车明显移动）则清空
  // 缓存，走下面的重新生成。
  if (!borrow_path_.empty() && !PropagateBorrowPathToCurrentFrame()) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: drop cached "
            << "borrow_path (propagate failed)";
    }
    borrow_path_.clear();
    borrow_bezier_pts_.clear();
    borrow_path_localize_pose_ = pnc::LocalizePose();
    borrow_path_target_box_ = pnc::Box2d();
  }
  if ((borrow_lane_mod_ == 1 || borrow_lane_mod_ == 2) &&
      borrow_path_.empty()) {
    const std::string borrow_lane_id = DetermineBorrowSide(
        borrow_target_->bounding_box, frame);
    if (borrow_lane_id.empty() ||
        !GenerateBorrowTrajectory(frame, borrow_target_, borrow_lane_id,
                                  &borrow_path_)) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
              << "reason=gen_borrow_path_failed";
      }
      borrow_target_ = nullptr;
      borrow_target_id_.clear();
      borrow_path_.clear();
      borrow_bezier_pts_.clear();
      return false;
    }
    // 生成成功：记录 borrow 道 id，EgoAgentForwardSimForBorrow 各步侧向
    // 来车判定用。
    borrow_lane_id_ = borrow_lane_id;
    // 记录轨迹所属坐标系与目标车 box 副本，供后续帧做帧间变换与失效判断。
    borrow_path_localize_pose_ = pnc::TruckStateProvider::localize_pose();
    borrow_path_target_box_ = borrow_target_->bounding_box;
  }

  // 调试打印与上面的主逻辑解耦：复用 borrow_path_ 的帧再按脚本的分组格式打
  // 一遍（GenerateBorrowTrajectory 只在首次生成帧打印一次，日志按大小轮转后
  // 后续日志里没有任何借道轨迹行，scripts/plot_borrow_trajectory.py 默认取
  // 最新 planning 日志就解析不到）。仅在缓存复用帧生效。
  if ((borrow_lane_mod_ == 1 || borrow_lane_mod_ == 2) &&
      !borrow_path_.empty() && FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] GenerateBorrowTrajectory: target="
          << (borrow_target_ != nullptr ? borrow_target_->obst_id
                                        : borrow_target_id_)
          << " reuse cached borrow_path";
    if (borrow_bezier_pts_.size() == 5) {
      AINFO << "[EUDM/ForwardSim] BORROW_BEZIER "
            << borrow_bezier_pts_[0].x() << " " << borrow_bezier_pts_[0].y()
            << " " << borrow_bezier_pts_[1].x() << " "
            << borrow_bezier_pts_[1].y() << " " << borrow_bezier_pts_[2].x()
            << " " << borrow_bezier_pts_[2].y() << " "
            << borrow_bezier_pts_[3].x() << " " << borrow_bezier_pts_[3].y()
            << " " << borrow_bezier_pts_[4].x() << " "
            << borrow_bezier_pts_[4].y();
    }
    for (const auto& bp : borrow_path_) {
      AINFO << "[EUDM/ForwardSim] BORROW_PATH " << bp.x() << " " << bp.y()
            << " " << bp.theta() << " " << bp.kappa() << " " << bp.s();
    }
  }
  // 差异 11：沿自车 box 航向角方向，若本帧规划起点已超过待 borrow 车辆的前轴
  // （前轴点在自车航向投影上位于规划起点处或之后，投影 ≤ 0），说明自车已
  // 越过目标车，借道序列不成立，清空 borrow_path_ 并直接返回 false。
  // 前轴点 = 目标车 box 中心沿航向前移半个轴距（轴距为按车长
  // WheelBaseEstimation 的估计值）。
  {
    const double ego_theta = plannig_start_point_.path_point().theta();
    const pnc::Vec2d ego_dir(std::cos(ego_theta), std::sin(ego_theta));
    const pnc::Vec2d start_xy(plannig_start_point_.path_point().x(),
                              plannig_start_point_.path_point().y());
    const double obs_theta = borrow_target_->bounding_box.heading();
    const pnc::Vec2d obs_dir(std::cos(obs_theta), std::sin(obs_theta));
    const pnc::Vec2d front_axle = borrow_target_->bounding_box.center() +
                                  obs_dir * (borrow_target_->wheel_base * 0.5);
    const double start_to_axle = (front_axle - start_xy).InnerProd(ego_dir);
    if (start_to_axle <= 0.0) {
      borrow_path_.clear();
      borrow_bezier_pts_.clear();
      borrow_path_localize_pose_ = pnc::LocalizePose();
      borrow_path_target_box_ = pnc::Box2d();
      borrow_lane_id_.clear();
      borrow_side_ = BorrowSide::kDirectlyBehind;
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: reject borrow, "
              << "reason=past_target_front_axle, target="
              << borrow_target_->obst_id
              << " start_to_axle=" << start_to_axle;
      }
      borrow_target_ = nullptr;
      borrow_target_id_.clear();
      return false;
    }
  }
  // 借道完成判定：自车已实际回到借道目标车道内（到该车道参考线的横向距离 < 0.3m 且
  // 与参考线航向差 < 3°）时，借道目的已达成，清空借道状态并返回 false（本帧 BORROW
  // 序列不再需要）。与差异 11 同一套清理字段，避免残留跨帧状态。
  if (!borrow_lane_id_.empty()) {
    auto borrow_finish_ref_line = frame->FindReferenceLineInfoById(borrow_lane_id_);
    if (borrow_finish_ref_line != nullptr) {
      const auto& borrow_finish_pts = borrow_finish_ref_line->reference_line().reference_points();
      double finish_s = 0.0;
      double finish_l = 0.0;
      double finish_heading = 0.0;
      const pnc::Vec2d finish_xy(plannig_start_point_.path_point().x(),
                                 plannig_start_point_.path_point().y());
      constexpr double kFinishLatThresh = 0.3;                // m
      constexpr double kFinishHeadingThresh = 3.0 * M_PI / 180.0;  // rad
      if (borrow_finish_pts.size() >= 2 &&
          ProjectPointOnPath(borrow_finish_pts, finish_xy, &finish_s, &finish_l, &finish_heading)) {
        const double finish_lat_err = std::fabs(finish_l);
        const double finish_head_err = std::fabs(
            pnc::NormalizeAngle(plannig_start_point_.path_point().theta() - finish_heading));
        if (finish_lat_err < kFinishLatThresh && finish_head_err < kFinishHeadingThresh) {
          const std::string finished_lane_id = borrow_lane_id_;
          borrow_path_.clear();
          borrow_bezier_pts_.clear();
          borrow_path_localize_pose_ = pnc::LocalizePose();
          borrow_path_target_box_ = pnc::Box2d();
          borrow_lane_id_.clear();
          borrow_side_ = BorrowSide::kDirectlyBehind;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] PrepareBorrowTargetAndPath: borrow finished, "
                  << "lane=" << finished_lane_id << " lat_err=" << finish_lat_err
                  << " head_err=" << finish_head_err << " s=" << finish_s
                  << " target=" << (borrow_target_ != nullptr ? borrow_target_->obst_id : std::string(""));
          }
          borrow_target_ = nullptr;
          borrow_target_id_.clear();
          return false;
        }
      }
    }
  }
  return true;
}

// BORROW（借道）动作序列专用的自车前向仿真，以 EgoAgentForwardSimOneStep 为
// 模板，差异：
//   1. 前车沿借道轨迹 borrow_path_ 查找（FindLeadVehicleOnBorrowPath），不走
//      FindEgosLeadingVehicle/FindLeadVehicleOnLeaderRefLine；待 borrow 目标车
//      在该查找中被跳过，不作为前车；
//   2. 不参与按横向行为记录的首步加塞判断（LAY1_FIRST_STEP_CUTIN），避免污染
//      同 lat 键的 PLATOON_FOLLOWING 跨帧状态；
//   3. 不做 platoon_only（变道避让）相关计算，沿借道轨迹找前车仍判断横向
//      重叠（含锥桶放宽/领航车豁免），但不做 box 几何过滤；
//   4. 不应用虚拟前车（ApplyVirtualObstacle）；
//   5. 在 FindLeadVehicleOnBorrowPath 之前先调 ConfirmBorrowTargetVehicle：
//      遍历 obstacle_groups_，用 IsObstacleInFront + FrontDistanceAlongHeading
//      找自车前方最近的目标车辆，找不到则该序列无效，直接返回 false；
//   6. lead_vehicle_target_lane_id_（领航车目标车道）既不是自车所在车道、
//      也不是领航车历史轨迹参考线（LeadVehicle 以 virtual_lane_id_ 构建，
//      当前即 "9999"）时，借道动作不成立，直接返回 false；
//   7. 本帧规划起点 plannig_start_point_ 的速度低于 3 m/s 时，自车速度
//      不足以完成借道，直接返回 false；
//   8. 在 FindLeadVehicleOnBorrowPath 之前先调 GenerateBorrowTrajectory
//      生成借道轨迹存入 borrow_path_（Bezier 段 + 领航车目标车道前方段），
//      整个序列只生成一次、各步复用，生成失败则该序列无效，直接返回 false。
//   9. ConfirmBorrowTargetVehicle 之后用 FindNearestLcSideObstacle 检查自车
//      在领航车历史轨迹所在侧（ego_platoon_l_ 符号，l>0 为左侧）有无侧方
//      车辆，存在 ≤4m 的侧方车辆则该侧被占、借道不成立，直接返回 false。
//  10. 不调用 ApplyGapBasedPlanning（gap 横向偏移规划），自车横向跟随借道
//      轨迹 borrow_path_，不做 gap 前后车引起的横向偏移与换道。
//  11. 借道轨迹生成后，若本帧规划起点沿自车 box 航向已超过待 borrow 车辆
//      前轴，自车已越过目标车，借道不成立，清空 borrow_path_ 并返回 false。
//  注：差异 7/6/5/9/8/11 的门控检查已封装至 PrepareBorrowTargetAndPath，由
//      SimulateOneFuture 在动作序列含 BORROW 时每个 scenario 调用一次；本函数
//      仅做 borrow_target_id_/borrow_path_ 就绪兜底判空，使用前车查找跳过用
//      borrow_target_id_（指针 borrow_target_ 跨仿真步可能悬垂）。
bool ForwardSimulation::EgoAgentForwardSimForBorrow(
    double dt, Frame* const frame, const IdmConfigs& idm_params,
    const PurePursuitConfigs& pp_params,
    const std::shared_ptr<ReferenceLineInfo>& target_ref_line,
    const DcpAction& action,
    EudmScenario* const scenario,
    const std::string& gap_front_id, const std::string& gap_rear_id,
    const std::string& gap_lane_id,
    std::string* ego_leading_id) {
  // 借道门控（差异 7/6/5/9/8/11：车速、车道、目标车确认、侧方车、借道轨迹
  // 生成与越过前轴检查）已封装至 PrepareBorrowTargetAndPath，由 SimulateOneFuture
  // 在动作序列含 BORROW 时每个 scenario 检查一次。此处兜底：门控未执行或
  // 未通过（borrow_target_id_ / borrow_path_ 为空）时该步无效。
  if (borrow_target_id_.empty() || borrow_path_.empty()) {
    if (FLAGS_enable_eudm_debug_print) {
      AINFO << "[EUDM/ForwardSim] EgoAgentForwardSimForBorrow: reject borrow, "
            << "reason=not_prepared, id_empty=" << borrow_target_id_.empty()
            << " path_empty=" << borrow_path_.empty();
    }
    borrow_target_ = nullptr;
    borrow_target_id_.clear();
    return false;
  }
  const auto& initial_point =
      scenario->ego_trajectory(scenario->ego_trajectory_size() - 1);
  // LonState 默认构造不会被初始化，查找失败时先置成“无前车”状态。
  std::pair<std::string, LonState> leading_vehicle;
  leading_vehicle.second = LonState(1e6, 0.0, 0.0);
  // 差异 1：前车沿借道轨迹 borrow_path_ 查找（PrepareBorrowTargetAndPath 已保证
  //         非空），待 borrow 目标车（borrow_target_id_）跳过不作为前车；
  // 差异 3：不做 platoon_only/变道避让侧后方目标计算；前车查找判断横向
  //         重叠，不做 box 几何过滤。
  if (!FindLeadVehicleOnBorrowPath(initial_point, borrow_path_,
                                   borrow_target_id_, &leading_vehicle)) {
    leading_vehicle.first.clear();
    leading_vehicle.second = LonState(1e6, 0.0, 0.0);
  }
  if (ego_leading_id != nullptr) {
    *ego_leading_id = leading_vehicle.first;
  }
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] EgoAgentForwardSimForBorrow: leading_vehicle id="
    << leading_vehicle.first
    << " s=" << leading_vehicle.second(0)
    << " v=" << leading_vehicle.second(1)
    << " a=" << leading_vehicle.second(2);
  }
  // 若前车是行人，标记 pedestrian_ahead_，该序列不允许加速。
  if (!leading_vehicle.first.empty()) {
    for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
      if (scenario->key_obstacles(i).id() == leading_vehicle.first) {
        if (scenario->key_obstacles(i).obstacle().sub_type() ==
            pnc::PerceptionObstacle::ST_PEDESTRIAN) {
          pedestrian_ahead_ = true;
          if (FLAGS_enable_eudm_debug_print) {
            AINFO << "[EUDM/ForwardSim] borrow pedestrian_ahead_=true, leading_id="
                  << leading_vehicle.first;
          }
        }
        break;
      }
    }
  }

  // 侧向来车判定：borrow 道上有来车时置标志，交给 PropagateOneStepForBorrow
  // 以尽可能大的减速度收敛（见 yield_to_side_obs）。搜索基准：位置取本帧
  // 规划起点，航向取 borrow_path_ 起始点航向；左右侧直接用
  // GenerateBorrowTrajectory 判定的 borrow_side_（kDirectlyBehind 时方向
  // 未定，不做判定）。
  bool yield_to_side_obs = false;
  if (!borrow_lane_id_.empty() && borrow_side_ != BorrowSide::kDirectlyBehind) {
    pnc::PathPoint aligned_pt = plannig_start_point_.path_point();
    aligned_pt.set_theta(borrow_path_.front().theta());
    const pnc::Box2d aligned_ego_box =
        pnc::TruckStateProvider::is_trailer_jointed()
            ? pnc::TruckHelper::TractorTrailerBox(aligned_pt)
            : pnc::TruckHelper::TractorBox(aligned_pt);
    const double side_sign =
        borrow_side_ == BorrowSide::kLeft ? 1.0 : -1.0;
    double side_dist = 0.0;
    const ObstacleInfo* side_obs = FindNearestLcSideObstacle(
        aligned_ego_box, side_sign, &side_dist, true);
    if (side_obs != nullptr && side_dist <= 4.0) {
      if (FLAGS_enable_eudm_debug_print) {
        AINFO << "[EUDM/ForwardSim] EgoAgentForwardSimForBorrow: yield to "
              << "side obs=" << side_obs->obst_id << " dist=" << side_dist
              << " side_sign=" << side_sign;
      }
      yield_to_side_obs = true;
    }
  }

  State init_state(initial_point.path_point().x(),
                   initial_point.path_point().y(),
                   initial_point.path_point().theta(), initial_point.v());
  Control last_control(
      initial_point.a(),
      initial_point.delta());
  State next_state;

  // 差异 10：借道序列不做 gap 横向偏移规划，跟随路径即借道轨迹
  // borrow_path_（差异 8 已保证非空、本帧内各步复用），横向偏移量也保持
  // 本 future 起始时重置的 0（lat_track_offset_）。
  const std::vector<pnc::PathPoint>* path_ptr = &borrow_path_;
  IdmConfigs local_idm_params = idm_params;
  PurePursuitConfigs local_pp_params = pp_params;

  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] EgoAgentForwardSimForBorrow: local_idm_params"
    << " v_des=" << local_idm_params.desired_velocity()
    << " thw=" << local_idm_params.desired_time_headway()
    << " a_max=" << local_idm_params.max_acceleration()
    << " b_comf=" << local_idm_params.comfortable_deceleration()
    << " s0=" << local_idm_params.min_safe_distance()
    << " delta=" << local_idm_params.acceleration_exponent();
  }
  if (!PropagateOneStepForBorrow(dt, local_idm_params, local_pp_params,
                                 wheel_base_, init_state, *path_ptr,
                                 leading_vehicle.second, &last_control,
                                 &next_state, leading_vehicle.first,
                                 yield_to_side_obs)) {
    if (FLAGS_enable_eudm_debug_print) {
      ADEBUG << "EgoAgentForwardSimForBorrow propagate one step failed";
    }
    borrow_target_ = nullptr;
    borrow_target_id_.clear();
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

void ForwardSimulation::GenerateBackupFuture(Frame* const frame) {
  auto* eudm_data = frame->mutable_eudm_data();
  eudm_data->clear_backup_future();

  Future* backup = eudm_data->mutable_backup_future();
  backup->set_id(-1);
  backup->set_cost(std::numeric_limits<double>::infinity());

  // Action: LANE_KEEPING or PLATOON_FOLLOWING depending on reference line
  auto platoon_ref_line = frame->GetPlatoonLeaderReferenceLineInfo();
  const bool is_platoon_ref = (platoon_ref_line != nullptr);
  const auto& ref_line = is_platoon_ref ? platoon_ref_line->reference_line() :
                                          frame->GetCurrentReferenceLineInfo()->reference_line();
  const EudmLatAction lat_action = is_platoon_ref ? EudmLatAction::PLATOON_FOLLOWING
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
  const double wheel_base = pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  const double max_decel = FLAGS_comfortable_longitudinal_acceleration_lower_bound;
  const double max_neg_jerk = FLAGS_comfortable_longitudinal_jerk_lower_bound;
  const double dt = 0.2;
  const double max_duration = 6.0;

  // Reference path for PurePursuit lateral control
  const std::vector<pnc::PathPoint>& target_path = ref_line.reference_points();

  // Compute initial s on the reference line once, then track incrementally.
  // This avoids an expensive XYToSL projection for every trajectory point (especially wasteful in the stopped-point
  // fill phase).
  pnc::SLPoint start_sl;
  double current_s = 0.0;
  if (ref_line.XYToSL(pnc::Vec2d(pnc_start.path_point().x(), pnc_start.path_point().y()), &start_sl)) {
    current_s = start_sl.s();
  }

  // Initialize lateral controller (PurePursuit) and vehicle model.
  // The backup trajectory follows a reference line, whose theta is a trustworthy heading, so the controller uses it
  // directly.
  PurePursuitController pp;
  pp.Init(wheel_base, /*lookahead_dist_ratio=*/1.0, /*min_lookahead_dist=*/5.0, /*use_path_theta=*/true);
  VehicleModel vehicle_model;
  vehicle_model.Init(wheel_base);

  // Initial state: [x, y, theta, v]
  Eigen::Vector4d current_state(pnc_start.path_point().x(), pnc_start.path_point().y(),
                                pnc_start.path_point().theta(), pnc_start.v());
  double init_delta = std::atan(pnc_start.path_point().kappa() * wheel_base);
  Eigen::Vector2d last_control(pnc_start.a(), init_delta);
  double current_a = std::min(0.0, pnc_start.a() + max_neg_jerk * dt);
  double t = pnc_start.relative_time();

  // Helper: add a trajectory point from the current vehicle state.
  // Uses the incrementally tracked current_s instead of calling XYToSL.
  auto add_pt = [&](const Eigen::Vector4d& state, double a_, double delta_, double t_) {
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

  add_pt(current_state, current_a, last_control(1), t);

  // Jerk-limited deceleration to stop, lateral by PurePursuit
  while (current_state(3) > 1e-3 && t - pnc_start.relative_time() < max_duration) {
    // Lateral: compute steering angle via PurePursuit
    double steer_angle = 0.0;
    pp.ComputeControlCommandWithShift(target_path, current_state, /*lat_track_offset=*/0.0, &steer_angle);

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
    current_s += std::hypot(current_state(0) - prev_x, current_state(1) - prev_y);
    t += dt;

    add_pt(current_state, current_a, steer_angle, t);
  }

  // Continue filling stopped points for the full duration. current_s is unchanged since the vehicle position does
  // not change.
  if (current_state(3) <= 1e-3) {
    current_state(3) = 0.0;
    current_a = max_decel;
  }
  while (t - pnc_start.relative_time() < max_duration) {
    t += dt;
    add_pt(current_state, current_a, last_control(1), t);
  }
}
}  // namespace planning
}  // namespace deepway
