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

DEFINE_bool(enable_eudm_lc_steer_avoidance, true, "enable eudm lane-change side obstacle avoidance");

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

ForwardSimulation::ForwardSimulation(const ForwardSimulationConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : config_(config), internal_(internal) {
  // 这两个是按横向行为（lat_key）存储的全局跨帧状态，初始化应在 eudm 建立时（EUDM::Init 里构造本对象）完成，而不是每帧的 SimulationInit 里重置。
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

  // Build obstacle id -> is_static flag map from frame obstacles, shared across all futures and scenarios in this
  // planning cycle.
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

  bool platoon_moderate_ok = true;
  auto simulate_future = [&](Future* const future) {
    const double t_future_start = pnc::Time::WallNowInSeconds();
    if (!SimulateOneFuture(frame, future)) {
      future->set_cost(std::numeric_limits<double>::infinity());
      if (IsLatLonSequence(future->action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE)) {
        platoon_moderate_ok = false;
      }
    }
    const double t_future_end = pnc::Time::WallNowInSeconds();
  };

  if (FLAGS_enable_platoon_collision_virtual_obstacle) {
    // Phase 1: simulate the platoon-moderate action sequence first so a collision it hits can be recorded. 是否推演成功由
    // simulate_future里的 platoon_moderate_ok 统一记录。
    for (auto& future : futures_) {
      if (IsLatLonSequence(future.action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE)) {
        simulate_future(&future);
      }
    }
    // Turn the recorded collision into an extra, ego-only virtual obstacle.
    BuildVirtualObstacle();
    // Phase 2: simulate the remaining futures in the original order.
    // The platoon-conservative action sequences use the virtual obstacle.
    for (auto& future : futures_) {
      if (IsLatLonSequence(future.action_sequence(), EudmLatAction::PLATOON_FOLLOWING, EudmLonAction::MODERATE)) continue;
      // platoon-moderate 推演成功时跟车方案已可用，lanekeeping 的 conservative/aggressive 队列不再推演；
      // 置成 inf 让下面按 cost 收集 simulated_futures 的循环直接把它剔除。
      if (platoon_moderate_ok && (IsLatLonSequence(future.action_sequence(), EudmLatAction::LANE_KEEPING, EudmLonAction::CONSERVATIVE) ||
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
    // （同 PurePursuit 由点序取横向基准的做法），与感知 heading 相差 >60° 时改用预测推得航向。
    // 前两点间距 <0.5m 视为方向不可信（静止退化预测的重复点），维持感知 heading。
    double init_theta = perception_obst.heading();
    if (pred_traj.size() >= 2) {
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
      obstacle_groups_[obst->target_lane_id()].back().is_static = (obs_is_static_[obst->id()] && ct.v() < 0.5) ||
          perception_obst.sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
          perception_obst.sub_type() == pnc::PerceptionObstacle::ST_OTHER_CONE;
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
                              record_platoon_collision)) return false;
    }
  }

  return true;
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
                                           bool record_platoon_collision) {
  const bool is_lane_change = (action.lat_action() == EudmLatAction::LANE_CHANGE_LEFT ||
                               action.lat_action() == EudmLatAction::LANE_CHANGE_RIGHT);
  if (scenario->ego_trajectory_size() < 1) return false;
  auto ego_target_ref_line = GetTargetRefLine(action, frame);
  if (ego_target_ref_line == nullptr) return false;

  // Find the gap front/rear vehicles once per action.
  std::string gap_front_id;
  std::string gap_rear_id;
  std::string gap_target_lane_id;
  EgoLaneBlocker ego_blocker;  // 自车道前方最近阻挡车：每动作查一次，供静止/慢车压力与加塞改判共用。
  FindGapVehicles(frame, scenario, action, &gap_front_id, &gap_rear_id, &gap_target_lane_id, &ego_blocker);

  IdmConfigs ego_idm_params;
  PurePursuitConfigs ego_pp_params;
  SetEgoSimulationParams(scenario, action, &ego_idm_params, &ego_pp_params);
  int start_index = scenario->ego_trajectory_size();
  if (FLAGS_enable_eudm_debug_print) {
    AINFO << "[EUDM/ForwardSim] PropagateOneAction: lat=" << EudmLatAction_Name(action.lat_action())
          << " lon=" << EudmLonAction_Name(action.lon_action()) << " start_index=" << start_index;
  }

  for (size_t i = 0; i < dt_steps.size(); ++i) {
    std::string ego_leading_id;
    std::string ego_second_leading_id;
      if (!EgoAgentForwardSimOneStep(dt_steps[i], frame, ego_idm_params, ego_pp_params,
                                     ego_target_ref_line, action, scenario, gap_front_id,
                                     gap_rear_id, gap_target_lane_id, ego_blocker, &ego_leading_id,
                                     &ego_second_leading_id)) return false;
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
  // DCP 树只有 2 个动作序列且当前横向行为是 PLATOON_FOLLOWING 时，标记标志位，让 StrictSafetyCheck 内部忽略最后 0.5s 的碰撞。
  bool skip_last_half_second = (frame->eudm_data()->action_sequences_size() <= 2 &&
                                action.lat_action() == EudmLatAction::PLATOON_FOLLOWING);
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
                                                  const std::string& gap_lane_id, const EgoLaneBlocker& ego_blocker,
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
  bool platoon_only = FLAGS_enable_eudm_lc_steer_avoidance &&
                      (frame->eudm_data()->action_sequences_size() <= 2) &&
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
      const ObstacleInfo* target_obs = FindNearestLcSideObstacle(ego_box, side_sign, &best_dist);
      if (target_obs != nullptr && best_dist < 1.5) { lc_avoid_target_id = target_obs->obst_id; }
    }
  }

  // 距自车第二近的前车候选：由前车查找函数出参填充；有值时随 PropagateOneStep 参与 CACC 加速度取 min。
  std::pair<std::string, LonState> second_lead;
  second_lead.first.clear();
  second_lead.second = LonState(1e6, 0.0, 0.0);

  if (turn_radius < 50.0 && action.lat_action() == EudmLatAction::PLATOON_FOLLOWING) {
    if (!FindLeadVehicleOnLeaderRefLine(frame, initial_point, &leading_vehicle, lc_avoid_target_id, platoon_only,
                                        &second_lead)) {
      leading_vehicle.first.clear();
      leading_vehicle.second = LonState(1e6, 0.0, 0.0);
    }
  } else {
    if (!FindEgosLeadingVehicle(frame, initial_point, target_ref_line, action, &leading_vehicle, scenario,
                                &second_lead)) {
      if (!FindLeadVehicleOnLeaderRefLine(frame, initial_point, &leading_vehicle, lc_avoid_target_id, platoon_only,
                                          &second_lead)) {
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

  const std::vector<pnc::PathPoint>& target_path = target_ref_line->reference_line().reference_points();

  State init_state(initial_point.path_point().x(), initial_point.path_point().y(), initial_point.path_point().theta(), initial_point.v());
  Control last_control(initial_point.a(), initial_point.delta());
  State next_state;

  const std::vector<pnc::PathPoint>* path_ptr = nullptr;
  IdmConfigs local_idm_params = idm_params;
  PurePursuitConfigs local_pp_params = pp_params;
  ApplyGapBasedPlanning(gap_front_id, gap_rear_id, gap_lane_id, target_path, init_state, target_ref_line, action,
                        scenario, frame, &path_ptr, &lat_track_offset_, leading_vehicle, ego_blocker);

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
                        /*gap_front_on_lead_line=*/&gap_front_on_lead_line)) return false;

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
  // 判碰窗口：默认前 3 步（第 k 步时 ego_trajectory 长度 k+1）；目标与自车航向差<5°放宽到前 5 步。
  // 轨迹首点(自车首点 x 目标首点)与本步推演点(自车当前 box x 目标当前 box)两组都判碰，任一命中即标记：
  //  a) 该组速度差 obst.v-ego.v>4 且盒体重叠；b) 交叠多边形全部顶点"它头 obs_lon>-1 x 我尾 ego_lon<-1"，
  //    或交叠面积>其车体面积 50% 且全部交叠顶点 ego_lon<0（大面积穿入我后半即失真，不要求头对尾）；
  //  c) 其轨迹首点至少一角在自车首点尾边界之后（来源佐证：来自后方，允许已部分侵入）。
  const auto rear_screen_bad_perception = [&](const ObstacleInfo& oi, bool leading_is_ego) -> bool {
    const bool heading_aligned = std::fabs(pnc::NormalizeAngle(oi.pt.path_point().theta() -
        ego_now_pt.path_point().theta())) < 5.0 * M_PI / 180.0;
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
          bool is_truck_type = obst_info.sub_type == pnc::PerceptionObstacle::ST_FREIGHT_HAULER;
          // 配对间隙阈值：前车是挂车（ST_TRAILER=4）时放宽到 3.0，否则用 1.5。
          const double pair_gap_threshold = leading_obst->sub_type == pnc::PerceptionObstacle::ST_TRAILER ? 3.0 : 1.5;
          // 配对速度差阈值：前车是挂车（ST_TRAILER=4）时放宽到 2.2，否则用 0.8。
          const double pair_speed_diff_threshold = leading_obst->sub_type == pnc::PerceptionObstacle::ST_TRAILER ? 2.2 : 0.8;
          if (pair_gap < pair_gap_threshold && pair_speed_diff < pair_speed_diff_threshold && is_truck_type) {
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
        Control control(truck_trailer_acc, steer_angle);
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
        next_point.set_a(truck_trailer_acc);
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
