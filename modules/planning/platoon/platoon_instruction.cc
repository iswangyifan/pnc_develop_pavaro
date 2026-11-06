/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/platoon_instruction.h"

#include <algorithm>

#include "common/math/math_utils.h"
#include "common/time/time.h"
#include "platoon.pb.h"
#include "lead_vehicle.pb.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {

namespace {
constexpr double kHornBufferVehicle    = 0.6;         // 车辆侧向缓冲距离，单位 m
constexpr double kHornBufferPedestrian = 0.8;         // 行人侧向缓冲距离，单位 m
constexpr double kHornBufferBicycle    = 1.5;         // 非机动车侧向缓冲距离，单位 m
constexpr double kHornCutinFirstSec    = 1.0;         // 切入持续超过该时长触发首次鸣笛，单位 s
constexpr double kHornCutinSecondSec   = 6.0;         // 切入持续超过该时长触发二次鸣笛，单位 s
constexpr double kHornParallelSec      = 20.0;        // 并行持续超过该时长触发鸣笛，单位 s
constexpr double kHornParallelSpeed    = 60.0 / 3.6;  // 并行鸣笛触发最低车速，单位 m/s
constexpr double kHornElecAirSpeed     = 30.0 / 3.6;  // 车速低于该阈值优先电喇叭，单位 m/s
constexpr double kHornDurationSec      = 3.0;         // 单次鸣笛持续时长，单位 s
constexpr double kHornTrackExpireSec   = 10.0;        // 目标轨迹状态超时清理阈值，单位 s
constexpr double kHornMinSpeedForCutin   = 10.0 / 3.6;   // 切入鸣笛触发最低车速，单位 m/s
constexpr double kHornBufferExtendForParallel = 0.2; // 并行状态下额外增加的侧向缓冲距离，单位 m
constexpr double kHornLeaderHornWindowSec  = 20.0;  // 领航车开始鸣笛后的放宽时长，单位 s
constexpr double kHornLeaderHornExtraBuffer = 1.0;  // 放宽期内 cut-in 横向阈值增量，单位 m
constexpr double kV2vLostHeadwayStep = 0.01;  // V2V 断开加时距每帧最多变 0.01 s（约 0.1 s/s）
}  // namespace

pnc::HornType PlatoonInstruction::MergeHorn(pnc::HornType leader,
                                            pnc::HornType cutin) {
  if (leader == pnc::HORN_OFF && cutin == pnc::HORN_OFF) {
    return pnc::HORN_OFF;
  }
  if (leader == pnc::HORN_BOTH || cutin == pnc::HORN_BOTH) {
    return pnc::HORN_BOTH;
  }
  bool has_air = (leader == pnc::HORN_AIR || cutin == pnc::HORN_AIR);
  bool has_elec = (leader == pnc::HORN_ELECTRIC || cutin == pnc::HORN_ELECTRIC);
  if (has_air && has_elec) {
    return pnc::HORN_BOTH;
  }
  if (has_air) {
    return pnc::HORN_AIR;
  }
  return pnc::HORN_ELECTRIC;
}

double PlatoonInstruction::GetBufferByType(pnc::PerceptionObstacle::Type type) {
  switch (type) {
    case pnc::PerceptionObstacle::PEDESTRIAN:
      return kHornBufferPedestrian;
    case pnc::PerceptionObstacle::BICYCLE:
      return kHornBufferBicycle;
    default:
      return kHornBufferVehicle;
  }
}

void PlatoonInstruction::Update(const pnc::PlatoonState& platoon_state,
                                const pnc::LeadVehicles& lead_vehicles,
                                const std::shared_ptr<PlanningInternal> internal) {
  if (platoon_state.state() == pnc::PlatoonState::OFF ||
      platoon_state.state() == pnc::PlatoonState::REJECT ||
      platoon_state.state() == pnc::PlatoonState::READY ||
      platoon_state.state() == pnc::PlatoonState::FAILURE) {
    is_valid_ = false;
  } else {
    is_valid_ = true;
  }
  double target_speed = platoon_state.target_speed() > 0
                            ? platoon_state.target_speed() / 3.6
                            : FLAGS_default_cruise_speed;
  command_.set_target_speed(target_speed);


  // 车速限幅（单位：kph）
  // v = clamp(v_ego, 0, 90)
  double v_ego = pnc::TruckStateProvider::speed() * 3.6;
  const double v_ego_min = 0.0; // kph
  const double v_ego_max = 90.0;
  v_ego = pnc::Clamp(v_ego, v_ego_min, v_ego_max);

  // 基础时距：T_base = clamp(T_cfg, T_min, T_max) + 1.2
  // 配置示例（T_cfg -> T_base）：0.8 -> 2.0; 1.0 -> 2.2; 1.2 -> 2.4
  double base_time_headway = pnc::Clamp(platoon_state.time_headway(),
                                   FLAGS_min_following_time_headway,
                                   FLAGS_max_following_time_headway) + 1.2;

  // 时距策略（高速段启用，低速段置零）：
  //   T_hw = 0                          (v <= 10 kph，低速由安全距离兜底)
  //   T_hw = T_base - 0.01 * v          (v >  10 kph，随速线性递减，每 1kph 减 0.01s)
  double time_headway = 0.0;
  if (v_ego > 10.0) {
    time_headway = base_time_headway - 0.01 * v_ego;
  }

  // 最小安全距离策略（低速段兜底，高速段由时距接管）：
  //   d_min = 5.278
  auto scenario_status = internal->planning_status().scenario_status();
  double min_safe_distance = FLAGS_default_following_safe_distance;  // 5.278
  if (scenario_status.scenario_type() == pnc::ScenarioType::PLATOON_TOLL_GATE) {
    min_safe_distance = FLAGS_default_following_safe_distance +
                        FLAGS_toll_gate_following_safe_distance_extra;
  } else {
    min_safe_distance = FLAGS_default_following_safe_distance;  // 5.278
  }
  double test_safe_gap = FLAGS_test_emergency_brake_safe_distance;
  min_safe_distance = min_safe_distance + test_safe_gap;

  double real_time_headway = time_headway;
  if (v_ego < 10.0) {
    real_time_headway = 0.0;
  } else {
    real_time_headway =
        time_headway - min_safe_distance / (v_ego / 3.6);
  }
  // V2V 断开只剩感知，没有领航车加速度，时距加大；逐帧渐变，免得高速断连时期望车距突增急刹
  const double v2v_lost_target = LeadVehicle::Instance()->is_v2v_lost()
                                     ? FLAGS_v2v_lost_extra_time_headway
                                     : 0.0;
  v2v_lost_extra_time_headway_ += pnc::Clamp(
      v2v_lost_target - v2v_lost_extra_time_headway_, -kV2vLostHeadwayStep,
      kV2vLostHeadwayStep);
  // 加完封顶到 FLAGS_max_following_time_headway，但不压低原本的时距
  real_time_headway = std::max(
      real_time_headway,
      std::min(real_time_headway + v2v_lost_extra_time_headway_,
               FLAGS_max_following_time_headway));

  command_.set_min_safe_following_distance(min_safe_distance);
  command_.set_time_headway(real_time_headway);

  command_.set_ego_vehicle_id(platoon_state.vehicle_id());
  command_.set_ego_position_in_platoon(platoon_state.vehicle_pos());

  const pnc::LeadVehicle* lead_vehicle_ptr =
      ChooseLeadVehicle(lead_vehicles, platoon_state);

  const pnc::LeadVehicle& lead_vehicle =
      lead_vehicle_ptr != nullptr ? *lead_vehicle_ptr
                                  : pnc::LeadVehicle::default_instance();
  if (!lead_vehicle.has_vehicle_body_info()) {
    command_.set_lane_change_direction(planning::PlatoonCommand::FORWARD);
  }

  const auto& vehicle_body_info = lead_vehicle.vehicle_body_info();

  if (!vehicle_body_info.left_turn_signal() &&
      !vehicle_body_info.right_turn_signal()) {
    command_.set_lane_change_direction(planning::PlatoonCommand::FORWARD);
  } else if (vehicle_body_info.left_turn_signal() &&
             !vehicle_body_info.right_turn_signal()) {
    command_.set_lane_change_direction(planning::PlatoonCommand::LEFT);
  } else if (!vehicle_body_info.left_turn_signal() &&
             vehicle_body_info.right_turn_signal()) {
    command_.set_lane_change_direction(planning::PlatoonCommand::RIGHT);
  }
  command_.set_emergency_light(vehicle_body_info.emergency_light_signal());
  command_.set_low_beam(vehicle_body_info.low_beam_signal());
  command_.set_high_beam(vehicle_body_info.high_beam_signal());
  command_.set_overtake_light(false);
  command_.set_front_fog_light(vehicle_body_info.front_fog_light());
  command_.set_wiper(static_cast<pnc::WiperType>(vehicle_body_info.wiper()));
  command_.set_wiper_valid(vehicle_body_info.wiper_valid());
  command_.set_horn(static_cast<pnc::HornType>(vehicle_body_info.horn()));
  command_.set_manual_emergency_brake(vehicle_body_info.manual_emergency_brake());
  command_.set_ipts_leadveh_weight_learn_set(vehicle_body_info.ipts_leadveh_weight_learn_set());
  command_.set_gear_request(vehicle_body_info.ipts_flw_vehrnd_set());
  ADEBUG << "vehicle_body_info.horn: " << vehicle_body_info.horn()
         << ", vehicle_body_info.wiper: " << vehicle_body_info.wiper()
         << ", vehicle_body_info.wiper_valid: "
         << vehicle_body_info.wiper_valid()
         << ", vehicle_body_info.high_beam_signal: "
         << vehicle_body_info.high_beam_signal();
  ADEBUG << "Platoon instruction, body control, lane_change_direction: "
         << command_.lane_change_direction()
         << ", emergency_light: " << command_.emergency_light()
         << ", low_beam: " << command_.low_beam()
         << ", high_beam: " << command_.high_beam()
         << ", overtake_light: " << command_.overtake_light()
         << ", front_fog_light: " << command_.front_fog_light()
         << ", wiper: " << command_.wiper()
         << ", wiper_valid: " << command_.wiper_valid()
         << ", horn: " << command_.horn()
         << ", manual_emergency_brake: " << command_.manual_emergency_brake();

  if (platoon_state.toll_gate_control_req() == pnc::PlatoonState::TOLL_GATE_CONTROL_NONE) {
    command_.set_toll_gate_control_req(planning::PlatoonCommand::TOLL_GATE_CONTROL_NONE);
  } else if (platoon_state.toll_gate_control_req() == pnc::PlatoonState::TOLL_GATE_CONTROL_STOP) {
    command_.set_toll_gate_control_req(planning::PlatoonCommand::TOLL_GATE_CONTROL_STOP);
  } else if (platoon_state.toll_gate_control_req() == pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP) {
    command_.set_toll_gate_control_req(planning::PlatoonCommand::TOLL_GATE_CONTROL_CREEP);
  } else {
    command_.set_toll_gate_control_req(planning::PlatoonCommand::TOLL_GATE_CONTROL_NONE);
  }

  if (platoon_state.platoon_toll_station_mode_set() == pnc::PlatoonState::MODE_NULL) {
    command_.set_platoon_toll_station_mode_set(planning::PlatoonCommand::MODE_NULL);
  } else if (platoon_state.platoon_toll_station_mode_set() == pnc::PlatoonState::MODE_MANUAL) {
    command_.set_platoon_toll_station_mode_set(planning::PlatoonCommand::MODE_MANUAL);
  } else if (platoon_state.platoon_toll_station_mode_set() == pnc::PlatoonState::MODE_CARD) {
    command_.set_platoon_toll_station_mode_set(planning::PlatoonCommand::MODE_CARD);
  } else if (platoon_state.platoon_toll_station_mode_set() == pnc::PlatoonState::MODE_ETC) {
    command_.set_platoon_toll_station_mode_set(planning::PlatoonCommand::MODE_ETC);
  } else if (platoon_state.platoon_toll_station_mode_set() == pnc::PlatoonState::MODE_NO) {
    command_.set_platoon_toll_station_mode_set(planning::PlatoonCommand::MODE_NO);
  } else if (platoon_state.platoon_toll_station_mode_set() == pnc::PlatoonState::MODE_UNKNOWN) {
    command_.set_platoon_toll_station_mode_set(planning::PlatoonCommand::MODE_UNKNOWN);
  } else {
    command_.set_platoon_toll_station_mode_set(planning::PlatoonCommand::MODE_NULL);
  }

  if (platoon_state.platoon_epb_mode_req() == pnc::PlatoonState::EPB_NULL) {
    command_.set_platoon_epb_mode_req(planning::PlatoonCommand::EPB_NULL);
  } else if (platoon_state.platoon_epb_mode_req() == pnc::PlatoonState::EPB_PARKING) {
    command_.set_platoon_epb_mode_req(planning::PlatoonCommand::EPB_PARKING);
  } else if (platoon_state.platoon_epb_mode_req() == pnc::PlatoonState::EPB_RELEASE_PARKING) {
    command_.set_platoon_epb_mode_req(planning::PlatoonCommand::EPB_RELEASE_PARKING);
  } else if (platoon_state.platoon_epb_mode_req() == pnc::PlatoonState::EPB_RESERVED) {
    command_.set_platoon_epb_mode_req(planning::PlatoonCommand::EPB_RESERVED);
  } else {
    command_.set_platoon_epb_mode_req(planning::PlatoonCommand::EPB_NULL);
  }

  ADEBUG << "Platoon instruction, target_speed: " << command_.target_speed()
         << ", min_dist: " << command_.min_safe_following_distance()
         << ", thw: " << command_.time_headway()
         << ", ego_id: " << command_.ego_vehicle_id()
         << ", ego_pos: " << command_.ego_position_in_platoon()
         << ", lane_change_direction: " << command_.lane_change_direction()
         << ", emergency_light: " << command_.emergency_light()
         << ", toll_gate_control_req: " << static_cast<int>(command_.toll_gate_control_req())
         << ", platoon_epb_mode_req: " << static_cast<int>(command_.platoon_epb_mode_req());
}

void PlatoonInstruction::UpdateHornRequest(
    Frame* const frame, const PlanningStatus& planning_status) {
  if (!is_valid_) {
    ResetHornState();
    return;
  }
  if (!frame) return;

  if (planning_status.scenario_status().scenario_type() !=
      pnc::ScenarioType::PLATOON) {
    ResetHornState();
    return;
  }

  const double v_ego = pnc::TruckStateProvider::speed();
  if (v_ego < kHornMinSpeedForCutin) {
    ResetHornState();
    return;
  }

  auto reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
  if (!reference_line_info) return;

  const double now = pnc::Time::NowInSeconds();

  const auto& tractor_sl = reference_line_info->tractor_sl_boundary();
  const double ego_front_s = tractor_sl.end_s();
  const double ego_rear_s = reference_line_info->trailer_sl_boundary_vailed()
      ? reference_line_info->trailer_sl_boundary().start_s()
      : tractor_sl.start_s();

  ADEBUG << "Ego SL: front_s=" << ego_front_s << ", rear_s=" << ego_rear_s;

  // const int32_t lead_perception_id = 99990 + command_.ego_position_in_platoon() - 1;
  // const std::string leader_obstacle_id = std::to_string(lead_perception_id);
  // const Obstacle* leader_obstacle =
  //     reference_line_info->path_decision()->Find(leader_obstacle_id);
  // if (!leader_obstacle) return;
  if (!LeadVehicle::Instance()->is_valided()) {
    ResetHornState();
    return;
  }

  pnc::Vec2d leader_xy{LeadVehicle::Instance()->current_path_point().x(),
                       LeadVehicle::Instance()->current_path_point().y()};
  pnc::SLPoint leader_sl;
  reference_line_info->reference_line().XYToSL(leader_xy, &leader_sl);
  double leader_start_s, leader_end_s;
  SLBoundary leader_sl_boundary;
  if (reference_line_info->reference_line().GetSLBoundary(
          LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
          &leader_sl_boundary)) {
    leader_start_s = leader_sl_boundary.start_s();
    leader_end_s = leader_sl_boundary.end_s();
  } else {
    leader_start_s = leader_sl.s() + LeadVehicle::Instance()->length() / 2;
    leader_end_s = leader_sl.s() - LeadVehicle::Instance()->length() / 2;
  }
  ADEBUG << "UpdateHornRequest, leader_start_s: " << leader_start_s
         << ", leader_end_s: " << leader_end_s;

  const double ego_half_width =
      pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;

  // 领航车开始鸣笛起 20s 内，cut-in 横向阈值加 1m
  const bool leader_horn_on = command_.horn() != pnc::HORN_OFF;
  if (leader_horn_on && !leader_horn_on_) leader_horn_start_ts_ = now;
  leader_horn_on_ = leader_horn_on;
  const double cutin_extra_buffer =
      (leader_horn_start_ts_ >= 0.0 &&
       now - leader_horn_start_ts_ < kHornLeaderHornWindowSec)
          ? kHornLeaderHornExtraBuffer
          : 0.0;
  ADEBUG << "UpdateHornRequest, leader_horn: " << command_.horn()
         << ", leader_horn_start_ts: " << leader_horn_start_ts_
         << ", cutin_extra_buffer: " << cutin_extra_buffer;

  for (const auto* obstacle :
       reference_line_info->path_decision()->obstacles().Items()) {
    if (!obstacle || obstacle->is_virtual() || obstacle->is_occ()) {
      continue;
    }

    const auto& tgt_sl = obstacle->sl_boundary();
    const auto tgt_type = obstacle->perception_obstacle().type();
    const int32_t obs_pid = obstacle->perception_id();

    if (tgt_type != pnc::PerceptionObstacle::VEHICLE &&
        tgt_type != pnc::PerceptionObstacle::BICYCLE &&
        tgt_type != pnc::PerceptionObstacle::PEDESTRIAN) {
      continue;
    }

    if (tgt_type == pnc::PerceptionObstacle::VEHICLE ||
        tgt_type == pnc::PerceptionObstacle::BICYCLE) {
      if (obstacle->speed() < 0.5 || obstacle->speed() > v_ego + 5.0) {
        continue;
      }
    }

    const bool s_in_gap =
        tgt_sl.start_s() < leader_start_s && tgt_sl.end_s() > ego_front_s;
    const bool s_in_parallel =
        tgt_sl.start_s() < ego_front_s && tgt_sl.end_s() > ego_rear_s;

    double lateral_dist;
    if (tgt_sl.start_l() >= 0.0) {
      lateral_dist = tgt_sl.start_l();
    } else if (tgt_sl.end_l() <= 0.0) {
      lateral_dist = -tgt_sl.end_l();
    } else {
      lateral_dist = 0.0;
    }

    const double threshold = ego_half_width + GetBufferByType(tgt_type);
    const bool lateral_in_cutin = lateral_dist < threshold + cutin_extra_buffer;
    const bool lateral_in_parallel = lateral_dist < (threshold + kHornBufferExtendForParallel);

    const bool is_cutin = s_in_gap && lateral_in_cutin;
    const bool is_parallel = s_in_parallel && lateral_in_parallel;

    ADEBUG << "Obstacle " << obs_pid << ": s_in_gap=" << s_in_gap
           << ", s_in_parallel=" << s_in_parallel
           << ", lateral_dist=" << lateral_dist << ", threshold=" << threshold
           << ", cutin_extra_buffer=" << cutin_extra_buffer
           << ", is_cutin=" << is_cutin << ", is_parallel=" << is_parallel;

    auto& state = track_states_[obs_pid];

    if (is_cutin) {
      if (state.first_cutin_ts < 0.0) state.first_cutin_ts = now;
      state.last_seen_ts = now;
      const double dur = now - state.first_cutin_ts;

      if (dur > kHornCutinFirstSec && !state.honked_1s) {
        state.honked_1s = true;
        pnc::HornType ht;
        if (tgt_type == pnc::PerceptionObstacle::VEHICLE) {
          ht = (v_ego < kHornElecAirSpeed) ? pnc::HORN_ELECTRIC : pnc::HORN_AIR;
        } else {
          ht = pnc::HORN_ELECTRIC;
        }
        active_horns_.push_back({ht, now + kHornDurationSec});
        ADEBUG << "CutIn 1s horn: obs_pid=" << obs_pid << " type=" << tgt_type
               << " horn=" << ht << " cutin_dur=" << dur;
      }
      if (dur > kHornCutinSecondSec && !state.honked_6s) {
        state.honked_6s = true;
        const pnc::HornType ht = (tgt_type == pnc::PerceptionObstacle::VEHICLE)
                                     ? pnc::HORN_AIR
                                     : pnc::HORN_ELECTRIC;
        active_horns_.push_back({ht, now + kHornDurationSec});
        ADEBUG << "CutIn 6s horn: obs_pid=" << obs_pid << " type=" << tgt_type
               << " horn=" << ht;
      }
    } else if (is_parallel) {
      if (state.first_parallel_ts < 0.0) state.first_parallel_ts = now;
      state.last_seen_ts = now;
      if (now - state.first_parallel_ts > kHornParallelSec &&
          !state.honked_parallel && v_ego > kHornParallelSpeed) {
        state.honked_parallel = true;
        active_horns_.push_back({pnc::HORN_AIR, now + kHornDurationSec});
        ADEBUG << "Parallel 10s horn: obs_pid=" << obs_pid;
      }
    }
  }

  active_horns_.erase(
      std::remove_if(active_horns_.begin(), active_horns_.end(),
                     [now](const ActiveHorn& h) { return h.expire_ts <= now; }),
      active_horns_.end());

  pnc::HornType cutin_horn = pnc::HORN_OFF;
  for (const auto& h : active_horns_) {
    if (h.type > cutin_horn) cutin_horn = h.type;
  }

  command_.set_horn(MergeHorn(command_.horn(), cutin_horn));
  ADEBUG << "UpdateHornRequest, cutin_horn: " << cutin_horn;

  CleanupExpired(now);
}

void PlatoonInstruction::ResetHornState() {
  active_horns_.clear();
  track_states_.clear();
  leader_horn_on_ = false;
  leader_horn_start_ts_ = -1.0;
}

void PlatoonInstruction::CleanupExpired(double now) {
  for (auto it = track_states_.begin(); it != track_states_.end(); ) {
    if (now - it->second.last_seen_ts > kHornTrackExpireSec) {
      it = track_states_.erase(it);
    } else {
      ++it;
    }
  }
  // for (auto it = track_states_.begin(); it != track_states_.end(); ++it) {
  //   ADEBUG << "TrackState obs_pid=" << it->first
  //          << " first_cutin_ts=" << it->second.first_cutin_ts
  //          << " first_parallel_ts=" << it->second.first_parallel_ts
  //          << " last_seen_ts=" << it->second.last_seen_ts
  //          << " honked_1s=" << it->second.honked_1s
  //          << " honked_6s=" << it->second.honked_6s
  //          << " honked_parallel=" << it->second.honked_parallel;
  // }
}

const PlatoonCommand& PlatoonInstruction::command() const {
  return command_;
}

const bool PlatoonInstruction::is_valid() const {
  return is_valid_;
}

void PlatoonInstruction::modify_safe_following_distance(double safe_distance) {
  command_.set_min_safe_following_distance(safe_distance);
}

const pnc::LeadVehicle* PlatoonInstruction::ChooseLeadVehicle(
    const pnc::LeadVehicles& lead_vehicles,
    const pnc::PlatoonState& platoon_state) {
  int lead_vehicle_id = 99990;
  if (platoon_state.has_vehicle_pos()) {
    lead_vehicle_id = int(99990) + platoon_state.vehicle_pos() - 1;
  }

  for (const auto& lead_vehicle : lead_vehicles.lead_vehicles()) {
    if (lead_vehicle_id == lead_vehicle.id()) {
      return &lead_vehicle;
    }
  }

  for (const auto& lead_vehicle : lead_vehicles.lead_vehicles()) {
    if (int(99990) == lead_vehicle.id()) {
      return &lead_vehicle;
    }
  }

  return nullptr;
}

} // namespace planning
} // namespace deepway