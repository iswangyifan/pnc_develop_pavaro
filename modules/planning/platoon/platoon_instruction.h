/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_PLATOON_INSTRUCTION_H_
#define PLANNING_PLATOON_PLATOON_INSTRUCTION_H_

#include "common/design_pattern/singleton.h"
#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "platoon.pb.h"
#include "lead_vehicle.pb.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {

class PlatoonInstruction {
 public:
  void Update(const pnc::PlatoonState& platoon_state,
              const pnc::LeadVehicles& lead_vehicles) {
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
    //   d_min = 4.0                        (v <  5 kph，静止/极低速保护)
    //   d_min = 4.0 + 0.2556 * (v - 5)    (5 <= v < 10 kph，线性过渡至约 5.28m)
    //   d_min = 0.0                        (v >= 10 kph，完全依赖时距策略)
    double min_safe_distance = FLAGS_default_following_safe_distance;
    double test_safe_gap = FLAGS_test_emergency_brake_safe_distance;
    if (v_ego < 10.0) {
      min_safe_distance = 5.278;
    } else {
      min_safe_distance = 0.0;
    }
    min_safe_distance = min_safe_distance + test_safe_gap;
    command_.set_min_safe_following_distance(
        min_safe_distance);
    command_.set_time_headway(time_headway);

    command_.set_ego_vehicle_id(platoon_state.vehicle_id());
    command_.set_ego_position_in_platoon(platoon_state.vehicle_pos());

    pnc::LeadVehicle lead_vehicle = ChooseLeadVehicle(lead_vehicles, platoon_state);
    if (!lead_vehicle.has_vehicle_body_info()) {
      command_.set_lane_change_direction(planning::PlatoonCommand::FORWARD);
    }

    auto vehicle_body_info = lead_vehicle.vehicle_body_info();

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
    command_.set_manual_emergency_brake(
        vehicle_body_info.manual_emergency_brake());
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

    ADEBUG << "Platoon instruction, target_speed: " << command_.target_speed()
           << ", min_dist: " << command_.min_safe_following_distance()
           << ", thw: " << command_.time_headway()
           << ", ego_id: " << command_.ego_vehicle_id()
           << ", ego_pos: " << command_.ego_position_in_platoon()
           << ", lane_change_direction: " << command_.lane_change_direction()
           << ", emergency_light: " << command_.emergency_light()
           << ", toll_gate_control_req: " << static_cast<int>(command_.toll_gate_control_req());
  }

  const PlatoonCommand command() const {
    return command_;
  }

  const bool is_valid() const {
    return is_valid_;
  }

  void modify_safe_following_distance(double safe_distance) {
    command_.set_min_safe_following_distance(safe_distance);
  }

 private:
  pnc::LeadVehicle ChooseLeadVehicle(
      const pnc::LeadVehicles& lead_vehicles,
      const pnc::PlatoonState& platoon_state) {
    int lead_vehicle_id = 99990;
    if (platoon_state.has_vehicle_pos()) {
      lead_vehicle_id = int(99990) + platoon_state.vehicle_pos() - 1;
    }

    for (const auto& lead_vehicle : lead_vehicles.lead_vehicles()) {
      if (lead_vehicle_id == lead_vehicle.id()) {
        return lead_vehicle;
      }
    }

    for (const auto& lead_vehicle : lead_vehicles.lead_vehicles()) {
      if (int(99990) == lead_vehicle.id()) {
        return lead_vehicle;
      }
    }

    pnc::LeadVehicle res;
    return res;
  }
  
 private:
  PlatoonCommand command_;
  bool is_valid_ = false;
 private:
  PlatoonInstruction() {}
  DECLARE_SINGLETON(PlatoonInstruction)
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_PLATOON_INSTRUCTION_H_