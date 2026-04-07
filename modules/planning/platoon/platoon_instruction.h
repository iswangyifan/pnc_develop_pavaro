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

    double v_ego = pnc::TruckStateProvider::speed();
    const double v_ego_min = 5;
    const double v_ego_max = 10;
    v_ego = pnc::Clamp(v_ego, v_ego_min, v_ego_max);
    double v_ego_factor = 
      (v_ego - v_ego_min) / (v_ego_max - v_ego_min);
    v_ego_factor = pnc::Clamp(v_ego_factor, 0.0, 1.0);

    command_.set_min_safe_following_distance(
        FLAGS_default_following_safe_distance);
    double time_headway = pnc::Clamp(platoon_state.time_headway(),
                                     FLAGS_min_following_time_headway,
                                     FLAGS_max_following_time_headway);
    time_headway = time_headway * v_ego_factor;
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
           << ", v_ego_factor: " << v_ego_factor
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