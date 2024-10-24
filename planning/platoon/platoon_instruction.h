/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_PLATOON_INSTRUCTION_H_
#define PLANNING_PLATOON_PLATOON_INSTRUCTION_H_

#include "common/design_pattern/singleton.h"
#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "platoon.pb.h"

namespace deepway {
namespace planning {

class PlatoonInstruction {
 public:
  void Update(const pnc::PlatoonState& platoon_state,
              const pnc::VehicleBodyInfo& vehicle_body_info) {
    double target_speed = platoon_state.target_speed() > 0
                              ? platoon_state.target_speed() / 3.6
                              : FLAGS_default_cruise_speed;
    command_.set_target_speed(target_speed);
    command_.set_min_safe_following_distance(
        FLAGS_default_following_safe_distance);
    double time_headway = pnc::Clamp(platoon_state.time_headway(),
                                     FLAGS_min_following_time_headway,
                                     FLAGS_max_following_time_headway);
    command_.set_time_headway(time_headway);
    command_.set_ego_vehicle_id(platoon_state.vehicle_id());
    command_.set_ego_position_in_platoon(platoon_state.vehicle_pos());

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

    ADEBUG << "Platoon instruction, target_speed: " << command_.target_speed()
           << ", min_dist: " << command_.min_safe_following_distance()
           << ", thw: " << command_.time_headway()
           << ", ego_id: " << command_.ego_vehicle_id()
           << ", ego_pos: " << command_.ego_position_in_platoon()
           << ", lane_change_direction: " << command_.lane_change_direction()
           << ", emergency_light: " << command_.emergency_light();
  }

  PlatoonCommand command() {
    return command_;
  }
  
 private:
  PlatoonCommand command_;
 private:
  PlatoonInstruction() {}
  DECLARE_SINGLETON(PlatoonInstruction)
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_PLATOON_INSTRUCTION_H_