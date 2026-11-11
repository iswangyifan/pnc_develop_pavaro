/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_TYPES_EGO_STATE_H_
#define SAFETY_GUARDIAN_COMMON_TYPES_EGO_STATE_H_

#include <cstdint>

namespace deepway {
namespace safety_guardian {

struct EgoState {
  bool valid = false;
  // Vehicle-frame pose. Filled as the origin (0,0,0); used by geometry,
  // region map, enrichment, heading gates, and debug overlay.
  double loc_x = 0.0;
  double loc_y = 0.0;
  double loc_z = 0.0;
  double loc_heading = 0.0;
  // Localization / world pose (ENU or UTM). Used by ego / lead history.
  double world_x = 0.0;
  double world_y = 0.0;
  double world_z = 0.0;
  double world_heading = 0.0;
  double speed_mps = 0.0;
  double lateral_speed_mps = 0.0;
  double acceleration_mps2 = 0.0;
  double lateral_acceleration_mps2 = 0.0;
  double yaw_rate = 0.0;
};

struct ChassisState {
  bool valid = false;
  double speed_mps = 0.0;
  double acceleration_mps2 = 0.0;
  double steer_angle_rad = 0.0;
  double steer_angle_speed_radps = 0.0;
  bool steer_angle_valid = false;
  bool steer_angle_speed_valid = false;
  bool steer_fault = false;
  bool ebs_fault = false;
  bool epb_fault = false;
  bool front_left_wheel_speed_valid = false;
  bool front_right_wheel_speed_valid = false;
  bool rear_left_wheel_speed_valid = false;
  bool rear_right_wheel_speed_valid = false;
  double front_left_wheel_speed_kph = 0.0;
  double front_right_wheel_speed_kph = 0.0;
  double rear_left_wheel_speed_kph = 0.0;
  double rear_right_wheel_speed_kph = 0.0;
  uint32_t gear = 0;
  uint32_t direction = 0;
  bool trailer_jointed = false;
  double ebs_vehicle_mass_kg = 0.0;
  bool wiper_valid = false;
  uint32_t wiper = 0;
  bool has_ipts_function_mode_req = false;
  uint32_t ipts_function_mode_req = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_TYPES_EGO_STATE_H_
