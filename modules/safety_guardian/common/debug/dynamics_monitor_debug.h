/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_DYNAMICS_MONITOR_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_DYNAMICS_MONITOR_DEBUG_H_

#include <cstddef>
#include <cstdint>
#include <string>

namespace deepway {
namespace safety_guardian {

// Shared per-channel snapshot (raw check + hold + info string).
struct DynamicsChannelDebug {
  bool enabled = false;
  bool triggered = false;
  bool held = false;
  std::string code;
  std::string metric_name;
  double metric = 0.0;
  std::string metric_unit;
  double duration_sec = 0.0;
  std::string info;
};

struct DynamicsChassisDebug {
  bool valid = false;
  bool front_left_wheel_speed_valid = false;
  bool front_right_wheel_speed_valid = false;
  bool rear_left_wheel_speed_valid = false;
  bool rear_right_wheel_speed_valid = false;
  double front_left_wheel_speed_kph = 0.0;
  double front_right_wheel_speed_kph = 0.0;
  double rear_left_wheel_speed_kph = 0.0;
  double rear_right_wheel_speed_kph = 0.0;
  bool steer_angle_valid = false;
  double steer_angle_rad = 0.0;
  bool steer_angle_speed_valid = false;
  double steer_angle_speed_radps = 0.0;
  bool wiper_valid = false;
  uint32_t wiper = 0;
};

struct DynamicsEgoDebug {
  bool valid = false;
  double speed_mps = 0.0;
  double ay_mps2 = 0.0;
  double yaw_rate_radps = 0.0;
};

struct DynamicsRolloverExtrasDebug {
  double ltr = 0.0;
  double com_height_m = 0.0;
  double mass_kg = 0.0;
  std::string mass_src;
  std::size_t hit_frames = 0;
  std::size_t required_frames = 0;
  bool speed_ok = false;
  bool yaw_ok = false;
};

struct DynamicsDriftingExtrasDebug {
  double yaw_ref = 0.0;
  double yaw_err = 0.0;
  bool understeer = false;
  bool speed_ok = false;
  bool ay_ok = false;
  bool steer_rate_ok = false;
  bool yaw_err_ok = false;
  double continuous_sec = 0.0;
};

struct DynamicsSlipperyExtrasDebug {
  double vehicle_speed_kph = 0.0;
  double fl_slip = 0.0;
  double fr_slip = 0.0;
  double rl_slip = 0.0;
  double rr_slip = 0.0;
  std::size_t fl_cnt = 0;
  std::size_t fr_cnt = 0;
  std::size_t rl_cnt = 0;
  std::size_t rr_cnt = 0;
  double rate_thr = 0.0;
  std::size_t count_thr = 0;
  bool wiper_boost = false;
  double wiper_high_sec = 0.0;
};

// Per-frame dynamics-monitor snapshot for JSONL diagnosis (WARNING-only path).
struct DynamicsMonitorDebug {
  bool enabled = false;
  DynamicsChassisDebug chassis;
  DynamicsEgoDebug ego;
  DynamicsChannelDebug slippery;
  DynamicsChannelDebug rollover;
  DynamicsChannelDebug drifting;
  DynamicsChannelDebug braking;
  DynamicsRolloverExtrasDebug rollover_extras;
  DynamicsDriftingExtrasDebug drifting_extras;
  DynamicsSlipperyExtrasDebug slippery_extras;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_DYNAMICS_MONITOR_DEBUG_H_
