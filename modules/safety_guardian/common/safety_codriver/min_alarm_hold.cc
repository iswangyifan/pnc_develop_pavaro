/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/safety_codriver/min_alarm_hold.h"

#include <cmath>

namespace deepway {
namespace safety_guardian {

bool MinAlarmHold::Apply(bool raw_active, double timestamp_sec,
                         double hold_sec) {
  if (raw_active) {
    last_active_sec_ = timestamp_sec;
    has_last_ = true;
    return true;
  }
  if (!has_last_ || hold_sec <= 0.0 || !std::isfinite(timestamp_sec) ||
      !std::isfinite(last_active_sec_)) {
    has_last_ = false;
    return false;
  }
  const double elapsed_sec = timestamp_sec - last_active_sec_;
  if (elapsed_sec >= 0.0 && elapsed_sec < hold_sec) {
    return true;
  }
  Reset();
  return false;
}

void AlarmOutputHold::Reset() {
  for (int i = 0; i < kChannelCount; ++i) {
    channels_[i].Reset();
  }
}

void AlarmOutputHold::ResetHardSteering() {
  // Slot of ego_hard_steering_warn in Apply()'s flag table.
  constexpr int kHardSteeringChannel = 18;
  channels_[kHardSteeringChannel].Reset();
}

void AlarmOutputHold::Apply(AlarmOutput* alarms, double timestamp_sec,
                            double hold_sec) {
  if (alarms == nullptr) {
    return;
  }
  bool* flags[kChannelCount] = {
      &alarms->front_veh_collision_warn.active,
      &alarms->front_vru_collision_warn.active,
      &alarms->front_blind_zone_warn.active,
      &alarms->side_squeeze_warn.active,
      &alarms->side_vru_warn.active,
      &alarms->rear_fast_approach_veh_warn.active,
      &alarms->wrong_way_veh_warn.active,
      &alarms->road_departure_warn.active,
      &alarms->ego_rollover_warn.active,
      &alarms->front_warn.active,
      &alarms->left_warn.active,
      &alarms->right_warn.active,
      &alarms->rear_warn.active,
      &alarms->ego_inssufficient_braking_warn.active,
      &alarms->ego_drifting_warn.active,
      &alarms->ego_sway_warn.active,
      &alarms->ego_sway_brake.active,
      &alarms->ego_crosslane_warn.active,
      &alarms->ego_hard_steering_warn.active,
      &alarms->road_slippery_warn.active,
      &alarms->trajectory_sanity_warn.active,
      &alarms->reserved_1.active,
      &alarms->reserved_2.active,
      &alarms->reserved_3.active,
      &alarms->reserved_4.active,
      &alarms->reserved_5.active,
  };
  for (int i = 0; i < kChannelCount; ++i) {
    *flags[i] = channels_[i].Apply(*flags[i], timestamp_sec, hold_sec);
  }
}

}  // namespace safety_guardian
}  // namespace deepway
