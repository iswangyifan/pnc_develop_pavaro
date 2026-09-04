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

void AlarmOutputHold::Apply(AlarmOutput* alarms, double timestamp_sec,
                            double hold_sec) {
  if (alarms == nullptr) {
    return;
  }
  bool* flags[kChannelCount] = {
      &alarms->front_vehicle_collision_warning.active,
      &alarms->front_vru_collision_warning.active,
      &alarms->front_blind_zone_object_warning.active,
      &alarms->side_squeeze_object_warning.active,
      &alarms->side_merging_object_warning.active,
      &alarms->side_vru_warning.active,
      &alarms->rear_fast_approaching_vehicle_warning.active,
      &alarms->multiple_vru_warning.active,
      &alarms->vru_abnormal_behavior_warning.active,
      &alarms->potential_cut_in_warning.active,
      &alarms->wrong_way_vehicle_warning.active,
      &alarms->road_departure_warning.active,
      &alarms->rollover_warning.active,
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
