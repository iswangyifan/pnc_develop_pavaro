/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_ALARM_OUTPUT_H_
#define SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_ALARM_OUTPUT_H_

namespace deepway {
namespace safety_guardian {

// Per-alarm channel types aligned with safety_guardian_msgs AlarmOutput.
// Debug fields are reserved per type and filled later.

struct AlarmFrontVehCollision {
  bool active = false;
  void Clear() { *this = AlarmFrontVehCollision{}; }
};

struct AlarmFrontVruCollision {
  bool active = false;
  void Clear() { *this = AlarmFrontVruCollision{}; }
};

struct AlarmFrontBlindZone {
  bool active = false;
  void Clear() { *this = AlarmFrontBlindZone{}; }
};

struct AlarmSideSqueeze {
  bool active = false;
  void Clear() { *this = AlarmSideSqueeze{}; }
};

struct AlarmSideMerging {
  bool active = false;
  void Clear() { *this = AlarmSideMerging{}; }
};

struct AlarmSideVru {
  bool active = false;
  void Clear() { *this = AlarmSideVru{}; }
};

struct AlarmRearFastApproachVeh {
  bool active = false;
  void Clear() { *this = AlarmRearFastApproachVeh{}; }
};

struct AlarmMultipleVru {
  bool active = false;
  void Clear() { *this = AlarmMultipleVru{}; }
};

struct AlarmVruAbnormalBehavior {
  bool active = false;
  void Clear() { *this = AlarmVruAbnormalBehavior{}; }
};

struct AlarmPotentialCutIn {
  bool active = false;
  void Clear() { *this = AlarmPotentialCutIn{}; }
};

struct AlarmWrongWayVeh {
  bool active = false;
  void Clear() { *this = AlarmWrongWayVeh{}; }
};

struct AlarmRoadDeparture {
  bool active = false;
  void Clear() { *this = AlarmRoadDeparture{}; }
};

struct AlarmEgoRollover {
  bool active = false;
  void Clear() { *this = AlarmEgoRollover{}; }
};

struct AlarmFrontWarn {
  bool active = false;
  void Clear() { *this = AlarmFrontWarn{}; }
};

struct AlarmLeftWarn {
  bool active = false;
  void Clear() { *this = AlarmLeftWarn{}; }
};

struct AlarmRightWarn {
  bool active = false;
  void Clear() { *this = AlarmRightWarn{}; }
};

struct AlarmRearWarn {
  bool active = false;
  void Clear() { *this = AlarmRearWarn{}; }
};

struct AlarmEgoInsufficientBraking {
  bool active = false;
  void Clear() { *this = AlarmEgoInsufficientBraking{}; }
};

struct AlarmEgoDrifting {
  bool active = false;
  void Clear() { *this = AlarmEgoDrifting{}; }
};

struct AlarmEgoSway {
  bool active = false;
  void Clear() { *this = AlarmEgoSway{}; }
};

struct AlarmEgoSwayBrake {
  bool active = false;
  void Clear() { *this = AlarmEgoSwayBrake{}; }
};

struct AlarmEgoCrosslane {
  bool active = false;
  void Clear() { *this = AlarmEgoCrosslane{}; }
};

struct AlarmEgoHardSteering {
  bool active = false;
  void Clear() { *this = AlarmEgoHardSteering{}; }
};

struct AlarmRoadSlippery {
  bool active = false;
  void Clear() { *this = AlarmRoadSlippery{}; }
};

struct AlarmTrajectorySanity {
  bool active = false;
  void Clear() { *this = AlarmTrajectorySanity{}; }
};

struct AlarmReserved1 {
  bool active = false;
  void Clear() { *this = AlarmReserved1{}; }
};

struct AlarmReserved2 {
  bool active = false;
  void Clear() { *this = AlarmReserved2{}; }
};

struct AlarmReserved3 {
  bool active = false;
  void Clear() { *this = AlarmReserved3{}; }
};

struct AlarmReserved4 {
  bool active = false;
  void Clear() { *this = AlarmReserved4{}; }
};

struct AlarmReserved5 {
  bool active = false;
  void Clear() { *this = AlarmReserved5{}; }
};

struct AlarmOutput {
  AlarmFrontVehCollision front_veh_collision_warn;
  AlarmFrontVruCollision front_vru_collision_warn;
  AlarmFrontBlindZone front_blind_zone_warn;
  AlarmSideSqueeze side_squeeze_warn;
  AlarmSideMerging side_merging_warn;
  AlarmSideVru side_vru_warn;
  AlarmRearFastApproachVeh rear_fast_approach_veh_warn;
  AlarmMultipleVru multiple_vru_warn;
  AlarmVruAbnormalBehavior vru_abnormal_behavior_warn;
  AlarmPotentialCutIn potential_cut_in_warn;
  AlarmWrongWayVeh wrong_way_veh_warn;
  AlarmRoadDeparture road_departure_warn;
  AlarmEgoRollover ego_rollover_warn;
  AlarmFrontWarn front_warn;
  AlarmLeftWarn left_warn;
  AlarmRightWarn right_warn;
  AlarmRearWarn rear_warn;
  AlarmEgoInsufficientBraking ego_inssufficient_braking_warn;
  AlarmEgoDrifting ego_drifting_warn;
  AlarmEgoSway ego_sway_warn;
  AlarmEgoSwayBrake ego_sway_brake;
  AlarmEgoCrosslane ego_crosslane_warn;
  AlarmEgoHardSteering ego_hard_steering_warn;
  AlarmRoadSlippery road_slippery_warn;
  AlarmTrajectorySanity trajectory_sanity_warn;
  AlarmReserved1 reserved_1;
  AlarmReserved2 reserved_2;
  AlarmReserved3 reserved_3;
  AlarmReserved4 reserved_4;
  AlarmReserved5 reserved_5;

  void Clear() {
    front_veh_collision_warn.Clear();
    front_vru_collision_warn.Clear();
    front_blind_zone_warn.Clear();
    side_squeeze_warn.Clear();
    side_merging_warn.Clear();
    side_vru_warn.Clear();
    rear_fast_approach_veh_warn.Clear();
    multiple_vru_warn.Clear();
    vru_abnormal_behavior_warn.Clear();
    potential_cut_in_warn.Clear();
    wrong_way_veh_warn.Clear();
    road_departure_warn.Clear();
    ego_rollover_warn.Clear();
    front_warn.Clear();
    left_warn.Clear();
    right_warn.Clear();
    rear_warn.Clear();
    ego_inssufficient_braking_warn.Clear();
    ego_drifting_warn.Clear();
    ego_sway_warn.Clear();
    ego_sway_brake.Clear();
    ego_crosslane_warn.Clear();
    ego_hard_steering_warn.Clear();
    road_slippery_warn.Clear();
    trajectory_sanity_warn.Clear();
    reserved_1.Clear();
    reserved_2.Clear();
    reserved_3.Clear();
    reserved_4.Clear();
    reserved_5.Clear();
  }

  bool AnyActive() const {
    return front_veh_collision_warn.active || front_vru_collision_warn.active ||
           front_blind_zone_warn.active || side_squeeze_warn.active ||
           side_merging_warn.active || side_vru_warn.active ||
           rear_fast_approach_veh_warn.active || multiple_vru_warn.active ||
           vru_abnormal_behavior_warn.active || potential_cut_in_warn.active ||
           wrong_way_veh_warn.active || road_departure_warn.active ||
           ego_rollover_warn.active || front_warn.active || left_warn.active ||
           right_warn.active || rear_warn.active ||
           ego_inssufficient_braking_warn.active || ego_drifting_warn.active ||
           ego_sway_warn.active || ego_sway_brake.active ||
           ego_crosslane_warn.active || ego_hard_steering_warn.active ||
           road_slippery_warn.active || trajectory_sanity_warn.active ||
           reserved_1.active || reserved_2.active || reserved_3.active ||
           reserved_4.active || reserved_5.active;
  }
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_ALARM_OUTPUT_H_
