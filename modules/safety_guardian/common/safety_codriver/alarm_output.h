/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_ALARM_OUTPUT_H_
#define SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_ALARM_OUTPUT_H_

namespace deepway {
namespace safety_guardian {

// Per-alarm channel types aligned with safety_guardian_msgs AlarmOutput.
// Debug fields are reserved per type and filled later.

struct AlarmFrontVehicleCollision {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmFrontVehicleCollision{}; }
};

struct AlarmFrontVruCollision {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmFrontVruCollision{}; }
};

struct AlarmFrontBlindZoneObject {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmFrontBlindZoneObject{}; }
};

struct AlarmSideSqueezeObject {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmSideSqueezeObject{}; }
};

struct AlarmSideMergingObject {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmSideMergingObject{}; }
};

struct AlarmSideVru {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmSideVru{}; }
};

struct AlarmRearFastApproachingVehicle {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmRearFastApproachingVehicle{}; }
};

struct AlarmMultipleVru {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmMultipleVru{}; }
};

struct AlarmVruAbnormalBehavior {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmVruAbnormalBehavior{}; }
};

struct AlarmPotentialCutIn {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmPotentialCutIn{}; }
};

struct AlarmWrongWayVehicle {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmWrongWayVehicle{}; }
};

struct AlarmRoadDeparture {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmRoadDeparture{}; }
};

struct AlarmRollover {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmRollover{}; }
};

struct AlarmReserved1 {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmReserved1{}; }
};

struct AlarmReserved2 {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmReserved2{}; }
};

struct AlarmReserved3 {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmReserved3{}; }
};

struct AlarmReserved4 {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmReserved4{}; }
};

struct AlarmReserved5 {
  bool active = false;
  // Reserved for debug info.
  void Clear() { *this = AlarmReserved5{}; }
};

struct AlarmOutput {
  AlarmFrontVehicleCollision front_vehicle_collision_warning;
  AlarmFrontVruCollision front_vru_collision_warning;
  AlarmFrontBlindZoneObject front_blind_zone_object_warning;
  AlarmSideSqueezeObject side_squeeze_object_warning;
  AlarmSideMergingObject side_merging_object_warning;
  AlarmSideVru side_vru_warning;
  AlarmRearFastApproachingVehicle rear_fast_approaching_vehicle_warning;
  AlarmMultipleVru multiple_vru_warning;
  AlarmVruAbnormalBehavior vru_abnormal_behavior_warning;
  AlarmPotentialCutIn potential_cut_in_warning;
  AlarmWrongWayVehicle wrong_way_vehicle_warning;
  AlarmRoadDeparture road_departure_warning;
  AlarmRollover rollover_warning;
  AlarmReserved1 reserved_1;
  AlarmReserved2 reserved_2;
  AlarmReserved3 reserved_3;
  AlarmReserved4 reserved_4;
  AlarmReserved5 reserved_5;

  void Clear() {
    front_vehicle_collision_warning.Clear();
    front_vru_collision_warning.Clear();
    front_blind_zone_object_warning.Clear();
    side_squeeze_object_warning.Clear();
    side_merging_object_warning.Clear();
    side_vru_warning.Clear();
    rear_fast_approaching_vehicle_warning.Clear();
    multiple_vru_warning.Clear();
    vru_abnormal_behavior_warning.Clear();
    potential_cut_in_warning.Clear();
    wrong_way_vehicle_warning.Clear();
    road_departure_warning.Clear();
    rollover_warning.Clear();
    reserved_1.Clear();
    reserved_2.Clear();
    reserved_3.Clear();
    reserved_4.Clear();
    reserved_5.Clear();
  }

  bool AnyActive() const {
    return front_vehicle_collision_warning.active ||
           front_vru_collision_warning.active ||
           front_blind_zone_object_warning.active ||
           side_squeeze_object_warning.active ||
           side_merging_object_warning.active ||
           side_vru_warning.active ||
           rear_fast_approaching_vehicle_warning.active ||
           multiple_vru_warning.active ||
           vru_abnormal_behavior_warning.active ||
           potential_cut_in_warning.active ||
           wrong_way_vehicle_warning.active ||
           road_departure_warning.active ||
           rollover_warning.active || reserved_1.active || reserved_2.active ||
           reserved_3.active || reserved_4.active || reserved_5.active;
  }
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_ALARM_OUTPUT_H_
