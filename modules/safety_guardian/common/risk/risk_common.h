/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_RISK_COMMON_H_
#define SAFETY_GUARDIAN_INTERFACES_RISK_COMMON_H_

namespace deepway {
namespace safety_guardian {

enum class RiskType {
  UNKNOWN = 0,
  EGO_TRAJECTORY_SANITY = 1,
  EGO_SWAY = 2,
  EGO_CROSSLANE = 3,
  EGO_ROAD_DEPARTURE = 4,
  EGO_SLIPPERY_ROAD = 5,
  EGO_ROLLOVER = 6,
  EGO_DRIFTING = 7,
  EGO_INSUFFICIENT_BRAKING = 8,
  FRONT_VEHICLE = 9,
  FRONT_VRU = 10,
  FRONT_BLIND_ZONE = 11,
  SIDE_SQUEEZE = 12,
  // 13 reserved (formerly SIDE_MERGING).
  SIDE_VRU = 14,
  REAR_FAST_APPROACH = 15,
  // 16/17 reserved (formerly MULTIPLE_VRU / VRU_ABNORMAL).
  // 18 reserved (formerly POTENTIAL_CUT_IN).
  WRONG_WAY = 19,
  PLATOON_LEAD_FCW = 20,
  EGO_HARD_STEERING = 21,
  // Internal OCC body-overlap alarm. Not a published classified alarm channel.
  OCC_BODY_COLLISION = 22,
};

enum class RiskSeverity {
  NONE = 0,
  WARNING = 1,
  IMMINENT = 2,
  CRITICAL = 3,
};

enum class RiskDirection {
  NONE = 0,
  FRONT = 1,
  REAR = 2,
  LEFT = 3,
  RIGHT = 4,
};

// Side to suppress. NOT_LEFT forbids the left side; it is not a steer-left command.
enum class LateralNotAction {
  NONE = 0,
  NOT_LEFT = 1,
  NOT_RIGHT = 2,
  NOT_BOTH = 3,
};

// NOT_BRAKE forbids braking. It is not a brake request.
enum class LonNotAction {
  NONE = 0,
  NOT_BRAKE = 1,
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_RISK_COMMON_H_
