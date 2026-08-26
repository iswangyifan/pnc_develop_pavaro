/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_RISK_COMMON_H_
#define SAFETY_GUARDIAN_INTERFACES_RISK_COMMON_H_

namespace deepway {
namespace safety_guardian {

enum class RiskSource {
  NONE = 0,
  COLLISION = 1,
  MAIN_FUNCTION = 2,
  DYNAMICS = 3,
  PLATOON = 4,
  INPUT_HEALTH = 5,
  PLANNING_TRAJECTORY = 6,
  WORLD_MODEL = 7,
  OCC_COLLISION = 8,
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

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_RISK_COMMON_H_
