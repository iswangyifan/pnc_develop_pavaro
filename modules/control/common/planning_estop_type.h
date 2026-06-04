/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_PLANNING_ESTOP_TYPE_H_
#define CONTROL_COMMON_PLANNING_ESTOP_TYPE_H_

#include "planning.pb.h"

namespace deepway {
namespace control {

enum class PlanningEstopType {
  kNone = 0,
  kNormal = 1,
  kKeepLateralControlWithBrake = 2,
};

inline PlanningEstopType GetPlanningEstopType(
    const planning::ADCTrajectory& trajectory) {
  if (!trajectory.has_estop() || !trajectory.estop().is_estop()) {
    return PlanningEstopType::kNone;
  }

  const auto& reason = trajectory.estop().reason();
  if (reason == "LEADER_MANUAL_EMERGENCY_BRAKE" ||
      reason == "EGO_MANUAL_EMERGENCY_BRAKE") {
    return PlanningEstopType::kKeepLateralControlWithBrake;
  }

  return PlanningEstopType::kNormal;
}

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_PLANNING_ESTOP_TYPE_H_
