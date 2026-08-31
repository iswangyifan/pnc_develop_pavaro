/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_MODEL_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_MODEL_H_

#include <vector>

#include "common/ego/ego_capability_limits.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/model/model_issue.h"
#include "common/types/ego_state.h"

namespace deepway {
namespace safety_guardian {

struct EgoModel {
  bool HasState() const { return has_state && state.valid; }
  bool HasPlanningFrameState() const {
    return has_planning_frame_state && planning_frame_state.valid;
  }
  bool HasChassis() const { return has_chassis && chassis.valid; }
  bool HasCapabilityLimits() const {
    return has_capability_limits && capability_limits.valid;
  }
  bool HasPathGeometry() const {
    return ego_predicted_trajectory.HasPathGeometry();
  }
  bool HasTimeTrajectory() const {
    return ego_predicted_trajectory.HasTimeTrajectory();
  }
  bool HasTrailerHeading() const { return has_trailer_heading; }
  bool HasTrailerArticulation() const { return has_trailer_articulation; }

  const EgoState& State() const { return state; }
  const EgoState& PlanningFrameState() const { return planning_frame_state; }
  const ChassisState& Chassis() const { return chassis; }
  const EgoCapabilityLimits& CapabilityLimits() const {
    return capability_limits;
  }
  const EgoPredictedTrajectory& PredictedTrajectory() const {
    return ego_predicted_trajectory;
  }
  double TrailerHeading() const { return trailer_heading; }
  double TrailerArticulationRad() const { return trailer_articulation_rad; }
  double SpeedMpsOr(double fallback) const {
    if (HasChassis()) {
      return chassis.speed_mps;
    }
    if (HasState()) {
      return state.speed_mps;
    }
    return fallback;
  }
  const EgoCapabilityLimits& CapabilityLimitsOr(
      const EgoCapabilityLimits& fallback) const {
    return HasCapabilityLimits() ? capability_limits : fallback;
  }

  bool has_state = false;
  bool has_planning_frame_state = false;
  bool has_chassis = false;
  bool has_capability_limits = false;
  // TrailerDetection.angle is body-frame articulation; trailer_heading is world
  // absolute when ego localization heading is available.
  bool has_trailer_heading = false;
  bool has_trailer_articulation = false;
  std::vector<ModelIssue> issues;

  EgoState state;
  EgoState planning_frame_state;
  ChassisState chassis;
  EgoCapabilityLimits capability_limits;
  double trailer_heading = 0.0;
  double trailer_articulation_rad = 0.0;
  // Planning supplies geometry only; time samples use ego localization motion.
  EgoPredictedTrajectory ego_predicted_trajectory;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_MODEL_H_
