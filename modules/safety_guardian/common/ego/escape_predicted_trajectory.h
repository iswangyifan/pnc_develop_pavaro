/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_ESCAPE_PREDICTED_TRAJECTORY_H_
#define SAFETY_GUARDIAN_COMMON_EGO_ESCAPE_PREDICTED_TRAJECTORY_H_

#include <vector>

#include "common/action/trajectory_response.h"
#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {

class SafetyInternal;
class Frame;

struct FollowedEscapePath {
  bool valid = false;
  double origin_world_x = 0.0;
  double origin_world_y = 0.0;
  double origin_world_heading = 0.0;
  double deceleration_mps2 = 0.0;
  ResponseTrajectoryType type = ResponseTrajectoryType::NONE;
  // Risk that produced this path (SelectedTrajectory.source). The shared FSM
  // uses it to apply ELKA's own handback confirmation budget:
  // EGO_ROAD_DEPARTURE = the path came from ELKA.
  RiskType source = RiskType::UNKNOWN;
  int direction = 0;
  double lateral_shift_m = 0.0;
  bool sticky_target_valid = false;
  double sticky_target_l_m = 0.0;
  bool current_target_valid = false;
  double current_target_l_m = 0.0;
  LateralEscapeQuinticStitch stitch;
  std::vector<WorldModelTrajectoryPoint> points;
};

bool IsLateralEscapeType(ResponseTrajectoryType type);

std::vector<WorldModelTrajectoryPoint> EscapePointsToPath(
    const std::vector<ResponseTrajectoryPoint>& points);

// Signed lateral offset of the ego w.r.t. a path, projected on the path's
// left normal (positive = ego is left of the path), plus the heading error.
// Returns false when the path is empty or the errors exceed the sanity bounds.
bool ComputePathTrackingError(const EgoModel& ego_model,
                              const std::vector<WorldModelTrajectoryPoint>& path,
                              double* lateral_error_m,
                              double* heading_error_rad);

void ClearFollowedEscapePath(SafetyInternal* internal);

void CaptureFollowedEscapePath(SafetyInternal* internal, const Frame& frame,
                               const SelectedTrajectory& selected);

bool LoadFollowedEscapePathInCurrentFrame(
    const SafetyInternal& internal, const Frame& frame,
    std::vector<WorldModelTrajectoryPoint>* path);

bool BuildEgoPredictedFromTrackedEscapePath(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& escape_path,
    const EgoLongitudinalMotionEstimate& motion,
    const SafetyGuardianConfig& config, EgoPredictedTrajectory* predicted,
    double commanded_deceleration_mps2 = 0.0,
    bool apply_tracking_offset = true);

bool RebuildEgoPredictedFromSelectedEscape(Frame* frame,
                                           const SelectedTrajectory& selected,
                                           const SafetyGuardianConfig& config);

bool FillSelectedFromFollowedEscapePath(const SafetyInternal& internal,
                                        const Frame& frame,
                                        SelectedTrajectory* selected);
bool FillSelectedFromFollowedEscapePath(const SafetyInternal& internal,
                                        const Frame& frame,
                                        double path_target_l,
                                        SelectedTrajectory* selected);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_ESCAPE_PREDICTED_TRAJECTORY_H_
