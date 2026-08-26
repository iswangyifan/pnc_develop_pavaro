/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_BUILDER_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_BUILDER_H_

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {

struct EgoLongitudinalMotionEstimate {
  bool valid = false;
  double speed_mps = 0.0;
  double acceleration_mps2 = 0.0;
};

class EgoLongitudinalMotionEstimator {
 public:
  void Reset();
  EgoLongitudinalMotionEstimate Update(
      double timestamp_sec, double localization_speed_mps,
      const EgoPredictedTrajectoryConfig& config);

 private:
  bool initialized_ = false;
  double last_timestamp_sec_ = 0.0;
  double filtered_speed_mps_ = 0.0;
  double filtered_acceleration_mps2_ = 0.0;
};

// Build projected path geometry and time samples. Planning contributes only
// path-point geometry. Longitudinal motion comes from the ego estimator.
void BuildEgoPredictedTrajectory(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_path,
    const EgoLongitudinalMotionEstimate& motion,
    const EgoPredictedTrajectoryConfig& trajectory_config,
    const PredictionObstacleCollisionConfig& tractor_shape_config,
    const TrailerCollisionConfig& trailer_config,
    EgoPredictedTrajectory* predicted_path);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_PREDICTED_TRAJECTORY_BUILDER_H_
