/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_TRACKER_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_TRACKER_H_

#include "common/action/trajectory_tracking_control.h"
#include "common/action/trajectory_response.h"
#include "common/config/safety_guardian_config.h"
#include "common/frame/frame.h"

namespace deepway {
namespace safety_guardian {

class LateralEscapeTracker {
 public:
  TrajectoryTrackingControl Evaluate(
      const Frame& frame,
      const SelectedTrajectory& trajectory,
      const LateralEscapeConfig& escape_config);

  void Reset();

 private:
  bool has_previous_command_ = false;
  double previous_timestamp_sec_ = 0.0;
  double previous_steering_deg_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_TRACKER_H_
