/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_TYPES_TRAJECTORY_POINT_H_
#define SAFETY_GUARDIAN_COMMON_TYPES_TRAJECTORY_POINT_H_

namespace deepway {
namespace safety_guardian {

struct WorldModelTrajectoryPoint {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double theta_sub = 0.0;
  bool theta_sub_valid = false;
  double articulation_angle_rad = 0.0;
  bool articulation_angle_valid = false;
  double kappa = 0.0;
  double s = 0.0;
  double v = 0.0;
  double a = 0.0;
  double relative_time = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_TYPES_TRAJECTORY_POINT_H_
