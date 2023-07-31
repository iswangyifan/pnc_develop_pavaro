/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_INTERFACES_ROS_TRAJECTORY_GENERATOR_H_
#define CONTROL_INTERFACES_ROS_TRAJECTORY_GENERATOR_H_

#include <string>
#include <math.h>
#include "planning.pb.h"

namespace deepway {
namespace control {

class TrajectoryGenerator {
 public:

  void GenerateStraightTrajectory();
  void GenerateStraightTrajectoryAccSimple();
  void GenerateStraightTrajectoryAcc();

  void GenerateStraightTrajectoryByHybridAStar();

  void GenerateCircularMotionTrajectory();
  void GenerateCircularMotionTrajectoryAcc();

  void GenerateSineWaveTrajectory();

  const planning::ADCTrajectory Trajectory() {
    return trajectory_;
  }

 private:
  planning::ADCTrajectory trajectory_;
  
  double pre_s_ = 0.0;
  double pre_x_ = 0.0;
  double pre_y_ = 0.0;
  double pre_heading_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_INTERFACES_ROS_TRAJECTORY_GENERATOR_H_