/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_INTERFACES_ROS_TRAJECTORY_GENERATOR_H_
#define CONTROL_INTERFACES_ROS_TRAJECTORY_GENERATOR_H_

#include <math.h>

#include <string>

#include "common/math/interpolation_1d.h"
#include "control/interface/ros/quintic_polynomials_planner.h"
#include "planning.pb.h"

namespace deepway {
namespace control {

class TrajectoryGenerator {
 public:
  void GenerateStraightTrajectoryConstSpeed();
  void GenerateStraightTrajectoryAcc();

  void GenerateStraightTrajectoryByHybridAStar();

  void GenerateCircularMotionTrajectoryConstSpeed();
  void GenerateCircularMotionTrajectoryAcc();

  void GenerateSineWaveTrajectoryConstSpeed();
  void GenerateSineWaveTrajectoryAcc();

  void GenerateDoubleLaneChangeTrajectoryConstSpeed();
  void GenerateDoubleLaneChangeTrajectoryConstSpeedB();
  void GenerateDoubleLaneChangeTrajectoryAcc();

  // five order splines
  void GenerateTrajectoryByFiveOrderSplines();

  const planning::ADCTrajectory Trajectory() { return trajectory_; }

  void SetHeaderTime(const double t) {
    trajectory_.mutable_header()->set_timestamp_sec(t);
  }

 private:
  bool QuinticPolynomialsPlanner(const double sx, const double sy,
                                 const double syaw, const double sv,
                                 const double sa, const double gx,
                                 const double gy, const double gyaw,
                                 const double gv, const double ga,
                                 const double max_accel, const double max_jerk,
                                 const double max_speed, const double dt);

  planning::ADCTrajectory trajectory_;

  double pre_s_ = 0.0;
  double pre_x_ = 0.0;
  double pre_y_ = 0.0;
  double pre_heading_ = 0.0;

  deepway::pnc::Interpolation1D s_x_;
  deepway::pnc::Interpolation1D s_y_;
  deepway::pnc::Interpolation1D s_theta_;
  deepway::pnc::Interpolation1D s_kappa_;

  std::vector<double> time_;
  std::vector<double> rx_;
  std::vector<double> ry_;
  std::vector<double> ryaw_;
  std::vector<double> rv_;
  std::vector<double> ra_;
  std::vector<double> rj_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_INTERFACES_ROS_TRAJECTORY_GENERATOR_H_