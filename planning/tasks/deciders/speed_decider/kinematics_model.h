/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_KINEMATICS_MODEL_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_KINEMATICS_MODEL_H_
#include <limits>

namespace deepway {
namespace planning {
class ConstantAccelerationModelT {
 public:
  void Init(double s0, double v0, double a = 0);

  double EvaluateTranslation(double t) const;

  double EvaluateVelocity(double t) const;

  double StartDistance() const;

  double StartVelocity() const;

  double Acceleration() const;

 private:
  double a_ = 0;

  double v0_ = 0;

  double s0_ = 0;
  
  double v_max_ = 35.0;

  double brake_dis_ = std::numeric_limits<double>::max();

  double brake_time_ = std::numeric_limits<double>::max();

  double vmax_time_ = std::numeric_limits<double>::max();

  double vmax_dis_ = std::numeric_limits<double>::max();
};


} // namespace planning 
} // namespace deepway
#endif // PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_KINEMATICS_MODEL_H_