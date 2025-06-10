/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_VEHICLE_MODEL_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_VEHICLE_MODEL_H_

#include <cmath>

#include "tasks/optimizers/trajectory_optimizer/type.h"
#include "truck_config.pb.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace planning {

class VehicleModel {
 public:
  VehicleModel() = default;
  ~VehicleModel() = default;

  void Init(const double dt) {
    dt_ = dt;
    truck_config_ = pnc::TruckConfigProvider::GetConfig();
    wheel_base_ = truck_config_.tractor_config().wheel_base();
  }

  void DynamicsJacbian(
      const State& state, 
      const Control& control,
      SystemMatrix* const A, 
      InputMatrix* const B) {
    
    double v = state(3, 0);
    double theta = pnc::NormalizeAngle(state(2, 0));
    double delta = pnc::NormalizeAngle(state(5, 0));
    
    double a = state(4, 0);
    // double jerk = control(0, 0);
    double omega = control(1, 0);
    
    double theta_mid = theta + 0.5 * dt_ * v * std::tan(delta) / wheel_base_;
    double tan_delta = std::tan(delta);
    double tan_omega = std::tan(delta + 0.5 * dt_ * omega);
    double cos_theta_mid = std::cos(theta_mid); 
    double sin_theta_mid = std::sin(theta_mid);
    double tan_delta_square = tan_delta * tan_delta;
    double tan_omega_square = tan_omega * tan_omega;
    double v_tan_omega =  v * (tan_omega_square + 1);

    *A << 1.0, 0.0, -dt_ * (0.5 * a * dt_ + v) * sin_theta_mid, 
              dt_ * cos_theta_mid - 0.5 * dt_ * dt_ * (0.5 * a * dt_ + v) * sin_theta_mid * tan_delta / wheel_base_, 
              0.5 * dt_ * dt_ * cos_theta_mid, 
              -0.5 * dt_ * dt_ * v * (0.5 * a * dt_ + v) * (tan_delta_square + 1) * sin_theta_mid / wheel_base_,
              
          0.0, 1.0, dt_ * (0.5 * a * dt_ + v) * cos_theta_mid,
              dt_ * sin_theta_mid + 0.5 * dt_ * dt_ * (0.5 * a * dt_ + v) * cos_theta_mid * tan_delta / wheel_base_,
              0.5 * dt_ * dt_ * sin_theta_mid,
              0.5 * dt_ * dt_ * v * (0.5 * a * dt_ + v) * (tan_delta_square + 1) * cos_theta_mid / wheel_base_,
              
          0.0, 0.0, 1.0, 
              dt_ * tan_omega / wheel_base_, 
              0.5 * dt_ *  dt_ * tan_omega / wheel_base_, 
              dt_ * v_tan_omega / wheel_base_,
              
          0.0, 0.0, 0.0, 1.0, dt_, 0.0,
          0.0, 0.0, 0.0, 0.0, 1.0, 0.0,
          0.0, 0.0, 0.0, 0.0, 0.0, 1.0;

    *B << 0.0, 0.0,
          0.0, 0.0, 
          0.0, 0.5 * dt_ * dt_ * v * (tan_omega_square + 1) / wheel_base_,
          0.5 * dt_ * dt_, 0.0,
          dt_, 0.0,
          0.0, dt_;
  }

  void Dynamics(
      const State& cur_state, 
      const Control& control, 
      State* const next_state) {
    
    // double theta = cur_state(2, 0);
    // double v = cur_state(3, 0);
    // double a = cur_state(4, 0);
    // double delta = cur_state(5, 0);
    
    State k1 = DynamicsContinuous(cur_state, control);
    State mid_state = cur_state + 0.5 * dt_ * k1;
    State k2 = DynamicsContinuous(mid_state, control);
    *next_state = cur_state + dt_ * k2;
    (*next_state)(2, 0) = pnc::NormalizeAngle((*next_state)(2, 0));
    (*next_state)(5, 0) = pnc::NormalizeAngle((*next_state)(5, 0));
  }

 private:
  State DynamicsContinuous(
      const State& state, const Control& control) {
      
    double theta = pnc::NormalizeAngle(state(2, 0));
    double v = state(3, 0);
    double a = state(4, 0);
    double delta = pnc::NormalizeAngle(state(5, 0));
    
    State res;
    res << v * std::cos(theta),
           v * std::sin(theta),
           v * std::tan(delta) / wheel_base_,
           a,
           control(0, 0),
           control(1, 0);
    return res;
  }

 private:
  pnc::TruckConfig truck_config_;
  double dt_;
  double wheel_base_;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_VEHICLE_MODEL_H_