/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/controller/vehicle_model.h"

namespace deepway {
namespace planning {

bool VehicleModel::Init(double wheelbase) {
  if (wheelbase < 1e-6) {
    // AERROR << "Wheelbase is not correctly configured.";
    return false;
  }
  wheelbase_ = wheelbase;
  is_initialized_ = true;
  return true;
}

VehicleModel::State VehicleModel::UpdateState(const State& current_state,
                                              const Control& control,
                                              double dt) const {
  if (!is_initialized_) {
    // AERROR << "VehicleModel is not initialized.";
    return current_state;
  }

  // Fourth-Order Runge-Kutta (RK4) integration
  State k1 = Dynamics(current_state, control);
  State k2 = Dynamics(current_state + 0.5 * dt * k1, control);
  State k3 = Dynamics(current_state + 0.5 * dt * k2, control);
  State k4 = Dynamics(current_state + dt * k3, control);

  State next_state = current_state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

  // Velocity floor: vehicle cannot move backward.
  // Matches BicycleModel in multi_candi_traj_optimizer.
  next_state(3) = std::max(0.0, next_state(3));

  return next_state;
}

VehicleModel::State VehicleModel::Dynamics(const State& state,
                                           const Control& control) const {
  const double theta = state(2);
  const double v = std::max(0.0, state(3));

  // Control vector: [a, delta] (acceleration, steering angle).
  // Matches BicycleModel in multi_candi_traj_optimizer and
  // Control convention in forward_simulation.h.
  const double a = control(0);
  const double delta = control(1);

  State d_state;
  d_state(0) = v * std::cos(theta);                  // dx/dt
  d_state(1) = v * std::sin(theta);                  // dy/dt
  d_state(2) = v * std::tan(delta) / wheelbase_;     // dtheta/dt
  d_state(3) = a;                                    // dv/dt

  return d_state;
}

}  // namespace planning
}  // namespace deepway