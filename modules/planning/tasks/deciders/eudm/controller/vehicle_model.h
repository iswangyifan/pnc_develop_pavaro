/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_CONTROL_VEHICLE_MODEL_H_
#define PLANNING_TASKS_DECIDERS_EUDM_CONTROL_VEHICLE_MODEL_H_

#include <Eigen/Dense>
#include <cmath>

namespace deepway {
namespace planning {

class VehicleModel {
 public:
  // State vector: [x, y, theta, v]
  using State = Eigen::Vector4d;
  // Control vector: [a, delta] (acceleration, steering angle)
  using Control = Eigen::Vector2d;

  VehicleModel() = default;
  ~VehicleModel() = default;

  /**
   * @brief Initializes the vehicle model with vehicle parameters.
   * @param wheelbase The vehicle's wheelbase.
   * @return Returns true if initialization is successful.
   */
  bool Init(double wheelbase);

  /**
   * @brief Updates the vehicle state for one time step using RK4 integration.
   * @param current_state The current state [x, y, theta, v].
   * @param control The control input [a, delta] applied over the time step.
   * @param dt The time step duration in seconds.
   * @return The next state after the time step.
   */
  State UpdateState(const State& current_state, const Control& control,
                    double dt) const;

 private:
  /**
   * @brief Computes the state derivatives based on the kinematic model.
   * @param state The current state [x, y, theta, v].
   * @param control The control input [delta, a].
   * @return The derivative of the state vector.
   */
  State Dynamics(const State& state, const Control& control) const;

  double wheelbase_ = 0.0;
  bool is_initialized_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_EUDM_CONTROL_VEHICLE_MODEL_H_