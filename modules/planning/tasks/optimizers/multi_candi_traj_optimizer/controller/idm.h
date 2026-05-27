/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONTROLLER_IDM_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONTROLLER_IDM_H_

#include <algorithm>
#include <cmath>

namespace deepway {
namespace planning {

/**
 * @struct IDMParameters
 * @brief Stores the parameters for the Intelligent Driver Model (IDM).
 */
struct IDMParameters {
  double desired_velocity = 20.0;      // v0: Desired velocity in free traffic [m/s]
  double desired_time_headway = 1.5; // T: Desired time headway [s]
  double max_acceleration = 2.0;       // a: Maximum acceleration [m/s^2]
  double comfortable_deceleration = 3.0; // b: Comfortable braking deceleration [m/s^2]
  double min_safe_distance = 2.0;       // s0: Minimum bumper-to-bumper distance [m]
  double acceleration_exponent = 4.0;  // delta: Acceleration exponent
  double lead_acc_feedforward_gain = 0.3;  // k_ff: Lead vehicle acceleration feedforward gain
};

class IntelligentDriverModel {
 public:
  IntelligentDriverModel() = default;
  ~IntelligentDriverModel() = default;

  /**
   * @brief Initialize the IDM controller with given parameters.
   * @param params The set of parameters for the IDM.
   */
  void Init(const IDMParameters& params);

  /**
   * @brief Compute the desired acceleration based on the current state.
   * @param ego_velocity The current velocity of the ego vehicle.
   * @param lead_velocity The velocity of the lead vehicle.
   * @param gap The bumper-to-bumper distance to the lead vehicle.
   * @return The calculated longitudinal acceleration in m/s^2.
   */
  double ComputeAcceleration(double ego_velocity, double lead_velocity,
                             double gap, double lead_acceleration = 0.0);

  /**
   * @brief Compute the desired acceleration for free-road driving (no lead vehicle).
   * @param ego_velocity The current velocity of the ego vehicle.
   * @return The calculated longitudinal acceleration in m/s^2.
   */
  double ComputeFreeRoadAcceleration(double ego_velocity);

 private:
  IDMParameters params_;
  bool is_initialized_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONTROLLER_IDM_H_