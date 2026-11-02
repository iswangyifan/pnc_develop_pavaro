/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_CONTROLLER_CACC_H_
#define PLANNING_TASKS_DECIDERS_EUDM_CONTROLLER_CACC_H_

namespace deepway {
namespace planning {

/**
 * @struct CACCParameters
 * @brief Stores the parameters for the Cooperative Adaptive Cruise Control (CACC).
 */
struct CACCParameters {
  double kP = 0.1;           // Position error feedback gain
  double kV = 0.4;           // Velocity error feedback gain
  double kA = 0.9;           // Acceleration feedforward gain
  double desired_time_gap = 1.5;    // Desired time gap [s]
  double min_safe_distance = 5.0;   // Minimum safe distance [m]
  double desired_velocity = 20.0;   // Desired velocity in free traffic [m/s]
  // Lower bound of the clamped position error s_error = s_desired - s_gap [m]. Bounds the gap-exceeding desired
  // by this amount, i.e. caps the position-driven acceleration at kP * |s_error_lower_bound|.
  double s_error_lower_bound = -15.0;
};

class CACCController {
 public:
  CACCController() = default;
  ~CACCController() = default;

  /**
   * @brief Initialize the CACC controller with given parameters.
   * @param params The set of parameters for the CACC.
   */
  void Init(const CACCParameters& params);

  /**
   * @brief Compute the desired acceleration based on CACC logic.
   * @param ego_velocity The current velocity of the ego vehicle [m/s].
   * @param lead_velocity The velocity of the lead vehicle [m/s].
   * @param ego_s The longitudinal position of the ego vehicle [m].
   * @param lead_s The longitudinal position of the lead vehicle [m].
   * @param lead_acceleration The acceleration of the lead vehicle [m/s^2].
   * @return The calculated longitudinal acceleration in m/s^2.
   */
  double ComputeAcceleration(double v_ego, double v_obs,
                                             double s_ego, double s_obs,
                                             double s_desired, double a_obs = 0.0,
                                             double v_ref = 0.0);

 private:
  CACCParameters params_;
  bool is_initialized_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_EUDM_CONTROLLER_CACC_H_