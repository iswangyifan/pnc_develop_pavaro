/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/controller/idm.h"

namespace deepway {
namespace planning {

void IntelligentDriverModel::Init(const IDMParameters& params) {
  params_ = params;
  is_initialized_ = true;
}

double IntelligentDriverModel::ComputeAcceleration(double ego_velocity,
                                                   double lead_velocity,
                                                   double gap,
                                                   double lead_acceleration) {
  if (!is_initialized_) {
    // Return 0 acceleration if not initialized to be safe.
    return 0.0;
  }

  // Ensure gap is positive to avoid division by zero.
  if (gap <= 0) {
    // This implies a collision or very close proximity, command maximum deceleration.
    return -params_.comfortable_deceleration;
  }

  if (gap > 300.0) {
    return ComputeFreeRoadAcceleration(ego_velocity);
  }

  // Calculate the interaction term (s*)
  const double delta_v = ego_velocity - lead_velocity;
  const double s_star =
      params_.min_safe_distance +
      std::max(0.0,
               (ego_velocity * params_.desired_time_headway +
                (ego_velocity * delta_v) /
                    (2.0 * std::sqrt(params_.max_acceleration *
                                     params_.comfortable_deceleration))));

  // IDM formula
  const double free_road_term =
      std::pow(ego_velocity / params_.desired_velocity, params_.acceleration_exponent);
  const double interaction_term = std::pow(s_star / gap, 2);

  const double idm_acc = 
      params_.max_acceleration * (1.0 - free_road_term - interaction_term);
  return idm_acc + params_.lead_acc_feedforward_gain * lead_acceleration;
}

double IntelligentDriverModel::ComputeFreeRoadAcceleration(double ego_velocity) {
  if (!is_initialized_) {
    return 0.0;
  }

  // Simplified IDM formula for free road conditions (interaction term is zero).
  const double free_road_term =
      std::pow(ego_velocity / params_.desired_velocity, params_.acceleration_exponent);
  
  return params_.max_acceleration * (1.0 - free_road_term);
}

}  // namespace planning
}  // namespace deepway