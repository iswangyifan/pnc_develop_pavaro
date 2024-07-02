/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/steering_offset_estimator.h"

#include <algorithm>
#include <iostream>
#include <numeric>

#include "common/math/math_utils.h"

namespace deepway {
namespace control {

SteeringOffsetEstimator::SteeringOffsetEstimator(const double wheelbase,
                                                 const int average_num,
                                                 const double vel_thres,
                                                 const double steer_thres,
                                                 const double offset_limit)
    : wheelbase_(wheelbase),
      average_num_(average_num),
      update_vel_threshold_(vel_thres),
      update_steer_threshold_(steer_thres),
      offset_limit_(offset_limit),
      steering_offset_storage_(average_num, 0.0) {}

void SteeringOffsetEstimator::UpdateSteeringOffset(
    const std::shared_ptr<pnc::Localization> localization,
    const double steering) {
  const bool update_offset =
      (std::fabs(pnc::TruckStateProvider::speed()) > update_vel_threshold_ &&
       std::fabs(steering) < update_steer_threshold_);

  if (!update_offset) return;
  // blow value must correct enough, how to calculate estimated_steer_angle is
  // important. input signal add filter ?
  const double yaw_rate = localization->angular_velocity().z();
  ADEBUG << "yaw rate: " << yaw_rate;
  const auto estimated_steer_angle =
      std::atan2(yaw_rate * wheelbase_, pnc::TruckStateProvider::speed());
  ADEBUG << "estimated_steer_angle by yaw rate: " << estimated_steer_angle;

  // calculate estimated_steer_angle by wheel speed
  const double wheel_distance = 2.090;
  double front_wheel_speed = 0.0;
  double rear_wheel_speed = 0.0;

  const auto estimated_steer_angle_11 =
      std::atan2((rear_wheel_speed - front_wheel_speed) * wheelbase_,
                 rear_wheel_speed * wheel_distance);
  ADEBUG << "estimated_steer_angle by wheel speed: "
         << estimated_steer_angle_11;

  const auto steer_offset = steering - estimated_steer_angle;

  // if (std::fabs((estimated_steer_angle - steering_offset_) /
  //               std::max(0.0001, steering_offset_)) > 0.5) {
  //   AWARN << "estimated_steer_angle exceed average value. ";
  //   return;
  // }

  if (std::fabs(steer_offset) > 0.02) {
    AWARN << "steer_offset too large. ";
    return;
  }

  steering_offset_storage_.push_back(steer_offset);
  ADEBUG << "steering_offset_storage_.size(): "
         << steering_offset_storage_.size();
  if (steering_offset_storage_.size() > average_num_) {
    steering_offset_storage_.pop_front();
  }

  // add more detailed algorithm

  steering_offset_ = std::accumulate(std::begin(steering_offset_storage_),
                                     std::end(steering_offset_storage_), 0.0) /
                     static_cast<double>(steering_offset_storage_.size());
}

double SteeringOffsetEstimator::SteeringOffset() const {
  return pnc::Clamp(steering_offset_, -offset_limit_, offset_limit_);
}

}  // namespace control
}  // namespace deepway
