/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/common/steering_offset_estimator.h"

#include <algorithm>
#include <iostream>
#include <numeric>

#include "common/logger/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace control {

SteeringOffsetEstimator::SteeringOffsetEstimator(double wheelbase,
                                                 double average_num,
                                                 double vel_thres,
                                                 double steer_thres,
                                                 double offset_limit)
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

  if (!update_offset) {
    ADEBUG << "steer offset estimator in prepare... ";
    return;
  }
  const double yaw_rate = localization->angular_velocity().z();
  const auto steer_angvel =
      std::atan2(yaw_rate * wheelbase_, pnc::TruckStateProvider::speed());
  const auto steer_offset = steering - steer_angvel;
  steering_offset_storage_.push_back(steer_offset);
  if (steering_offset_storage_.size() > average_num_) {
    steering_offset_storage_.pop_front();
  }

  steering_offset_ = std::accumulate(std::begin(steering_offset_storage_),
                                     std::end(steering_offset_storage_), 0.0) /
                     std::size(steering_offset_storage_);
}

double SteeringOffsetEstimator::SteeringOffset() const {
  if (std::fabs(steering_offset_) > offset_limit_) {
    AERROR << "steer offset larger than tolerance, need re-calibration. ";
  }
  return pnc::Clamp(steering_offset_, -offset_limit_, offset_limit_);
}

}  // namespace control
}  // namespace deepway