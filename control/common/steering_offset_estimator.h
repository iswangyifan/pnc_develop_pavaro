/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_STEERING_OFFSET_ESTIMATOR_H_
#define CONTROL_COMMON_STEERING_OFFSET_ESTIMATOR_H_

#include <cmath>
#include <deque>
#include <vector>

#include "common/truck_state/truck_state_provider.h"
#include "localization.pb.h"

namespace deepway {
namespace control {

class SteeringOffsetEstimator {
 public:
  SteeringOffsetEstimator(const double wheelbase, const int average_num,
                          const double vel_thres, const double steer_thres,
                          const double offset_limit);
  ~SteeringOffsetEstimator() = default;

  double SteeringOffset() const;
  void UpdateSteeringOffset(
      const std::shared_ptr<pnc::Localization> localization,
      const double steering);

 private:
  // parameters
  double wheelbase_ = 5.175;
  int average_num_ = 1000;
  double update_vel_threshold_ = 13.88;
  double update_steer_threshold_ = 0.02;
  double offset_limit_ = 0.01;

  // results
  std::deque<double> steering_offset_storage_;
  double steering_offset_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_STEERING_OFFSET_ESTIMATOR_H_
