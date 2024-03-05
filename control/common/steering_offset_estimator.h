/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef MPC_LATERAL_CONTROLLER__STEERING_OFFSET__STEERING_OFFSET_HPP_
#define MPC_LATERAL_CONTROLLER__STEERING_OFFSET__STEERING_OFFSET_HPP_

#include <cmath>
#include <deque>
#include <vector>

#include "common/truck_state/truck_state_provider.h"
#include "localization.pb.h"

namespace deepway {
namespace control {

class SteeringOffsetEstimator {
 public:
  SteeringOffsetEstimator(double wheelbase, double average_num,
                          double vel_thres, double steer_thres,
                          double offset_limit);
  ~SteeringOffsetEstimator() = default;

  double SteeringOffset() const;
  void UpdateSteeringOffset(const std::shared_ptr<pnc::Localization> localization,
                            const double steering);

 private:
  // parameters
  double wheelbase_ = 3.0;
  size_t average_num_ = 1000;
  double update_vel_threshold_ = 8.0;
  double update_steer_threshold_ = 0.05;
  double offset_limit_ = 0.02;

  // results
  std::deque<double> steering_offset_storage_;
  double steering_offset_ = 0.0;
};

}  // namespace control
}  // namespace deepway

#endif  // MPC_LATERAL_CONTROLLER__STEERING_OFFSET__STEERING_OFFSET_HPP_
