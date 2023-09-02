/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_TRAJECTORY_PUBLISHABLE_TRAJECTORY_H_
#define PLANNING_COMMON_TRAJECTORY_PUBLISHABLE_TRAJECTORY_H_

#include "planning/common/trajectory/discretized_trajectory.h"
#include "planning.pb.h"

namespace deepway {
namespace planning {

class PublishableTrajectory : public DiscretizedTrajectory {
 public:
  PublishableTrajectory() = default;
  ~PublishableTrajectory() = default;

  PublishableTrajectory(const double header_time,
                        const DiscretizedTrajectory& discretized_trajectory);

  explicit PublishableTrajectory(const ADCTrajectory& trajectory_pb);

  double header_time() const {
    return header_time_;
  }

  void set_header_time(const double header_time) {
    header_time_ = header_time;
  }

  void PopulateTrajectoryProtobuf(ADCTrajectory* trajectory_pb);

 private:
  double header_time_ = 0.0;
};

} // namespace planning
} // namespace deepway

#endif //PLANNING_COMMON_TRAJECTORY_PUBLISHABLE_TRAJECTORY_H_