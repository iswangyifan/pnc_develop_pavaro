/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_CONSTRAINT_CHECKER_CONSTRAINT_CHECKER_H_
#define PLANNING_COMMON_CONSTRAINT_CHECKER_CONSTRAINT_CHECKER_H_

#include "planning/common/trajectory/discretized_trajectory.h"

namespace deepway {
namespace planning {

class ConstraintChecker {
 public:
  ConstraintChecker() = delete;
  static bool ValidTrajectroy(const DiscretizedTrajectory& trajectory);
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_CONSTRAINT_CHECKER_CONSTRAINT_CHECKER_H_