/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PLANNING_INTERNAL_PLANNING_INTERNAL_H_
#define PLANNING_COMMON_PLANNING_INTERNAL_PLANNING_INTERNAL_H_

#include "planning_status.pb.h"
#include "planning.pb.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

class PlanningInternal {
 public:
  PlanningInternal() = default;
  ~PlanningInternal() = default;

  void Init() {
    Clear();
  }

  void Clear() {
    clear_planning_status();
    clear_adc_trajectory();
  }

  const PlanningStatus& planning_status() const {
    return planning_status_;
  }

  const ADCTrajectory& adc_trajectory() const {
    return adc_trajectory_;
  }

  PlanningStatus* mutable_planning_status() {
    return &planning_status_;
  }

  ADCTrajectory* mutable_adc_trajectory() {
    return &adc_trajectory_;
  }

  void clear_planning_status() {
    planning_status_.Clear();
  }

  void clear_adc_trajectory() {
    adc_trajectory_.Clear();
  }

 private:
  PlanningStatus planning_status_;
  ADCTrajectory adc_trajectory_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_PLANNING_INTERNAL_PLANNING_INTERNAL_H_