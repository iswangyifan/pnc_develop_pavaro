/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_BUILDERS_PRIMARY_DRIVER_MODEL_TASK_H_
#define SAFETY_GUARDIAN_TASKS_BUILDERS_PRIMARY_DRIVER_MODEL_TASK_H_

#include "common/ego/ego_predicted_trajectory_builder.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class PrimaryDriverModelTask : public Task {
 public:
  explicit PrimaryDriverModelTask(
      const std::shared_ptr<DependencyInjector>& injector);
  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  EgoLongitudinalMotionEstimator motion_estimator_;
  EgoYawRateEstimator yaw_rate_estimator_;
  EgoYawRateEstimator yaw_rate_rollout_estimator_;  // rollout ω only
  EgoYawRateSanitizer yaw_rate_sanitizer_;
  EgoKappaPathFilter kappa_path_filter_;
  bool has_filtered_curve_u_ = false;
  double filtered_curve_u_ = 0.0;
  double last_curve_u_filter_timestamp_sec_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_BUILDERS_PRIMARY_DRIVER_MODEL_TASK_H_
