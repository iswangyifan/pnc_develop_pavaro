/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/processors/pre_processor.h"

#include "common/time/time.h"

namespace deepway {
namespace control {

bool PreProcessor::Init(const PreProcessorConfig& control_conf) {
  control_conf_ = control_conf;
  AINFO << "PreProcessor::Init Success.";
  return true;
}

bool PreProcessor::Init(const PreProcessorConfig& control_conf,
                        const std::shared_ptr<DependencyInjector>& injector) {
  injector_ = injector;
  return Init(control_conf);
  return true;
}

void PreProcessor::Proc(LocalView* local_view) {
  bool status = CheckInput(local_view);
  if (!status) {
    AERROR << "Control input data failed.";
    estop_ = true;
    estop_reason_ = "Control input data failed.";
    return;
  }
  bool status_ts = CheckTimestamp(local_view);
  if (!status_ts) {
    estop_ = true;
    estop_reason_ = "input message time out.";
    return;
  }

  // if (local_view->trajectory().estop().is_estop()) {
  //   estop_ = true;
  //   estop_reason_ = "estop from planning : ";
  //   estop_reason_ += local_view.trajectory().estop().reason();
  // }

  // // check estop
  // estop_ = control_conf_.enable_persistent_estop()
  //              ? estop_ || local_view->trajectory().estop().is_estop()
  //              : local_view->trajectory().estop().is_estop();

  // if (local_view->trajectory().trajectory_point().empty()) {
  //   AERROR << "planning has no trajectory point. ";
  //   estop_ = true;
  //   estop_reason_ = "estop for empty planning trajectory, planning headers  \
  //       time : " + local_view->trajectory().header().timestamp_sec();
  // }

  // FLAGS_enable_gear_drive_negative_speed_protection
  // input debug

  //   if (control_preprocessor->local_view().trajectory().is_replan()) {
  //     latest_replan_trajectory_header_.CopyFrom(
  //         control_preprocessor->local_view().trajectory().header());
  //   }

  //   if (latest_replan_trajectory_header_.has_sequence_num()) {
  // input_debug->mutable_latest_replan_trajectory_header()->CopyFrom(
  //         latest_replan_trajectory_header_);
  //   }

  injector_->set_estop(estop_);
  injector_->set_estop_reason(estop_reason_);
}

// check trajectory and update dependency injector
bool PreProcessor::CheckInput(LocalView* local_view) {
  // if (!local_view->trajectory().estop().is_estop() &&
  //     local_view->trajectory().trajectory_point().empty()) {
  //   AERROR << "planning has no trajectory point, seq_num: " <<
  //   local_view->trajectory().header().sequence_num();

  //   return false;
  // }

  // for (auto trajectory_point : local_view->trajectory().trajectory_point())
  // {
  //   if (std::abs(trajectory_point.v()) <
  //   control_conf_.minimum_speed_resolution() &&
  //       std::abs(trajectory_point.a()) <
  //       control_conf_.max_acceleration_when_stopped()) {
  //     trajectory_point.set_v(0.0);
  //     trajectory_point.set_a(0.0);
  //   }
  // }

  // injector_->vehicle_state()->Update(local_view->localization(),
  //                                    local_view->chassis());

  return true;
}

bool PreProcessor::CheckTimestamp(const LocalView* local_view) {
  // if (!control_conf_.enable_input_timestamp_check() ||
  //     control_conf_.is_control_test_mode()) {
  //   AINFO << "Skip input timestamp check by gflags";
  //   return true;
  // }

  //   double current_timestamp = time::NowInSeconds();
  //   double localization_diff =
  //       current_timestamp -
  //       local_view->localization().header().timestamp_sec();

  //   if (localization_diff > (control_conf_.max_localization_miss_num() *
  //                            control_conf_.localization_period())) {
  //     AERROR << "Localization msg lost for " << std::setprecision(6)
  //            << localization_diff << "s";
  //     return false;
  // }

  // double chassis_diff =
  //       current_timestamp - local_view->chassis().header().timestamp_sec();

  //   if (chassis_diff > (control_common_conf_.max_chassis_miss_num() *
  //                       control_common_conf_.chassis_period())) {
  //     AERROR << "Chassis msg lost for " << std::setprecision(6) <<
  //     chassis_diff
  //            << "s";
  //     return false;
  //   }

  //   double trajectory_diff =
  //       current_timestamp -
  //       local_view->trajectory().header().timestamp_sec();

  //   if (trajectory_diff > (control_common_conf_.max_planning_miss_num() *
  //                          control_common_conf_.trajectory_period())) {
  //     AERROR << "Trajectory msg lost for " << std::setprecision(6)
  //            << trajectory_diff << "s";
  //     return false;
  //   }

  return true;
}

}  // namespace control
}  // namespace deepway