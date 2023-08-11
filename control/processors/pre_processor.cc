/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/processors/pre_processor.h"

#include <iomanip>

#include "common/time/time.h"

namespace deepway {
namespace control {

bool PreProcessor::Init(const PreProcessorConfig& control_conf) {
  control_conf_ = control_conf;
  // ADEBUG << "[PreProcessor] PreProcessorConfig: "
  //        << control_conf.ShortDebugString();
  // ADEBUG << "[PreProcessor] PreProcessor::Init Success.";
  return true;
}

bool PreProcessor::Init(const PreProcessorConfig& control_conf,
                        const std::shared_ptr<DependencyInjector>& injector) {
  injector_ = injector;
  return Init(control_conf);
}

void PreProcessor::Proc(LocalView* local_view, ControlCommand* const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();
  // init estop and estop reason
  injector_->set_estop(false);
  injector_->estop_reason().clear();

  auto debug = cmd->mutable_debug()->mutable_pre_debug();
  debug->Clear();

  // common blew function temperaryily
  // if (local_view->trajectory->estop().is_estop()) {
  //   injector_->set_estop(true);
  //   injector_->set_estop_reason(local_view->trajectory->estop().reason());
  //   return;
  // }

  if (local_view->trajectory->trajectory_point().empty()) {
    injector_->set_estop(true);
    injector_->set_estop_reason("planning has no trajectory point.");
    AERROR << "[PreProcessor] planning has no trajectory point, planning "
              "header time :"
           << local_view->trajectory->header().timestamp_sec();
    return;
  }

  if (!CheckTimestamp(local_view)) {
    injector_->set_estop(true);
    injector_->set_estop_reason("Input message time out");
    AERROR << "[PreProcessor] Input message time out.";
    return;
  }

  // // input debug， replan
  // for (auto trajectory_point : local_view->trajectory->trajectory_point()) {
  //   if (std::abs(trajectory_point.v()) <
  //           control_conf_.minimum_speed_resolution() &&
  //       std::abs(trajectory_point.a()) <
  //           control_conf_.max_acceleration_when_stopped()) {
  //     trajectory_point.set_v(0.0);
  //     trajectory_point.set_a(0.0);
  //   }
  // }

  // update truck state
  const bool status = pnc::TruckStateProvider::Update(
      *(local_view->localization.get()), *(local_view->chassis_info.get()),
      *(local_view->trailer_detection.get()));

  if (!status) {
    injector_->set_estop(true);
    injector_->set_estop_reason("update truck state failed.");
    AERROR << "[PreProcessor] TruckStateProvider::Update failed";
  }

  auto localize_pose = pnc::TruckStateProvider::localize_pose();

  debug->set_localization_x(localize_pose.x);
  debug->set_localization_y(localize_pose.y);
  debug->set_localization_heading(localize_pose.heading);

  // trajectory transform 0,0,0, now state
  if (FLAGS_control_test_by_pseudo_trajectory) {
    last_localize_pose_.x = 0;
    last_localize_pose_.y = 0;
    last_localize_pose_.heading = 0;
  } else {
    // need double confirm
    if (last_localize_pose_.is_valid && localize_pose.is_valid) {
      for (auto trajectory_point : local_view->trajectory->trajectory_point()) {
        pnc::PathPointPropagate(last_localize_pose_, localize_pose,
                                trajectory_point.mutable_path_point());
        if (std::fabs(trajectory_point.path_point().x()) < 1) {
          ADEBUG << "[PreProcessor] PathPointPropagate point: "
                 << trajectory_point.ShortDebugString();
        }
      }
    }
    last_localize_pose_ = localize_pose;
  }

  std::vector<pnc::TrajectoryPoint> cal_trajectory;
  for (auto trajectory_point : local_view->trajectory->trajectory_point()) {
    pnc::PathPointPropagate(last_localize_pose_, localize_pose,
                            trajectory_point.mutable_path_point());

    // if (trajectory_point.relative_time() < 0.5 ||
    //     trajectory_point.relative_time() > 4.5) {
    //   ADEBUG << "[PreProcessor] PathPointPropagate point: "
    //          << trajectory_point.ShortDebugString();
    // }

    cal_trajectory.emplace_back(trajectory_point);
  }

  local_view->trajectory->mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});

  // for (size_t i = 0; i < 20; i++) {
  //   ADEBUG << "[PreProcessor] local view point: "
  //          << local_view->trajectory->trajectory_point(i).ShortDebugString();
  // }

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
}

bool PreProcessor::CheckTimestamp(const LocalView* local_view) {
  if (!control_conf_.enable_input_timestamp_check()) {
    // ADEBUG << "[PreProcessor] Skip input timestamp check by config settings";
    return true;
  }

  // need double confirm time with planning module
  double current_timestamp = pnc::Time::NowInMilliSeconds();

  double localization_diff =
      current_timestamp - local_view->localization->header().timestamp_sec();

  if (localization_diff > (control_conf_.max_localization_miss_num() *
                           control_conf_.localization_period())) {
    AERROR << "[PreProcessor] Localization msg lost for "
           << std::setprecision(6) << localization_diff << "s";
    return false;
  }

  double chassis_diff =
      current_timestamp - local_view->chassis->header().timestamp_sec();

  if (chassis_diff >
      (control_conf_.max_chassis_miss_num() * control_conf_.chassis_period())) {
    AERROR << "[PreProcessor] Chassis msg lost for " << std::setprecision(6)
           << chassis_diff << "s";
    return false;
  }

  double trajectory_diff =
      current_timestamp - local_view->trajectory->header().timestamp_sec();

  if (trajectory_diff > (control_conf_.max_planning_miss_num() *
                         control_conf_.trajectory_period())) {
    AERROR << "[PreProcessor] Trajectory msg lost for " << std::setprecision(6)
           << trajectory_diff << "s";
    return false;
  }

  return true;
}

}  // namespace control
}  // namespace deepway