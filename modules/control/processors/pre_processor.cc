/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "processors/pre_processor.h"

#include <algorithm>
#include <iomanip>
#include <limits>

#include "common/time/time.h"
#include "common/trajectory_analyzer.h"
#include "common/gflags/global_gflags.h"
#include "common/planning_estop_type.h"

namespace deepway {
namespace control {
namespace {

constexpr double kMinPlanningEstopForwardTrajectoryTimeSec = 3.0;

double ComputeForwardTrajectoryTimeSec(const planning::ADCTrajectory& trajectory,
                                       const double x, const double y) {
  if (trajectory.trajectory_point().empty()) {
    return 0.0;
  }
  // 初值必须取轨迹自身的最大值。estop fallback 会反复给 relative_time 叠加负偏移，
  // 整条轨迹都过期时若把初值钳在 0，这里算出来的就是「过期了多久」而不是「前方还剩
  // 多少」，越陈旧值越大，反而会误判成轨迹够长。
  double max_relative_time = std::numeric_limits<double>::lowest();
  for (const auto& trajectory_point : trajectory.trajectory_point()) {
    max_relative_time =
        std::max(max_relative_time, trajectory_point.relative_time());
  }

  TrajectoryAnalyzer trajectory_analyzer;
  trajectory_analyzer.Update(&trajectory);
  const auto matched_point = trajectory_analyzer.QueryMatchedTrajectoryPoint(x, y);
  return max_relative_time - matched_point.relative_time();
}

}  // namespace


bool PreProcessor::Init(const PreProcessorConfig& control_conf) {
  control_conf_ = control_conf;
  // ADEBUG << "PreProcessorConfig: " << control_conf.ShortDebugString();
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
  injector_->set_planning_estop_type(PlanningEstopType::kNone);

  const PlanningEstopType planning_estop_type =
      GetPlanningEstopType(*local_view->trajectory);
  injector_->set_planning_estop_type(planning_estop_type);

  // update truck state
  const bool status = pnc::TruckStateProvider::Update(
      *(local_view->localization.get()), *(local_view->chassis_info.get()),
      *(local_view->trailer_detection.get()));
  
  // update max acceleration
  double max_acc = pnc::TruckStateProvider::GetMaxAcceleration();
  ADEBUG << "truck max acc: " << max_acc;
  for (const auto& p : local_view->trajectory->trajectory_point()) {
    max_acc = std::max(max_acc, p.a());
  }
  ADEBUG << "trajectory max acc: " << max_acc;
  pnc::TruckStateProvider::UpdateMaxAcceleration(max_acc);

  // add override algorithms

  auto debug = cmd->mutable_debug()->mutable_pre_debug();

  if (local_view->trajectory->trajectory_point().empty()) {
    injector_->set_estop(true);
    injector_->set_estop_reason("planning has no trajectory point.");
    // different condition of trajectory is empty.
    if (std::fabs(pnc::TruckStateProvider::speed()) < 0.5) {
      AINFO << "planning has no trajectory point, planning "
               "header time :"
            << std::fixed << std::setprecision(10)
            << local_view->trajectory->header().timestamp_sec();
    } else {
      AWARN << "planning has no trajectory point, planning "
               "header time :"
            << std::fixed << std::setprecision(10)
            << local_view->trajectory->header().timestamp_sec();
    }
    return;
  } else if (planning_estop_type == PlanningEstopType::kNormal) {
    planning::ADCTrajectory trajectory_for_match = *local_view->trajectory;
    double match_x = 0.0;
    double match_y = 0.0;
    if (FLAGS_use_utm_coordinate) {
      match_x = pnc::TruckStateProvider::tractor_x();
      match_y = pnc::TruckStateProvider::tractor_y();
    } else {
      pnc::LocalizePose localize_pose_origin;
      if (planning_sequence_num_ !=
          static_cast<int>(local_view->trajectory->header().sequence_num())) {
        localize_pose_origin.x = local_view->trajectory->localize_pose().x();
        localize_pose_origin.y = local_view->trajectory->localize_pose().y();
        localize_pose_origin.heading =
            local_view->trajectory->localize_pose().theta();
      } else {
        localize_pose_origin = last_localize_pose_;
      }

      const auto localize_pose = pnc::TruckStateProvider::localize_pose();
      for (auto& trajectory_point :
           *trajectory_for_match.mutable_trajectory_point()) {
        pnc::PathPointPropagate(localize_pose_origin, localize_pose,
                                trajectory_point.mutable_path_point());
      }
    }

    const double forward_trajectory_time =
        ComputeForwardTrajectoryTimeSec(trajectory_for_match, match_x, match_y);
    if (forward_trajectory_time >
        kMinPlanningEstopForwardTrajectoryTimeSec) {
      injector_->set_planning_estop_type(
          PlanningEstopType::kKeepLateralControlWithBrake);
      AERROR << "planning send estop, but forward trajectory time is "
             << forward_trajectory_time
             << " s. Keep lateral control calculation with brake, time :"
             << std::fixed << std::setprecision(10)
             << local_view->trajectory->header().timestamp_sec();
    } else {
      injector_->set_estop(true);
      injector_->set_estop_reason("planning send estop.");
      AERROR << "planning send estop, time :" << std::fixed
             << std::setprecision(10)
             << local_view->trajectory->header().timestamp_sec();
      return;
    }
  } else if (planning_estop_type ==
             PlanningEstopType::kKeepLateralControlWithBrake) {
    AERROR << "planning send manual emergency brake estop, keep lateral "
              "control calculation, time :"
           << std::fixed << std::setprecision(10)
           << local_view->trajectory->header().timestamp_sec();
  }

  if (local_view->trajectory->trajectory_point().size() < 1) {
    AWARN << "trajectory_point size less than 1";
    return;
  }

  // for planning fallback in none control mode
  if ((local_view->hnp_status->status() != pnc::HNPStatus::HNP_CONTROL) &&
      (local_view->trajectory->trajectory_type() !=
       planning::ADCTrajectory::NORMAL) &&
      (injector_->planning_estop_type() !=
       PlanningEstopType::kKeepLateralControlWithBrake)) {
    injector_->set_estop(true);
    injector_->set_estop_reason(
        "Planning message fallback in none control mode");
    AINFO << "Planning message fallback in none control mode.";
    return;
  }

  if (!CheckTimestamp(local_view)) {
    injector_->set_estop(true);
    injector_->set_estop_reason("Input message time out");
    AERROR << "Input message time out.";
    return;
  }

  if (!status) {
    injector_->set_estop(true);
    injector_->set_estop_reason("update truck state failed.");
    AERROR << "TruckStateProvider::Update failed";
  }
  pnc::LocalizePose localize_pose_origin;
  if (planning_sequence_num_ !=
      static_cast<int>(local_view->trajectory->header().sequence_num())) {
    // from planning
    localize_pose_origin.x = local_view->trajectory->localize_pose().x();
    localize_pose_origin.y = local_view->trajectory->localize_pose().y();
    localize_pose_origin.heading =
        local_view->trajectory->localize_pose().theta();
    planning_sequence_num_ =
        static_cast<int>(local_view->trajectory->header().sequence_num());
  } else {
    // from last localization
    localize_pose_origin.x = last_localize_pose_.x;
    localize_pose_origin.y = last_localize_pose_.y;
    localize_pose_origin.heading = last_localize_pose_.heading;
  }

  last_timestamp_ = local_view->trajectory->header().timestamp_sec();

  auto localize_pose = pnc::TruckStateProvider::localize_pose();
  debug->set_localization_x(localize_pose.x);
  debug->set_localization_y(localize_pose.y);
  debug->set_localization_heading(localize_pose.heading);
  last_localize_pose_ = localize_pose;
  
  if (!FLAGS_use_utm_coordinate) {
    for (auto& trajectory_point :
         *local_view->trajectory->mutable_trajectory_point()) {
      pnc::PathPointPropagate(localize_pose_origin, localize_pose,
                              trajectory_point.mutable_path_point());
    }
  }
  
  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
}

bool PreProcessor::CheckTimestamp(const LocalView* local_view) {
  if (!control_conf_.enable_input_timestamp_check()) {
    ADEBUG << "Skip input timestamp check by config settings";
    return true;
  }

  double current_timestamp = pnc::Time::NowInSeconds();

  double localization_diff =
      current_timestamp - local_view->localization->header().timestamp_sec();

  if (localization_diff > (control_conf_.max_localization_miss_num() *
                           control_conf_.localization_period())) {
    AERROR << "Localization msg lost for " << std::setprecision(6)
           << localization_diff << " s";
    AERROR << " --------------- Emergency stop  because of Localization msg "
              "lost -------------!!!";
    return false;
  }

  double chassis_info_diff =
      current_timestamp -
      local_view->chassis_info->gear_info().header().timestamp_sec();

  if (chassis_info_diff >
      (control_conf_.max_chassis_miss_num() * control_conf_.chassis_period())) {
    AERROR << "Chassis msg lost for " << std::setprecision(6)
           << chassis_info_diff << " s";
    // return false;
  }

  double trajectory_diff =
      current_timestamp - local_view->trajectory->header().timestamp_sec();
  ADEBUG << "current_timestamp, trajectory timestamp: "
         << deepway::pnc::Time::NowInDateWithSec(current_timestamp) << ", "
         << deepway::pnc::Time::NowInDateWithSec(local_view->trajectory->header().timestamp_sec());

  if (trajectory_diff > (control_conf_.max_planning_miss_num() *
                         control_conf_.trajectory_period())) {
    AERROR << "Trajectory msg lost for " << std::setprecision(6)
           << trajectory_diff << " s";
    AERROR << "--------------- Emergency stop  because of trajectory msg lost "
              "-------------!!!";

    return false;
  }

  return true;
}

}  // namespace control
}  // namespace deepway
