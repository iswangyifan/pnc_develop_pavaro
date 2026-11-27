/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common//trajectory_stitcher/trajectory_stitcher.h"

#include "common/planning_gflags/planning_gflags.h"
#include "common/math/vec2d.h"
#include "common/logger.h"
#include "vehicle_signal.pb.h"
#include "common/math/math_utils.h"
#include "common/truck_state/truck_model.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/interface/ros/slave_topic.h"

namespace deepway {
namespace planning {

std::vector<pnc::TrajectoryPoint> TrajectoryStitcher::ComputeStitchingTrajectory (
    const pnc::TruckState& truck_state,
    const pnc::HNPStatus* const hnp_status,
    const pnc::SafetyOutput* const safety_output,
    const SafetyGuardianRequest& safety_guardian_request,
    const planning::LaneBreakDeciderStatus& lane_break_status,
    const pnc::GlobalLocalizeState& global_loc_state,
    const pnc::HNPStatus::Status last_hnp_status,
    const double current_timestamp,
    const double master_control_time,
    const double planning_cycle_time, 
    const PublishableTrajectory* prev_trajectory,
    bool* const replan,
    std::string* const replan_reason) {

  const bool ignore_safety_request = FLAGS_ignore_safety_request_in_stitcher;
  const bool emergency_steering =
      !ignore_safety_request &&
      (safety_guardian_request.emergency_steering_required ||
       (safety_output != nullptr &&
        safety_output->has_emergency_steering_required() &&
        safety_output->emergency_steering_required()));
  const bool emergency_brake =
      !ignore_safety_request && safety_guardian_request.emergency_brake_required;

  if (!FLAGS_enable_trajectory_stitcher) {
    AINFO << "stitch is disabled by gflags.";
    *replan = true;
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  if (!prev_trajectory || prev_trajectory->empty()) {
    AINFO << "replan for nor previous trajectory.";
    *replan = true;
    *replan_reason = "no_previous_trajectory";
    return ComputeReinitStitchingTrajectory(truck_state);
  }
  
  if (hnp_status->has_status() && 
      (hnp_status->status() == pnc::HNPStatus::HNP_OFF ||
       hnp_status->status() == pnc::HNPStatus::HNP_REJECT ||
       hnp_status->status() == pnc::HNPStatus::HNP_READY ||
       hnp_status->status() == pnc::HNPStatus::HNP_FAILURE)) {
    AINFO << "replan for HNP Status is not in Control status.";
    *replan = true;
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  // 从板热备时车由主板控制，每帧从实际车状态起步，避免轨迹漂离实际车。
  if (IsSlaveStandby(hnp_status, current_timestamp, master_control_time)) {
    AINFO << "replan for slave board standby, hnp: " << hnp_status->status()
          << ", master control age: "
          << current_timestamp - master_control_time;
    *replan = true;
    *replan_reason = "slave_standby";
    return ComputeReinitStitchingTrajectory(truck_state);
  }
  // if (truck_state.driving_mode() != pnc::DrivingMode::COMPLETE_AUTO_DRIVE) {
  //   AINFO << "replan for nor not in auto driving mode.";
  //   return ComputeReinitStitchingTrajectory(truck_state);
  // }

  if (lane_break_status.status() == LaneBreakDeciderStatus::BREAK ||
      lane_break_status.status() == LaneBreakDeciderStatus::FINALPOINTBREAK) {
    AINFO << "replan for lane break";
    *replan = true;
    *replan_reason = "lane_break";
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  const double veh_relative_time = 
      current_timestamp - prev_trajectory->header_time();
  // size_t prev_trajectory_size = prev_trajectory->NumOfPoints();

  size_t time_matched_index;
  if (!prev_trajectory->QueryLowerBoundPoint(veh_relative_time, &time_matched_index)) {
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  constexpr double time_buffer = -0.03;
  if (time_matched_index == 0 &&
      veh_relative_time - prev_trajectory->StartPoint().relative_time() < time_buffer) {
    AINFO << "current time smaller than the previous trajectory's first time";
    *replan = true;
    *replan_reason = "current_time_smaller";
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  auto time_matched_point = prev_trajectory->TrajectoryPointAt(
      static_cast<uint32_t>(time_matched_index));
  if (!time_matched_point.has_path_point()) {
    AINFO << "replan for previous trajectory missed path point.";
    *replan = true;
    *replan_reason = "previous_path_point_missed";
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  size_t position_matched_index = prev_trajectory->QueryNearestPoint(
      {truck_state.tractor_state().x(), truck_state.tractor_state().y()});

  auto frenet_sd = ComputePositionProjection(
      truck_state.tractor_state().x(), truck_state.tractor_state().y(),
      prev_trajectory->TrajectoryPointAt(position_matched_index));
  
  auto lon_diff = time_matched_point.path_point().s() - frenet_sd.first;
  auto lat_diff = frenet_sd.second;

  AINFO << "Control lateral diff: " << lat_diff
        << ", longitudinal diff: " << lon_diff;

  // 安全紧急转向和紧急制动同时触发：横纵向都从实车起步。
  if (emergency_steering && emergency_brake) {
    AINFO << "replan for safety emergency steering and brake.";
    *replan = true;
    *replan_reason = "safety_emergency_steering_and_brake";
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  // 安全紧急转向只重置横向，纵向沿用上一帧的 v/a；纵向偏差超限仍全量重规划。
  if (emergency_steering &&
      std::fabs(lon_diff) <= FLAGS_replan_longitudinal_distance_threshold) {
    AINFO << "replan laterally for safety emergency steering.";
    *replan = true;
    *replan_reason = "laterally_for_safety_emergency_steering";
    return ComputeLateralReinitStitchingTrajectory(truck_state,
                                                   time_matched_point);
  }

  (void)global_loc_state;
  // if ((!FLAGS_enable_trajectory_stitcher_for_vehicle_follow &&
  //      global_loc_state == pnc::GlobalLocalizeState::AHRS_WAIT_GPS) ||
  //     global_loc_state == pnc::GlobalLocalizeState::AHRS_INITIALIZING ||
  //     global_loc_state == pnc::GlobalLocalizeState::AHRS_NOT_READY_FOR_INIT) {
  //   AINFO << "replan for bad localization";
  //   *replan = true;
  //   if (std::fabs(lon_diff) <= FLAGS_replan_longitudinal_distance_threshold) {
  //     *replan_reason = "laterally_for_bad_localiztion";
  //     return ComputeLateralReinitStitchingTrajectory(truck_state,
  //                                                    time_matched_point);
  //   } else {
  //     *replan_reason = "bad_localiztion";
  //     return ComputeReinitStitchingTrajectory(truck_state);
  //   }
  // }

  if (std::fabs(lat_diff) > FLAGS_replan_lateral_distance_threshold) {
    AINFO << "replan for lat_diff";
    *replan = true;
    *replan_reason = "lat_diff";
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  // 安全紧急制动：纵向从实车 v/a 起步，横向沿用上一帧路径（不算重规划）。
  // 放在纵向偏差判断前，制动时实车落后规划，偏差变大也走这里。
  if (emergency_brake) {
    AINFO << "replan longitudinally for safety emergency brake, prev v: "
          << time_matched_point.v() << ", ego v: "
          << truck_state.tractor_state().linear_velocity()
          << ", lon diff: " << lon_diff;
    *replan = false;
    *replan_reason = "longitudinally_for_safety_emergency_brake";
    return ComputeLongitudinalReinitStitchingTrajectory(
        truck_state, prev_trajectory->TrajectoryPointAt(position_matched_index));
  }

  // 停车时实车常落后轨迹好几米，起步时先对齐到实车，免得起步途中纵向误差过门槛重规划。
  constexpr double kLaunchAlignLonDiff = 0.5;
  if (lon_diff > kLaunchAlignLonDiff &&
      IsLaunchFromStop(truck_state, *prev_trajectory, time_matched_point,
                       veh_relative_time)) {
    AINFO << "replan longitudinally for launch from stop, lon diff: "
          << lon_diff << ", prev v: " << time_matched_point.v()
          << ", prev a: " << time_matched_point.a();
    *replan = false;
    *replan_reason = "longitudinally_for_launch";
    return ComputeLateralReinitStitchingTrajectory(truck_state,
                                                   time_matched_point);
  }

  if (std::fabs(lon_diff) > FLAGS_replan_longitudinal_distance_threshold) {
    // 起步途中按重规划处理，控制会清加速度滤波、起点 v=0 又像要停车，车没动起来就重进坡停保持、
    // 扭矩回落，坡上溜车。这时只把位置对齐到实车，v/a 沿用上一帧，不算重规划。
    if (IsLaunching(truck_state, time_matched_point)) {
      AINFO << "replan longitudinally for lon_diff while launching, prev v: "
            << time_matched_point.v() << ", a: " << time_matched_point.a()
            << ", lon diff: " << lon_diff;
      *replan = false;
      *replan_reason = "longitudinally_for_lon_diff_launch";
      return ComputeLateralReinitStitchingTrajectory(truck_state,
                                                     time_matched_point);
    }
    AINFO << "replan for lon_diff";
    *replan = true;
    *replan_reason = "lon_diff";
    return ComputeReinitStitchingTrajectory(truck_state);
  }

  // MRM 刚触发：纵向从实车位置和 v/a 起步，横向沿用上一帧路径（不算重规划），避免打方向。
  if (IsMrmOnset(hnp_status, last_hnp_status)) {
    AINFO << "replan longitudinally for mrm onset, prev v: "
          << time_matched_point.v() << ", ego v: "
          << truck_state.tractor_state().linear_velocity()
          << ", lon diff: " << lon_diff;
    *replan = false;
    *replan_reason = "longitudinally_for_mrm";
    return ComputeLongitudinalReinitStitchingTrajectory(
        truck_state, prev_trajectory->TrajectoryPointAt(position_matched_index));
  }

  double forward_rel_time = veh_relative_time + planning_cycle_time;
  size_t forward_time_index;
  if (!prev_trajectory->QueryLowerBoundPoint(forward_rel_time, &forward_time_index)) {
    *replan_reason = "query_lower_bound_point";
    *replan = true;
    return ComputeReinitStitchingTrajectory(truck_state);
  }
  // 自车停住后位置匹配点不再前进、时间匹配点一直后移，只按时间匹配，否则拼接段会无限变长
  constexpr double kStandstillSpeed = 0.1;
  const bool is_standstill =
      std::fabs(truck_state.tractor_state().linear_velocity()) < kStandstillSpeed;
  auto matched_index =
      is_standstill ? time_matched_index
                    : std::min(time_matched_index, position_matched_index);

  std::vector<pnc::TrajectoryPoint> stitching_trajectory(
      prev_trajectory->begin() +
          std::max(0, std::min(static_cast<int>(matched_index - FLAGS_trajectory_stitching_preserved_length),
                               static_cast<int>(forward_time_index - FLAGS_max_stitcher_trajectory_size))),
      prev_trajectory->begin() + forward_time_index + 1);
  AINFO << "stitching size: " << stitching_trajectory.size()
        << ", prev size: " << prev_trajectory->size()
        << ", time matched: " << time_matched_index
        << ", position matched: " << position_matched_index
        << ", standstill: " << is_standstill;

  // Stopped: start from where the wheels are, not the previous plan (L4-46436).
  // Not while a launch is planned: control does not steer at standstill, so
  // resetting it every frame keeps the plan from ever starting (L4-47982)
  if (is_standstill && IsStayStoppedPlan(*prev_trajectory, time_matched_index)) {
    stitching_trajectory.back().mutable_path_point()->set_kappa(
        SteerKappa(truck_state.tractor_state().steering_angle()));
  }

  const double zero_s = stitching_trajectory.back().path_point().s();
  for (auto& tp : stitching_trajectory) {
    if (!tp.has_path_point()) {
      AWARN << "replan for previous trajectory missed path point";
      *replan = true;
      *replan_reason = "previous_path_point_missed";
      return ComputeReinitStitchingTrajectory(truck_state);
    }
    tp.set_relative_time(tp.relative_time() + prev_trajectory->header_time() -
                         current_timestamp);
    tp.mutable_path_point()->set_s(tp.path_point().s() - zero_s);
  }
  *replan = false;
  return stitching_trajectory;
}

bool TrajectoryStitcher::IsSlaveStandby(const pnc::HNPStatus* const hnp_status,
                                        const double current_timestamp,
                                        const double master_control_time) {
  if (!pnc::IsSlaveBoard() || !hnp_status->has_status()) {
    return false;
  }
  const auto status = hnp_status->status();
  if (status == pnc::HNPStatus::HNP_CONTROL) {
    return true;
  }
  // MRM 时主板可能还在控车，以主板 /pnc/control 没断为准。
  constexpr double kMasterControlTimeout = 0.3;
  const bool is_mrm = status == pnc::HNPStatus::HNP_MRM_1 ||
                      status == pnc::HNPStatus::HNP_MRM_2 ||
                      status == pnc::HNPStatus::HNP_MRM_3;
  return is_mrm && master_control_time > 0.0 &&
         current_timestamp - master_control_time < kMasterControlTimeout;
}

bool TrajectoryStitcher::IsMrmOnset(const pnc::HNPStatus* const hnp_status,
                                    const pnc::HNPStatus::Status last_hnp_status) {
  if (!hnp_status->has_status()) {
    return false;
  }
  auto is_mrm = [](const pnc::HNPStatus::Status status) {
    return status == pnc::HNPStatus::HNP_MRM_1 ||
           status == pnc::HNPStatus::HNP_MRM_2 ||
           status == pnc::HNPStatus::HNP_MRM_3;
  };
  return is_mrm(hnp_status->status()) && !is_mrm(last_hnp_status);
}

bool TrajectoryStitcher::IsLaunchFromStop(
    const pnc::TruckState& truck_state,
    const PublishableTrajectory& prev_trajectory,
    const pnc::TrajectoryPoint& time_matched_point,
    const double veh_relative_time) {
  constexpr double kStopSpeed = 0.1;
  constexpr double kLaunchLookahead = 1.0;  // s
  if (std::fabs(truck_state.tractor_state().linear_velocity()) >= kStopSpeed ||
      time_matched_point.v() >= kStopSpeed) {
    return false;
  }
  size_t ahead_index;
  if (!prev_trajectory.QueryLowerBoundPoint(
          veh_relative_time + kLaunchLookahead, &ahead_index)) {
    return false;
  }
  return prev_trajectory.TrajectoryPointAt(static_cast<uint32_t>(ahead_index))
             .v() > kStopSpeed;
}

bool TrajectoryStitcher::IsLaunching(
    const pnc::TruckState& truck_state,
    const pnc::TrajectoryPoint& time_matched_point) {
  // 0.3 和控制进坡停保持的车速一致
  constexpr double kLaunchEgoSpeed = 0.3;
  constexpr double kMovingSpeed = 0.1;
  return truck_state.tractor_state().linear_velocity() < kLaunchEgoSpeed &&
         time_matched_point.v() > kMovingSpeed &&
         time_matched_point.a() > 0.0;
}

std::vector<pnc::TrajectoryPoint> 
TrajectoryStitcher::ComputeReinitStitchingTrajectory(
    const double planning_cycle_time, const pnc::TruckState& truck_state) {
  pnc::TrajectoryPoint reinit_point;
  constexpr double kEpsilonV = 0.1;
  constexpr double kEpsilonA = 0.4;

  if (std::abs(truck_state.tractor_state().linear_velocity()) < kEpsilonV &&
      std::abs(truck_state.tractor_state().linear_acceleration()) < kEpsilonA) {
    reinit_point = ComputeTrajectoryPointFromVehicleState(truck_state);
  } else {
    pnc::TruckState predicted_truck_state =
        pnc::TruckModel::Predict(planning_cycle_time, truck_state);
    reinit_point =
        ComputeTrajectoryPointFromVehicleState(predicted_truck_state);
  }

  return std::vector<pnc::TrajectoryPoint>(1, reinit_point);
}

std::vector<pnc::TrajectoryPoint> 
TrajectoryStitcher::ComputeReinitStitchingTrajectory(
    const pnc::TruckState& truck_state) {
  pnc::TrajectoryPoint reinit_point;
  reinit_point = ComputeTrajectoryPointFromVehicleState(truck_state);
  return std::vector<pnc::TrajectoryPoint>(1, reinit_point);
}

pnc::TrajectoryPoint
TrajectoryStitcher::ComputeTrajectoryPointFromVehicleState(
    const pnc::TruckState& truck_state) {
  pnc::TrajectoryPoint reinit_point;
  reinit_point.mutable_path_point()->set_s(0.0);
  reinit_point.mutable_path_point()->set_x(truck_state.tractor_state().x());
  reinit_point.mutable_path_point()->set_y(truck_state.tractor_state().y());
  reinit_point.mutable_path_point()->set_z(truck_state.tractor_state().z());
  reinit_point.mutable_path_point()->set_theta(truck_state.tractor_state().heading());
  reinit_point.mutable_path_point()->set_kappa(truck_state.tractor_state().kappa());
  // Yaw rate gives no curvature at standstill, use the wheel angle
  constexpr double kStandstillSpeed = 0.1;
  if (std::fabs(truck_state.tractor_state().linear_velocity()) < kStandstillSpeed) {
    reinit_point.mutable_path_point()->set_kappa(
        SteerKappa(truck_state.tractor_state().steering_angle()));
  }
  reinit_point.set_v(truck_state.tractor_state().linear_velocity());
  reinit_point.set_a(truck_state.tractor_state().linear_acceleration());
  reinit_point.set_relative_time(0.0);
  if (truck_state.trailer_state_valid()) {
    reinit_point.mutable_path_point()->set_theta_sub(truck_state.trailer_state().heading());
  } else {
    reinit_point.mutable_path_point()->set_theta_sub(truck_state.tractor_state().heading());
  }
  return reinit_point;
}

bool TrajectoryStitcher::IsStayStoppedPlan(
    const PublishableTrajectory& trajectory, const size_t from_index) {
  constexpr double kStoppedPlanSpeed = 0.1;  // as in Planning::HoldSteerWhenStopped
  for (size_t i = from_index; i < trajectory.NumOfPoints(); ++i) {
    if (std::fabs(trajectory.TrajectoryPointAt(i).v()) >= kStoppedPlanSpeed) {
      return false;
    }
  }
  return true;
}

double TrajectoryStitcher::SteerKappa(const double steering_angle) {
  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (!std::isfinite(steering_angle) || tractor.steer_ratio() < pnc::kMathEpsilon ||
      tractor.wheel_base() < pnc::kMathEpsilon) {
    return 0.0;
  }
  return std::tan(steering_angle / tractor.steer_ratio()) / tractor.wheel_base();
}

std::vector<pnc::TrajectoryPoint>
TrajectoryStitcher::ComputeLateralReinitStitchingTrajectory(
    const pnc::TruckState& truck_state,
    pnc::TrajectoryPoint& time_matched_point) {
  pnc::TrajectoryPoint reinit_point;
  reinit_point.mutable_path_point()->set_s(0.0);
  reinit_point.mutable_path_point()->set_x(truck_state.tractor_state().x());
  reinit_point.mutable_path_point()->set_y(truck_state.tractor_state().y());
  reinit_point.mutable_path_point()->set_z(truck_state.tractor_state().z());
  reinit_point.mutable_path_point()->set_theta(
      truck_state.tractor_state().heading());
  reinit_point.mutable_path_point()->set_kappa(
      truck_state.tractor_state().kappa());
  ADEBUG << "time_matched_point, v: " << time_matched_point.v() << ", a: " << time_matched_point.a();
  reinit_point.set_v(time_matched_point.v());
  reinit_point.set_a(time_matched_point.a());
  reinit_point.set_relative_time(0.0);
  if (truck_state.trailer_state_valid()) {
    reinit_point.mutable_path_point()->set_theta_sub(
        truck_state.trailer_state().heading());
  } else {
    reinit_point.mutable_path_point()->set_theta_sub(
        truck_state.tractor_state().heading());
  }

  return std::vector<pnc::TrajectoryPoint>(1, reinit_point);
}

std::vector<pnc::TrajectoryPoint>
TrajectoryStitcher::ComputeLongitudinalReinitStitchingTrajectory(
    const pnc::TruckState& truck_state,
    const pnc::TrajectoryPoint& position_matched_point) {
  pnc::TrajectoryPoint reinit_point;
  reinit_point.mutable_path_point()->CopyFrom(
      position_matched_point.path_point());
  reinit_point.mutable_path_point()->set_s(0.0);
  reinit_point.set_v(truck_state.tractor_state().linear_velocity());
  reinit_point.set_a(truck_state.tractor_state().linear_acceleration());
  reinit_point.set_relative_time(0.0);
  return std::vector<pnc::TrajectoryPoint>(1, reinit_point);
}

std::pair<double, double> TrajectoryStitcher::ComputePositionProjection(
    const double x, const double y, const pnc::TrajectoryPoint& p) {
  pnc::Vec2d v(x - p.path_point().x(), y - p.path_point().y());
  pnc::Vec2d n(std::cos(p.path_point().theta()), std::sin(p.path_point().theta()));

  std::pair<double, double> frenet_sd;
  frenet_sd.first = v.InnerProd(n) + p.path_point().s();
  frenet_sd.second = v.CrossProd(n);
  return frenet_sd;
}

void TrajectoryStitcher::TransformLastPublishedTrajectory(
    const double x_diff, const double y_diff, const double theta_diff,
    PublishableTrajectory* const prev_trajectory) {
  if (!prev_trajectory) {
    return;
  }

  double cos_theta = std::cos(theta_diff);
  double sin_theta = -std::sin(theta_diff);

  double tx = -(cos_theta * x_diff - sin_theta * y_diff);
  double ty = -(sin_theta * x_diff + cos_theta * y_diff);

  std::for_each(prev_trajectory->begin(), prev_trajectory->end(),
                [&cos_theta, &sin_theta, &tx, &ty,
                 &theta_diff](pnc::TrajectoryPoint& p) {
                  double x = p.path_point().x();
                  double y = p.path_point().y();
                  double theta = p.path_point().theta();

                  double x_new = cos_theta * x - sin_theta * y + tx;
                  double y_new = sin_theta * x + cos_theta * y + ty;
                  double theta_new =
                      pnc::NormalizeAngle(theta - theta_diff);

                  p.mutable_path_point()->set_x(x_new);
                  p.mutable_path_point()->set_y(y_new);
                  p.mutable_path_point()->set_theta(theta_new);

                  if (p.path_point().has_theta_sub()) {
                    double theta_sub_new =
                        pnc::NormalizeAngle(p.path_point().theta_sub() - theta_diff);
                    p.mutable_path_point()->set_theta_sub(theta_sub_new);
                  }
                });
}

} // namespace planning
} // namespace deepway
