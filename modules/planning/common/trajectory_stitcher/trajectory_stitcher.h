/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_TRAJECTORY_STITCHER_TRAJECTORY_STITCHER_H_
#define PLANNING_COMMON_TRAJECTORY_STITCHER_TRAJECTORY_STITCHER_H_

#include <vector>

#include "common/local_view.h"
#include "common/trajectory/publishable_trajectory.h"
#include "truck_state.pb.h"
#include "hnp_status.pb.h"
#include "localization.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace planning {

class TrajectoryStitcher {

 public:
  static std::vector<pnc::TrajectoryPoint> ComputeStitchingTrajectory (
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
      std::string* const replan_reason);

  static void TransformLastPublishedTrajectory(
      const double x_diff, const double y_diff, const double theta_diff,
      PublishableTrajectory* const prev_trajectory);

  // 从板热备：主板还在控车，从板不接管
  static bool IsSlaveStandby(const pnc::HNPStatus* const hnp_status,
                             const double current_timestamp,
                             const double master_control_time);

  // MRM 刚触发：上一帧 HNP 不是 MRM，这一帧是
  static bool IsMrmOnset(const pnc::HNPStatus* const hnp_status,
                         const pnc::HNPStatus::Status last_hnp_status);

  // 车和上一帧轨迹都停着，轨迹 1 s 内开始起步
  static bool IsLaunchFromStop(const pnc::TruckState& truck_state,
                               const PublishableTrajectory& prev_trajectory,
                               const pnc::TrajectoryPoint& time_matched_point,
                               const double veh_relative_time);

  // 车还没动起来（低于控制坡停保持车速），上一帧轨迹在加速
  static bool IsLaunching(const pnc::TruckState& truck_state,
                          const pnc::TrajectoryPoint& time_matched_point);

  // Trajectory stays below stopped speed from from_index on
  static bool IsStayStoppedPlan(const PublishableTrajectory& trajectory,
                                const size_t from_index);

  // Path curvature of the current wheel angle (steering wheel angle in rad)
  static double SteerKappa(const double steering_angle);

 private:
  static std::vector<pnc::TrajectoryPoint> ComputeReinitStitchingTrajectory(
      const double planning_cycle_time, const pnc::TruckState& truck_state);

  static std::vector<pnc::TrajectoryPoint> ComputeReinitStitchingTrajectory(
      const pnc::TruckState& truck_state);

  static std::vector<pnc::TrajectoryPoint>
  ComputeLateralReinitStitchingTrajectory(
      const pnc::TruckState& truck_state,
      pnc::TrajectoryPoint& time_matched_point);

  static std::vector<pnc::TrajectoryPoint>
  ComputeLongitudinalReinitStitchingTrajectory(
      const pnc::TruckState& truck_state,
      const pnc::TrajectoryPoint& position_matched_point);

  static pnc::TrajectoryPoint ComputeTrajectoryPointFromVehicleState(
      const pnc::TruckState& truck_state);

  static std::pair<double, double> ComputePositionProjection(
    const double x, const double y, const pnc::TrajectoryPoint& p);

  TrajectoryStitcher() = delete;
  TrajectoryStitcher(const TrajectoryStitcher&) = delete;
  TrajectoryStitcher &operator=(const TrajectoryStitcher&) = delete;
};

} // namespace planning
} // namesapce deepway

#endif // PLANNING_COMMON_TRAJECTORY_STITCHER_TRAJECTORY_STITCHER_H_
