/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLANNING_H_
#define PLANNING_PLANNING_H_

#include <string>
#include <memory>
#include <vector>

#include "common/local_view.h"
#include "scenarios/scenario_manager.h"
#include "common/frame/frame.h"
#include "pnc_map/reference_line_provider.h"
#include "common/planning_internal/planning_internal.h"
#include "planning_config.pb.h"
#include "common/data_manager/data_manager.h"
#include "patterns/pattern_manager.h"
#include "common/brake_prefill/brake_prefill_decider.h"

namespace deepway {
namespace planning {

class Planning {
 public:
  Planning() = default;
  ~Planning();

 public:
  bool Init(const std::string& proto_config_file_path);

  bool Process(const LocalView& local_view, 
               ADCTrajectory* const ptr_trajectory_pb);

 private:
  void Init();
  bool CheckInput();
  bool Plan(
      const double timestamp,
      const std::vector<pnc::TrajectoryPoint>& stitching_trajectory,
      ADCTrajectory* const ptr_trajectory_pb);

  void FillPlanningPb(const bool replan, const std::string& replan_reason,
                      ADCTrajectory* const ptr_trajectory_pb);
  
	void FillVehicleSignal(ADCTrajectory* const ptr_trajectory_pb);

  void HoldStillWhenEpbApply(ADCTrajectory* const ptr_trajectory_pb);
  void HoldSteerWhenStopped(ADCTrajectory* const ptr_trajectory_pb);

  void FillPlatooningStatus(ADCTrajectory* const ptr_trajectory_pb);

  void FillIptsFunctionMode(ADCTrajectory* const ptr_trajectory_pb);

  void FillScenarioStatus(ADCTrajectory* const ptr_trajectory_pb);
  
  void FillHeader(ADCTrajectory* const ptr_trajectory_pb);

  void FillCandidateTrajectory(const double start_timestamp,
                               ADCTrajectory* const ptr_trajectory_pb);

  // 制动预充压请求，每个出口都调
  void FillBrakePrefill(ADCTrajectory* const ptr_trajectory_pb);

  void GenerateFallbackTrajectory(ADCTrajectory* ptr_trajectory_pb);

  void TransformLastPublishedTrajectory(
      const pnc::LocalizePose& last_localize_pose,
      const pnc::LocalizePose& current_localize_pose,
      PublishableTrajectory* const prev_trajectory);

  void TransformLastTrajForLocalStateChange(
      const pnc::LocalizePose& last_localize_pose,
      const pnc::LocalizePose& current_localize_pose,
      PublishableTrajectory* const prev_trajectory);

  void DrawEmLanes();

  bool IsHNPStatuReady();

  void CalStitherInfo(
    const std::vector<pnc::TrajectoryPoint>& stitching_trajectory);

  void CalFollowVehicleID();

 private:
  uint32_t sequence_num_ = 0;
  PlanningConfig config_;
  LocalView local_view_;
  std::unique_ptr<Frame> frame_;
  std::shared_ptr<PlanningInternal> internal_;
  std::unique_ptr<ReferenceLineProvider> reference_line_provider_ptr_;
  pnc::LocalizePose last_localize_pose_;
  
  PatternManager pattern_manager_;
  StitcherInfo sticher_info_;
  std::string follow_vehicle_id_ = "";
  // 从板接管后已停稳过，本次接管内不再鸣笛
  bool slave_takeover_stopped_ = false;

  // EPB 保持锁：一旦规划请求 APPLY，锁住直到底盘反馈 D 档才允许释放，
  // 防止非 D 档下松手刹导致溜车
  bool epb_holding_ = false;

  BrakePrefillDecider brake_prefill_decider_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLANNING_H_
