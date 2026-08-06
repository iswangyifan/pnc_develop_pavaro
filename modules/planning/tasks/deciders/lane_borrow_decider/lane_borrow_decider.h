/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_LANE_BORROW_DECIDER_LANE_BORROW_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_LANE_BORROW_DECIDER_LANE_BORROW_DECIDER_H_

#include "tasks/task.h"

namespace deepway {
namespace planning {

class LaneBorrowDecider : public Task {
 public:
  LaneBorrowDecider(
      const pnc::TaskConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;

  bool Process(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      Frame* const frame) override;

 private:
  bool UpdateADCState();

  bool IsNecessaryToBorrowLane(
      std::string* const nudge_obstacle_id,
      LaneBorrowStatus::LaneBorrowDirection* const direction);

  bool IsSingleReferenceLine();

  bool IsEgoSpeedInRange();

  bool IsStaticObstacleFront(Obstacle* const static_obstacl);

  LaneBorrowStatus::LaneBorrowDirection 
  LaneBorrowDirection(const Obstacle& obstacle);

  bool HasReferenceLineInTargetDirection(
      const Obstacle& obstacle,
      const LaneBorrowStatus::LaneBorrowDirection& direction);

  bool IsLaneMarkingAllow(
      const Obstacle& obstacle,
      const LaneBorrowStatus::LaneBorrowDirection& direction);

  bool IsBlockInEgoLane(const Obstacle& obstacle);

  bool IsLaneBorrowSafety(
      const Obstacle& obstacle,
      const LaneBorrowStatus::LaneBorrowDirection& direction);

  bool IsBackSpaceSafety(
      const std::shared_ptr<ReferenceLineInfo>& reference_line_info);

  bool IsLaneBorrowDirectionBlock(
      const Obstacle& obstacle,
      const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
      const LaneBorrowStatus::LaneBorrowDirection& direction);

  bool IsLaneBorrowTimeOut();

  void UpdateLaneBorrowStatus(
      const bool is_lane_borrow,
      const std::string& nudge_obstacle_id,
      const LaneBorrowStatus::LaneBorrowDirection& direction,
      const double lane_borrow_start_time,
      const std::string& path_id);
  
  void Arbitration(
      bool* const is_lane_borrow,
      std::string* const nudge_obstacle_id,
      LaneBorrowStatus::LaneBorrowDirection* const direction,
      double* const lane_borrow_start_time,
      std::string* const path_id);
  
  void ResetLateralShiftStatus(
      const bool is_lane_borrow,
      const LaneBorrowStatus::LaneBorrowDirection& direction);

  std::string LaneBorrowDirection(
      const LaneBorrowStatus::LaneBorrowDirection& direction);
  
  bool IsLaneChangeStatus();

  bool IsLaneBorrowPathIDChange();

  bool ObstacleLive(const std::string& id);

  void ReComputeLaneShift(
      const LaneBorrowStatus::LaneBorrowDirection& direction,
      const Obstacle& obstacle);

  bool IsSkipInFollowModel(const Obstacle& obstacle);

  bool IsADCInLeftMostLane() const;

  bool IsADCInRightMostLane() const;

 private:
  LaneBorrowDeciderConfig task_config_;
  double adc_frenet_s_ = 0.0;
  double adc_frenet_l_ = 0.0;
  double adc_speed_ = 0.0;
  double ego_start_s_ = 0.0;
  double ego_end_s_ = 0.0;

  int hold_on_nudge_count_ = 0;
  int hold_on_cancle_count_ = 0;
  int hold_on_nudge_obstacle_count_ = 0;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_LANE_BORROW_DECIDER_LANE_BORROW_DECIDER_H_