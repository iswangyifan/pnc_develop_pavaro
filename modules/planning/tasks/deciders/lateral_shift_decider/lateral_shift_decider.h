/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_LATERAL_SHIFT_DECIDER_LATERAL_SHIFT_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_LATERAL_SHIFT_DECIDER_LATERAL_SHIFT_DECIDER_H_

#include "common/obstacle/obstacle.h"
#include "tasks/task.h"

#include <unordered_set>

namespace deepway {
namespace planning {

class LateralShiftDecider : public Task {
 public:
  LateralShiftDecider(
      const pnc::TaskConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;

  bool Process(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      Frame* const frame) override;

 private:
  bool UpdateADCState(
      const ReferenceLineInfo& reference_line_info,
      const Frame& frame);

  bool IsOutOfLane(const ReferenceLineInfo& reference_line_info) const;

  void GetDistanceBetweenObstacleToBoundary(
      const ReferenceLineInfo& reference_line_info,
      double* left_distance_to_boundary, 
      double* right_distance_to_boundary);

  bool GetPredictedObstacleSlBoundary(
      const ReferenceLineInfo& reference_line_info, const Obstacle& obstacle,
      SLBoundary* const predicted_sl_boundary,
      const double max_encounter_time = 5.0);

  bool IsNeedPayAttention(
      const Obstacle& obstacle,
      const ReferenceLineInfo& reference_line_info) const;

  bool IsJaywalkingPedestrian(
      const Obstacle& obstacle,
      const ReferenceLineInfo& reference_line_info) const;

  double CalculateShiftDistances(const LateralShiftStatus::Type& type,
                                 const double distance_to_bound);

  void SelectShiftDirection(const ReferenceLineInfo& reference_line_info,
                            const double lateral_shift_distance_left,
                            const double lateral_shift_distance_right,
                            LateralShiftStatus::Type* const candidate_type,
                            double* const candidate_shift_distance);

  void UpdateLateralShiftStatus(
      const std::string& id,
      const LateralShiftStatus::Type& type,
      const double shift_distance);

  void ShiftArbitration(
      const LateralShiftStatus::Type& candidate_type,
      double& candidate_shift_distance);

  std::string LateralShiftDirection(
      const LateralShiftStatus::Type& candidate_type);

  bool IsADCInRightTurn();

  bool IsRightTurnBeforeADC();

  bool IsObstacleAfterRightTurn(const SLBoundary& sl_boundary);

  bool IsADCInRightMostLane() const;

  bool IsADCInLeftMostLane() const;

  double CalculateLateralSafeBuffer(const Frame& frame);

  bool IsSafeOnShiftDirection(
      const ReferenceLineInfo& reference_line_info,
      const LateralShiftStatus::Type& shift_type,
      const std::string& shift_obstacle_id,
      const double shift_distance);

  bool IsSafe(
    const ReferenceLineInfo& reference_line_info,
    const Obstacle& shift_obstacle,
    const Obstacle& unsafe_obstacle,
    const double shift_distance);

  bool StillUnsafe(
    const ReferenceLineInfo& reference_line_info,
    const Obstacle& shift_obstacle,
    const Obstacle& unsafe_obstacle,
    const LateralShiftStatus::Type& shift_type,
    const double shift_distance);

  bool IsSkipInFollowModel(const Obstacle& obstacle);

  int CalHoldOnDistanceCount(
      const LateralShiftStatus::Type& candidate_type);

  void AmendLaneWidth(
      double* const lane_width_left, 
      double* const lane_width_right);

  void PlatoonInNarrowLane();

  bool IsParralVehiles(
      const LateralShiftStatus::Type& shift_type,
      const std::string& shift_obstacle_id);

  bool IsOverlap(
      const SLBoundary& ls_boundary_0,
      const SLBoundary& ls_boundary_1);
  
  bool IsSafeWithEgo(
      const Obstacle* const obstacle_ptr);

  bool IsEmergencyShift();

  int CalWarnningCount(double& candidate_shift_distance);

  void ResetLastFrameInfo();

  void ConstraintShiftWithLanes(
      const LateralShiftStatus::Type& type,
      double* const shift_distance,
      const double origin_shift_distance,
      const double distance_to_bound);

  bool NeedShiftReturnInFuture(
      const Obstacle& obstacle,
      const LateralShiftStatus::Type& shift_type,
      const double shift_distance);

  bool IsBackVehicleInvade(
      const Obstacle& obstacle,
      const SLBoundary& pre_ls_boundary);

  bool IsSameDirection(const Obstacle& obstacle) const;

 private:
  LateralShiftDeciderConfig task_config_;
  double adc_frenet_s_ = 0.0;
  double adc_frenet_start_s_ = 0.0;
  double adc_frenet_end_s_ = 0.0; 
  double adc_frenet_l_ = 0.0;
  double adc_speed_ = 0.0;
  double ego_speed_ = 0.0;
  int safe_count_ = 0;
  int warnning_count_ = 0;
  int hold_on_direction_count_ = 0;
  int hold_on_distance_count_ = 0;
  std::string target_id_ = "";
  std::string left_target_id_ = "";
  std::string right_target_id_ = "";
  int keep_lateral_shift_count_ = 0;
  double lateral_safe_buff_ = 0.0;

  std::string unsafe_obstacle_id_ = "";

  std::unordered_set<std::string> left_candidate_obstacle_id_set_;
  std::unordered_set<std::string> right_candidate_obstacle_id_set_;

  bool is_platoon_in_narrow_lane_ = false;
  bool is_emergency_shift_ = false;

  std::string last_reference_line_id_ = "";
  LateralShiftStatus::Type last_lane_shift_direction_ = LateralShiftStatus::NONE;
  double last_lane_shift_distance_ = 0.0;
  bool is_need_road_boundary_ = false;
  bool is_unsafe_on_shift_direction_ = false;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_DECIDERS_LATERAL_SHIFT_DECIDER_LATERAL_SHIFT_DECIDER_H_
