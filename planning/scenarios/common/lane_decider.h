/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
#define PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
#include "common/time/time.h"
#include "lane_decider_config.pb.h"
#include "planning/common/frame/frame.h"
#include "planning/common/planning_internal/planning_internal.h"
namespace deepway {
namespace planning {
enum class LaneChangeDirection { FORWARD = 0, LEFT = 1, RIGHT = 2, BOTH = 3 };
class LaneDecider {
 public:
  LaneDecider(std::shared_ptr<PlanningInternal>& internal);
  LaneDecider(const LaneDeciderConfig& config,
              std::shared_ptr<PlanningInternal>& internal);
  ~LaneDecider() = default;

  bool Process(Frame* const frame);
  void UpdateStatus(const LaneChangeStatus::Status& status_code,
                    const double timestamp, const std::string& path_id);

 private:
  void GetNearObstaclesInfo(const ReferenceLineInfo& cur_reference_line_info,
                            Frame* const frame);
  bool UpdateDecisionObsIndex(const int index, const pnc::SLPoint& ego_sl_point,
                              const pnc::SLPoint& obstacle_sl_point,
                              const double ego_start_s, const double ego_end_s,
                              const SLBoundary& obstacle_slboundary,
                              float* const closest_obs_dist_front,
                              float* const closest_obs_dist_back,
                              int* const closest_obs_front_index,
                              int* const closest_obs_back_index);
  bool IsNeedChangeLane(const ReferenceLineInfo& cur_reference_line_info,
                        Frame* const frame,
                        LaneChangeDirection* const direction);
  bool CheckAheadObsIsStatic(const ReferenceLineInfo& cur_reference_line_info,
                             LaneChangeDirection* direction) const;
  bool CheckLaneTypeSatisfied(const ReferenceLineInfo& cur_reference_line_info,
                              const LaneChangeDirection& direction,
                              Frame* const frame) const;
  bool CheckLaneMarkSatisfied(const Frame& frame,
                              const ReferenceLineInfo& cur_reference_line_info,
                              const LaneChangeDirection& direction) const;
  bool CheckEgoSpeedSatisfied(
      const Frame& frame,
      const ReferenceLineInfo& cur_reference_line_info) const;
  bool CheckAheadObsSpeedIsLow(const ReferenceLineInfo& cur_reference_line_info,
                               Frame* const frame,
                               LaneChangeDirection* const direction) const;
  void JudgeTrafficEfficiency(const ReferenceLineInfo& cur_reference_line_info,
                              const double front_obstacle_v, Frame* const frame,
                              LaneChangeDirection* const direction) const;
  bool CheckLaneBend(const Frame& frame,
                     const ReferenceLineInfo& cur_reference_line_info) const;
  bool CheckNearLaneFrontAndBackSpace(
      const Frame& frame, const ReferenceLineInfo& cur_reference_line_info,
      const int closest_obs_front_index, const int closest_obs_back_index,
      const double closest_obs_dist_front, const double closest_obs_dist_back);
  bool CheckSpaceByDirection(const ReferenceLineInfo& cur_reference_line_info,
                             const LaneChangeDirection& direction,
                             Frame* const frame);
  bool CheckLaneChangeEnd(Frame* frame);
  bool CheckLongTimeOnNonRightRoad(
      const ReferenceLineInfo& cur_reference_line_info, Frame* const frame,
      LaneChangeDirection* const direction) const;
  bool LaneChangeJudge(const ReferenceLineInfo& cur_reference_line_info,
                       Frame* const frame);
  bool IsOnNonRightRoad(const ReferenceLineInfo& cur_reference_line_info,
                        Frame* const frame) const;
  bool IsChangLaneforLeftRoad(const ReferenceLineInfo& cur_reference_line_info,
                              Frame* const frame) const;
  bool SetPrioritizedReferenceLineInfos(const LaneChangeDirection& direction,
                                        Frame* const frame);
  bool load_default_config_ = false;
  LaneDeciderConfig config_;
  LaneChangeDirection change_direction_ = LaneChangeDirection::FORWARD;
  std::shared_ptr<PlanningInternal> internal_;
  int current_lane_front_obs_index_ = -1;
  int current_lane_back_obs_index_ = -1;
  int left_lane_front_obs_index_ = -1;
  int left_lane_back_obs_index_ = -1;
  int right_lane_front_obs_index_ = -1;
  int right_lane_back_obs_index_ = -1;

  int current_lane_front_big_vehicle_obs_index_ = -1;
  int left_lane_front_big_vehicle_obs_index_ = -1;
  int right_lane_front_big_vehicle_obs_index_ = -1;
  int back_big_vehicle_obs_index_ = -1;

  float current_lane_closest_obs_dist_front_;
  float current_lane_closest_obs_dist_back_;
  float left_lane_closest_obs_dist_front_;
  float left_lane_closest_obs_dist_back_;
  float right_lane_closest_obs_dist_front_;
  float right_lane_closest_obs_dist_back_;
  double lane_change_prepare_time_ = pnc::Time::NowInSeconds();
  double lane_change_time_ = pnc::Time::NowInSeconds();
  double lane_follow_time_ = pnc::Time::NowInSeconds();
  double non_right_lane_time_ = pnc::Time::NowInSeconds();
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
