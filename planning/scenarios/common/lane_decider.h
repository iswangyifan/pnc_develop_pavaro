/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
#define PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_

#include "common/time/time.h"
#include "lane_decider_config.pb.h"
#include "planning/common/frame/frame.h"
#include "planning/common/planning_internal/planning_internal.h"
#include "truck_config.pb.h"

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
  void LaneDeciderInit(Frame* const frame);
  void UpdateStatus(const LaneChangeStatus::Status& status_code,
                    const double timestamp, const std::string& path_id);

 private:
  void GetNearObstaclesInfo(Frame* const frame);
  bool UpdateDecisionObsIndex(const int index, const pnc::SLPoint& ego_sl_point,
                              const pnc::SLPoint& obstacle_sl_point,
                              const double ego_start_s, const double ego_end_s,
                              const SLBoundary& obstacle_slboundary,
                              float* const closest_obs_dist_front,
                              float* const closest_obs_dist_back,
                              int* const closest_obs_front_index,
                              int* const closest_obs_back_index);
  bool IsNeedChangeLane(Frame* const frame,
                        LaneChangeDirection* const direction);
  bool CheckAheadObsIsStatic(Frame* const frame,
                             LaneChangeDirection* direction) const;
  bool CheckLaneTypeSatisfied(const LaneChangeDirection& direction,
                              Frame* const frame) const;
  bool CheckLaneMarkSatisfied(const Frame& frame,
                              const LaneChangeDirection& direction) const;
  bool CheckEgoSpeedSatisfied() const;
  bool CheckAheadObsSpeedIsLow(Frame* const frame,
                               LaneChangeDirection* const direction) const;
  void JudgeTrafficEfficiency(const double front_obstacle_v, Frame* const frame,
                              LaneChangeDirection* const direction) const;
  bool CheckLaneBend(const Frame& frame) const;
  bool CheckNearLaneFrontAndBackSpace(const Frame& frame,
                                      const int closest_obs_front_index,
                                      const int closest_obs_back_index,
                                      const double closest_obs_dist_front,
                                      const double closest_obs_dist_back);
  bool CheckSpaceByDirection(const LaneChangeDirection& direction,
                             Frame* const frame);
  bool CheckLaneChangeEnd(Frame* frame);
  bool CheckLongTimeOnNonRightRoad(Frame* const frame,
                                   LaneChangeDirection* const direction) const;
  bool LaneChangeJudge(Frame* const frame);
  bool IsOnNonRightRoad(Frame* const frame) const;
  bool IsChangLaneforLeftRoad(Frame* const frame) const;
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

  float current_lane_closest_obs_dist_front_;
  float current_lane_closest_obs_dist_back_;
  float left_lane_closest_obs_dist_front_;
  float left_lane_closest_obs_dist_back_;
  float right_lane_closest_obs_dist_front_;
  float right_lane_closest_obs_dist_back_;
  pnc::SLPoint truck_sl_;
  ReferenceLineInfo* cur_reference_line_info_;
  ReferenceLineInfo* left_reference_line_info_;
  ReferenceLineInfo* right_reference_line_info_;
  double non_right_lane_time_ = pnc::Time::NowInSeconds();
  pnc::TruckConfig truck_config_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
