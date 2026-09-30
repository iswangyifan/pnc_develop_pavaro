/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
#define PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_

#include "common/time/time.h"
#include "common/math/interpolation_1d.h"
#include "scenarios/common/lane_change_speed_decider.h"
#include "lane_decider_config.pb.h"
#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "truck_config.pb.h"

namespace deepway {
namespace planning {

class LaneDecider {
 public:
  enum class LaneChangeDirection { FORWARD = 0, LEFT = 1, RIGHT = 2 };

 public:
  LaneDecider(std::shared_ptr<PlanningInternal>& internal);
  LaneDecider(const LaneDeciderConfig& config,
              std::shared_ptr<PlanningInternal>& internal);
  ~LaneDecider() = default;

  bool Process(Frame* const frame);

  bool Process(
      const std::string& target_lane_id,
      Frame* const frame,
      bool* const ignore_prepare);

  bool PlatooningProcess(Frame* const frame);

  bool VehicleFollowProcess(Frame* const frame);

 private:
  bool LaneDeciderInit(Frame* const frame);

  void UpdateStatus(const LaneChangeStatus::Status& status_code,
                    const double timestamp, const std::string& path_id);

  void GetNearObstaclesInfo(Frame* const frame);

  bool UpdateDecisionObsIndex(
      const int index, const pnc::SLPoint& ego_sl_point,
      const pnc::SLPoint& obstacle_sl_point,
      const double ego_start_s, const double ego_end_s,
      const SLBoundary& obstacle_slboundary,
      float* const closest_obs_dist_front,
      float* const closest_obs_dist_back,
      int* const closest_obs_front_index,
      int* const closest_obs_back_index);

  bool IsNeedChangeLane(Frame* const frame);

  bool PreLaneChangeDesision(
      Frame* const frame, LaneChangeDirection* const direction);

  bool PreLaneChangeDesisionPlatoon(Frame* const frame);

  // 领航车匹配不到参考线时，用横向偏差反推它的车道序
  pnc::LaneOrder EstimateLeaderLaneOrder(
      const pnc::LaneOrder& ego_lane_order);

  bool PreDecisionForPullOver(LaneChangeDirection* const direction);
      
  bool CheckCurReferencelineShort(Frame* const frame,
                                  LaneChangeDirection* direction);

  bool CheckCurReferencelineShort();

  bool CheckCurrentLaneDeath(Frame* const frame,
                             LaneChangeDirection* const direction);

  bool CheckCurrentLaneEmergency(LaneChangeDirection* const direction);

  bool IsJaywalkingPedestrian(const Obstacle* obst_ptr);

  bool CheckAheadObsIsStatic(
      Frame* const frame, LaneChangeDirection* const direction);

  bool CheckLaneTypeSatisfied(const LaneChangeDirection& direction) const;

  bool CheckLaneMarkSatisfied(const LaneChangeDirection& direction) const;

  bool CheckLaneMerge(const LaneChangeDirection& direction) const;

  bool CheckRightLaneMergeEmergencyLane(Frame* const frame) const;

  bool CheckEgoSpeedSatisfied() const;

  bool CheckNearDestination(Frame* const frame) const;

  bool CheckAheadObsSpeedIsLow(
      Frame* const frame, LaneChangeDirection* const direction);

  void JudgeTrafficEfficiencyToFrontObstSpeed(
      const double front_obstacle_v, Frame* const frame,
      LaneChangeDirection* const direction);

  bool JudgeRightLaneEfficiencyToEgoSpeed(const double ego_speed,
                                          Frame* const frame);

  bool JudgeLeftLaneEfficiencyToEgoSpeed(const double ego_speed,
                                         Frame* const frame);

  bool CheckLaneBend() const;

  bool CheckCurrentLaneBackSpace(const Frame& frame,
                                 const int closest_obs_back_index,
                                 const double closest_obs_dist_back);

  bool CheckNearLaneFrontAndBackSpace(const Frame& frame,
                                      const int closest_obs_front_index,
                                      const int closest_obs_back_index,
                                      const double closest_obs_dist_front,
                                      const double closest_obs_dist_back);

  bool CheckLateralSpaceByCurRefLine();

  bool CheckLateralSpaceByCurRefLine(std::string direction);

  bool CheckFollowLeaderTrajSafety(Frame* const frame);

  bool CheckSpaceByDirection(Frame* const frame);

  bool CheckLaneByDirection();

  bool SelectSpaceByDirection(Frame* const frame);

  bool CheckLaneChangeEnd(Frame* const frame);

  bool CheckRightLaneHasStaticObst(Frame* const frame,
                                   const double obstacle_lon_position);

  bool CheckRightLaneHasStaticObst(const double distance_thres);

  bool CheckLongTimeOnNonRightRoad(
      Frame* const frame, LaneChangeDirection* const direction);

  bool CheckRightRightLaneHasStaticObst(Frame* const frame);

  bool CheckRightRightLaneHasStaticObst(Frame* const frame,
                                        const double obstacle_lon_position);

  bool CheckChangeToRecommendedLane(Frame* const frame,
                                    LaneChangeDirection* const direction);

  void CheckOnRecommendedLane(Frame* const frame);

  bool CheckLaneChangeForTrafficLight(Frame* const frame,
                                      LaneChangeDirection* const direction);

  void CheckLaneOrder();

  void CheckIsOnHighway();

  bool IsObstacleNearStopLine(Frame* const frame, const Obstacle* obstacle,
                              double distance_thres = 80.0);

  bool CheckAjacentOncomingLaneSafe(const double& ego_speed,
                                    const double& front_obst_dist,
                                    const double& oncoming_vehicle_dist,
                                    const Obstacle* obstacle);

  bool SetPrioritizedReferenceLineInfos(
      const LaneChangeDirection& direction, Frame* const frame);

  bool LoadLaneChangeDisJudgeScheduler();

  double GetLaneChangeDistanceBySpeed(
      const double ego_speed, const double obs_speed) const;

  void SystemStatusTreatment(Frame* const frame);

  bool CheckPlatoonInSameLane(Frame* const frame);

  bool IsChangeSuccessByFrontBumperPos(const LaneChangeDirection& direction);

  void SelectPlatoonCruisingRefLine(
      const std::shared_ptr<ReferenceLineInfo>& cur_ref_line,
      const std::shared_ptr<ReferenceLineInfo>& leader_ref_line,
      const bool& prioritize_follow_leader,
      std::list<std::shared_ptr<ReferenceLineInfo>>* ref_line_list);

  void FindLeaderTargetLaneId();

  bool IsADCInRightTurn(Frame* const frame);

  bool IsInUTurn();

  void DirectionDebugLog(const LaneChangeDirection& direction) const;

 private: 
  bool load_default_config_ = false;
  LaneDeciderConfig config_;
  std::shared_ptr<PlanningInternal> internal_;
  pnc::TruckConfig truck_config_;
  double current_time_ = pnc::Time::NowInSeconds();
  double non_right_lane_time_ = pnc::Time::NowInSeconds();
  double not_on_recommended_lane_time_ = pnc::Time::NowInSeconds();
  bool is_on_non_rightmost_lane_ = false;
  bool is_left_lane_allowed_enter_ = false;
  bool is_on_recommended_lane_ = true;
  LaneChangeDirection recommended_lane_direction_ =
      LaneChangeDirection::FORWARD;
  pnc::LaneOrder ego_lane_order_ = pnc::LaneOrder::FIRST_LANE;

  LaneChangeDirection change_direction_ = LaneChangeDirection::FORWARD;
  LaneChangeDirection pre_desision_direction_ = LaneChangeDirection::FORWARD;
  LaneChangeDirection change_direction_by_paddle_ =
      LaneChangeDirection::FORWARD;
  LaneChangeDirection last_change_direction_by_paddle_ =
      LaneChangeDirection::FORWARD;
  bool change_direction_enable_ = false;
  bool last_change_direction_enable_ = false;

  int current_lane_front_obs_index_ = -1;
  int current_lane_back_obs_index_ = -1;
  int left_lane_front_obs_index_ = -1;
  int left_lane_back_obs_index_ = -1;
  int right_lane_front_obs_index_ = -1;
  int right_lane_back_obs_index_ = -1;
  int left_left_lane_front_obs_index_ = -1;
  int left_left_lane_back_obs_index_ = -1;
  int right_right_lane_front_obs_index_ = -1;
  int right_right_lane_back_obs_index_ = -1;

  std::vector<int> left_lane_obs_indexes_;
  std::vector<int> left_left_lane_obs_indexes_;
  std::vector<int> right_lane_obs_indexes_;
  std::vector<int> right_right_lane_obs_indexes_;

  float current_lane_closest_obs_dist_front_;
  float current_lane_closest_obs_dist_back_;
  float left_lane_closest_obs_dist_front_;
  float left_lane_closest_obs_dist_back_;
  float right_lane_closest_obs_dist_front_;
  float right_lane_closest_obs_dist_back_;
  float left_left_lane_closest_obs_dist_front_;
  float left_left_lane_closest_obs_dist_back_;
  float right_right_lane_closest_obs_dist_front_;
  float right_right_lane_closest_obs_dist_back_;

  int no_need_change_counter_ = 0;
  std::vector<std::pair<std::array<double, 3>, double>> left_lane_obstacles_;
  std::vector<std::pair<std::array<double, 3>, double>> right_lane_obstacles_;
  std::pair<std::array<double, 3>, double> ego_lane_front_closest_obs_;
  std::array<double, 3> truck_state_;

  pnc::Vec2d plannig_start_point_;
  pnc::SLPoint truck_sl_;
  pnc::SLPoint front_bumper_sl_;
  pnc::SLPoint last_front_bumper_sl_;
  double left_lane_width_ = 3.75 / 2.0;
  double right_lane_width_ = 3.75 / 2.0;
  double last_left_lane_width_ = 3.75 / 2.0;
  double last_right_lane_width_ = 3.75 / 2.0;
  std::shared_ptr<ReferenceLineInfo> cur_reference_line_info_;
  std::shared_ptr<ReferenceLineInfo> left_reference_line_info_;
  std::shared_ptr<ReferenceLineInfo> right_reference_line_info_;
  std::shared_ptr<ReferenceLineInfo> left_left_reference_line_info_;
  std::shared_ptr<ReferenceLineInfo> right_right_reference_line_info_;
  std::unique_ptr<LaneChangeSpeedDecider> lane_change_speed_decider_ptr_;
  std::unique_ptr<pnc::Interpolation1D> ego_speed_dis_thr_interpolation_table_;
  std::unique_ptr<pnc::Interpolation1D> relative_speed_dis_thr_interpolation_table_;
  pnc::HNPStatus::Status hnp_work_status_;
  pnc::HNPStatus::Status last_hnp_work_status_;
  bool reckless_lane_change_ = false;
  bool ignore_target_lane_front_obst_ = false;
  bool is_on_highway_ = false;
  static std::deque<uint8_t> has_low_speed_obst_queue_;
  static bool allow_use_negative_direction_lane_;

  bool is_leader_lane_change_ = false;
  bool prioritize_follow_leader_ = false;
  std::string leader_target_lane_id_ = "";
  int space_satisfied_counter_ = 0;
  LaneChangeStatus::Status last_lane_change_status_ = LaneChangeStatus::LANE_FOLLOW;

  bool lane_change_for_traffic_light_ = false;
  bool is_platoon_in_same_lane_ = true;

  // 参考线切换时间迟滞
  int follow_leader_unsafe_counter_ = 0;  // 连续不安全帧计数
  int follow_leader_safe_counter_ = 0;    // 连续安全帧计数
  bool follow_leader_safety_ = false;  // 安全校验降级标志
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_SCENARIOS_COMMON_LANE_DECIDER_H_
