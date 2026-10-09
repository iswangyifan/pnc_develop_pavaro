/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_FRAME_FRAME_H_
#define PLANNING_COMMON_FRAME_FRAME_H_

#include <list>
#include <string>
#include <unordered_map>
#include <vector>
#include <deque>

#include "common/local_view.h"
#include "common/obstacle/obstacle.h"
#include "common/planning_internal/planning_internal.h"
#include "common/reference_line_info/reference_line_info.h"
#include "pnc_map/reference_line.h"
#include "pnc_point.pb.h"
#include "truck_state.pb.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "em_lane.pb.h"
#include "platoon/lead_vehicle.h"
#include "platoon/follow_vehicle.h"
#include "common/occ/polygon_decomposer.h"
#include "eudm.pb.h"
namespace deepway {
namespace planning {

class Frame {
 public:
  Frame() = default;

  ~Frame() {
    if (stitching_trajectory_ != nullptr) {
      stitching_trajectory_ = nullptr;
    }
  }

  bool Init(const double current_timestamp,
            const pnc::TruckState& truck_state,
            std::list<ReferenceLine>& reference_lines,
            const LocalView& local_view,
            const std::shared_ptr<PlanningInternal> internal,
            const bool is_replan,
            std::vector<pnc::TrajectoryPoint>* const stitching_trajectory);

  std::list<std::shared_ptr<ReferenceLineInfo>>
  GetPrioritizedReferenceLineInfos() {
    return prioritized_reference_line_info_ptrs_;
  }

  void SetPrioritizedReferenceLineInfos(
      const std::list<std::shared_ptr<ReferenceLineInfo>>&
          reference_line_infos) {
    prioritized_reference_line_info_ptrs_ = reference_line_infos;
  }

  std::list<std::shared_ptr<ReferenceLineInfo>> GetReferenceLineInfos() {
    return reference_line_infos_;
  }

  const int ReferenceLineInfoSize() const {
    return static_cast<int>(reference_line_infos_.size());
  }

  const Obstacle* CreateStopObstacle(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::string& obstacle_id, const double obstacle_s);

  const Obstacle* CreateStopObstacle(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::string& obstacle_id, const double obstacle_s,
      const double obstacle_length, const double obstacle_width);

  const Obstacle* CreateStaticVirtualObstacle(const std::string& id,
                                              const pnc::Box2d& box);

  std::shared_ptr<ReferenceLineInfo> GetCurrentReferenceLineInfo() {
    return cur_reference_line_info_;
  }

  std::shared_ptr<ReferenceLineInfo> GetLeftReferenceLineInfo() {
    return left_reference_line_info_;
  }

  std::shared_ptr<ReferenceLineInfo> GetRightReferenceLineInfo() {
    return right_reference_line_info_;
  }

  std::shared_ptr<ReferenceLineInfo> GetLeftLeftReferenceLineInfo() {
    return left_left_reference_line_info_;
  }

  std::shared_ptr<ReferenceLineInfo> GetRightRightReferenceLineInfo() {
    return right_right_reference_line_info_;
  }

  std::vector<pnc::TrajectoryPoint>* const mutable_stitching_trajectory() {
    return stitching_trajectory_;
  }

  std::shared_ptr<ReferenceLineInfo> GetPlatoonLeaderReferenceLineInfo() {
    return platoon_leader_reference_line_info_;
  }

  std::shared_ptr<ReferenceLineInfo> GetSocialTargetVehicleReferenceLineInfo() {
    return social_target_vehicle_reference_line_info_;
  }

  const std::shared_ptr<ReferenceLineInfo> FindNearestReferenceLineInfo(
      const double truck_x, const double truck_y);

  const std::shared_ptr<ReferenceLineInfo> FindReferenceLineInfoById(
      std::string id);

  const std::shared_ptr<ReferenceLineInfo> FindReferenceLineInfoByOrder(
      int order);

  const std::shared_ptr<ReferenceLineInfo> FindDriveReferenceLineInfo();

  const std::vector<const Obstacle*> obstacles() const;

  std::string FindExactAdjacentLaneId(const std::string& lane_id,
                                      const int lane_order,
                                      const std::string& direction);

  const double planning_start_time() const;
  const bool is_replan() const;
  const std::string& ego_lane_id() const;
  const std::vector<std::string>& recommended_lane_ids() const;
  const bool has_emergency_lane() const;
  // 沿自车车道往前看推演时长能走到的距离，到领航车线的最大横距；缺任一条线
  // 时为 0。
  double ego_lane_dist_to_leader_line() const {
    return ego_lane_dist_to_leader_line_;
  }
  // 自车车道和领航车线分岔（路口转向道、分流），沿它走就离队了。领航车正常
  // 变道只差一个车道宽，不算。
  bool ego_lane_departs_leader() const {
    return ego_lane_dist_to_leader_line_ > kLaneDepartsLeaderDist;
  }
  const bool has_right_turn_lane() const;
  const std::tuple<bool, int, pnc::Vec2d> nearest_stop_line() const;
  const double nearest_stop_line_distance() const;

  const std::vector<pnc::RoadMark> toll_gate_stop_lines() const;

  const pnc::TollGate& GetTollGateStatus() const;

  const pnc::TruckState& truck_state() const;
  const pnc::TrajectoryPoint& planning_start_point() const;
  const pnc::Vec2d& destination() const;
  const bool is_near_destination() const;
  const double DistToChangePoint() const;
  const std::vector<std::string>& LanesToChangePoint() const;
  const pnc::Routing::DirectionType& DirectionToChangePoint() const;
  void ClearLanesToChangePoint() { lane_ids_.clear(); };
  pnc::TurnSignal LaneChangeByPanel() const;
  bool LaneChangeByPanelTriggerStatus() const;
  bool PulloverSignalByPanel() const;
  bool TrafficLightLaneChangeByRemote() const;
  bool EmergencyStopByRemote() const;

  bool IsCurrentLaneMarkingValid() const;

  double GetReflineInfoBuildTime() {
    return refline_info_build_time_;
  }
  const pnc::HNPStatus::Status GetHNPStatus() const {
    return local_view_.HNP_status->status();
  }
  const pnc::HNPStatus::Status GetLastHNPStatus() const {
    return last_hnp_work_status_;
  }

  const pnc::VehicleBodyInfo::IptsFuncModeReq GetIptsFuncModeReq() const {
    return local_view_.chassis_info->vehicle_body_info()
        .ipts_function_mode_req();
  }

  const pnc::GlobalLocalizeState GetGobalLocalizationState() const {
    return local_view_.localization->global_state();
  }

  const pnc::GlobalLocalizeState GetLastGobalLocalizationState() const {
    return last_global_localization_state_;
  }

  const pnc::ErrorCode GetPredictionErrorCode() const {
    return local_view_.prediction_obstacles->error_code();
  }

  const pnc::SteerInfo GetSteerInfo() const {
    if (local_view_.chassis_info != nullptr && 
        local_view_.chassis_info->has_steer_info()) {
      return local_view_.chassis_info->steer_info();
    } else {
      pnc::SteerInfo steer_info;
      return steer_info;
    }
  }

  const bool GetManualEmergencyBrakeStatus() const {
    if (local_view_.chassis_info != nullptr &&
        local_view_.chassis_info->has_vehicle_body_info()) {
      return local_view_.chassis_info->vehicle_body_info()
          .manual_emergency_brake();
    } else {
      return false;
    }
  }

  const std::shared_ptr<pnc::TrafficLights> GetTrafficLightsInfo() const {
    return local_view_.traffic_lights;
  }

  const std::shared_ptr<pnc::ChassisInfo> GetChassisInfo() const {
    return local_view_.chassis_info;
  }

  const std::shared_ptr<pnc::SafetyOutput> GetSafetyOutput() const {
    return local_view_.safety_output;
  }

  void SystemStatusTreatment(Frame* const frame);
  
  const planning::EudmData* eudm_data() const {
    return &eudm_data_;
  }

  planning::EudmData* const mutable_eudm_data() {
    return &eudm_data_;
  }

  void clear_eudm_data() {
    eudm_data_.Clear();
  }

  void AssignObstaclesToLane();

 private:
  void Reset();
  bool BuildReferenceLineInfo(
      const std::list<ReferenceLine>& reference_lines);
  bool InitFrameData();
  void AlignPredictionTime();
  void AddObstacle(const Obstacle& obstacle);
  void DestinationConvert();
  void CalculationReferenceLineInfo();
  double MaxDistToLeaderLine();
  void BuildRoadChangeInfo();
  void CheckNearDestination();

  void TrafficRuleDecider();
  void SetCruiseSpeedForDeathLane();
  void TrafficLightDecider();
  void RightTurnYieldDecider();
  void CalculateNearestStopLine();
  bool GetNearestTrafficLight(pnc::TrafficLight* const nearest_light);
  void AdjustCruiseSpeedForTrafficLight(
      const bool& has_valid_nearest_traffic_light,
      const pnc::TrafficLight& nearest_light,
      const double& distance_to_stop_line);
  bool CheckGreenLightBlinking(const bool& has_valid_nearest_traffic_light,
                               const pnc::TrafficLight& nearest_light);
  bool CheckYellowLightBlinking(const bool& has_valid_nearest_traffic_light,
                               const pnc::TrafficLight& nearest_light);

  void AlignFollowVehicleTime();

  void AddFollowVehicle(const FollowVehicle& follow_vehicle);

 private:
  double planning_start_time_;
  bool is_replan_;
  LocalView local_view_;
  std::shared_ptr<PlanningInternal> internal_;
  pnc::TrajectoryPoint planning_start_point_;
  pnc::TruckState truck_state_;
  IndexedObstacles obstacles_;
  std::list<std::shared_ptr<ReferenceLineInfo>> reference_line_infos_;
  std::shared_ptr<ReferenceLineInfo> cur_reference_line_info_ = nullptr;
  std::shared_ptr<ReferenceLineInfo> left_reference_line_info_ = nullptr;
  std::shared_ptr<ReferenceLineInfo> right_reference_line_info_ = nullptr;
  std::shared_ptr<ReferenceLineInfo> left_left_reference_line_info_ = nullptr;
  std::shared_ptr<ReferenceLineInfo> right_right_reference_line_info_ = nullptr;
  std::shared_ptr<ReferenceLineInfo> platoon_leader_reference_line_info_ = nullptr;
  std::shared_ptr<ReferenceLineInfo> social_target_vehicle_reference_line_info_ = nullptr;

  std::list<std::shared_ptr<ReferenceLineInfo>>
      prioritized_reference_line_info_ptrs_;
  std::vector<pnc::TrajectoryPoint>* stitching_trajectory_ = nullptr;
  std::string ego_lane_id_;
  static std::string last_ego_lane_id_;
  std::vector<std::string> recommended_lane_ids_;
  pnc::Vec2d destination_xy_;
  static inline pnc::Vec2d change_point_xy_ = {};
  static inline pnc::Routing::DirectionType change_direction_ = {};
  static inline std::vector<std::string> lane_ids_ = {};

  double refline_info_build_time_ = 0.0;
  bool has_emergency_lane_ = false;
  static constexpr double kLaneDepartsLeaderDist = 7.0;  // m，约两个车道宽
  double ego_lane_dist_to_leader_line_ = 0.0;
  static int traffic_light_red_counter_;
  static int traffic_light_yellow_blinking_counter_;
  std::tuple<bool, int, pnc::Vec2d> nearest_stop_line_; // <is_valid, id, center>
  double nearest_stop_line_distance_ = 0.0;
  static int stopped_stop_line_id_;
  static std::deque<bool> green_light_color_queue_; // true: green, false: other
  static std::deque<bool> yellow_light_color_queue_; //
  static bool can_see_traffic_light_;
  static bool set_cruise_speed_for_traffic_light_;
  static pnc::HNPStatus::Status last_hnp_work_status_;
  static bool start_hnp_near_destination_;
  bool is_near_destination_ = false;
  static pnc::GlobalLocalizeState last_global_localization_state_;

  IndexedFollowVehicles follow_vehicles_;
  pnc::occ::PolygonDecomposer polygon_decomposer_;

  planning::EudmData eudm_data_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_COMMON_FRAME_FRAME_H_
