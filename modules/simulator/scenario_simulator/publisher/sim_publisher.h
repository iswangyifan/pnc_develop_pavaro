/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_PUBLISHER_SIM_PUBLISHER_H_
#define SIMULATOR_SCENARIO_SIMULATOR_PUBLISHER_SIM_PUBLISHER_H_

#include <cstdint>
#include <map>
#include <memory>
#include <vector>
#include <functional>
#include <google/protobuf/message.h>

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "perception_em_msgs/proto/EmObstacles.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/OccObstacles.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"
#include "perception_nn_msgs/proto/TollAccess.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "routing_msgs/proto/RoutingInfo.pb.h"

#include "pavaro/component/component.h"

#include "common/math/vec2d.h"
#include "sim_scenario.pb.h"
#include "world/agent.h"
#include "world/lane_source.h"
#include "world/world_state.h"

namespace deepway {
namespace simulator {

// 把世界状态填成 PNC 各模块订阅的 proto 消息并发布。
// 所有消息的时间戳由调用方传入的同一时钟源写入，避免各 topic 之间出现相对延迟。
class SimPublisher {
 public:
  void SetRecorder(std::function<void(const std::string&, const google::protobuf::Message&)> recorder) { recorder_ = std::move(recorder); }
  bool Init(const std::shared_ptr<::apollo::os::computing::Node>& node,
            const ScenarioConfig& config);

  void PublishEmLanes(double now_sec, const EgoState& ego,
                      const LaneSource& lane_source);
  void PublishLocalization(double now_sec, const EgoState& ego);
  // leader_mode_req 填进 VehicleBodyInfo.leader_vehicle_mode_req，
  // planning 侧 Frame::GetIptsFuncModeReq 读的就是这一路
  void PublishChassis(double now_sec, const EgoState& ego,
                      unsigned int leader_mode_req);
  // 超出感知作用距离的障碍物不发布，实车传感器也测不到那么远。
  // 领航车走 V2V，例外。
  void SetPerceptionRange(const PerceptionRange& range) { range_ = range; }
  void PublishPrediction(double now_sec, const EgoState& ego,
                         const std::map<int, Agent>& agents,
                         const perception_em_msgs::msg::PredictionObstacles* scripted = nullptr);
  // routing / trailer / tlr / tan：planning 侧要求存在，内容置空
  void PublishPlaceholders(double now_sec);
  // OCC 多边形：点转到车身坐标系，基准位姿写进 localize_state。
  // 消费侧 PolygonDecomposer::TransformToEgoLoc 与 safety_monitor 都按车身坐标读。
  void PublishOccObstacles(double now_sec, const EgoState& ego,
                           const std::vector<OccPolygon>& polygons);

  // ---- 编队 ----
  // lead 为 nullptr 时发一条不含领航车的空消息，planning 会走 reset 分支
  void PublishLeadVehicles(double now_sec, const EgoState& ego,
                           const Agent* lead, const PlatoonRuntime& platoon);
  void PublishPlatoonState(double now_sec, const EgoState& ego,
                           const Agent* lead, const PlatoonRuntime& platoon);
  void PublishV2vLocalization(double now_sec, const Agent* lead);

 private:
  // 取 line 上位于 [ego_s + backward, ego_s + forward] 的点，转到车身坐标系。
  // is_loop 为真时下标取模绕回，自车过接缝前方车道线才不会断。
  std::vector<pnc::Vec2d> ClipToVehicleCoord(
      const std::vector<pnc::Vec2d>& line, const EgoState& ego,
      bool is_loop) const;

  // LocalizeOutput 的公共填充，自车与领航车(v2v)共用
  void FillLocalizeOutput(double now_sec, std::uint64_t seq, double x, double y,
                          double theta, double v, double a, double yaw_rate,
                          localization_msgs::msg::LocalizeOutput* msg) const;

  static void FitCubicCurve(const std::vector<pnc::Vec2d>& pts_vehicle,
                            perception_em_msgs::msg::CubicCurve* curve);

  void FillCommonHeader(double now_sec, std::uint64_t seq,
                        common_msgs::msg::Header* header) const;

 private:
  ScenarioConfig config_;
  std::function<void(const std::string&, const google::protobuf::Message&)> recorder_;
  PerceptionRange range_;

  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::EmLanes>> em_lanes_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      localization_msgs::msg::LocalizeOutput>> localization_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      chassis_msgs::msg::ChassisInfo>> chassis_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      chassis_msgs::msg::VehicleBodyInfo>> vehicle_body_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::PredictionObstacles>> prediction_pub_;
  // debug_tool 画障碍物用的是 EmObstacles，不是 PredictionObstacles
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::EmObstacles>> em_obstacles_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::EmObstacles>> safety_obstacles_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::OccObstacles>> occ_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      routing_msgs::msg::RoutingInfo>> routing_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::TrailerDetection>> trailer_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_nn_msgs::msg::Objects>> tlr_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_nn_msgs::msg::TollAccess>> toll_access_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::PredictionLeadVehicles>> lead_vehicles_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      platoon_control_msgs::msg::PlatoonState>> platoon_state_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      localization_msgs::msg::LocalizeOutput>> v2v_localization_pub_;

  std::uint64_t em_lanes_seq_ = 0;
  std::uint64_t localization_seq_ = 0;
  std::uint64_t chassis_seq_ = 0;
  std::uint64_t prediction_seq_ = 0;
  std::uint64_t placeholder_seq_ = 0;
  std::uint64_t occ_seq_ = 0;
  std::uint64_t lead_vehicles_seq_ = 0;
  std::uint64_t platoon_state_seq_ = 0;
  std::uint64_t v2v_localization_seq_ = 0;

  double steer_ratio_ = 1.0;
  double vehicle_mass_ = 0.0;
  int last_ego_lane_id_ = -1;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_PUBLISHER_SIM_PUBLISHER_H_
