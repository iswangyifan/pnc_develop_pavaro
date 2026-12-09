/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "publisher/sim_publisher.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

#include "common/logger.h"
#include "common/math/box2d.h"
#include "common/math/curve_math.h"
#include "common/math/line_segments.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace simulator {

namespace {
// LaneMark 常量取值，与 emlanes_simulator 保持一致
constexpr int kLineTypeSingleDashed = 1;
constexpr int kColorWhite = 2;
// pnc::LaneMarkingQuality::MARKING_VALID，参考线可用性由该值决定
constexpr int kQualityValid = 1;
constexpr int kSourceTypeHdmap = 1;
// LocalizeOutput 状态：局部 TRACKING_L、全局 AHRS_FUSE_ALL_GOOD
constexpr int kLocalStateTracking = 6;
constexpr int kGlobalStateAllGood = 10;
constexpr int kGearD = 4;
constexpr double kLaneEndLengthInf = 9999.0;

// safety 的 lon_safety.cc 把 /perception/em/safety_related_obstacles 当成固定
// 6 槽位数组按下标 0~5 取（0/1=vehicle 2/3=VRU 4/5=FTCB，各自 FCW/AEB 一份），
// 条数不足会直接越界。所以这一路必须恒发 6 条，空槽用 id=0
// （CalculateTTC 见到 id==0 即返回 100，表示该槽无威胁）。
constexpr int kSafetySlotCount = 6;
// 只把大致在自车行进路径上的目标填进槽位；纯按纵向距离挑会把邻道车当成前车
constexpr double kSafetyLateralRange = 2.5;
}  // namespace

bool SimPublisher::Init(
    const std::shared_ptr<::apollo::os::computing::Node>& node,
    const ScenarioConfig& config) {
  if (node == nullptr) {
    AERROR << "sim publisher: null node";
    return false;
  }
  config_ = config;

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  steer_ratio_ = truck_config.tractor_config().steer_ratio();
  if (steer_ratio_ < 1e-3) {
    AWARN << "invalid steer_ratio in truck config, fallback to 1.0";
    steer_ratio_ = 1.0;
  }
  vehicle_mass_ = truck_config.default_mass();

  em_lanes_pub_ =
      node->CreatePublisher<perception_em_msgs::msg::EmLanes>(
          "/perception/em/lanes");
  localization_pub_ =
      node->CreatePublisher<localization_msgs::msg::LocalizeOutput>(
          "/localization/output");
  chassis_pub_ = node->CreatePublisher<chassis_msgs::msg::ChassisInfo>(
      "/data_interface/chassis/chassis_info");
  vehicle_body_pub_ =
      node->CreatePublisher<chassis_msgs::msg::VehicleBodyInfo>(
          "/data_interface/chassis/vehicle_body");
  prediction_pub_ =
      node->CreatePublisher<perception_em_msgs::msg::PredictionObstacles>(
          "/perception/em/prediction");
  em_obstacles_pub_ =
      node->CreatePublisher<perception_em_msgs::msg::EmObstacles>(
          "/perception/em/obstacles");
  safety_obstacles_pub_ =
      node->CreatePublisher<perception_em_msgs::msg::EmObstacles>(
          "/perception/em/safety_related_obstacles");
  occ_pub_ = node->CreatePublisher<perception_em_msgs::msg::OccObstacles>(
      "/perception/em/occ_polygons");
  routing_pub_ = node->CreatePublisher<routing_msgs::msg::RoutingInfo>(
      "/map/routing");
  trailer_pub_ =
      node->CreatePublisher<perception_em_msgs::msg::TrailerDetection>(
          "/perception/em/inner/lidar_trailer_detection");
  lead_vehicles_pub_ =
      node->CreatePublisher<perception_em_msgs::msg::PredictionLeadVehicles>(
          "/perception/em/predictionleadervehicle");
  platoon_state_pub_ =
      node->CreatePublisher<platoon_control_msgs::msg::PlatoonState>(
          "/psc/state_output");
  v2v_localization_pub_ =
      node->CreatePublisher<localization_msgs::msg::LocalizeOutput>(
          "/v2v/localization/output");
  tlr_pub_ = node->CreatePublisher<perception_nn_msgs::msg::Objects>(
      "/perception/nn/tlr");
  toll_access_pub_ =
      node->CreatePublisher<perception_nn_msgs::msg::TollAccess>(
          "/perception/nn/tan");

  AINFO << "sim publisher inited, steer_ratio: " << steer_ratio_
        << ", default_mass: " << vehicle_mass_ << " t";
  return true;
}

namespace {
// AgentType → safety 槽位组：0=vehicle 1=VRU 2=FTCB（静止/其它）
int SafetySlotOf(AgentType type) {
  switch (type) {
    case AgentType::CAR:
    case AgentType::TRUCK:      return 0;
    case AgentType::PEDESTRIAN:
    case AgentType::BICYCLE:    return 1;
    case AgentType::STATIC:     return 2;
    default:                    return -1;
  }
}
}  // namespace

void SimPublisher::FillCommonHeader(double now_sec, std::uint64_t seq,
                                    common_msgs::msg::Header* header) const {
  header->set_timestamp_sec(now_sec);
  header->set_sequence_num(seq);
  header->set_module_name("scenario_simulator");
}

std::vector<pnc::Vec2d> SimPublisher::ClipToVehicleCoord(
    const std::vector<pnc::Vec2d>& line, const EgoState& ego,
    bool is_loop) const {
  if (line.size() < 2) {
    return {};
  }

  pnc::LineSegments segs(line);
  double s = 0.0;
  double l = 0.0;
  if (!segs.GetProjection({ego.x, ego.y}, &s, &l)) {
    return {};
  }

  const double backward = config_.em_lanes_range().backward();
  const double forward = config_.em_lanes_range().forward();
  const double total_length = segs.Length();

  double x = 0.0;
  double y = 0.0;
  std::vector<pnc::Vec2d> result;

  if (is_loop) {
    // 环道折线首尾重合，去掉重复的收尾点后按下标取模绕回。
    // 不绕的话自车一过接缝，前方车道线就被截断，planning 会以为路没了。
    const int n = static_cast<int>(line.size()) - 1;
    if (n < 2) {
      return {};
    }
    int start_index = 0;
    int end_index = 0;
    segs.GetXY(WrapS(s + backward, total_length), &x, &y, &start_index);
    segs.GetXY(WrapS(s + forward, total_length), &x, &y, &end_index);
    start_index = ((start_index % n) + n) % n;
    end_index = ((end_index % n) + n) % n;
    const int count = (end_index - start_index + n) % n + 1;
    result.reserve(count);
    for (int i = 0; i < count; ++i) {
      result.push_back(line[(start_index + i) % n]);
    }
  } else {
    const double start_s = std::max(0.0, s + backward);
    const double end_s = std::min(total_length, s + forward);
    if (end_s - start_s < 1.0) {
      return {};
    }
    int start_index = 0;
    int end_index = 0;
    segs.GetXY(start_s, &x, &y, &start_index);
    segs.GetXY(end_s, &x, &y, &end_index);
    start_index =
        std::max(0, std::min(start_index, static_cast<int>(line.size()) - 1));
    end_index = std::max(
        start_index, std::min(end_index, static_cast<int>(line.size()) - 1));
    result.assign(line.begin() + start_index, line.begin() + end_index + 1);
  }

  if (result.size() < 2) {
    return {};
  }
  for (auto& p : result) {
    double px = p.x();
    double py = p.y();
    pnc::TransformLocalToVehicleCoord(ego.x, ego.y, ego.theta, &px, &py);
    p.set_x(px);
    p.set_y(py);
  }
  return result;
}

void SimPublisher::FitCubicCurve(
    const std::vector<pnc::Vec2d>& pts_vehicle,
    perception_em_msgs::msg::CubicCurve* curve) {
  if (pts_vehicle.size() < 4) {
    return;
  }
  std::vector<Eigen::Matrix<float, 2, 1>> xy_points(pts_vehicle.size());
  for (size_t i = 0; i < pts_vehicle.size(); ++i) {
    xy_points[i](0) = static_cast<float>(pts_vehicle[i].x());
    xy_points[i](1) = static_cast<float>(pts_vehicle[i].y());
  }

  Eigen::Matrix<float, 4, 1> coeff;
  if (!pnc::CurveMath::PolyFit(xy_points, 3, &coeff)) {
    AWARN << "cubic curve fit failed, points: " << pts_vehicle.size();
    return;
  }
  curve->set_c0(coeff(0));
  curve->set_c1(coeff(1));
  curve->set_c2(coeff(2));
  curve->set_c3(coeff(3));
  curve->set_start(pts_vehicle.front().x());
  curve->set_end(pts_vehicle.back().x());
}

void SimPublisher::PublishEmLanes(double now_sec, const EgoState& ego,
                                  const LaneSource& lane_source) {
  if (em_lanes_pub_ == nullptr) {
    return;
  }

  // 无图场景：只发帧头和定位。planning 那边参考线为空，只剩领航车虚拟线。
  // 不发整条消息的话下游会当成"输入丢了"，与真实的无车道线工况不是一回事。
  if (!config_.publish_em_lanes()) {
    auto msg = std::make_shared<perception_em_msgs::msg::EmLanes>();
    FillCommonHeader(now_sec, ++em_lanes_seq_, msg->mutable_common_header());
    msg->mutable_header()->set_frame_id("vehicle");
    msg->mutable_localize_state()->set_x(ego.x);
    msg->mutable_localize_state()->set_y(ego.y);
    msg->mutable_localize_state()->set_theta(ego.theta);
    msg->set_error_code(0);
    if (recorder_) recorder_("/perception/em/lanes", *msg);
    em_lanes_pub_->Publish(msg);
    return;
  }

  int lane_id = lane_source.GetNearestLaneId(ego.x, ego.y, ego.theta,
                                             last_ego_lane_id_);
  if (lane_id < 0) {
    AWARN << "ego not on any lane, skip em_lanes";
    return;
  }
  last_ego_lane_id_ = lane_id;

  // 从自车所在车道一路向右走到最右车道，再自右向左依次发布
  int current_id = lane_id;
  while (true) {
    const SimLane* lane = lane_source.GetLane(current_id);
    if (lane == nullptr || lane->right_id <= 0) {
      break;
    }
    current_id = lane->right_id;
  }

  auto msg = std::make_shared<perception_em_msgs::msg::EmLanes>();
  FillCommonHeader(now_sec, ++em_lanes_seq_, msg->mutable_common_header());
  msg->mutable_header()->set_frame_id("vehicle");
  msg->mutable_localize_state()->set_x(ego.x);
  msg->mutable_localize_state()->set_y(ego.y);
  msg->mutable_localize_state()->set_theta(ego.theta);
  msg->set_error_code(0);

  auto add_lane_mark = [&](int mark_id, const std::vector<pnc::Vec2d>& pts) {
    auto* lane_mark = msg->add_lane_mark();
    lane_mark->set_id(mark_id);
    lane_mark->set_type(kLineTypeSingleDashed);
    lane_mark->set_color(kColorWhite);
    lane_mark->set_quality(kQualityValid);
    lane_mark->set_quality_status(0);
    lane_mark->set_source_type(kSourceTypeHdmap);
    lane_mark->set_position(0);
    for (const auto& p : pts) {
      auto* pt = lane_mark->add_pts_vehicle_coord();
      pt->set_x(p.x());
      pt->set_y(p.y());
      pt->set_z(0.0);
    }
    FitCubicCurve(pts, lane_mark->mutable_curve_vehicle_coord());
    auto* section = lane_mark->add_linetype_sections();
    section->set_type(kLineTypeSingleDashed);
    section->set_start_point(lane_mark->curve_vehicle_coord().start());
    section->set_end_point(lane_mark->curve_vehicle_coord().end());
  };

  int lane_mark_id = 0;
  int lane_order = 1;
  while (true) {
    const SimLane* lane = lane_source.GetLane(current_id);
    if (lane == nullptr) {
      break;
    }

    // 走 GetContinuousLine 而不是 lane->xxx：OSM 路网的单条车道只有几十米，
    // 直接用原线的话自车前方车道线会在片段边界断掉
    const double view = config_.em_lanes_range().forward();
    const auto right_pts = ClipToVehicleCoord(
        lane_source.GetContinuousLine(lane->id, 0, view), ego, lane->is_loop);
    const auto center_pts = ClipToVehicleCoord(
        lane_source.GetContinuousLine(lane->id, 1, view), ego, lane->is_loop);
    if (right_pts.empty() || center_pts.empty()) {
      AWARN << "lane " << lane->id << " clipped to empty, skip em_lanes";
      return;
    }
    add_lane_mark(lane_mark_id, right_pts);
    // 最右车道右边界即道路右边界，参考线的 road width 依赖它
    if (lane_order == 1) {
      for (const auto& p : right_pts) {
        auto* pt = msg->add_right_road_boudary();
        pt->set_x(p.x());
        pt->set_y(p.y());
      }
    }

    auto* lane_info = msg->add_lane_info();
    lane_info->set_lane_id(lane_order);
    lane_info->set_leftline_id(lane_mark_id + 1);
    lane_info->set_rightline_id(lane_mark_id);
    for (const auto& p : center_pts) {
      auto* pt = lane_info->add_pts_center();
      pt->set_x(p.x());
      pt->set_y(p.y());
      pt->set_z(0.0);
    }
    FitCubicCurve(center_pts, lane_info->mutable_curve_center());
    lane_info->set_lane_type(0);
    lane_info->set_max_speed_limit(lane->max_speed_limit * 3.6);
    lane_info->set_min_speed_limit(lane->min_speed_limit * 3.6);
    lane_info->set_width(lane->width);
    lane_info->set_restricted_lane_type(0);
    lane_info->set_is_lane_ending(false);
    lane_info->set_lane_end_length(kLaneEndLengthInf);
    lane_info->set_lane_order(lane_order);

    if (lane->left_id <= 0) {
      const auto left_pts = ClipToVehicleCoord(
          lane_source.GetContinuousLine(lane->id, 2, view), ego, lane->is_loop);
      if (left_pts.empty()) {
        return;
      }
      add_lane_mark(lane_mark_id + 1, left_pts);
      // 最左车道左边界即道路左边界
      for (const auto& p : left_pts) {
        auto* pt = msg->add_left_road_boudary();
        pt->set_x(p.x());
        pt->set_y(p.y());
      }
      break;
    }
    current_id = lane->left_id;
    ++lane_mark_id;
    ++lane_order;
  }

  if (recorder_) recorder_("/perception/em/lanes", *msg);
  em_lanes_pub_->Publish(msg);
}

void SimPublisher::FillLocalizeOutput(
    double now_sec, std::uint64_t seq, double x, double y, double theta,
    double v, double a, double yaw_rate,
    localization_msgs::msg::LocalizeOutput* msg) const {
  FillCommonHeader(now_sec, seq, msg->mutable_common_header());
  msg->set_sequence(seq);
  msg->set_sys_time_us(static_cast<std::uint64_t>(now_sec * 1e6));
  msg->set_utc_time_sec(now_sec);
  msg->set_local_localize_state(kLocalStateTracking);
  msg->set_global_localize_state(kGlobalStateAllGood);

  auto* local = msg->mutable_local_localize_result();
  local->set_sequence(seq);
  local->set_sys_time_us(static_cast<std::uint64_t>(now_sec * 1e6));
  local->mutable_position()->set_x(x);
  local->mutable_position()->set_y(y);
  local->mutable_position()->set_z(0.0);
  // euler_ypr.x 即航向角，planning 的 heading 直接取该值
  local->mutable_euler_ypr()->set_x(theta);
  local->mutable_euler_ypr()->set_y(0.0);
  local->mutable_euler_ypr()->set_z(0.0);
  local->mutable_rotation()->set_qx(0.0);
  local->mutable_rotation()->set_qy(0.0);
  local->mutable_rotation()->set_qz(std::sin(0.5 * theta));
  local->mutable_rotation()->set_qw(std::cos(0.5 * theta));
  // 车身坐标系速度/加速度：纵向沿 x
  local->mutable_velocity_in_vehicle()->set_x(v);
  local->mutable_velocity_in_vehicle()->set_y(0.0);
  local->mutable_velocity_in_vehicle()->set_z(0.0);
  local->mutable_velocity()->set_x(v * std::cos(theta));
  local->mutable_velocity()->set_y(v * std::sin(theta));
  local->mutable_velocity()->set_z(0.0);
  local->mutable_linear_acceleration_in_vehicle()->set_x(a);
  local->mutable_linear_acceleration_in_vehicle()->set_y(0.0);
  local->mutable_linear_acceleration_in_vehicle()->set_z(0.0);
  local->mutable_angular_velocity_in_vehicle()->set_x(0.0);
  local->mutable_angular_velocity_in_vehicle()->set_y(0.0);
  local->mutable_angular_velocity_in_vehicle()->set_z(yaw_rate);

  // 全局定位与局部同源：mercator 直接复用 local，yaw 与 theta 差 pi/2
  auto* global_level =
      msg->mutable_global_localize_result()->mutable_global_level();
  global_level->set_mercator_x(x);
  global_level->set_mercator_y(y);
  global_level->set_mercator_z(0.0);
  global_level->set_yaw(pnc::NormalizeAngle(theta - M_PI_2));
}

void SimPublisher::PublishLocalization(double now_sec, const EgoState& ego) {
  if (localization_pub_ == nullptr) {
    return;
  }
  auto msg = std::make_shared<localization_msgs::msg::LocalizeOutput>();
  FillLocalizeOutput(now_sec, ++localization_seq_, ego.x, ego.y, ego.theta,
                     ego.v, ego.a, ego.v * ego.kappa, msg.get());
  if (recorder_) recorder_("/localization/output", *msg);
  localization_pub_->Publish(msg);
}

void SimPublisher::PublishChassis(double now_sec, const EgoState& ego,
                                  unsigned int leader_mode_req) {
  const std::uint64_t seq = ++chassis_seq_;

  if (chassis_pub_ != nullptr) {
    auto msg = std::make_shared<chassis_msgs::msg::ChassisInfo>();
    FillCommonHeader(now_sec, seq, msg->mutable_common_header());
    msg->set_isvalid(true);
    msg->set_speed(ego.v);
    msg->set_acceleration(ego.a);
    msg->set_steer_angle_isvalid(true);
    msg->set_steer_angle_actual(ego.front_wheel_angle * steer_ratio_);
    msg->set_steer_angle_command(ego.front_wheel_angle * steer_ratio_);
    msg->set_steer_angle_speed_isvalid(true);
    msg->set_gearbox_actual(kGearD);
    msg->set_gearbox_command(kGearD);
    // 轮扭矩闭环：上下限决定 WHEEL_TORQUE_OPTIMIZER 的 Clamp 区间，
    // motor_torque_actual 是上一拍生效的扭矩（观测器/卡尔曼要用）
    msg->set_motor_torque_vaild(true);
    msg->set_motor_torque_actual(ego.wheel_torque);
    msg->set_veh_max_drv_tq(config_.ego().veh_max_drv_tq());
    msg->set_veh_max_rgn_tq(config_.ego().veh_max_rgn_tq());
    msg->set_deceleration_actual(std::min(0.0, ego.a));
    msg->set_epb_status(0);
    msg->set_front_left_valid(true);
    msg->set_front_right_valid(true);
    msg->set_rear_left_valid(true);
    msg->set_rear_right_valid(true);
    msg->set_front_left_speed(ego.v);
    msg->set_front_right_speed(ego.v);
    msg->set_rear_left_speed(ego.v);
    msg->set_rear_right_speed(ego.v);
    if (recorder_) recorder_("/data_interface/chassis/chassis_info", *msg);
    chassis_pub_->Publish(msg);
  }

  if (vehicle_body_pub_ != nullptr) {
    auto msg = std::make_shared<chassis_msgs::msg::VehicleBodyInfo>();
    FillCommonHeader(now_sec, seq, msg->mutable_common_header());
    msg->set_vehicle_mass(vehicle_mass_);
    msg->set_vehicle_mass_kg(
        static_cast<std::uint32_t>(vehicle_mass_ * 1000.0));
    msg->set_is_trailer_jointed(ego.with_trailer);
    msg->set_hnp_work_status(config_.ego().hnp_work_status());
    msg->set_manual_emergency_brake(false);
    msg->set_leader_vehicle_mode_req(leader_mode_req);
    if (recorder_) recorder_("/data_interface/chassis/vehicle_body", *msg);
    vehicle_body_pub_->Publish(msg);
  }
}

namespace {
// AgentType → EmObstacle 的 type / sub_type
void FillObstacleType(AgentType type, perception_em_msgs::msg::EmObstacle* obs) {
  using EmObstacle = perception_em_msgs::msg::EmObstacle;
  switch (type) {
    case AgentType::CAR:
      obs->set_type(EmObstacle::VEHICLE);
      obs->set_sub_type(EmObstacle::ST_CAR);
      break;
    case AgentType::TRUCK:
      obs->set_type(EmObstacle::VEHICLE);
      obs->set_sub_type(EmObstacle::ST_FREIGHT_HAULER);
      break;
    case AgentType::PEDESTRIAN:
      obs->set_type(EmObstacle::PEDESTRIAN);
      obs->set_sub_type(EmObstacle::ST_PEDESTRIAN);
      break;
    case AgentType::BICYCLE:
      obs->set_type(EmObstacle::BICYCLE);
      obs->set_sub_type(EmObstacle::ST_MOTORCYCLE);
      break;
    case AgentType::STATIC:
      obs->set_type(EmObstacle::UNKNOWN_UNMOVABLE);
      obs->set_sub_type(EmObstacle::ST_UNKNOWN);
      break;
    default:
      obs->set_type(EmObstacle::UNKNOWN);
      obs->set_sub_type(EmObstacle::ST_UNKNOWN);
  }
}

// planning 侧 ManeuverType（obstacle.h）：1=STATIONARY 2=MOVING
// 3=LEFT_CHANGE 4=STRAIGHT 5=RIGHT_CHANGE
std::uint32_t LeadManeuverType(const Agent& lead) {
  if (lead.lane_change_direction > 0) return 3;
  if (lead.lane_change_direction < 0) return 5;
  if (lead.v < 1e-3) return 1;
  return 4;
}
}  // namespace

void SimPublisher::PublishPrediction(double now_sec, const EgoState& ego,
                                     const std::map<int, Agent>& agents,
                                     const perception_em_msgs::msg::PredictionObstacles* scripted) {
  if (prediction_pub_ == nullptr) {
    return;
  }
  auto msg = std::make_shared<perception_em_msgs::msg::PredictionObstacles>();
  FillCommonHeader(now_sec, ++prediction_seq_, msg->mutable_common_header());
  msg->mutable_local_localize_state()->set_x(ego.x);
  msg->mutable_local_localize_state()->set_y(ego.y);
  msg->mutable_local_localize_state()->set_theta(ego.theta);
  msg->mutable_global_localize_state()->set_x(ego.x);
  msg->mutable_global_localize_state()->set_y(ego.y);
  msg->mutable_global_localize_state()->set_theta(ego.theta);

  // 同一批障碍物还要以 EmObstacles 发一份：debug_tool 的可视化、safety 都取这个
  auto em_msg = std::make_shared<perception_em_msgs::msg::EmObstacles>();
  FillCommonHeader(now_sec, prediction_seq_, em_msg->mutable_common_header());
  em_msg->mutable_localize_state()->set_x(ego.x);
  em_msg->mutable_localize_state()->set_y(ego.y);
  em_msg->mutable_localize_state()->set_theta(ego.theta);

  // 每类取自车前方最近的一个，填进 safety 的固定槽位。
  // 存副本而不是指向 em_msg 的指针：后面还要继续 add_em_obstacle()，
  // repeated 字段重分配会让指针悬垂。
  perception_em_msgs::msg::EmObstacle nearest[3];
  bool has_nearest[3] = {false, false, false};
  double nearest_x[3] = {0.0, 0.0, 0.0};

  for (const auto& entry : agents) {
    const Agent& agent = entry.second;
    // 障碍物状态是 local 坐标，感知输出是车身坐标系
    double px = agent.x;
    double py = agent.y;
    double ptheta = agent.theta;
    pnc::TransformLocalToVehicleCoord(ego.x, ego.y, ego.theta, &px, &py,
                                      &ptheta);

    // 超出感知作用距离就当没看见。领航车例外：它走 V2V，
    // IsLeadVehicleLegal 允许到 max(220, v*12) m，按感知距离裁会让编队断开。
    if (!agent.is_lead) {
      const double limit = px >= 0.0 ? range_.forward() : range_.backward();
      if (std::hypot(px, py) > limit) {
        continue;
      }
    }

    // obs 先建进 EmObstacles（debug_tool 可视化 / safety 都取这份，领航车也保留在这）。
    auto* obs = em_msg->add_em_obstacle();
    obs->set_timestamp(now_sec);
    obs->set_id(agent.id);
    obs->set_tracking_time(now_sec - agent.spawn_time_sec);
    // 1 = 主功能目标。planning 的 IsValidPerceptionObstacle 只认这个值，
    // 不填（默认 0）整条障碍物会被判无效丢掉。
    obs->set_is_debug_obstacle(1);

    obs->mutable_position()->set_x(px);
    obs->mutable_position()->set_y(py);
    obs->mutable_position()->set_z(0.0);
    obs->mutable_velocity()->set_x(agent.v * std::cos(ptheta));
    obs->mutable_velocity()->set_y(agent.v * std::sin(ptheta));
    obs->mutable_velocity()->set_z(0.0);
    obs->mutable_acceleration()->set_x(agent.a * std::cos(ptheta));
    obs->mutable_acceleration()->set_y(agent.a * std::sin(ptheta));
    obs->mutable_acceleration()->set_z(0.0);
    obs->set_theta(ptheta);
    obs->set_length(agent.length);
    obs->set_width(agent.width);
    obs->set_height(agent.height);
    FillObstacleType(agent.type, obs);
    // 不发车道线时障碍物也不该带车道归属，真实无图工况就是没有。
    if (config_.publish_em_lanes() && agent.lane_id > 0) {
      obs->add_lane_ids(agent.lane_id);
    }

    const pnc::Box2d box({px, py}, ptheta, agent.length, agent.width);
    for (const auto& corner : box.corners()) {
      auto* pt = obs->add_polygon_point();
      pt->set_x(corner.x());
      pt->set_y(corner.y());
      pt->set_z(0.0);
    }

    const int slot = SafetySlotOf(agent.type);
    if (slot >= 0 && px > 0.0 && std::fabs(py) <= kSafetyLateralRange &&
        (!has_nearest[slot] || px < nearest_x[slot])) {
      has_nearest[slot] = true;
      nearest_x[slot] = px;
      nearest[slot].CopyFrom(*obs);
    }

    // 领航车只经 PredictionLeadVehicles 下发，绝不进通用 PredictionObstacles：
    // 否则 planning 的 CreateObstacles(predictions) 会在 obstacles_ 里多出一份
    // is_lead_vehicle=false 的重复领航车（真正的领航车走 LeadVehicle::Instance()）。
    if (!agent.is_lead) {
      auto* po = msg->add_prediction_obstacle();
      po->mutable_perception_obstacle()->CopyFrom(*obs);

      auto* pred_traj = po->add_prediction_trajectory();
      pred_traj->set_probability(1.0);
      for (const auto& tp : agent.trajectory) {
        double tx = tp.x;
        double ty = tp.y;
        double ttheta = tp.theta;
        pnc::TransformLocalToVehicleCoord(ego.x, ego.y, ego.theta, &tx, &ty,
                                          &ttheta);
        auto* point = pred_traj->add_trajectory();
        point->mutable_path_point()->set_x(tx);
        point->mutable_path_point()->set_y(ty);
        point->mutable_path_point()->set_z(0.0);
        point->mutable_path_point()->set_theta(ttheta);
        point->mutable_path_point()->set_kappa(tp.kappa);
        point->mutable_path_point()->set_s(tp.s);
        point->set_v(tp.v);
        point->set_a(0.0);
        point->set_relative_time(tp.t);
      }

      po->set_is_static(agent.v < 1e-3);
      po->set_is_caution(false);
    }
  }

  // 与普通合成目标由同一个发布者发出，避免多发布者交替覆盖 Planning 输入。
  if (scripted != nullptr) {
    for (const auto& item : scripted->prediction_obstacle()) {
      auto* prediction = msg->add_prediction_obstacle();
      prediction->CopyFrom(item);
      prediction->mutable_perception_obstacle()->set_timestamp(now_sec);
      auto* obs = em_msg->add_em_obstacle();
      obs->CopyFrom(item.perception_obstacle());
      obs->set_timestamp(now_sec);
      using EmObstacle = perception_em_msgs::msg::EmObstacle;
      const int slot = obs->type() == EmObstacle::VEHICLE ? 0
          : (obs->type() == EmObstacle::PEDESTRIAN || obs->type() == EmObstacle::BICYCLE ? 1 : 2);
      const double px = obs->position().x(), py = obs->position().y();
      if (px > 0.0 && std::fabs(py) <= kSafetyLateralRange &&
          (!has_nearest[slot] || px < nearest_x[slot])) {
        has_nearest[slot] = true;
        nearest_x[slot] = px;
        nearest[slot].CopyFrom(*obs);
      }
    }
  }
  if (recorder_) recorder_("/perception/em/prediction", *msg);
  prediction_pub_->Publish(msg);
  if (em_obstacles_pub_ != nullptr) {
    if (recorder_) recorder_("/perception/em/obstacles", *em_msg);
    em_obstacles_pub_->Publish(em_msg);
  }
  if (safety_obstacles_pub_ != nullptr) {
    auto safety_msg = std::make_shared<perception_em_msgs::msg::EmObstacles>();
    safety_msg->mutable_common_header()->CopyFrom(em_msg->common_header());
    safety_msg->mutable_localize_state()->CopyFrom(em_msg->localize_state());
    // 恒发 6 条：每类的最近目标 FCW / AEB 各占一个槽位，没有就留 id=0 的空槽
    for (int i = 0; i < kSafetySlotCount; ++i) {
      auto* slot = safety_msg->add_em_obstacle();
      if (has_nearest[i / 2]) {
        slot->CopyFrom(nearest[i / 2]);
      }
    }
    if (recorder_) recorder_("/perception/em/safety_related_obstacles", *safety_msg);
    safety_obstacles_pub_->Publish(safety_msg);
  }
}

// ---------------------------------------------------------------------------
// 编队
//
// planning 消费链（读 lead_vehicle.cc / pattern_fsm.cc 得出，改动前务必对照）：
//   1. platoon_state.vehicle_pos != 0，否则 planning.cc 直接 reset 领航车
//   2. lead_vehicle.id == 99990 + vehicle_pos - 1，否则 ChooseLeadVehicle 找不到
//   3. position / velocity / 预测轨迹都是**车身坐标系**，基准位姿取
//      PredictionLeadVehicles.local_localize_state（即自车 local 位姿）
//   4. IsLeadVehicleLegal 要求 7 < 车距 < max(220, v_ego*12) 且领航车在自车前方
// ---------------------------------------------------------------------------

void SimPublisher::PublishLeadVehicles(double now_sec, const EgoState& ego,
                                       const Agent* lead,
                                       const PlatoonRuntime& platoon) {
  if (lead_vehicles_pub_ == nullptr) {
    return;
  }
  auto msg = std::make_shared<perception_em_msgs::msg::PredictionLeadVehicles>();
  FillCommonHeader(now_sec, ++lead_vehicles_seq_, msg->mutable_common_header());
  // 自车位姿：领航车的车身坐标全靠它还原回 local
  msg->mutable_local_localize_state()->set_x(ego.x);
  msg->mutable_local_localize_state()->set_y(ego.y);
  msg->mutable_local_localize_state()->set_theta(ego.theta);
  msg->mutable_global_localize_state()->set_x(ego.x);
  msg->mutable_global_localize_state()->set_y(ego.y);
  msg->mutable_global_localize_state()->set_theta(ego.theta);

  if (lead == nullptr) {
    // 空列表：planning 侧 ChooseLeadVehicle 失败 → reset，退回 autonomy
    if (recorder_) recorder_("/perception/em/predictionleadervehicle", *msg);
    lead_vehicles_pub_->Publish(msg);
    return;
  }

  const bool towing = config_.lead_vehicle().with_trailer();
  auto* conf = msg->mutable_pred_hmi_veh_conf();
  conf->set_towing(towing ? 1 : 2);
  conf->set_weight(lead->weight_ton);
  conf->set_vehicle_id(lead->vehicle_id);

  auto* lv = msg->add_prediction_lead_vehicle();
  lv->set_id(platoon.lead_vehicle_id());
  lv->mutable_global_localize_state()->set_x(lead->x);
  lv->mutable_global_localize_state()->set_y(lead->y);
  lv->mutable_global_localize_state()->set_theta(lead->theta);
  lv->mutable_local_localize_state()->set_x(lead->x);
  lv->mutable_local_localize_state()->set_y(lead->y);
  lv->mutable_local_localize_state()->set_theta(lead->theta);
  lv->mutable_pred_v2v_hmi_veh_conf()->CopyFrom(*conf);
  lv->set_tralier_valid(towing);
  lv->set_tralier_angle(0.0);

  auto* chassis = lv->mutable_chassis_info();
  FillCommonHeader(now_sec, lead_vehicles_seq_, chassis->mutable_common_header());
  chassis->set_isvalid(true);
  chassis->set_speed(lead->v);
  chassis->set_acceleration(lead->a);
  chassis->set_steer_angle_isvalid(true);
  chassis->set_steer_angle_actual(0.0);

  auto* body = lv->mutable_veh_body_info();
  FillCommonHeader(now_sec, lead_vehicles_seq_, body->mutable_common_header());
  body->set_is_trailer_jointed(towing);
  // 转向灯是 planning 判断领航车变道的依据（lead_vehicle.cc UpdateInfo）
  body->mutable_light_info()->set_left_turnlight_status(
      lead->lane_change_direction > 0);
  body->mutable_light_info()->set_right_turnlight_status(
      lead->lane_change_direction < 0);
  // 同一个值也放进领航车的车身信息，保持整条线上自洽；真正驱动 planning 的是
  // 自车 /data_interface/chassis/vehicle_body 那一路（见 PublishChassis）
  body->set_leader_vehicle_mode_req(platoon.leader_vehicle_mode_req);

  // 领航车位姿 → 车身坐标系
  double px = lead->x;
  double py = lead->y;
  double ptheta = lead->theta;
  pnc::TransformLocalToVehicleCoord(ego.x, ego.y, ego.theta, &px, &py, &ptheta);

  auto* po = lv->mutable_prediction_obstacle();
  auto* obs = po->mutable_perception_obstacle();
  obs->set_timestamp(now_sec);
  obs->set_id(platoon.lead_vehicle_id());
  obs->set_tracking_time(now_sec - lead->spawn_time_sec);
  // 1 = 主功能目标。planning 的 IsValidPerceptionObstacle 只认这个值，
  // 不填（默认 0）整条障碍物会被判无效丢掉。
  obs->set_is_debug_obstacle(1);

  obs->mutable_position()->set_x(px);
  obs->mutable_position()->set_y(py);
  obs->mutable_position()->set_z(0.0);
  obs->mutable_velocity()->set_x(lead->v * std::cos(ptheta));
  obs->mutable_velocity()->set_y(lead->v * std::sin(ptheta));
  obs->mutable_velocity()->set_z(0.0);
  obs->mutable_acceleration()->set_x(lead->a * std::cos(ptheta));
  obs->mutable_acceleration()->set_y(lead->a * std::sin(ptheta));
  obs->mutable_acceleration()->set_z(0.0);
  obs->set_theta(ptheta);
  obs->set_length(lead->length);
  obs->set_width(lead->width);
  obs->set_height(lead->height);
  FillObstacleType(lead->type, obs);
  // 领航车加速度走这个字段：enable_direct_use_v2v_acceleration 默认 false，
  // planning 取的是 v2v_chassis_acceleration 而不是 v2v 定位里的加速度
  obs->set_v2v_chassis_acceleration(lead->a);
  obs->set_message_source(config_.lead_vehicle().message_source());
  if (config_.publish_em_lanes() && lead->lane_id > 0) {
    obs->add_lane_ids(lead->lane_id);
  }
  const pnc::Box2d box({px, py}, ptheta, lead->length, lead->width);
  for (const auto& corner : box.corners()) {
    auto* pt = obs->add_polygon_point();
    pt->set_x(corner.x());
    pt->set_y(corner.y());
    pt->set_z(0.0);
  }

  auto* pred_traj = po->add_prediction_trajectory();
  pred_traj->set_probability(1.0);
  pred_traj->set_maneuver_type(LeadManeuverType(*lead));
  for (const auto& tp : lead->trajectory) {
    double tx = tp.x;
    double ty = tp.y;
    double ttheta = tp.theta;
    pnc::TransformLocalToVehicleCoord(ego.x, ego.y, ego.theta, &tx, &ty,
                                      &ttheta);
    auto* point = pred_traj->add_trajectory();
    point->mutable_path_point()->set_x(tx);
    point->mutable_path_point()->set_y(ty);
    point->mutable_path_point()->set_z(0.0);
    point->mutable_path_point()->set_theta(ttheta);
    point->mutable_path_point()->set_kappa(tp.kappa);
    point->mutable_path_point()->set_s(tp.s);
    point->set_v(tp.v);
    point->set_a(0.0);
    point->set_relative_time(tp.t);
  }
  po->set_is_static(lead->v < 1e-3);
  po->set_is_caution(true);

  if (recorder_) recorder_("/perception/em/predictionleadervehicle", *msg);
  lead_vehicles_pub_->Publish(msg);
}

void SimPublisher::PublishPlatoonState(double now_sec, const EgoState& ego,
                                       const Agent* lead,
                                       const PlatoonRuntime& platoon) {
  if (platoon_state_pub_ == nullptr) {
    return;
  }
  auto msg = std::make_shared<platoon_control_msgs::msg::PlatoonState>();
  FillCommonHeader(now_sec, ++platoon_state_seq_, msg->mutable_common_header());
  msg->set_target_speed(platoon.target_speed_kph);
  msg->set_target_time_headway(platoon.target_time_headway);
  msg->set_platoon_size(lead != nullptr ? 2 : 1);

  auto* self = msg->mutable_self_state();
  self->set_psm_state(platoon.state);
  self->set_vehicle_pos(platoon.vehicle_pos);
  self->set_vehicle_id(platoon.vehicle_id);
  self->set_vehicle_speed(ego.v * 3.6);
  self->set_is_towing(ego.with_trailer ? 1 : 2);
  self->set_vehicle_weight(platoon.vehicle_weight_ton);
  self->set_vehicle_length(platoon.vehicle_length);
  if (lead != nullptr) {
    const double gap = std::hypot(lead->x - ego.x, lead->y - ego.y);
    self->set_follow_distance(gap);
    self->set_time_headway(ego.v > 0.1 ? gap / ego.v : 0.0);
  }

  if (recorder_) recorder_("/psc/state_output", *msg);
  platoon_state_pub_->Publish(msg);
}

void SimPublisher::PublishV2vLocalization(double now_sec, const Agent* lead) {
  if (v2v_localization_pub_ == nullptr || lead == nullptr) {
    return;
  }
  auto msg = std::make_shared<localization_msgs::msg::LocalizeOutput>();
  FillLocalizeOutput(now_sec, ++v2v_localization_seq_, lead->x, lead->y,
                     lead->theta, lead->v, lead->a, 0.0, msg.get());
  if (recorder_) recorder_("/v2v/localization/output", *msg);
  v2v_localization_pub_->Publish(msg);
}

void SimPublisher::PublishOccObstacles(
    double now_sec, const EgoState& ego,
    const std::vector<OccPolygon>& polygons) {
  if (occ_pub_ == nullptr) {
    return;
  }
  auto msg = std::make_shared<perception_em_msgs::msg::OccObstacles>();
  FillCommonHeader(now_sec, ++occ_seq_, msg->mutable_common_header());
  // 多边形点是相对这个位姿的车身坐标
  msg->mutable_localize_state()->set_x(ego.x);
  msg->mutable_localize_state()->set_y(ego.y);
  msg->mutable_localize_state()->set_theta(ego.theta);
  msg->set_error_code(0);

  for (const auto& poly : polygons) {
    // 少于 3 个点的多边形消费侧会直接跳过，别发出去占位
    if (poly.points.size() < 3) {
      continue;
    }
    auto* occ = msg->add_occ_obstacles();
    occ->set_timestamp(now_sec);
    occ->set_id(static_cast<std::uint32_t>(poly.id));
    occ->set_tracking_time(1.0);
    occ->set_fusion_state(0);
    occ->set_platoon_veh_order(-1);
    occ->mutable_velocity()->set_x(0.0);
    occ->mutable_velocity()->set_y(0.0);
    occ->mutable_velocity()->set_z(0.0);
    occ->mutable_acceleration()->set_x(0.0);
    occ->mutable_acceleration()->set_y(0.0);
    occ->mutable_acceleration()->set_z(0.0);
    for (const auto& p : poly.points) {
      double px = p.x();
      double py = p.y();
      pnc::TransformLocalToVehicleCoord(ego.x, ego.y, ego.theta, &px, &py);
      auto* pt = occ->add_occ_points();
      pt->set_x(px);
      pt->set_y(py);
    }
  }
  if (recorder_) recorder_("/perception/em/occ_polygons", *msg);
  occ_pub_->Publish(msg);
}

void SimPublisher::PublishPlaceholders(double now_sec) {
  const std::uint64_t seq = ++placeholder_seq_;

  if (routing_pub_ != nullptr) {
    auto msg = std::make_shared<routing_msgs::msg::RoutingInfo>();
    FillCommonHeader(now_sec, seq, msg->mutable_common_header());
    if (recorder_) recorder_("/map/routing", *msg);
    routing_pub_->Publish(msg);
  }
  if (trailer_pub_ != nullptr) {
    auto msg = std::make_shared<perception_em_msgs::msg::TrailerDetection>();
    FillCommonHeader(now_sec, seq, msg->mutable_common_header());
    if (recorder_) recorder_("/perception/em/inner/lidar_trailer_detection", *msg);
    trailer_pub_->Publish(msg);
  }
  if (tlr_pub_ != nullptr) {
    auto msg = std::make_shared<perception_nn_msgs::msg::Objects>();
    FillCommonHeader(now_sec, seq, msg->mutable_common_header());
    if (recorder_) recorder_("/perception/nn/tlr", *msg);
    tlr_pub_->Publish(msg);
  }
  if (toll_access_pub_ != nullptr) {
    auto msg = std::make_shared<perception_nn_msgs::msg::TollAccess>();
    FillCommonHeader(now_sec, seq, msg->mutable_common_header());
    if (recorder_) recorder_("/perception/nn/tan", *msg);
    toll_access_pub_->Publish(msg);
  }
}

}  // namespace simulator
}  // namespace deepway
