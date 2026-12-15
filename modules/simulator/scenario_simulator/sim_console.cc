/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *
 * ScenarioSimulator 的网页控制台部分：HTTP 路由、世界状态序列化、命令执行。
 *****************************************************************************/

#include <google/protobuf/util/json_util.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/coordinate.h"
#include "pattern.pb.h"
#include "planning.pb.h"
#include "scenario_config.pb.h"
#include "scenario_simulator.h"
#include "stage_config.pb.h"

namespace deepway {
namespace simulator {

namespace {
// 地图折线的抽稀间隔，原始 1m 采样对网页绘制是浪费
constexpr int kMapPointStride = 5;
// 障碍物预测轨迹 0.1s 一个点，画图取 0.5s 一个足够
constexpr int kPredictionStride = 5;
// 规划轨迹点是 state 里最大的一块，抽稀后画出来看不出差别
constexpr int kPlanningStride = 3;

// 枚举值 → 名字，越界时回落成数字，避免 protobuf 的 _Name() 对未知值报错
template <typename EnumT, typename NameFn>
std::string EnumName(NameFn name_fn, bool (*is_valid)(int), int value) {
  if (is_valid(value)) {
    return name_fn(static_cast<EnumT>(value));
  }
  return std::to_string(value);
}

const char* TurnSignalName(int value) {
  switch (value) {
    case 1:  return "LEFT";
    case 2:  return "RIGHT";
    case 3:  return "HAZARD";
    default: return "NONE";
  }
}

const char* DecisionTypeName(int value) {
  switch (value) {
    case 0:  return "IGNORE";
    case 1:  return "STOP";
    case 2:  return "FOLLOW";
    case 3:  return "YIELD";
    case 4:  return "OVERTAKE";
    case 5:  return "NUDGE";
    default: return "UNKNOWN";
  }
}

const char* LaneChangeName(int value) {
  switch (value) {
    case 1:  return "LANE_CHANGE_PREPARE";
    case 2:  return "LANE_CHANGE";
    default: return "LANE_FOLLOW";
  }
}

const char* LaneBorrowName(int value) {
  switch (value) {
    case 1:  return "LEFT_BORROW";
    case 2:  return "RIGHT_BORROW";
    default: return "NONE";
  }
}

std::string ToJson(const google::protobuf::Message& message) {
  std::string json;
  google::protobuf::util::JsonPrintOptions options;
  options.always_print_primitive_fields = true;
  options.preserve_proto_field_names = true;
  google::protobuf::util::MessageToJsonString(message, &json, options);
  return json;
}

void FillPolyline(int id, int lane_order, const char* kind,
                  const std::vector<pnc::Vec2d>& points, SimMap* map) {
  auto* line = map->add_line();
  line->set_id(id);
  line->set_lane_order(lane_order);
  line->set_kind(kind);
  for (size_t i = 0; i < points.size(); i += kMapPointStride) {
    auto* pt = line->add_point();
    pt->set_x(points[i].x());
    pt->set_y(points[i].y());
  }
  // 保证末点不丢
  if (!points.empty() && (points.size() - 1) % kMapPointStride != 0) {
    auto* pt = line->add_point();
    pt->set_x(points.back().x());
    pt->set_y(points.back().y());
  }
}
}  // namespace

bool ScenarioSimulator::StartHttpServer() {
  const auto& truck = pnc::TruckConfigProvider::GetConfig();
  tractor_length_ = truck.tractor_config().length();
  tractor_width_ = truck.tractor_config().width();
  tractor_rear_to_back_ = truck.tractor_config().back_overhang_length();
  trailer_length_ = truck.trailer_config().length();
  trailer_width_ = truck.trailer_config().width();

  std::string web_root = scenario_.web_root();
  if (web_root.empty()) {
    web_root = _node->config() + "/simulator/web";
  }
  const int port = scenario_.http_port();
  if (port <= 0) {
    AINFO << "http console disabled (http_port <= 0)";
    return true;
  }
  return http_server_.Start(
      port, web_root,
      [this](const HttpRequest& request, HttpResponse* response) {
        return this->OnHttpRequest(request, response);
      });
}

bool ScenarioSimulator::OnHttpRequest(const HttpRequest& request,
                                      HttpResponse* response) {
  if (OnVirtualSceneRequest(request, response)) {
    return true;
  }
  if (request.path == "/api/map" && request.method == "GET") {
    SimMap map;
    BuildMap(&map);
    response->body = ToJson(map);
    return true;
  }

  if (request.path == "/api/state" && request.method == "GET") {
    SimWorldState state;
    BuildState(&state);
    response->body = ToJson(state);
    return true;
  }

  if (request.path == "/api/cmd" && request.method == "POST") {
    SimCommand command;
    SimCommandResponse result;
    const auto status =
        google::protobuf::util::JsonStringToMessage(request.body, &command);
    if (!status.ok()) {
      result.set_ok(false);
      result.set_message("bad command json");
    } else {
      ApplyCommand(command, &result);
    }
    response->body = ToJson(result);
    return true;
  }

  return false;
}

void ScenarioSimulator::BuildMap(SimMap* map) const {
  if (lane_source_ == nullptr) {
    return;
  }
  const auto& lanes = lane_source_->lanes();
  map->set_lane_num(static_cast<int>(lanes.size()));
  if (!lanes.empty()) {
    map->set_lane_width(lanes.front().width);
  }
  for (const auto& lane : lanes) {
    FillPolyline(lane.id, lane.lane_order, "center", lane.center_line, map);
    FillPolyline(lane.id, lane.lane_order, "right", lane.right_boundary, map);
    // 只有最左车道额外画左边界，其余与右邻车道的右边界重合
    if (lane.left_id <= 0) {
      FillPolyline(lane.id, lane.lane_order, "left", lane.left_boundary, map);
    }
  }
}

void ScenarioSimulator::BuildState(SimWorldState* state) const {
  const double now = pnc::Time::NowInSeconds();
  state->set_timestamp_sec(now);

  EgoState ego;
  std::map<int, Agent> agents;
  PlatoonRuntime platoon;
  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    ego = ego_;
    agents = agents_.agents();
    // 引擎输出位于该帧自车系；用输出自带锚点转回 local，不能用稍后的自车位姿。
    const auto& anchor = library_tick_.prediction.localization_pose();
    const double c = std::cos(anchor.theta()), s = std::sin(anchor.theta());
    std::map<int, bool> trigger_waiting;
    if (library_engine_) {
      for (const auto& status : library_engine_->TriggerStatus()) {
        trigger_waiting[status.id] = status.waiting;
      }
    }
    for (const auto& event : scene_events_) {
      *state->add_scene_event() = event;
    }
    for (const auto& item : library_tick_.prediction.prediction_obstacle()) {
      const auto& obs = item.perception_obstacle();
      auto* box = state->add_obstacle();
      box->set_id(obs.id());
      box->set_type("scripted");
      box->set_x(anchor.x() + c * obs.position().x() - s * obs.position().y());
      box->set_y(anchor.y() + s * obs.position().x() + c * obs.position().y());
      box->set_theta(anchor.theta() + obs.heading());
      box->set_length(obs.length());
      box->set_width(obs.width());
      box->set_v(std::hypot(obs.velocity().x(), obs.velocity().y()));
      box->set_a(std::hypot(obs.acceleration().x(), obs.acceleration().y()));
      box->set_target_speed(box->v());
      box->set_path_type("library");
      // 运行时 id 加了 1000000，状态查询用原始 id
      const auto trig = trigger_waiting.find(obs.id() - 1000000);
      if (trig != trigger_waiting.end()) {
        box->set_trigger_state(trig->second ? "waiting" : "running");
      }
      for (const auto& traj : item.prediction_trajectory()) {
        for (const auto& sample : traj.trajectory().trajectory_point()) {
          auto* pt = box->add_prediction_point();
          const auto& pos = sample.path_point();
          pt->set_x(anchor.x() + c * pos.x() - s * pos.y());
          pt->set_y(anchor.y() + s * pos.x() + c * pos.y());
        }
      }
    }
    platoon = platoon_;
    state->set_elapsed_sec(sim_elapsed_sec_);
    state->set_paused(paused_);
    state->set_traffic_density(agents_.traffic_config().enable()
                                   ? agents_.traffic_config().density_per_km()
                                   : 0.0);
    state->set_traffic_count(agents_.traffic_count());
    state->set_traffic_speed(agents_.traffic_config().speed_mean());
  }

  auto* ego_box = state->mutable_ego();
  ego_box->set_id(0);
  ego_box->set_type("ego");
  // 后轴中心 → 车体几何中心
  const double ego_center_offset = 0.5 * tractor_length_ - tractor_rear_to_back_;
  ego_box->set_x(ego.x + ego_center_offset * std::cos(ego.theta));
  ego_box->set_y(ego.y + ego_center_offset * std::sin(ego.theta));
  ego_box->set_theta(ego.theta);
  ego_box->set_length(tractor_length_);
  ego_box->set_width(tractor_width_);
  ego_box->set_v(ego.v);
  ego_box->set_a(ego.a);

  if (ego.with_trailer) {
    auto* trailer = state->mutable_trailer();
    trailer->set_id(-1);
    trailer->set_type("trailer");
    const double trailer_center_offset = 0.5 * trailer_length_;
    trailer->set_x(ego.trailer_x +
                   trailer_center_offset * std::cos(ego.trailer_theta));
    trailer->set_y(ego.trailer_y +
                   trailer_center_offset * std::sin(ego.trailer_theta));
    trailer->set_theta(ego.trailer_theta);
    trailer->set_length(trailer_length_);
    trailer->set_width(trailer_width_);
  }

  for (const auto& entry : agents) {
    const Agent& agent = entry.second;
    auto* box = state->add_obstacle();
    box->set_id(agent.id);
    box->set_type(AgentTypeName(agent.type));
    box->set_x(agent.x);
    box->set_y(agent.y);
    box->set_theta(agent.theta);
    box->set_length(agent.length);
    box->set_width(agent.width);
    box->set_v(agent.v);
    box->set_a(agent.a);
    box->set_lane_id(agent.lane_id);
    box->set_target_lane_id(agent.target_lane_id);
    box->set_target_speed(agent.target_speed);
    box->set_path_type(agent.path_type == AgentPathType::LINE ? "line"
                                                              : "lane");
    box->set_is_lead(agent.is_lead);
    box->set_lane_offset(agent.lane_offset > 0.0 ? 1
                       : (agent.lane_offset < 0.0 ? -1 : 0));
    for (size_t i = 0; i < agent.trajectory.size(); i += kPredictionStride) {
      auto* pt = box->add_prediction_point();
      pt->set_x(agent.trajectory[i].x);
      pt->set_y(agent.trajectory[i].y);
    }
  }

  const Agent* lead = nullptr;
  for (const auto& entry : agents) {
    if (entry.second.is_lead) {
      lead = &entry.second;
      break;
    }
  }
  state->set_lead_id(lead != nullptr ? lead->id : 0);
  state->set_platoon_active(lead != nullptr);
  state->set_platoon_state(platoon.state);
  state->set_platoon_target_speed_kph(platoon.target_speed_kph);
  state->set_leader_vehicle_mode_req(platoon.leader_vehicle_mode_req);
  state->set_platoon_info(BuildPlatoonInfo(ego, lead, platoon));

  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    for (const auto& entry : occ_polygons_) {
      auto* poly = state->add_occ_polygon();
      poly->set_id(entry.second.id);
      for (const auto& p : entry.second.points) {
        auto* pt = poly->add_point();
        pt->set_x(p.x());
        pt->set_y(p.y());
      }
    }
  }

  state->set_chassis_info(BuildChassisInfo(ego));

  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    state->set_control_valid(control_input_.valid);
    const auto& traj = planning_trajectory_.points;
    for (size_t i = 0; i < traj.size(); i += kPlanningStride) {
      auto* pt = state->add_planning_point();
      pt->set_x(traj[i].x);
      pt->set_y(traj[i].y);
      pt->set_v(traj[i].v);
    }
    if (!traj.empty() && (traj.size() - 1) % kPlanningStride != 0) {
      auto* pt = state->add_planning_point();
      pt->set_x(traj.back().x);
      pt->set_y(traj.back().y);
      pt->set_v(traj.back().v);
    }
    state->set_planning_info(BuildPlanningInfoLocked());
    state->set_control_info(BuildControlInfoLocked());
    state->set_safety_info(BuildSafetyInfoLocked());
    state->set_safety_monitor_info(BuildSafetyMonitorInfoLocked());
  }

  const char* mode = "kinematics";
  if (dynamics_.control_mode() == ControlMode::PERFECT) {
    mode = "perfect";
  } else if (dynamics_.control_mode() == ControlMode::TORQUE) {
    mode = "torque";
  }
  state->set_status(scenario_.name() + " / " + mode);
}

std::string ScenarioSimulator::BuildPlanningInfoLocked() const {
  if (!has_planning_) {
    return "等待 /pnc/planning …（是否忘了加 -p ?）";
  }
  const auto& p = last_planning_;
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(2);

  ss << "pattern    "
     << EnumName<planning::PatternType>(planning::PatternType_Name,
                                        planning::PatternType_IsValid,
                                        p.pattern_type()) << "\n";
  ss << "scenario   "
     << EnumName<pnc::ScenarioType>(pnc::ScenarioType_Name,
                                    pnc::ScenarioType_IsValid,
                                    p.scenario_type()) << "\n";
  ss << "stage      "
     << EnumName<pnc::StageType>(pnc::StageType_Name, pnc::StageType_IsValid,
                                 p.stage_type()) << "\n";
  ss << "traj_type  "
     << EnumName<planning::ADCTrajectory_TrajectoryType>(
            planning::ADCTrajectory_TrajectoryType_Name,
            planning::ADCTrajectory_TrajectoryType_IsValid,
            p.trajectory_type())
     << (p.estop().is_estop() ? "   [ESTOP]" : "") << "\n";
  ss << "lane       " << p.lane_id() << " → " << p.target_lane_id()
     << "   " << LaneChangeName(p.lane_change_status().status())
     << "  path_id " << p.lane_change_status().path_id() << "\n";
  ss << "lane_borrow " << LaneBorrowName(p.lane_borrow_status().side_pass_direction())
     << "  nudge_obs " << p.lane_borrow_status().front_static_obstacle_id() << "\n";
  ss << "turn_signal " << TurnSignalName(p.turn_signal()) << "\n";
  ss << "target_spd " << p.target_speed() << " m/s ("
     << p.target_speed() * 3.6 << " km/h)\n";
  ss << "traj       " << p.trajectory_point_size() << " pts, "
     << p.total_path_length() << " m / " << p.total_path_time() << " s\n";
  ss << "replan     " << (p.is_replan() ? "YES" : "no")
     << (p.replan_reason().empty() ? "" : "  " + p.replan_reason()) << "\n";

  if (p.obstalce_decision_size() > 0) {
    ss << "decisions  " << p.obstalce_decision_size() << "\n";
    // 只列前 5 条，避免面板被刷屏
    const int limit = std::min(5, p.obstalce_decision_size());
    for (int i = 0; i < limit; ++i) {
      const auto& d = p.obstalce_decision(i);
      ss << "  id " << d.id() << "  " << DecisionTypeName(d.decision_type())
         << "  x " << d.fence_point().x() << "\n";
    }
  } else {
    ss << "decisions  none\n";
  }
  ss << "error_code 0x" << std::hex << p.error_code() << std::dec;
  return ss.str();
}

std::string ScenarioSimulator::BuildControlInfoLocked() const {
  if (!control_input_.valid) {
    return "等待 /pnc/control …（是否忘了加 -c ?）";
  }
  const auto& c = last_control_;
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(3);
  ss << "accelerate  " << c.acceleration() << " m/s²\n";
  ss << "decelerate  " << c.decelerate() << " m/s²\n";
  ss << "wheel_torque " << std::setprecision(1) << c.wheel_torque() << " N·m"
     << (c.wheel_torque_isvalid() ? "" : "  (invalid)") << "\n";
  ss << std::setprecision(3);
  ss << "steering    " << c.steering() << " deg"
     << (c.steering_isvalid() ? "" : "  (invalid)") << "\n";
  ss << "steer_rate  " << c.steering_rate() << " deg/s\n";
  ss << "speed_cmd   " << c.speed() << " m/s\n";
  ss << "est_mass    " << std::setprecision(0) << c.vehicle_mass() << " kg\n";
  ss << "gear        " << c.gear_position()
     << "   standstill_brake " << (c.standstill_brake() ? "1" : "0")
     << "   emergency " << (c.emergency_brake_flag() ? "1" : "0") << "\n";
  ss << "estop       " << (c.debug().post_debug().is_estop() ? "TRUE" : "false");
  return ss.str();
}

std::string ScenarioSimulator::BuildChassisInfo(const EgoState& ego) const {
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(3);
  ss << "speed       " << ego.v << " m/s (" << std::setprecision(1)
     << ego.v * 3.6 << " km/h)\n";
  ss << std::setprecision(3);
  ss << "accel       " << ego.a << " m/s²\n";
  ss << "pose        (" << std::setprecision(2) << ego.x << ", " << ego.y
     << ")  θ " << std::setprecision(4) << ego.theta << " rad\n";
  ss << std::setprecision(4);
  ss << "front_wheel " << ego.front_wheel_angle << " rad   kappa " << ego.kappa
     << "\n";
  ss << "wheel_torque " << std::setprecision(1) << ego.wheel_torque << " N·m\n";
  ss << "trailer     " << (ego.with_trailer ? "jointed" : "none");
  if (ego.with_trailer) {
    ss << "   articulation " << std::setprecision(4)
       << ego.theta - ego.trailer_theta << " rad";
  }
  return ss.str();
}

std::string ScenarioSimulator::BuildPlatoonInfo(
    const EgoState& ego, const Agent* lead,
    const PlatoonRuntime& platoon) const {
  using PsmState = platoon_control_msgs::msg::PsmState;
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(2);

  // 复刻 LeadVehicle::IsLeadVehicleLegal 的判据
  const double max_gap = std::max(220.0, ego.v * 12.0);
  const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double front_edge =
      tractor.wheel_base() + tractor.front_overhang_length();

  ss << "psm_state  "
     << EnumName<PsmState::PsmStateType>(PsmState::PsmStateType_Name,
                                         PsmState::PsmStateType_IsValid,
                                         static_cast<int>(platoon.state))
     << "\n";
  ss << "veh_pos    " << platoon.vehicle_pos
     << (platoon.vehicle_pos == 0 ? "  (0 = 无编队)" : "") << "\n";
  ss << "tgt_speed  " << platoon.target_speed_kph << " kph  ("
     << platoon.target_speed_kph / 3.6 << " m/s)\n";
  ss << "headway    " << platoon.target_time_headway << " s\n";
  ss << "lead_mode  " << platoon.leader_vehicle_mode_req << " = "
     << (platoon.leader_vehicle_mode_req == 2
             ? "TRAJ_FOLLOW"
             : (platoon.leader_vehicle_mode_req == 1 ? "LANE_CRUISE"
                                                     : "MODE_NULL"))
     << "\n";

  if (lead == nullptr) {
    ss << "lead       --  未生成\n";
    ss << "可放置区   自车前方 7 ~ " << max_gap << " m\n";
    return ss.str();
  }

  ss << "lead_id    " << platoon.lead_vehicle_id() << "\n";
  const double gap = std::hypot(lead->x - ego.x, lead->y - ego.y);
  double lead_x = lead->x;
  double lead_y = lead->y;
  double lead_theta = lead->theta;
  pnc::TransformLocalToVehicleCoord(ego.x, ego.y, ego.theta, &lead_x, &lead_y,
                                    &lead_theta);
  const bool in_front =
      std::fabs(lead_theta) >= M_PI / 4 || lead_x >= front_edge;
  const bool legal = gap > 7.0 && gap < max_gap && in_front;

  ss << "lead       v " << lead->v << " m/s  a " << lead->a << " m/s2\n";
  ss << "gap        " << gap << " m  (7 ~ " << max_gap << ")"
     << (legal ? "" : "  << 超出有效窗口") << "\n";
  ss << "lead_x     " << lead_x << " m  (需 >= " << front_edge << ")\n";
  ss << "lane       " << lead->lane_id;
  if (lead->lane_offset != 0.0) {
    ss << (lead->lane_offset > 0.0 ? "  贴左线" : "  贴右线");
  }
  if (lead->lane_change_direction != 0) {
    // 纯跟踪没有"进度"，剩余横向偏差更能说明还差多少
    ss << " -> " << lead->target_lane_id << "  余 "
       << std::fabs(lead->lateral_error) << " m";
  }
  ss << "\n";
  // 转向灯是 planning 判断领航车变道方向的依据，直接显示出来便于核对
  ss << "turn_light " << (lead->lane_change_direction > 0    ? "LEFT"
                          : lead->lane_change_direction < 0 ? "RIGHT"
                                                            : "NONE")
     << "\n";
  return ss.str();
}

// 与 debug_tool 的 PublishSafetyControlOverlayText 逐行对齐：同样的字段、
// 同样的措辞、同样的两位小数（含它把 bool/整型也按 %.2f 打这一点）
std::string ScenarioSimulator::BuildSafetyInfoLocked() const {
  if (!has_safety_control_) {
    return "等待 /pnc/safety_control …（是否忘了加 -safe ?）";
  }
  const auto& c = last_safety_control_;
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(2);
  ss << "risk_type: " << static_cast<double>(c.risk_type()) << " \n";
  ss << "risk_level: " << static_cast<double>(c.risk_level()) << " \n";
  ss << "emergency_brake_required: "
     << static_cast<double>(c.emergency_brake_required()) << " \n";
  ss << "decelerate: " << c.decelerate() << " m/s2 \n";
  ss << "sequence number: " << c.header().seq() << "\n";
  ss << "error_code: " << static_cast<double>(c.error_code()) << " \n";
  ss << "obs id: " << c.reserved_5() << " \n";
  ss << "obs distance: " << c.reserved_1() << " \n";
  ss << "d_min: " << c.reserved_3() << " \n";
  return ss.str();
}

// 同上，对齐 PublishSafetyMonitorOverlayText
std::string ScenarioSimulator::BuildSafetyMonitorInfoLocked() const {
  if (!has_safety_monitor_) {
    return "等待 /pnc/safety_monitor …（是否忘了加 -safe ?）";
  }
  const auto& c = last_safety_monitor_;
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(2);
  ss << "risk_type: " << static_cast<double>(c.risk_type()) << " \n";
  ss << "risk_level: " << static_cast<double>(c.risk_level()) << " \n";
  ss << "sequence number: " << c.header().seq() << "\n";
  ss << "error_code: " << static_cast<double>(c.error_code()) << " \n";
  return ss.str();
}

void ScenarioSimulator::ResetScenarioLocked(bool preserve_runtime_lead) {
  const double now = pnc::Time::NowInSeconds();
  ResetEgoLocked();
  sim_elapsed_sec_ = 0.0;
  if (library_engine_) library_engine_->Reset();
  library_tick_ = safety_guardian::VirtualSceneTick{};
  occ_polygons_.clear();
  next_occ_id_ = 1;
  agents_.Clear();
  agents_.SpawnFromConfig(scenario_.obstacle(), now);
  agents_.InitTraffic(scenario_.traffic_flow(), scenario_.perception_range());
  const bool had_lead = preserve_runtime_lead && platoon_.vehicle_pos != 0;
  RemoveLeadLocked();
  if (!preserve_runtime_lead) {
    const auto& config = scenario_.platoon();
    platoon_.target_speed_kph = config.target_speed_kph();
    platoon_.target_time_headway = config.target_time_headway();
    platoon_.leader_vehicle_mode_req = config.leader_vehicle_mode_req();
  }
  if (scenario_.lead_vehicle().enable() || had_lead) {
    std::string reason;
    SpawnLeadLocked(false, 0.0, 0.0, 0.0, &reason);
  }
}

void ScenarioSimulator::ApplyCommand(const SimCommand& command,
                                     SimCommandResponse* result) {
  std::lock_guard<std::mutex> lock(ego_mutex_);
  if (library_batch_.active && command.type() != SimCommand::SET_PAUSED) {
    result->set_ok(false);
    result->set_message("批量运行中仅允许暂停/继续；请先停止批跑再修改运行环境");
    return;
  }
  if (library_batch_.active && library_batch_.status == "preparing") {
    result->set_ok(false);
    result->set_message("正在复位准备下一例，请稍后暂停");
    return;
  }
  const double now = pnc::Time::NowInSeconds();
  bool ok = false;

  switch (command.type()) {
    case SimCommand::SPAWN_OBSTACLE: {
      const int id = agents_.Spawn(command.obstacle(), now);
      ok = id >= 0;
      result->set_id(id);
      break;
    }
    case SimCommand::REMOVE_OBSTACLE:
      ok = agents_.Remove(command.id());
      break;
    case SimCommand::SET_OBSTACLE_SPEED:
      ok = agents_.SetSpeed(command.id(), command.value(), command.accel());
      break;
    case SimCommand::ACCELERATE_OBSTACLE:
      ok = agents_.Accelerate(command.id(), command.value());
      break;
    case SimCommand::CHANGE_OBSTACLE_LANE:
      ok = agents_.ChangeLane(command.id(), command.direction());
      break;
    case SimCommand::SET_OBSTACLE_OFFSET:
      ok = agents_.SetLaneOffset(command.id(), command.direction());
      break;
    case SimCommand::SET_OBSTACLE_LATERAL:
      ok = agents_.SetLateralOffset(command.id(), command.value());
      break;
    case SimCommand::MOVE_OBSTACLE:
      ok = agents_.MoveTo(command.id(), command.x(), command.y());
      break;
    case SimCommand::CLEAR_OBSTACLES:
      // 领航车不算普通障碍物，清空时保留，否则编队会意外退出
      agents_.Clear(true);
      ok = true;
      break;
    case SimCommand::SET_TRAFFIC_DENSITY:
      agents_.SetTrafficDensity(command.value());
      ok = true;
      break;
    case SimCommand::SET_TRAFFIC_SPEED:
      agents_.SetTrafficSpeed(command.value());
      ok = true;
      break;
    case SimCommand::RESET_SCENARIO: {
      ResetScenarioLocked();
      ok = true;
      break;
    }
    case SimCommand::SPAWN_LEAD: {
      std::string reason;
      ok = SpawnLeadLocked(command.has_x() || command.has_y(), command.x(),
                           command.y(), command.value(), &reason);
      if (!ok) {
        result->set_message(reason);
      } else {
        result->set_id(platoon_.lead_vehicle_id());
      }
      break;
    }
    case SimCommand::REMOVE_LEAD:
      RemoveLeadLocked();
      ok = true;
      break;
    case SimCommand::SET_PLATOON_STATE:
      platoon_.state = static_cast<unsigned int>(command.value());
      ok = true;
      break;
    case SimCommand::SET_PLATOON_SPEED:
      platoon_.target_speed_kph = std::max(0.0, command.value());
      ok = true;
      break;
    case SimCommand::SET_LEAD_MODE: {
      const unsigned int mode = static_cast<unsigned int>(command.value());
      // 只收 1/2；其它值转换层会当 MODE_NULL，等于悄悄关掉这个开关
      if (mode != 1 && mode != 2) {
        result->set_message("leader_vehicle_mode_req 只能是 1 或 2");
        break;
      }
      platoon_.leader_vehicle_mode_req = mode;
      AINFO << "leader_vehicle_mode_req set to " << mode
            << (mode == 2 ? " (TRAJ_FOLLOW)" : " (LANE_CRUISE)");
      ok = true;
      break;
    }
    case SimCommand::ADD_OCC_POLYGON: {
      // 少于 3 个点消费侧会跳过，直接在这里挡掉并给出原因
      if (command.point_size() < 3) {
        result->set_message("OCC 多边形至少需要 3 个点");
        break;
      }
      OccPolygon poly;
      poly.id = next_occ_id_++;
      for (const auto& pt : command.point()) {
        poly.points.emplace_back(pt.x(), pt.y());
      }
      result->set_id(poly.id);
      AINFO << "occ polygon " << poly.id << " added, " << poly.points.size()
            << " points";
      occ_polygons_[poly.id] = std::move(poly);
      ok = true;
      break;
    }
    case SimCommand::ADD_OCC_AHEAD: {
      const double dist = command.value() > 0.0 ? command.value() : 60.0;
      ok = AddOccAheadLocked(dist);
      if (!ok) {
        result->set_message("自车不在车道上，或该距离已超出道路尽头");
      } else {
        result->set_id(next_occ_id_ - 1);
      }
      break;
    }
    case SimCommand::REMOVE_OCC_POLYGON:
      ok = occ_polygons_.erase(command.id()) > 0;
      break;
    case SimCommand::CLEAR_OCC_POLYGONS:
      occ_polygons_.clear();
      ok = true;
      break;
    case SimCommand::SET_PAUSED:
      paused_ = command.value() != 0.0;
      AINFO << "simulation " << (paused_ ? "paused" : "resumed") << " at "
            << sim_elapsed_sec_ << " s";
      ok = true;
      break;
    default:
      result->set_message("unknown command type");
      break;
  }

  result->set_ok(ok);
  if (!ok && result->message().empty()) {
    result->set_message("command failed, check obstacle id / lane");
  }
}

}  // namespace simulator
}  // namespace deepway
