/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenario_simulator.h"
#include "safety_guardian/virtual_scene/virtual_scene_publish.h"

#include <algorithm>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "common/gflags/global_gflags.h"
#include "common/math/line_segments.h"
#include "common/math/math_utils.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/coordinate.h"
#include "pavaro/executor/timer.h"
#include "pavaro/lib/module_loader.h"

namespace deepway {
namespace simulator {

namespace {
// 场景文件由 sim.sh 拷贝到该固定路径，模块只认这一个入口
constexpr char kScenarioFile[] = "/simulator/current_scenario.pb.txt";
constexpr char kTruckConfigFile[] = "/common/truck_config.pb.txt";
// PsmState.PsmStateType::FOLLOW_PLATOONING
constexpr unsigned int kPlatoonFollowPlatooning = 13;
}  // namespace

bool ScenarioSimulator::Init(const std::string& mode) {
  (void)mode;

  FLAGS_truck_config_file = _node->config() + kTruckConfigFile;
  FLAGS_use_sim_time = false;
  if (!run_recorder_.InitFromEnvironment()) return false;
  publisher_.SetRecorder([this](const std::string& topic, const google::protobuf::Message& message) {
    run_recorder_.Write("inputs", topic, message);
  });

  if (!LoadScenario()) {
    return false;
  }

  // osm_file 写相对路径时按 conf/pnc 解析（与场景文件、web 根目录同一约定）：
  // pavaro 的工作目录是仓库根，直接用相对路径会找不到
  if (scenario_.lane_source().has_osm_file() &&
      !scenario_.lane_source().osm_file().empty() &&
      scenario_.lane_source().osm_file()[0] != '/') {
    scenario_.mutable_lane_source()->set_osm_file(
        _node->config() + "/" + scenario_.lane_source().osm_file());
  }
  lane_source_ = CreateLaneSource(scenario_.lane_source());
  if (lane_source_ == nullptr) {
    AERROR << "create lane source failed";
    return false;
  }
  // -platoon 用在原本非编队的场景上时，自车往往是 init_speed=0，而领航车一上来
  // 就按 cruise_speed 跑，几秒就把车距拉出 max(220, v*12) 窗口、编队根本进不去。
  // 跟随车本来也是加入一支已经在跑的队伍，所以让两者同速起步。
  if (!std::getenv("SIM_CASE_STRICT") && scenario_.lead_vehicle().enable() && scenario_.ego().init_speed() <= 0.1) {
    const double speed = scenario_.lead_vehicle().cruise_speed();
    scenario_.mutable_ego()->set_init_speed(speed);
    AINFO << "platoon enabled on a standstill scenario, ego init_speed raised to "
          << speed << " m/s to match the lead vehicle";
  }

  if (!dynamics_.Init(scenario_.ego().control_mode(),
                      scenario_.ego().with_trailer())) {
    return false;
  }

  ResetEgo();

  agents_.Init(lane_source_.get());
  const int spawned =
      agents_.SpawnFromConfig(scenario_.obstacle(), pnc::Time::NowInSeconds());
  AINFO << "spawned " << spawned << " obstacles from scenario";
  agents_.InitTraffic(scenario_.traffic_flow(), scenario_.perception_range());
  publisher_.SetPerceptionRange(scenario_.perception_range());

  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    const auto& platoon_cfg = scenario_.platoon();
    // 有无领航车只由 lead_vehicle.enable 决定（sim.sh 的 -platoon 覆盖它）。
    // 没有领航车时 vehicle_pos 必须是 0，planning 才会整段跳过领航车逻辑。
    platoon_.state = 0;
    platoon_.vehicle_pos = 0;
    platoon_.vehicle_id = platoon_cfg.vehicle_id();
    platoon_.target_speed_kph = platoon_cfg.target_speed_kph();
    platoon_.target_time_headway = platoon_cfg.target_time_headway();
    platoon_.vehicle_weight_ton = platoon_cfg.vehicle_weight_ton();
    platoon_.vehicle_length = platoon_cfg.vehicle_length();
    platoon_.leader_vehicle_mode_req = platoon_cfg.leader_vehicle_mode_req();
    if (scenario_.lead_vehicle().enable()) {
      std::string reason;
      if (!SpawnLeadLocked(false, 0.0, 0.0, 0.0, &reason)) {
        AERROR << "spawn lead vehicle at startup failed: " << reason;
      }
    }
  }

  if (!publisher_.Init(_node, scenario_)) {
    return false;
  }

  control_sub_ = _node->CreateSubscriber<control_msgs::msg::Control>(
      "/pnc/control",
      std::bind(&ScenarioSimulator::OnControl, this, std::placeholders::_1));
  planning_sub_ = _node->CreateSubscriber<planning_msgs::msg::Planning>(
      "/pnc/planning",
      std::bind(&ScenarioSimulator::OnPlanning, this, std::placeholders::_1));
  safety_control_sub_ = _node->CreateSubscriber<safety_msgs::msg::SafetyOutput>(
      "/pnc/safety_control",
      std::bind(&ScenarioSimulator::OnSafetyControl, this,
                std::placeholders::_1));
  safety_monitor_sub_ = _node->CreateSubscriber<safety_msgs::msg::SafetyOutput>(
      "/pnc/safety_monitor",
      std::bind(&ScenarioSimulator::OnSafetyMonitor, this,
                std::placeholders::_1));

  start_time_sec_ = pnc::Time::NowInSeconds();
  last_step_sec_ = start_time_sec_;
  inited_ = true;
  paused_ = std::getenv("SIM_CASE_START_PAUSED") != nullptr;

  auto* timer = ::apollo::os::computing::Timer::Instance();
  auto add_task = [&](const char* name, int period_ms,
                      std::function<void()> fn) {
    auto task = timer->AddTask(fn, _node, std::chrono::milliseconds(period_ms));
    if (task != nullptr) {
      task->set_name(name);
    }
  };
  if (!StartHttpServer()) {
    AWARN << "http console failed to start, simulation continues without it";
  }

  add_task("SimStep", 10, [this] { this->OnStep(); });
  add_task("SimPublish100Hz", 10, [this] { this->OnPublish100Hz(); });
  add_task("SimPublish50Hz", 20, [this] { this->OnPublish50Hz(); });
  add_task("SimPublish10Hz", 100, [this] { this->OnPublish10Hz(); });

  AINFO << "scenario_simulator inited, scenario: " << scenario_.name();
  return true;
}

bool ScenarioSimulator::LoadScenario() {
  const std::string path = _node->config() + kScenarioFile;
  ::apollo::os::computing::ModuleLoader module_loader;
  if (!module_loader.ReadConfig(path.c_str(), &scenario_)) {
    AERROR << "read scenario config failed: " << path;
    return false;
  }
  AINFO << "scenario loaded from " << path << "\n" << scenario_.DebugString();
  return true;
}

void ScenarioSimulator::ResetEgo() {
  std::lock_guard<std::mutex> lock(ego_mutex_);
  ResetEgoLocked();
}

void ScenarioSimulator::ResetEgoLocked() {
  const auto& cfg = scenario_.ego();
  ego_ = EgoState();
  // perfect 模式按轨迹绝对插值写位姿；不清缓存，复位后的下一帧会被旧轨迹
  // 拉回复位前的位置，复位在 perfect 模式下等于无效。
  planning_trajectory_.points.clear();
  planning_trajectory_.timestamp_sec = 0.0;
  perfect_hold_until_sec_ = pnc::Time::NowInSeconds() + 0.5;
  ego_.with_trailer = cfg.with_trailer();
  ego_.v = cfg.init_speed();

  if (cfg.use_init_pose()) {
    ego_.x = cfg.init_x();
    ego_.y = cfg.init_y();
    ego_.theta = cfg.init_heading();
    return;
  }

  // 落到指定车道中心线上 init_s 处
  const SimLane* lane = nullptr;
  for (const auto& l : lane_source_->lanes()) {
    if (l.lane_order == cfg.init_lane_order()) {
      lane = &l;
      break;
    }
  }
  if (lane == nullptr || lane->center_line.size() < 2) {
    AERROR << "ego init lane not found, order: " << cfg.init_lane_order();
    return;
  }

  pnc::LineSegments segs(lane->center_line);
  double x = 0.0;
  double y = 0.0;
  int index = 0;
  // 环道上 init_s 超过一圈就绕回
  segs.GetXY(lane->is_loop ? WrapS(cfg.init_s(), segs.Length()) : cfg.init_s(),
             &x, &y, &index);
  ego_.x = x;
  ego_.y = y;
  const int next = std::min(index + 1,
                            static_cast<int>(lane->center_line.size()) - 1);
  ego_.theta = (lane->center_line[next] - lane->center_line[index]).Angle();
  dynamics_.Reset(&ego_);

  AINFO << "ego reset at (" << ego_.x << ", " << ego_.y << ", " << ego_.theta
        << "), lane_order " << cfg.init_lane_order();
}

bool ScenarioSimulator::SpawnLeadLocked(bool use_pose, double x, double y,
                                        double cruise_speed,
                                        std::string* reason) {
  LeadVehicleConfig config = scenario_.lead_vehicle();
  if (cruise_speed > 0.0) {
    config.set_cruise_speed(cruise_speed);
  } else if (!std::getenv("SIM_CASE_STRICT") && ego_.v > 0.1) {
    // 没指定速度就跟上自车当前车速，否则车距马上被拉开、领航车判无效
    config.set_cruise_speed(ego_.v);
  }

  if (use_pose) {
    // 复刻 LeadVehicle::IsLeadVehicleLegal 的判据，在这里就把非法位置挡掉，
    // 否则 planning 只会静默地不进编队，网页上看不出为什么
    double lead_x = x;
    double lead_y = y;
    double lead_theta = ego_.theta;
    pnc::TransformLocalToVehicleCoord(ego_.x, ego_.y, ego_.theta, &lead_x,
                                      &lead_y, &lead_theta);
    const auto& tractor = pnc::TruckConfigProvider::GetConfig().tractor_config();
    const double front_edge =
        tractor.wheel_base() + tractor.front_overhang_length();
    const double distance = std::hypot(x - ego_.x, y - ego_.y);
    const double max_distance = std::max(220.0, ego_.v * 12.0);

    std::ostringstream ss;
    if (lead_x < front_edge) {
      ss << "领航车必须放在自车车头前方（当前在车身坐标 x=" << std::fixed
         << std::setprecision(1) << lead_x << "m，需 >= " << front_edge << "m）";
    } else if (distance <= 7.0) {
      ss << "离自车太近，车距 " << std::fixed << std::setprecision(1) << distance
         << "m，需 > 7m";
    } else if (distance >= max_distance) {
      ss << "离自车太远，车距 " << std::fixed << std::setprecision(1) << distance
         << "m，需 < " << max_distance << "m";
    } else {
      // GetNearestLaneId 不限横向距离，离路很远也会返回一条车道，
      // 这里再补一道横向判据，否则会把领航车放到路外面
      const SimLane* lane = lane_source_->GetLane(
          lane_source_->GetNearestLaneId(x, y, ego_.theta, -1));
      double lane_s = 0.0;
      double lane_l = 0.0;
      if (lane == nullptr || lane->center_line.size() < 2 ||
          !pnc::LineSegments(lane->center_line)
               .GetProjection({x, y}, &lane_s, &lane_l) ||
          std::fabs(lane_l) > lane->width) {
        ss << "该位置不在车道上";
      }
    }
    if (!ss.str().empty()) {
      if (reason != nullptr) {
        *reason = ss.str();
      }
      AWARN << "spawn lead rejected: " << ss.str();
      return false;
    }
    config.set_use_pose(true);
    config.set_x(x);
    config.set_y(y);
  }

  // vehicle_pos 决定 id，必须先定下来。场景没配就按第一跟随车。
  if (platoon_.vehicle_pos == 0) {
    platoon_.vehicle_pos = scenario_.platoon().vehicle_pos() != 0
                               ? scenario_.platoon().vehicle_pos()
                               : 1;
  }
  const int id = platoon_.lead_vehicle_id();
  agents_.Remove(id);
  const int spawned =
      agents_.SpawnLead(config, id, ego_, pnc::Time::NowInSeconds());
  if (spawned < 0) {
    if (reason != nullptr) {
      *reason = "生成失败，位置附近没有可用车道";
    }
    platoon_.vehicle_pos = 0;
    return false;
  }

  // 状态还是 OFF 的话顺手切到 FOLLOW_PLATOONING，否则加了车也进不了编队
  if (platoon_.state == 0) {
    platoon_.state = scenario_.platoon().init_state() != 0
                         ? scenario_.platoon().init_state()
                         : kPlatoonFollowPlatooning;
  }

  AINFO << "lead vehicle spawned, id " << spawned << ", cruise "
        << config.cruise_speed() << " m/s, vehicle_pos " << platoon_.vehicle_pos
        << ", psm_state " << platoon_.state;
  return true;
}

void ScenarioSimulator::RemoveLeadLocked() {
  agents_.Remove(platoon_.lead_vehicle_id());
  // vehicle_pos 归 0，planning 会整段跳过领航车逻辑，不会刷
  // "cannot find lead vehicle" 告警
  platoon_.vehicle_pos = 0;
  platoon_.state = 0;
}

void ScenarioSimulator::OnControl(
    const std::shared_ptr<control_msgs::msg::Control>& msg) {
  run_recorder_.Write("control", "/pnc/control", *msg);
  std::lock_guard<std::mutex> lock(input_mutex_);
  control_input_.acceleration = msg->acceleration();
  control_input_.deceleration = msg->decelerate();
  control_input_.wheel_torque = msg->wheel_torque();
  control_input_.vehicle_mass = msg->vehicle_mass();
  control_input_.steering = msg->steering();
  control_input_.is_estop = msg->debug().post_debug().is_estop();
  control_input_.valid = true;
  last_control_ = *msg;
}

void ScenarioSimulator::OnPlanning(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg) {
  run_recorder_.Write("planning", "/pnc/planning", *msg);
  // 轨迹点是车身坐标系的，基准位姿由 Planning.localize_state 给出，
  // 这里统一转回 local 坐标，保持与仿真世界同一参考系。
  const double base_x = msg->localize_state().x();
  const double base_y = msg->localize_state().y();
  const double base_theta = msg->localize_state().theta();

  PlanningTrajectory traj;
  traj.timestamp_sec = msg->common_header().timestamp_sec();
  traj.points.reserve(msg->trajectory_point_size());
  for (const auto& p : msg->trajectory_point()) {
    TrajectorySample sample;
    sample.x = p.path_point().x();
    sample.y = p.path_point().y();
    sample.theta = p.path_point().theta();
    pnc::TransformVehicleToLocalCoord(base_x, base_y, base_theta, &sample.x,
                                      &sample.y, &sample.theta);
    sample.theta_sub =
        pnc::NormalizeAngle(p.path_point().theta_sub() + base_theta);
    sample.kappa = p.path_point().kappa();
    sample.v = p.v();
    sample.a = p.a();
    sample.relative_time = p.relative_time();
    traj.points.push_back(sample);
  }
  std::lock_guard<std::mutex> lock(input_mutex_);
  planning_trajectory_ = std::move(traj);
  last_planning_ = *msg;
  has_planning_ = true;
}

void ScenarioSimulator::OnSafetyControl(
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg) {
  run_recorder_.Write("safety", "/pnc/safety_control", *msg);
  std::lock_guard<std::mutex> lock(input_mutex_);
  last_safety_control_ = *msg;
  has_safety_control_ = true;
}

void ScenarioSimulator::OnSafetyMonitor(
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg) {
  run_recorder_.Write("safety_monitor", "/pnc/safety_monitor", *msg);
  std::lock_guard<std::mutex> lock(input_mutex_);
  last_safety_monitor_ = *msg;
  has_safety_monitor_ = true;
}

EgoState ScenarioSimulator::CopyEgo() const {
  std::lock_guard<std::mutex> lock(ego_mutex_);
  return ego_;
}

bool ScenarioSimulator::AddOccAheadLocked(double distance) {
  const SimLane* lane = lane_source_->GetLane(
      lane_source_->GetNearestLaneId(ego_.x, ego_.y, ego_.theta, -1));
  if (lane == nullptr || lane->center_line.size() < 2) {
    AWARN << "add occ ahead failed: ego not on any lane";
    return false;
  }
  pnc::LineSegments segs(lane->center_line);
  double s = 0.0;
  double l = 0.0;
  if (!segs.GetProjection({ego_.x, ego_.y}, &s, &l)) {
    return false;
  }
  const double total = segs.Length();
  double target_s = s + std::max(1.0, distance);
  if (lane->is_loop) {
    target_s = WrapS(target_s, total);
  } else if (target_s > total) {
    AWARN << "add occ ahead failed: beyond the end of the road";
    return false;
  }

  double cx = 0.0;
  double cy = 0.0;
  int index = 0;
  segs.GetXY(target_s, &cx, &cy, &index);
  const int last = static_cast<int>(lane->center_line.size()) - 1;
  const int i0 = std::max(0, std::min(index, last));
  const int i1 = std::min(i0 + 1, last);
  const double heading =
      (lane->center_line[std::max(i1, 1)] - lane->center_line[std::max(i1 - 1, 0)])
          .Angle();

  // 横跨整个车道宽、纵向 2m 的矩形
  const double half_w = 0.5 * lane->width;
  constexpr double kHalfLen = 1.0;
  const double cs = std::cos(heading);
  const double sn = std::sin(heading);
  OccPolygon poly;
  poly.id = next_occ_id_++;
  const double corners[4][2] = {
      {kHalfLen, half_w}, {kHalfLen, -half_w},
      {-kHalfLen, -half_w}, {-kHalfLen, half_w}};
  for (const auto& c : corners) {
    poly.points.emplace_back(cx + c[0] * cs - c[1] * sn,
                             cy + c[0] * sn + c[1] * cs);
  }
  occ_polygons_[poly.id] = std::move(poly);
  AINFO << "occ polygon " << next_occ_id_ - 1 << " added across lane "
        << lane->id << " at " << distance << " m ahead";
  return true;
}

void ScenarioSimulator::OnStep() {
  if (!inited_) {
    return;
  }
  const double now = pnc::Time::NowInSeconds();
  const double dt = now - last_step_sec_;
  last_step_sec_ = now;

  const bool perfect_mode = dynamics_.control_mode() == ControlMode::PERFECT;
  ControlInput control;
  PlanningTrajectory trajectory;
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    control = control_input_;
    if (perfect_mode) {
      trajectory = planning_trajectory_;
      // 保持期内忽略轨迹（含复位前旧轨迹），自车钉在复位位姿。
      if (now < perfect_hold_until_sec_) {
        trajectory = PlanningTrajectory{};
      }
    }
  }

  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    // 暂停时不积分，但 last_step_sec_ 上面已经推进过，恢复时 dt 不会一次补上
    if (paused_) {
      return;
    }
    sim_elapsed_sec_ += dt;
    dynamics_.Step(now, dt, control, trajectory, &ego_);
    // 先维护车流（回收出窗的、补上缺口），再统一步进
    agents_.UpdateTraffic(ego_, now);
    agents_.Update(now, dt, ego_);
  }

  ++step_count_;
  if (step_count_ % 500 == 0) {
    const EgoState ego = CopyEgo();
    AINFO << "sim running " << now - start_time_sec_ << " s, ego (" << ego.x
          << ", " << ego.y << ") theta " << ego.theta << " v " << ego.v
          << " a " << ego.a << " | control valid " << control.valid
          << " estop " << control.is_estop
          << " acc " << control.acceleration << " dec " << control.deceleration
          << " torque " << control.wheel_torque << " steer "
          << control.steering << " mass " << control.vehicle_mass;
  }
}

void ScenarioSimulator::OnPublish100Hz() {
  if (!inited_) {
    return;
  }
  EgoState ego;
  Agent lead;
  bool has_lead = false;
  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    ego = ego_;
    const Agent* ptr = agents_.lead_agent();
    if (ptr != nullptr) {
      lead = *ptr;
      has_lead = true;
    }
  }
  const double now = pnc::Time::NowInSeconds();
  publisher_.PublishLocalization(now, ego);
  publisher_.PublishV2vLocalization(now, has_lead ? &lead : nullptr);
}

void ScenarioSimulator::OnPublish50Hz() {
  if (!inited_) {
    return;
  }
  unsigned int leader_mode_req = 0;
  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    leader_mode_req = platoon_.leader_vehicle_mode_req;
  }
  publisher_.PublishChassis(pnc::Time::NowInSeconds(), CopyEgo(),
                            leader_mode_req);
}

void ScenarioSimulator::OnPublish10Hz() {
  if (!inited_) {
    return;
  }
  EgoState ego;
  std::map<int, Agent> agents;
  PlatoonRuntime platoon;
  perception_em_msgs::msg::PredictionObstacles scripted;
  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    AdvanceLibraryBatchLocked(pnc::Time::NowInSeconds());
    ego = ego_;
    agents = agents_.agents();
    platoon = platoon_;
    if (library_engine_) {
      if (!paused_) {
        safety_guardian::VirtualSceneEgoInput input;
        input.loc_valid = true;
        // 动作按仿真时间执行，暂停不会消耗动作时长。
        input.timestamp_sec = sim_elapsed_sec_;
        input.world_x = ego.x;
        input.world_y = ego.y;
        input.world_heading = ego.theta;
        input.speed_mps = ego.v;
        library_tick_ = library_engine_->Tick(input);
        for (const auto& event : library_engine_->TakeEvents()) {
          SimSceneEvent record;
          record.set_elapsed_sec(event.timestamp_sec);
          record.set_object_id(event.object_id);
          record.set_kind(event.kind);
          record.set_segment_index(event.segment_index);
          scene_events_.push_back(std::move(record));
        }
        for (auto& item : *library_tick_.prediction.mutable_prediction_obstacle()) {
          item.mutable_perception_obstacle()->set_id(
              item.perception_obstacle().id() + 1000000);
        }
      }
      safety_guardian::FillVirtualPredictionMsg(library_tick_, 0, &scripted,
                                               "synthetic_scene_library");
      scripted.mutable_common_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    }
  }
  // 领航车同时也是 id 为 lead_vehicle_id() 的感知障碍物，两处都要发：
  // planning 的 LeadVehicle 走 PredictionLeadVehicles，
  // path_decision 里的领航车障碍物走 PredictionObstacles
  const Agent* lead = nullptr;
  for (const auto& entry : agents) {
    if (entry.second.is_lead) {
      lead = &entry.second;
      break;
    }
  }

  const double now = pnc::Time::NowInSeconds();
  publisher_.PublishEmLanes(now, ego, *lane_source_);
  publisher_.PublishPrediction(now, ego, agents, &scripted);
  publisher_.PublishLeadVehicles(now, ego, lead, platoon);
  publisher_.PublishPlatoonState(now, ego, lead, platoon);
  std::vector<OccPolygon> occ;
  {
    std::lock_guard<std::mutex> lock(ego_mutex_);
    occ.reserve(occ_polygons_.size());
    for (const auto& entry : occ_polygons_) {
      occ.push_back(entry.second);
    }
  }
  publisher_.PublishOccObstacles(now, ego, occ);
  publisher_.PublishPlaceholders(now);
  if (run_recorder_.enabled()) {
    SimWorldState truth;
    BuildState(&truth);
    run_recorder_.Write("truth", "simulator/world_truth", truth);
  }
}

}  // namespace simulator
}  // namespace deepway

APOLLO_REGISTER_COMPONENT(deepway::simulator::ScenarioSimulator)
