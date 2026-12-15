/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "world/agent_manager.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>

#include "common/idm/intelligent_driver_model.h"
#include "common/logger.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace simulator {

namespace {
// IDM 搜索前车的纵向范围
constexpr double kFrontSearchRange = 120.0;
// 无前车时给 IDM 一个足够远的虚拟前车
constexpr double kFarAwayDistance = 500.0;

// ---- 纯跟踪横向控制 ----
// 前视距离 Ld = gain * v，再钳到 [min, max]。快车前视更远，并线自然更缓。
constexpr double kLookaheadMin = 5.0;
constexpr double kLookaheadGain = 1.2;
constexpr double kLookaheadMax = 30.0;
// 变道期间按剩余横向偏差额外拉长的前视距离，曲率自然降下来，不用靠横向加速度
// 限幅去削。只在变道时加：弯道里纯跟踪本来就有稳态内切，偏差一旦反过来加长前视
// 就成了正反馈，内切会越滚越大。
constexpr double kLaneChangeLookaheadGain = 6.0;
constexpr double kLaneChangeLookaheadMax = 25.0;
// 曲率上限：低速时 v^2 很小，横向加速度限不住，用它兜底（约 R=5m）
constexpr double kMaxCurvature = 0.2;
// 横向加速度上限 m/s^2：kappa <= a_lat / v^2。只当兜底，正常变道够不着它。
// 别再往下压，R=30 路口 6m/s 转弯本身就要 1.2。
constexpr double kMaxLateralAcc = 2.0;
// 横向偏差小于该值即认为已贴到目标车道，变道完成
constexpr double kLaneChangeDoneLateral = 0.25;
// 编队领航车占用的保留 id 段（99990 + vehicle_pos - 1）。
// 这段 id 不参与自增，否则放一次领航车之后新障碍物就从 99991 开始编号了。
constexpr int kReservedIdBase = 99900;

// ---- 随机交通流 ----
// 每帧最多补一辆，避免开局或密度调大时一帧刷出一堆车
constexpr int kTrafficSpawnPerTick = 1;
// 补车位置从窗口边缘往里缩一点，免得刚生成就被判出窗来回抖
constexpr double kTrafficSpawnInset = 1.0;
// 随机变道要求目标车道该位置前后的净空
constexpr double kTrafficLaneChangeClearance = 20.0;
// 面板调速时，车速标准差取均值的这个比例
constexpr double kTrafficSpeedSpread = 0.2;

struct TypeDefault {
  double length;
  double width;
  double height;
};

TypeDefault DefaultSize(AgentType type) {
  switch (type) {
    case AgentType::TRUCK:      return {12.0, 2.5, 3.8};
    case AgentType::PEDESTRIAN: return {0.6, 0.6, 1.7};
    case AgentType::BICYCLE:    return {1.8, 0.7, 1.6};
    case AgentType::STATIC:     return {1.0, 1.0, 1.0};
    case AgentType::CAR:
    default:                    return {4.8, 2.0, 1.6};
  }
}
}  // namespace

void AgentManager::Init(const LaneSource* lane_source) {
  lane_source_ = lane_source;
  agents_.clear();
  lane_cache_.clear();
  next_id_ = 1;

  // 自车后轴到车尾的距离，用于把自车当作前车时取车尾投影
  const auto& cfg = pnc::TruckConfigProvider::GetConfig();
  tractor_rear_offset_ = cfg.tractor_config().back_overhang_length();
  trailer_rear_offset_ = std::fabs(cfg.tractor_rear_axle_to_hitch()) +
                         cfg.trailer_config().wheel_base() +
                         cfg.trailer_config().back_overhang_length();
}

const AgentManager::LaneGeometry* AgentManager::GetLaneGeometry(int lane_id) {
  if (lane_source_ == nullptr || lane_id < 0) {
    return nullptr;
  }
  auto it = lane_cache_.find(lane_id);
  if (it != lane_cache_.end()) {
    return &it->second;
  }
  auto points = lane_source_->GetContinuousLine(lane_id, 1, 0.0);
  if (points.size() < 2) {
    return nullptr;
  }
  LaneGeometry geometry;
  geometry.segments.reset(new pnc::LineSegments(points));
  geometry.length = geometry.segments->Length();
  const SimLane* lane = lane_source_->GetLane(lane_id);
  geometry.is_loop = lane != nullptr && lane->is_loop;
  if (lane != nullptr) {
    geometry.width = lane->width;
  }
  geometry.points = std::move(points);
  auto inserted = lane_cache_.emplace(lane_id, std::move(geometry));
  return &inserted.first->second;
}

double AgentManager::LaneChangeLookahead(const Agent& agent) {
  if (agent.target_lane_id == agent.lane_id) {
    return 0.0;
  }
  return std::min(kLaneChangeLookaheadMax,
                  kLaneChangeLookaheadGain * std::fabs(agent.lateral_error));
}

double AgentManager::HugOffsetOf(const Agent& agent) {
  const LaneGeometry* geometry = GetLaneGeometry(agent.lane_id);
  if (geometry == nullptr) {
    return 0.0;
  }
  // 车侧边正好压线：半车道宽 - 半车宽
  return std::max(0.0, 0.5 * geometry->width - 0.5 * agent.width);
}

bool AgentManager::PurePursuitStep(const LaneGeometry& geometry, double dt,
                                   double v, double lateral_bias,
                                   double extra_lookahead, double* x, double* y,
                                   double* theta, double* lateral) {
  double s = 0.0;
  double l = 0.0;
  if (!geometry.segments->GetProjection({*x, *y}, &s, &l)) {
    return false;
  }
  // 回填的是相对参考线（中心线 + 贴线偏移）的跟踪误差
  *lateral = l - lateral_bias;
  if (v <= 0.0 || dt <= 0.0) {
    return true;
  }

  // 前视点取参考线上 s + Ld 处
  const double lookahead =
      std::max(kLookaheadMin, std::min(kLookaheadMax, kLookaheadGain * v)) +
      extra_lookahead;
  double target_s = s + lookahead;
  if (geometry.is_loop) {
    target_s = WrapS(target_s, geometry.length);
  } else {
    target_s = std::min(target_s, geometry.length);
  }
  double tx = 0.0;
  double ty = 0.0;
  int index = 0;
  if (!geometry.segments->GetXY(target_s, &tx, &ty, &index)) {
    return false;
  }
  // 贴线行驶：把前视点沿法向平移，等价于跟踪一条平行于中心线的参考线，
  // 省掉再建一条 LineSegments 的开销
  if (std::fabs(lateral_bias) > 1e-6) {
    const int last = static_cast<int>(geometry.points.size()) - 1;
    const int i0 = std::max(0, std::min(index, last));
    const int i1 = std::min(i0 + 1, last);
    double heading = 0.0;
    if (i1 != i0) {
      heading = (geometry.points[i1] - geometry.points[i0]).Angle();
    } else if (i0 > 0) {
      heading = (geometry.points[i0] - geometry.points[i0 - 1]).Angle();
    }
    tx -= lateral_bias * std::sin(heading);
    ty += lateral_bias * std::cos(heading);
  }

  // kappa = 2 sin(alpha) / d，alpha 为车头朝向与"车 → 前视点"连线的夹角
  const double dx = tx - *x;
  const double dy = ty - *y;
  const double dist = std::hypot(dx, dy);
  if (dist < 1e-3) {
    return true;
  }
  const double alpha = pnc::NormalizeAngle(std::atan2(dy, dx) - *theta);
  double kappa = 2.0 * std::sin(alpha) / dist;

  // 舒适度限幅：横向加速度 v^2 * kappa 不超过 kMaxLateralAcc
  const double acc_limit = kMaxLateralAcc / std::max(1.0, v * v);
  const double limit = std::min(kMaxCurvature, acc_limit);
  kappa = std::max(-limit, std::min(limit, kappa));

  // 单轮模型：先按曲率转向，再沿新朝向前进，朝向即行进方向
  *theta = pnc::NormalizeAngle(*theta + v * kappa * dt);
  *x += v * std::cos(*theta) * dt;
  *y += v * std::sin(*theta) * dt;
  return true;
}

double AgentManager::CruiseAcceleration(double v, double target_speed,
                                        double max_accel, double max_decel) {
  const double diff = target_speed - v;
  if (std::fabs(diff) < 1e-3) {
    return 0.0;
  }
  // 到达目标前保持声明的加/减速度；UpdateAlongLane 和预测步进会在
  // 单步可能越过目标时吸附，避免 diff 小于限值后过早变慢或来回抖动。
  return diff > 0.0 ? max_accel : -max_decel;
}

int AgentManager::SpawnFromConfig(
    const google::protobuf::RepeatedPtrField<ObstacleConfig>& configs,
    double now_sec) {
  int count = 0;
  for (const auto& config : configs) {
    if (Spawn(config, now_sec) >= 0) {
      ++count;
    }
  }
  return count;
}

int AgentManager::Spawn(const ObstacleConfig& config, double now_sec) {
  if (lane_source_ == nullptr) {
    AERROR << "agent manager not inited";
    return -1;
  }

  Agent agent;
  agent.id = config.id() > 0 ? config.id() : next_id_++;
  if (agents_.count(agent.id) > 0) {
    AWARN << "agent id " << agent.id << " already exists, replaced";
  }
  if (agent.id < kReservedIdBase) {
    next_id_ = std::max(next_id_, agent.id + 1);
  }

  agent.type = AgentTypeFromString(config.type());
  agent.path_type = AgentPathTypeFromString(config.path_type());
  const auto size = DefaultSize(agent.type);
  agent.length = config.length() > 0.0 ? config.length() : size.length;
  agent.width = config.width() > 0.0 ? config.width() : size.width;
  agent.height = config.height() > 0.0 ? config.height() : size.height;
  agent.target_speed =
      agent.type == AgentType::STATIC ? 0.0 : config.target_speed();
  agent.life_time = config.life_time();
  agent.spawn_time_sec = now_sec;
  agent.use_idm = config.use_idm();
  agent.v = agent.target_speed;

  if (config.use_pose()) {
    agent.x = config.x();
    agent.y = config.y();
    agent.theta = config.theta();
    agent.lane_id =
        lane_source_->GetNearestLaneId(agent.x, agent.y, agent.theta, -1);
  } else {
    const SimLane* lane = nullptr;
    for (const auto& l : lane_source_->lanes()) {
      if (l.lane_order == config.lane_order()) {
        lane = &l;
        break;
      }
    }
    if (lane == nullptr || lane->center_line.size() < 2) {
      AERROR << "spawn failed, lane_order not found: " << config.lane_order();
      return -1;
    }
    pnc::LineSegments segs(lane->center_line);
    double x = 0.0;
    double y = 0.0;
    int index = 0;
    // 环道上 s 超过一圈就绕回，方便直接写 "起点前方 6000m" 这种配置
    segs.GetXY(lane->is_loop ? WrapS(config.s(), segs.Length()) : config.s(),
               &x, &y, &index);
    const int next =
        std::min(index + 1, static_cast<int>(lane->center_line.size()) - 1);
    agent.theta = (lane->center_line[next] - lane->center_line[index]).Angle();
    // 横向偏移沿法向，正值向左
    agent.x = x - config.lateral_offset() * std::sin(agent.theta);
    agent.y = y + config.lateral_offset() * std::cos(agent.theta);
    agent.lane_id = lane->id;
  }
  agent.target_lane_id = agent.lane_id;

  const int id = agent.id;
  agents_[id] = std::move(agent);
  return id;
}

int AgentManager::SpawnLead(const LeadVehicleConfig& config, int id,
                            const EgoState& ego, double now_sec) {
  if (lane_source_ == nullptr) {
    AERROR << "agent manager not inited";
    return -1;
  }

  ObstacleConfig obs;
  obs.set_id(id);
  obs.set_type("truck");
  obs.set_path_type("lane");
  obs.set_length(config.length());
  obs.set_width(config.width());
  obs.set_height(config.height());
  obs.set_target_speed(config.cruise_speed());
  obs.set_life_time(-1.0);
  // 领航车是队首，IDM 只看前方，自车在其后不会影响它
  obs.set_use_idm(true);

  if (config.use_pose()) {
    // 网页点击放置：直接给 local 坐标，朝向取自车朝向，
    // 第一步沿车道更新时会自动吸附到车道中心线
    obs.set_use_pose(true);
    obs.set_x(config.x());
    obs.set_y(config.y());
    obs.set_theta(ego.theta);
    return FinishSpawnLead(obs, config, now_sec);
  }

  // 落在哪条车道：显式指定优先，否则跟自车同车道
  const SimLane* lane = nullptr;
  if (config.init_lane_order() > 0) {
    for (const auto& l : lane_source_->lanes()) {
      if (l.lane_order == config.init_lane_order()) {
        lane = &l;
        break;
      }
    }
  } else {
    lane = lane_source_->GetLane(
        lane_source_->GetNearestLaneId(ego.x, ego.y, ego.theta, -1));
  }
  if (lane == nullptr) {
    AERROR << "spawn lead failed, no lane found";
    return -1;
  }

  // 间距从自车沿该车道的投影起算
  const LaneGeometry* geometry = GetLaneGeometry(lane->id);
  double ego_s = 0.0;
  double ego_l = 0.0;
  if (geometry == nullptr ||
      !geometry->segments->GetProjection({ego.x, ego.y}, &ego_s, &ego_l)) {
    AERROR << "spawn lead failed, cannot project ego onto lane " << lane->id;
    return -1;
  }

  obs.set_lane_order(lane->lane_order);
  obs.set_s(ego_s + config.init_gap());
  obs.set_lateral_offset(config.init_lateral_offset());
  return FinishSpawnLead(obs, config, now_sec);
}

int AgentManager::FinishSpawnLead(const ObstacleConfig& obs,
                                  const LeadVehicleConfig& config,
                                  double now_sec) {
  const int spawned = Spawn(obs, now_sec);
  if (spawned < 0) {
    return -1;
  }
  Agent& agent = agents_[spawned];
  agent.is_lead = true;
  agent.weight_ton = config.weight_ton();
  agent.vehicle_id = config.vehicle_id();
  // 领航车是队首，点哪儿放哪儿之后仍要吸附到车道中心线走正，
  // 否则点击时的横向偏差会一直带着，编队看起来歪着跑
  return spawned;
}

const Agent* AgentManager::lead_agent() const {
  for (const auto& entry : agents_) {
    if (entry.second.is_lead) {
      return &entry.second;
    }
  }
  return nullptr;
}

bool AgentManager::Remove(int id) { return agents_.erase(id) > 0; }

void AgentManager::Clear(bool keep_lead) {
  // 领航车用的是保留 id，不影响普通障碍物重新从 1 开始编号
  next_id_ = 1;
  if (!keep_lead) {
    agents_.clear();
    return;
  }
  for (auto it = agents_.begin(); it != agents_.end();) {
    it = it->second.is_lead ? std::next(it) : agents_.erase(it);
  }
}

bool AgentManager::SetSpeed(int id, double target_speed, double accel_limit) {
  auto it = agents_.find(id);
  if (it == agents_.end()) {
    return false;
  }
  Agent& agent = it->second;
  agent.target_speed = std::max(0.0, target_speed);
  if (accel_limit > 0.0) {
    if (agent.target_speed >= agent.v) {
      agent.max_accel = accel_limit;
    } else {
      agent.max_decel = accel_limit;
    }
  } else {
    agent.max_accel = 2.0;
    agent.max_decel = 3.0;
  }
  // 领航车是队首。收到明确动作后按控制台指定的巡航律执行，避免
  // IDM 内部参数再次限制急刹/恢复加速度；普通 IDM 障碍物保持原语义。
  if (agent.is_lead) {
    agent.use_idm = false;
  }
  return true;
}

bool AgentManager::Accelerate(int id, double delta) {
  auto it = agents_.find(id);
  if (it == agents_.end()) {
    return false;
  }
  return SetSpeed(id, it->second.target_speed + delta);
}

bool AgentManager::ChangeLane(int id, int direction) {
  auto it = agents_.find(id);
  if (it == agents_.end() || lane_source_ == nullptr) {
    return false;
  }
  Agent& agent = it->second;
  if (agent.path_type != AgentPathType::LANE) {
    AWARN << "agent " << id << " is not lane-following, ignore lane change";
    return false;
  }
  // 变道中再下指令时以"当前跟踪的车道"为基准，而不是脚下那条：
  // 反向就是中途折返回原车道，同向就是连着变两条道。
  const int from_id =
      agent.target_lane_id > 0 ? agent.target_lane_id : agent.lane_id;
  const SimLane* lane = lane_source_->GetLane(from_id);
  if (lane == nullptr) {
    return false;
  }
  const int next_id = direction > 0 ? lane->left_id : lane->right_id;
  if (next_id <= 0) {
    AWARN << "agent " << id << " has no lane on that side";
    return false;
  }

  // 只换纯跟踪的参考线，横向由控制器自己收敛过去，没有过渡量要维护
  if (GetLaneGeometry(next_id) == nullptr) {
    return false;
  }
  agent.target_lane_id = next_id;
  // 折返回自己脚下这条车道不算变道，转向灯要灭
  agent.lane_change_direction =
      (next_id == agent.lane_id) ? 0 : (direction > 0 ? 1 : -1);
  return true;
}

bool AgentManager::SetLaneOffset(int id, int direction) {
  auto it = agents_.find(id);
  if (it == agents_.end()) {
    return false;
  }
  Agent& agent = it->second;
  if (agent.path_type != AgentPathType::LANE) {
    AWARN << "agent " << id << " is not lane-following, ignore lane offset";
    return false;
  }
  const int dir = direction > 0 ? 1 : (direction < 0 ? -1 : 0);
  const int now = agent.lane_offset > 0.0 ? 1 : (agent.lane_offset < 0.0 ? -1 : 0);
  // 再按一次同方向就回中心线，两个按钮就能覆盖左/中/右三种状态
  agent.lane_offset = (now == dir) ? 0.0 : dir * HugOffsetOf(agent);
  return true;
}

bool AgentManager::SetLateralOffset(int id, double offset) {
  auto it = agents_.find(id);
  if (it == agents_.end()) {
    return false;
  }
  Agent& agent = it->second;
  if (agent.path_type != AgentPathType::LANE) {
    AWARN << "agent " << id << " is not lane-following, ignore lateral offset";
    return false;
  }
  agent.lane_offset = offset;
  return true;
}

bool AgentManager::MoveTo(int id, double x, double y, double theta,
                           double speed) {
  auto it = agents_.find(id);
  if (it == agents_.end()) {
    return false;
  }
  it->second.x = x;
  it->second.y = y;
  if (!std::isnan(theta)) {
    it->second.theta = theta;
  }
  if (!std::isnan(speed)) {
    // LINE path agent 会在注入间隙按 v 自走(位置平滑插值),
    // target_speed 同步避免 Update 内部把 v 拉回目标值
    it->second.v = speed;
    it->second.target_speed = speed;
  }
  if (lane_source_ != nullptr) {
    it->second.lane_id =
        lane_source_->GetNearestLaneId(x, y, it->second.theta, -1);
    it->second.target_lane_id = it->second.lane_id;
  }
  return true;
}

void AgentManager::Update(double now_sec, double dt, const EgoState& ego) {
  if (lane_source_ == nullptr || dt <= 0.0) {
    return;
  }

  // 只按生命周期淘汰。道路是固定几何（环道还会绕回来），
  // 不能再按"离自车多远"删——环道对面直道上的车横向就差一个直径。
  for (auto it = agents_.begin(); it != agents_.end();) {
    const auto& agent = it->second;
    if (agent.life_time > 0.0 &&
        now_sec - agent.spawn_time_sec > agent.life_time) {
      it = agents_.erase(it);
    } else {
      ++it;
    }
  }

  for (auto& entry : agents_) {
    Agent& agent = entry.second;
    if (agent.path_type == AgentPathType::LINE) {
      UpdateAlongLine(&agent, dt);
    } else {
      UpdateAlongLane(&agent, dt, ego);
    }
  }
}

void AgentManager::UpdateAlongLine(Agent* agent, double dt) {
  agent->a = 0.0;
  agent->v = agent->target_speed;
  agent->x += agent->v * std::cos(agent->theta) * dt;
  agent->y += agent->v * std::sin(agent->theta) * dt;

  agent->trajectory.clear();
  for (double t = 0.0; t <= traj_time_; t += traj_resolution_) {
    agent->trajectory.emplace_back(
        agent->x + agent->v * std::cos(agent->theta) * t,
        agent->y + agent->v * std::sin(agent->theta) * t, agent->theta,
        agent->v, t, agent->v * t);
  }
}

void AgentManager::UpdateAlongLane(Agent* agent, double dt,
                                   const EgoState& ego) {
  if (agent->lane_id < 0) {
    agent->lane_id =
        lane_source_->GetNearestLaneId(agent->x, agent->y, agent->theta, -1);
    agent->target_lane_id = agent->lane_id;
    if (agent->lane_id < 0) {
      // 掉出路网，退化为直线行驶
      agent->path_type = AgentPathType::LINE;
      return;
    }
  }

  // 变道中跟踪目标车道，否则跟踪当前车道
  const int follow_id = agent->target_lane_id != agent->lane_id
                            ? agent->target_lane_id
                            : agent->lane_id;
  const LaneGeometry* geometry = GetLaneGeometry(follow_id);
  if (geometry == nullptr) {
    agent->path_type = AgentPathType::LINE;
    return;
  }

  // 纵向：IDM 跟车 / 巡航
  const double acc = DesiredAcceleration(*agent, *geometry, ego);
  const double previous_v = agent->v;
  double next_v = std::max(0.0, previous_v + acc * dt);
  if (!agent->use_idm &&
      ((acc > 0.0 && next_v > agent->target_speed) ||
       (acc < 0.0 && next_v < agent->target_speed))) {
    next_v = agent->target_speed;
  }
  agent->v = next_v;
  agent->a = dt > 0.0 ? (next_v - previous_v) / dt : 0.0;

  // 开放道路走到尽头就停住，避免冲出路网（环道会绕回来，不用管）
  double s_now = 0.0;
  double l_now = 0.0;
  if (!geometry->segments->GetProjection({agent->x, agent->y}, &s_now,
                                         &l_now)) {
    agent->path_type = AgentPathType::LINE;
    return;
  }
  if (!geometry->is_loop && s_now >= geometry->length - 1e-3) {
    agent->v = 0.0;
    agent->a = 0.0;
  }

  // 横向：纯跟踪，位姿直接由单轮模型积分
  if (!PurePursuitStep(*geometry, dt, agent->v, agent->lane_offset,
                       LaneChangeLookahead(*agent), &agent->x, &agent->y,
                       &agent->theta, &agent->lateral_error)) {
    agent->path_type = AgentPathType::LINE;
    return;
  }

  // 贴到目标车道中心线附近即算变道完成，转向灯随之熄灭
  if (agent->target_lane_id != agent->lane_id &&
      std::fabs(agent->lateral_error) < kLaneChangeDoneLateral) {
    agent->lane_id = agent->target_lane_id;
    agent->lane_change_direction = 0;
  } else if (agent->target_lane_id == agent->lane_id && !geometry->is_loop) {
    // OSM 车道是短片段。驶过片段边界后要推进 lane_id，否则代理一直使用
    // 初始片段的有限拼接线，会在匝道中途把参考线末端当成道路终点停车。
    const int nearest = lane_source_->GetNearestLaneId(
        agent->x, agent->y, agent->theta, agent->lane_id);
    if (nearest > 0 && nearest != agent->lane_id) {
      agent->lane_id = nearest;
      agent->target_lane_id = nearest;
    }
  }

  PredictTrajectory(agent, *geometry);
}

void AgentManager::PredictTrajectory(Agent* agent,
                                     const LaneGeometry& geometry) {
  agent->trajectory.clear();

  // 用与真实步进同一个控制器向前滚：纵向按巡航律收敛到目标速度，
  // 横向跑同一套纯跟踪。这样预测出来的就是它随后真正会走的路径，
  // 变道时不会出现"预测瞬间跳到目标车道中心线"。
  // 纵向不在这里重跑 IDM——预测窗口内邻车也在动，冻结邻车反而失真。
  double x = agent->x;
  double y = agent->y;
  double theta = agent->theta;
  double v = agent->v;
  double travelled = 0.0;
  // 整条预测用同一个前视增量：滚动中偏差会变，但重算它就等于假设变道进度已知
  const double extra_lookahead = LaneChangeLookahead(*agent);
  for (double t = 0.0; t <= traj_time_; t += traj_resolution_) {
    agent->trajectory.emplace_back(x, y, theta, v, t, travelled);

    const double cruise_acc = CruiseAcceleration(
        v, agent->target_speed, agent->max_accel, agent->max_decel);
    const double next_v = std::max(0.0, v + cruise_acc * traj_resolution_);
    v = (cruise_acc > 0.0 && next_v > agent->target_speed) ||
                (cruise_acc < 0.0 && next_v < agent->target_speed)
            ? agent->target_speed
            : next_v;
    const double px = x;
    const double py = y;
    double lateral = 0.0;
    if (!PurePursuitStep(geometry, traj_resolution_, v, agent->lane_offset,
                         extra_lookahead, &x, &y, &theta, &lateral)) {
      break;
    }
    travelled += std::hypot(x - px, y - py);
  }
}

// ---------------- 随机交通流 ----------------

void AgentManager::InitTraffic(const TrafficFlowConfig& config,
                               const PerceptionRange& range) {
  traffic_ = config;
  range_ = range;
  const unsigned int seed =
      traffic_.seed() != 0
          ? traffic_.seed()
          : static_cast<unsigned int>(
                std::chrono::steady_clock::now().time_since_epoch().count());
  traffic_rng_.seed(seed);
  traffic_count_ = 0;
  if (traffic_.enable()) {
    AINFO << "traffic flow enabled: seed " << seed << ", density "
          << traffic_.density_per_km() << " /km/lane, window [-"
          << range_.backward() << ", " << range_.forward() << "] m";
  }
}

double AgentManager::RollLaneOffset(const Agent& agent) {
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  if (unit(traffic_rng_) >= traffic_.lane_offset_ratio()) {
    return 0.0;  // 走中心线
  }
  const double dir = unit(traffic_rng_) < 0.5 ? 1.0 : -1.0;
  return dir * HugOffsetOf(agent);
}

double AgentManager::RollTrafficSpeed() {
  std::normal_distribution<double> dist(traffic_.speed_mean(),
                                        traffic_.speed_stddev());
  return std::max(traffic_.speed_min(),
                  std::min(traffic_.speed_max(), dist(traffic_rng_)));
}

void AgentManager::SetTrafficSpeed(double speed_mean) {
  if (speed_mean <= 0.0) {
    return;
  }
  traffic_.set_speed_mean(speed_mean);
  // 标准差取均值的 20%，上下限 ±2σ。固定标准差在低速档相对均值过宽，
  // 会跑出 1~2 m/s 的准静止车；上下限也必须跟着均值走，否则均值一旦
  // 调到原区间外，所有车都会被钳到同一个速度。
  const double stddev = std::max(0.5, kTrafficSpeedSpread * speed_mean);
  traffic_.set_speed_stddev(stddev);
  traffic_.set_speed_min(std::max(1.0, speed_mean - 2.0 * stddev));
  traffic_.set_speed_max(speed_mean + 2.0 * stddev);
  // 已有的车也重新取一次，否则调完速度要等一整个窗口才看得出变化
  for (auto& entry : agents_) {
    if (entry.second.is_traffic) {
      entry.second.target_speed = RollTrafficSpeed();
    }
  }
}

void AgentManager::SetTrafficDensity(double density_per_km) {
  if (density_per_km <= 0.0) {
    traffic_.set_enable(false);
    // 只清车流生成的车，手动放置的障碍物和领航车保留
    for (auto it = agents_.begin(); it != agents_.end();) {
      it = it->second.is_traffic ? agents_.erase(it) : std::next(it);
    }
    traffic_count_ = 0;
    return;
  }
  traffic_.set_enable(true);
  traffic_.set_density_per_km(density_per_km);
}

bool AgentManager::OutOfSensorRange(const Agent& agent,
                                    const EgoState& ego) const {
  const double dx = agent.x - ego.x;
  const double dy = agent.y - ego.y;
  // 前后阈值不同，先判在自车前还是后。横向不单独设限：欧氏距离已经够，
  // 环道对面那条直道离一个直径远，自然出窗。
  const double forward = dx * std::cos(ego.theta) + dy * std::sin(ego.theta);
  const double limit = forward >= 0.0 ? range_.forward() : range_.backward();
  return std::hypot(dx, dy) > limit;
}

bool AgentManager::PlacementClear(double x, double y, double half_length,
                                  const EgoState& ego, double min_gap) const {
  const double ego_half =
      ego.with_trailer ? trailer_rear_offset_ : tractor_rear_offset_;
  if (std::hypot(x - ego.x, y - ego.y) < min_gap + half_length + ego_half) {
    return false;
  }
  for (const auto& entry : agents_) {
    const Agent& other = entry.second;
    if (std::hypot(x - other.x, y - other.y) <
        min_gap + half_length + 0.5 * other.length) {
      return false;
    }
  }
  return true;
}

std::vector<int> AgentManager::EgoLaneGroup(const EgoState& ego) const {
  std::vector<int> ids;
  const int center =
      lane_source_->GetNearestLaneId(ego.x, ego.y, ego.theta, -1);
  if (center < 0) {
    return ids;
  }
  ids.push_back(center);
  for (int side = 0; side < 2; ++side) {
    int id = center;
    // 上限只是防环形邻接关系里打转，正常路网远到不了
    for (int step = 0; step < 8; ++step) {
      const SimLane* lane = lane_source_->GetLane(id);
      if (lane == nullptr) {
        break;
      }
      const int next = side == 0 ? lane->left_id : lane->right_id;
      if (next <= 0 ||
          std::find(ids.begin(), ids.end(), next) != ids.end()) {
        break;
      }
      ids.push_back(next);
      id = next;
    }
  }
  return ids;
}

bool AgentManager::LaneChangeClear(const Agent& agent, int target_lane_id,
                                   const EgoState& ego) {
  const LaneGeometry* geometry = GetLaneGeometry(target_lane_id);
  if (geometry == nullptr) {
    return false;
  }
  // 把该车投影到目标车道，在那个落点前后要有净空——否则就是贴着别人并线
  double s = 0.0;
  double l = 0.0;
  if (!geometry->segments->GetProjection({agent.x, agent.y}, &s, &l)) {
    return false;
  }
  double x = 0.0;
  double y = 0.0;
  int index = 0;
  if (!geometry->segments->GetXY(s, &x, &y, &index)) {
    return false;
  }
  const double clearance = kTrafficLaneChangeClearance + 0.5 * agent.length;
  // 只看目标车道上的车。若把所有车都算进来，跟车队列里自己的前车
  // （同车道 15m 外、横向一个车道宽）就会一直挡着，永远变不了道。
  const int ego_lane =
      lane_source_->GetNearestLaneId(ego.x, ego.y, ego.theta, -1);
  if (ego_lane == target_lane_id) {
    const double ego_half =
        ego.with_trailer ? trailer_rear_offset_ : tractor_rear_offset_;
    if (std::hypot(x - ego.x, y - ego.y) < clearance + ego_half) {
      return false;
    }
  }
  for (const auto& entry : agents_) {
    const Agent& other = entry.second;
    if (other.id == agent.id) {
      continue;
    }
    // 正在变进来的车也算占了位置
    if (other.lane_id != target_lane_id &&
        other.target_lane_id != target_lane_id) {
      continue;
    }
    if (std::hypot(x - other.x, y - other.y) <
        clearance + 0.5 * other.length) {
      return false;
    }
  }
  return true;
}

bool AgentManager::SpawnTrafficOne(const EgoState& ego, double now_sec,
                                   bool spread) {
  const std::vector<int> lane_ids = EgoLaneGroup(ego);
  if (lane_ids.empty()) {
    return false;
  }

  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::uniform_int_distribution<size_t> lane_pick(0, lane_ids.size() - 1);
  const LaneGeometry* geometry =
      GetLaneGeometry(lane_ids[lane_pick(traffic_rng_)]);
  if (geometry == nullptr) {
    return false;
  }

  const double speed = RollTrafficSpeed();

  const double forward = range_.forward() - kTrafficSpawnInset;
  const double backward = range_.backward() - kTrafficSpawnInset;
  double offset = 0.0;
  if (spread) {
    offset = -backward + unit(traffic_rng_) * (forward + backward);
  } else {
    // 慢车放前边缘、快车放后边缘，新车一律从窗口外往里走
    offset = speed <= ego.v ? forward : -backward;
  }

  double ego_s = 0.0;
  double ego_l = 0.0;
  if (!geometry->segments->GetProjection({ego.x, ego.y}, &ego_s, &ego_l)) {
    return false;
  }
  double s = ego_s + offset;
  if (geometry->is_loop) {
    s = WrapS(s, geometry->length);
  } else if (s < 0.0 || s > geometry->length) {
    // 开放道路走到尽头，那一侧补不了车
    return false;
  }

  double x = 0.0;
  double y = 0.0;
  int index = 0;
  if (!geometry->segments->GetXY(s, &x, &y, &index)) {
    return false;
  }
  const int last = static_cast<int>(geometry->points.size()) - 1;
  const int i0 = std::max(0, std::min(index, last));
  const int i1 = std::min(i0 + 1, last);
  double theta = 0.0;
  if (i1 != i0) {
    theta = (geometry->points[i1] - geometry->points[i0]).Angle();
  } else if (i0 > 0) {
    theta = (geometry->points[i0] - geometry->points[i0 - 1]).Angle();
  }

  const bool is_truck = unit(traffic_rng_) < traffic_.truck_ratio();
  const auto size = DefaultSize(is_truck ? AgentType::TRUCK : AgentType::CAR);
  if (!PlacementClear(x, y, 0.5 * size.length, ego, traffic_.min_gap())) {
    return false;
  }

  // 用位姿而不是 lane_order + s 生成：GetLaneGeometry 走的是
  // GetContinuousLine（OSM 上会拼接前后继），s 的原点与 Spawn 里用的
  // lane->center_line 不是一回事，混用会把车放到别处
  ObstacleConfig config;
  config.set_type(is_truck ? "truck" : "car");
  config.set_path_type("lane");
  config.set_target_speed(speed);
  config.set_use_idm(true);
  config.set_use_pose(true);
  config.set_x(x);
  config.set_y(y);
  config.set_theta(theta);
  const int id = Spawn(config, now_sec);
  if (id < 0) {
    return false;
  }

  Agent& agent = agents_[id];
  agent.is_traffic = true;
  agent.v = speed;
  agent.lane_offset = RollLaneOffset(agent);
  // 首次变道时刻在 [0, interval) 内均匀取：车在窗口里只待
  // 窗口长/相对速度 那么久，按完整周期排会让大多数车没轮到变道就出窗了。
  agent.next_lane_change_sec =
      now_sec + traffic_.lane_change_interval_sec() * unit(traffic_rng_);
  return true;
}

int AgentManager::UpdateTraffic(const EgoState& ego, double now_sec) {
  if (lane_source_ == nullptr) {
    return 0;
  }

  // 1) 出感知窗口的车流车回收。手动放置的障碍物与领航车不动——
  //    手动放的是特意摆在那儿的测试目标，自动删掉会很难用。
  traffic_count_ = 0;
  for (auto it = agents_.begin(); it != agents_.end();) {
    if (!it->second.is_traffic) {
      ++it;
      continue;
    }
    if (OutOfSensorRange(it->second, ego)) {
      it = agents_.erase(it);
    } else {
      ++traffic_count_;
      ++it;
    }
  }

  if (!traffic_.enable()) {
    return traffic_count_;
  }

  // 2) 到点就重掷横向行为（居中 / 贴左线 / 贴右线），并试着随机变道
  if (traffic_.lane_change_interval_sec() > 0.0) {
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    for (auto& entry : agents_) {
      Agent& agent = entry.second;
      if (!agent.is_traffic || now_sec < agent.next_lane_change_sec) {
        continue;
      }
      agent.next_lane_change_sec =
          now_sec + traffic_.lane_change_interval_sec() *
                        (0.5 + 1.5 * unit(traffic_rng_));
      agent.lane_offset = RollLaneOffset(agent);
      if (agent.target_lane_id != agent.lane_id) {
        continue;  // 上一次变道还没走完
      }
      const SimLane* lane = lane_source_->GetLane(agent.lane_id);
      if (lane == nullptr) {
        continue;
      }
      const int direction = unit(traffic_rng_) < 0.5 ? 1 : -1;
      const int next_id = direction > 0 ? lane->left_id : lane->right_id;
      if (next_id <= 0 || !LaneChangeClear(agent, next_id, ego)) {
        continue;
      }
      ChangeLane(agent.id, direction);
    }
  }

  // 3) 补车到目标密度
  const double window_km = (range_.forward() + range_.backward()) / 1000.0;
  const int lane_num = static_cast<int>(EgoLaneGroup(ego).size());
  int target = static_cast<int>(traffic_.density_per_km() * window_km *
                                std::max(1, lane_num));
  target = std::min(target, traffic_.max_count());
  // 缺口过半时（开局、重置、密度调大）在整个窗口内随机铺，
  // 否则新车全挤在两个边缘，min_gap 会把绝大多数尝试挡掉
  const bool spread = traffic_count_ * 2 < target;
  for (int i = 0; i < kTrafficSpawnPerTick && traffic_count_ < target; ++i) {
    if (SpawnTrafficOne(ego, now_sec, spread)) {
      ++traffic_count_;
    }
  }
  return traffic_count_;
}

double AgentManager::DesiredAcceleration(const Agent& agent,
                                         const LaneGeometry& geometry,
                                         const EgoState& ego) const {
  if (!agent.use_idm) {
    return CruiseAcceleration(agent.v, agent.target_speed, agent.max_accel,
                              agent.max_decel);
  }

  const pnc::LineSegments& segs = *geometry.segments;
  double agent_s = 0.0;
  double agent_l = 0.0;
  segs.GetProjection({agent.x, agent.y}, &agent_s, &agent_l);
  const double front_edge_s = agent_s + 0.5 * agent.length;

  double min_gap = std::numeric_limits<double>::max();
  double front_s = 0.0;
  double front_v = 0.0;
  bool found = false;

  auto consider = [&](double other_s, double other_v, double other_l) {
    if (std::fabs(other_l - agent_l) > 2.0) {
      return;
    }
    double gap = other_s - front_edge_s;
    // 环道上接缝两侧的 s 差会是一整圈的负值，折算回去才认得出这是前车
    if (geometry.is_loop && gap < 0.0) {
      gap += geometry.length;
    }
    if (gap <= 0.0 || gap > kFrontSearchRange) {
      return;
    }
    if (gap < min_gap) {
      min_gap = gap;
      // 用折算后的 gap 反推，环道接缝处不能直接拿 other_s
      front_s = front_edge_s + gap;
      front_v = other_v;
      found = true;
    }
  };

  // 自车也是潜在前车，取其车尾投影
  double ego_s = 0.0;
  double ego_l = 0.0;
  if (segs.GetProjection({ego.x, ego.y}, &ego_s, &ego_l)) {
    const double rear = ego.with_trailer ? trailer_rear_offset_
                                         : tractor_rear_offset_;
    consider(ego_s - rear, ego.v, ego_l);
  }

  for (const auto& entry : agents_) {
    const Agent& other = entry.second;
    if (other.id == agent.id) {
      continue;
    }
    double other_s = 0.0;
    double other_l = 0.0;
    if (!segs.GetProjection({other.x, other.y}, &other_s, &other_l)) {
      continue;
    }
    consider(other_s - 0.5 * other.length, other.v, other_l);
  }

  if (!found) {
    front_s = front_edge_s + kFarAwayDistance;
    front_v = agent.target_speed;
  }

  pnc::IDMParam param;
  param.kDesiredVelocity = agent.target_speed;
  pnc::IDMState state(front_edge_s, agent.v, front_s, front_v);
  double acc = 0.0;
  if (!pnc::IntelligentDriverModel::GetAccDesiredAcceleration(param, state,
                                                              &acc)) {
    return 0.0;
  }
  return std::max(acc, -param.kHardBrakingDeceleration);
}

}  // namespace simulator
}  // namespace deepway
