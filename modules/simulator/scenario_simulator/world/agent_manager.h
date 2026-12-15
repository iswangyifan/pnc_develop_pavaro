/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_WORLD_AGENT_MANAGER_H_
#define SIMULATOR_SCENARIO_SIMULATOR_WORLD_AGENT_MANAGER_H_

#include <limits>
#include <map>
#include <memory>
#include <random>
#include <vector>

#include "common/math/line_segments.h"
#include "sim_scenario.pb.h"
#include "world/agent.h"
#include "world/lane_source.h"
#include "world/world_state.h"

namespace deepway {
namespace simulator {

// 障碍物的生成 / 步进 / 交互命令。
// 移植自 perception_simulator 的 object.cc + UpdateObject + CalculateDesiredAcceleration。
class AgentManager {
 public:
  void Init(const LaneSource* lane_source);

  // 按场景配置批量生成，返回生成个数
  int SpawnFromConfig(
      const google::protobuf::RepeatedPtrField<ObstacleConfig>& configs,
      double now_sec);

  // 交互生成：位姿给 local 坐标，返回分配的 id，失败返回 -1
  int Spawn(const ObstacleConfig& config, double now_sec);

  // 在自车前方 init_gap 处生成领航车，id 由调用方给（必须是 99990+pos-1）。
  // 领航车就是一个 is_lead 的普通 agent，调速/变道复用同一套命令。
  int SpawnLead(const LeadVehicleConfig& config, int id, const EgoState& ego,
                double now_sec);
  const Agent* lead_agent() const;

  bool Remove(int id);
  // 清空障碍物；keep_lead 为真时保留领航车
  void Clear(bool keep_lead = false);

  // 交互命令
  // accel_limit > 0 时限制本次加速/减速幅值；否则恢复默认 2.0/3.0。
  bool SetSpeed(int id, double target_speed, double accel_limit = 0.0);
  bool Accelerate(int id, double delta);
  // direction: +1 左变道，-1 右变道
  bool ChangeLane(int id, int direction);
  // 贴线行驶：+1 贴左侧车道线，-1 贴右侧，再按一次同方向回中心线
  bool SetLaneOffset(int id, int direction);
  // 直接给横向偏移量 m，正=左。可以超出车道线，用来做缓慢挤入。
  bool SetLateralOffset(int id, double offset);
  // 拖拽/轨迹注入摆位。theta/speed 传 NaN 表示不修改对应字段；
  // 逐帧注入时同时给 (x, y, theta, speed)：位置钉到查表值，速度供
  // 注入间隙 LINE path 自走(平滑插值)且感知输出的 velocity 字段正确
  bool MoveTo(int id, double x, double y,
              double theta = std::numeric_limits<double>::quiet_NaN(),
              double speed = std::numeric_limits<double>::quiet_NaN());

  void Update(double now_sec, double dt, const EgoState& ego);

  // ---- 随机交通流 ----
  // 感知窗口内维持车流：出窗的回收，缺口在窗口边缘补新车，
  // 因此车数只与密度有关，与仿真时长无关。
  void InitTraffic(const TrafficFlowConfig& config,
                   const PerceptionRange& range);
  // 运行时改密度，<=0 表示关闭并清空车流
  void SetTrafficDensity(double density_per_km);
  // 运行时改平均车速；已有的车也会按新分布重新取速
  void SetTrafficSpeed(double speed_mean);
  // 每帧调用；返回当前车流车数
  int UpdateTraffic(const EgoState& ego, double now_sec);
  const TrafficFlowConfig& traffic_config() const { return traffic_; }
  int traffic_count() const { return traffic_count_; }

  const std::map<int, Agent>& agents() const { return agents_; }

 private:
  // 车道几何缓存：车道是静态的，每步重建 LineSegments 太贵，
  // 预测外推每帧要走 80 步，更离不开缓存。
  struct LaneGeometry {
    std::vector<pnc::Vec2d> points;
    std::unique_ptr<pnc::LineSegments> segments;
    // 折线总长（不是配置的解析长度），s 的绕回与钳位都以它为准
    double length = 0.0;
    double width = 3.75;
    bool is_loop = false;
  };
  const LaneGeometry* GetLaneGeometry(int lane_id);
  // SpawnLead 两条放置路径（按车道 / 按点击位姿）的公共收尾
  int FinishSpawnLead(const ObstacleConfig& obs, const LeadVehicleConfig& config,
                      double now_sec);

  void UpdateAlongLine(Agent* agent, double dt);
  void UpdateAlongLane(Agent* agent, double dt, const EgoState& ego);

  // 用障碍物自身的纵横向控制律向前滚 traj_time_，写入 agent->trajectory。
  // 与真实步进跑同一个纯跟踪控制器，预测才不会和实际走的路不一致。
  void PredictTrajectory(Agent* agent, const LaneGeometry& geometry);
  // 巡航律：按加/减速限值向目标速度收敛，预测外推用（不重跑邻车 IDM）
  static double CruiseAcceleration(double v, double target_speed,
                                    double max_accel, double max_decel);

  // 纯跟踪（pure pursuit）横向控制的一步：以 geometry 的中心线为参考路径，
  // 取前视点算转向曲率，再按单轮模型积分位姿。
  // 朝向由模型自带，因此行进方向恒等于车头朝向——不会出现"斜着走"。
  // v <= 0 时只回填 lateral 不积分，静止障碍物因此停在原位姿。
  // 返回 false 表示投影不上参考线（掉出路网）。
  // lateral_bias：参考线相对中心线的横向偏移（正值向左），贴线行驶用。
  // lateral 回填的是相对该参考线的跟踪误差，不是相对中心线的距离。
  static bool PurePursuitStep(const LaneGeometry& geometry, double dt, double v,
                              double lateral_bias, double extra_lookahead,
                              double* x, double* y, double* theta,
                              double* lateral);
  // 变道期间额外拉长的前视距离，不在变道时为 0
  double LaneChangeLookahead(const Agent& agent);
  // 贴线偏移量：车侧边正好压在车道线上
  double HugOffsetOf(const Agent& agent);

  // IDM 期望加速度：前车取同车道最近者，自车也算前车
  double DesiredAcceleration(const Agent& agent, const LaneGeometry& geometry,
                             const EgoState& ego) const;

  // ---- 随机交通流内部实现 ----
  // 补一辆车，成功返回 true。稳态下慢车放前边缘、快车放后边缘，
  // 这样新车总是从窗口外往里走，不会凭空出现在自车眼前；
  // spread 为真时改在整个窗口内随机取位置，用于开局/重置时一次铺满。
  bool SpawnTrafficOne(const EgoState& ego, double now_sec, bool spread);
  // 自车所在车道及其左右邻道。OSM 的 lanes() 是全图车道，
  // 不能拿它的条数当"这条路有几个车道"，必须从自车脚下往两边走。
  std::vector<int> EgoLaneGroup(const EgoState& ego) const;
  // 目标车道在该车当前纵向位置附近有没有空位
  bool LaneChangeClear(const Agent& agent, int target_lane_id,
                       const EgoState& ego);
  // 该点与所有已有车辆（含自车）的最近净距是否满足要求
  bool PlacementClear(double x, double y, double half_length,
                      const EgoState& ego, double min_gap) const;
  // 自车前后感知窗口的判定：返回 true 表示已出窗
  bool OutOfSensorRange(const Agent& agent, const EgoState& ego) const;
  // 横向行为：按 lane_offset_ratio 掷 居中 / 贴左线 / 贴右线，返回偏移量 m
  double RollLaneOffset(const Agent& agent);
  // 按 N(mean, stddev) 取速并钳到 [min, max]
  double RollTrafficSpeed();

 private:
  const LaneSource* lane_source_ = nullptr;
  std::map<int, Agent> agents_;
  std::map<int, LaneGeometry> lane_cache_;
  int next_id_ = 1;

  TrafficFlowConfig traffic_;
  PerceptionRange range_;
  std::mt19937 traffic_rng_;
  int traffic_count_ = 0;

  double traj_time_ = 8.0;
  double traj_resolution_ = 0.1;

  // 自车后轴到车尾的距离（挂车/无挂车两种）
  double tractor_rear_offset_ = 1.5;
  double trailer_rear_offset_ = 12.0;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_WORLD_AGENT_MANAGER_H_
