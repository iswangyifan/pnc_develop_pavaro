/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_WORLD_AGENT_H_
#define SIMULATOR_SCENARIO_SIMULATOR_WORLD_AGENT_H_

#include <string>
#include <vector>

namespace deepway {
namespace simulator {

enum class AgentType {
  UNKNOWN = 0,
  CAR = 1,
  TRUCK = 2,
  PEDESTRIAN = 3,
  BICYCLE = 4,
  STATIC = 5,
};

enum class AgentPathType {
  LANE = 0,  // 沿车道中心线行驶，可变道，可开 IDM 跟车
  LINE = 1,  // 沿初始朝向直线行驶
};

std::string AgentTypeName(AgentType type);
AgentType AgentTypeFromString(const std::string& name);
AgentPathType AgentPathTypeFromString(const std::string& name);

struct AgentTrajectoryPoint {
  AgentTrajectoryPoint() = default;
  AgentTrajectoryPoint(double _x, double _y, double _theta, double _v,
                       double _t, double _s = 0.0)
      : x(_x), y(_y), theta(_theta), v(_v), t(_t), s(_s) {}

  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double v = 0.0;
  double t = 0.0;
  double s = 0.0;
  double kappa = 0.0;
};

// 一个仿真障碍物。位姿均为 local 坐标，发布时再转到车身坐标系。
struct Agent {
  int id = 0;
  AgentType type = AgentType::CAR;
  AgentPathType path_type = AgentPathType::LANE;

  double length = 4.8;
  double width = 2.0;
  double height = 1.6;

  // IDM 的期望速度，也是无前车时的巡航速度
  double target_speed = 0.0;
  // <=0 表示永不消失
  double life_time = -1.0;
  double spawn_time_sec = 0.0;
  bool use_idm = false;
  // 非 IDM 巡航及领航动作的速度变化限值 m/s^2。
  double max_accel = 2.0;
  double max_decel = 3.0;

  // 运行时状态
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double v = 0.0;
  double a = 0.0;
  int lane_id = -1;

  // 位姿即状态：横向由纯跟踪控制器闭环收敛到目标车道中心线，
  // 位置和朝向都按单轮模型积分，不再有"横向偏移插值"这类中间量。
  // 鼠标放在哪儿、拖成什么朝向，就从那个位姿开始跟踪。

  // 变道：target_lane_id != lane_id 时纯跟踪的参考线换成目标车道，
  // 横向偏差收敛到阈值内即算完成
  int target_lane_id = -1;
  // 变道方向 1=左 -1=右 0=无。领航车据此发转向灯与 maneuver_type，
  // planning 的 LeadVehicle 靠转向灯判断领航车变道。
  int lane_change_direction = 0;
  // 相对车道中心线的横向偏移 m，正=左。可以超出车道线，用来做缓慢挤入。
  // 与变道不同，它不打转向灯——正好用来验 planning 会不会把贴线误判成变道。
  double lane_offset = 0.0;
  // 当前相对跟踪参考线（中心线 + 贴线偏移）的横向偏差 m
  double lateral_error = 0.0;

  // 随机交通流生成的车：出感知窗口会被自动回收，手动放置的障碍物不会。
  // next_lane_change_sec 是下一次随机变道的时刻。
  bool is_traffic = false;
  double next_lane_change_sec = 0.0;

  // 领航车：额外发布 chassis / 车身信号 / v2v 定位
  bool is_lead = false;
  // 领航车整车质量 t 与车辆 id，只在 is_lead 时有意义
  double weight_ton = 0.0;
  std::string vehicle_id;

  std::vector<AgentTrajectoryPoint> trajectory;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_WORLD_AGENT_H_
