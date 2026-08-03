/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_WORLD_WORLD_STATE_H_
#define SIMULATOR_SCENARIO_SIMULATOR_WORLD_WORLD_STATE_H_

#include <string>
#include <vector>

#include "common/math/vec2d.h"

namespace deepway {
namespace simulator {

// OCC 多边形障碍物（/perception/em/occ_polygons）。
// 不做成 Agent：它没有速度/车道/IDM/预测轨迹，只是一圈轮廓点。
// 点存 local 坐标，发布时转成车身坐标（消费侧靠 localize_state 做 PathPointPropagate）。
struct OccPolygon {
  int id = 0;
  std::vector<pnc::Vec2d> points;
};

// 自车状态，位姿为牵引车后轴中心在 local 坐标下的值
struct EgoState {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double v = 0.0;
  double a = 0.0;
  double kappa = 0.0;
  // 前轮转角(rad)，乘 steer_ratio 得方向盘转角
  double front_wheel_angle = 0.0;
  // 当前生效的轮扭矩(N·m)，回填到底盘 motor_torque_actual 供控制闭环
  double wheel_torque = 0.0;

  bool with_trailer = false;
  double trailer_x = 0.0;
  double trailer_y = 0.0;
  double trailer_theta = 0.0;
};

// 编队状态机的运行时值，控制台可改。发布到 /psc/state_output。
struct PlatoonRuntime {
  // PsmState.PsmStateType，13 = FOLLOW_PLATOONING
  unsigned int state = 13;
  // 0=领航车 -1=自由车 1=第一跟随车。为 0 时 planning 直接丢弃领航车。
  int vehicle_pos = 1;
  std::string vehicle_id = "ego";
  // kph；PlatoonInstruction 除以 3.6 得目标车速
  double target_speed_kph = 79.2;
  double target_time_headway = 1.0;
  // t；转换层会乘 1000 变 kg
  double vehicle_weight_ton = 40.0;
  double vehicle_length = 16.5;
  // VehicleBodyInfo.leader_vehicle_mode_req：1=LANE_CRUISE 2=TRAJ_FOLLOW。
  // 1/2 之外的值转换层一律当 MODE_NULL(0)。
  unsigned int leader_vehicle_mode_req = 2;

  // 领航车在 planning 里的 id，由 vehicle_pos 决定
  int lead_vehicle_id() const { return 99990 + vehicle_pos - 1; }
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_WORLD_WORLD_STATE_H_
