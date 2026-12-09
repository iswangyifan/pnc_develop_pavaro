/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_SCENARIO_SIMULATOR_WORLD_EGO_DYNAMICS_H_
#define SIMULATOR_SCENARIO_SIMULATOR_WORLD_EGO_DYNAMICS_H_

#include <string>
#include <vector>

#include "world/world_state.h"

namespace deepway {
namespace simulator {

enum class ControlMode {
  PERFECT = 0,     // 直接沿规划轨迹走，不经过 control
  KINEMATICS = 1,  // 自行车模型，吃 control 的加速度 + 转角
  TORQUE = 2,      // 同上，但纵向由轮扭矩经纵向动力学换算加速度
};

// 来自 /pnc/control 的一帧指令
struct ControlInput {
  double acceleration = 0.0;   // m/s^2
  double deceleration = 0.0;   // m/s^2，负值
  double wheel_torque = 0.0;   // N·m
  double vehicle_mass = 0.0;   // kg，<=0 表示用配置默认值
  double steering = 0.0;       // deg，方向盘转角
  bool is_estop = false;
  bool valid = false;
};

// PERFECT 模式下跟随的规划轨迹（由调用方从 /pnc/planning 转换而来）
struct TrajectorySample {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double theta_sub = 0.0;  // 挂车朝向
  double kappa = 0.0;
  double v = 0.0;
  double a = 0.0;
  double relative_time = 0.0;
};

struct PlanningTrajectory {
  double timestamp_sec = 0.0;
  std::vector<TrajectorySample> points;
};

// 牵引车 + 挂车运动学，移植自 dynamic_model_simulator/src/dynamic_model.cpp。
// 不依赖任何中间件：输入 ControlInput / PlanningTrajectory，输出 EgoState。
class EgoDynamics {
 public:
  // control_mode: "p" / "k" / "t"
  bool Init(const std::string& control_mode, bool with_trailer);

  // 把 ego 复位到指定位姿，挂车摆正
  void Reset(EgoState* ego) const;

  // 按 dt 推进一步；PERFECT 模式用 trajectory，其余用 control
  void Step(double now_sec, double dt, const ControlInput& control,
            const PlanningTrajectory& trajectory, EgoState* ego);

  ControlMode control_mode() const { return control_mode_; }

 private:
  void StepKinematics(double dt, const ControlInput& control, EgoState* ego);
  void StepPerfect(double now_sec, const PlanningTrajectory& trajectory,
                   EgoState* ego);
  // 由轮扭矩与行驶阻力反算纵向加速度
  double AccFromTorque(double torque, double mass, double v) const;
  // 由牵引车位姿与铰接角推出挂车后轴位置
  void UpdateTrailerPose(EgoState* ego) const;

 private:
  ControlMode control_mode_ = ControlMode::KINEMATICS;
  bool with_trailer_ = false;

  double tractor_wheel_base_ = 5.9;
  double trailer_wheel_base_ = 4.65;
  // 牵引车后轴到鞍座的距离，>0 表示鞍座在后轴之后
  double rear_axle_to_hitch_ = 0.0;
  double steer_ratio_ = 24.85;

  double min_acc_ = -5.0;
  double max_acc_ = 2.0;
  double min_speed_ = -20.0 / 3.6;
  double max_speed_ = 100.0 / 3.6;

  // 纵向动力学参数（TORQUE 模式）
  double wheel_radius_ = 0.525;
  double default_mass_ = 11446.0;
  double physical_mass_override_ = 0.0;
  double rolling_resistance_ = 0.015;
  double drag_coefficient_ = 0.8;
  double frontal_area_ = 8.5;
  double air_density_ = 1.2258;
  double slope_ = 0.0;

  // PERFECT 模式的轨迹索引缓存
  int prev_point_index_ = 0;
  int next_point_index_ = 0;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_SCENARIO_SIMULATOR_WORLD_EGO_DYNAMICS_H_
