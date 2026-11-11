/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PARAMS_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PARAMS_H_

// 约束层几个文件共用的常量，只有一个文件用的留在那个 .cc 里。

namespace deepway {
namespace planning {

// 可达性上限用的加速度。
constexpr double kLonDecelLimit = 2.0;  // m/s^2

// 转角速率上限由它换算：横向 jerk ≈ v²·δ̇/L。
constexpr double kLatJerkLimit = 1.0;  // m/s^3

// 车身到边界的最小硬间距
constexpr double kRoadBoundsLimitBuffer = 0.3;  // m

// 静止小目标的横向余量比车辆少这么多
constexpr double kSmallLatMarginCut = 0.4;  // m

// 预测全程低于这个速度算静止
constexpr double kStationarySpeed = 0.5;  // m/s

// 车道线为障碍物让位所需的法向贴合度，更斜的墙语义为跟随，应减速
constexpr double kLaneYieldNormalDot = 0.9;

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PARAMS_H_
