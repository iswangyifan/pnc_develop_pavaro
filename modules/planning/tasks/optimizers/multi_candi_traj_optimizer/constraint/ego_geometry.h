/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EGO_GEOMETRY_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EGO_GEOMETRY_H_

#include <vector>

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"

namespace deepway {
namespace planning {

constexpr double kRearClearBuffer = 0.5;  // m

// 后轴到车尾。挂车按车速渐进计入：低速当没挂车，高速按真实长度，
// 中间线性。低速紧弯铰接角能到 30 度，挂车实际往弯内切，而这个盒子只会跟着牵引
// 车航向往弯外扫，方向是反的，不如不算。
double RearReach(const pnc::TruckConfig& truck, double ego_speed);

// 挂车按真实长度算的后轴到车尾，与车速无关。用于剪枝半径这类宁大勿小的地方。
double MaxRearReach(const pnc::TruckConfig& truck);

// 横向安全余量，按车速线性插值：车辆 10km/h 以下取 base，70km/h 以上
// base + 0.7；行人、骑车人 30km/h 以下 base + 0.3，60km/h 以上 base + 0.7。
double SpeedDependentLatMargin(const ConstraintConfig& config,
                               double ego_speed, bool vulnerable = false);

// 前向安全余量（跟车距离）：30km/h 以上取配置值，静止退到停车间距，其间线性插值。
double SpeedDependentLonMargin(const ConstraintConfig& config,
                               double ego_speed);

// 自车参考点到含余量轮廓最远角点的距离，即碰撞多边形外接圆里的自车分量。
// 最远角点可能在车头，也可能在挂车尾，取两者大的。
double EgoCollisionReach(const pnc::TruckConfig& truck, double lon_margin,
                         double lat_margin);

// 逐步的自车反射轮廓。只跟航向和余量有关，与障碍物无关，故按步共用。
struct EgoFootprints {
  std::vector<std::vector<PolyPoint>> full;  // 含安全余量
  std::vector<std::vector<PolyPoint>> geo;   // 纯车身
};

EgoFootprints MakeEgoFootprints(const pnc::TruckConfig& truck,
                                const std::vector<State>& X_ref,
                                double lon_margin, double lat_margin);

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_EGO_GEOMETRY_H_
