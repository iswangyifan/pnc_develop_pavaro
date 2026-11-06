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

// 后轴到车尾，挂车按车速线性计入：低速不计，高速按真实长度。低速急弯中挂车
// 向弯内切，而沿牵引车航向的盒子会扫向弯外，方向相反。
double RearReach(const pnc::TruckConfig& truck, double ego_speed);

// 按挂车真实长度算的后轴到车尾，用于剪枝半径等需保守估计的场合
double MaxRearReach(const pnc::TruckConfig& truck);

// 横向安全余量，按车速线性插值：车辆 10km/h 以下取 base，70km/h 以上
// base + 0.7；行人、骑车人 30km/h 以下 base + 0.3，60km/h 以上 base + 0.7；
// 大车在车辆基础上再加 0.2 m，但不超过 70km/h 的余量（约 53km/h 起逐渐收掉）。
double SpeedDependentLatMargin(const ConstraintConfig& config,
                               double ego_speed, bool vulnerable = false,
                               bool large = false);

// 前向安全余量（跟车距离）：30km/h 以上取配置值，静止退到停车间距，其间线性插值。
double SpeedDependentLonMargin(const ConstraintConfig& config,
                               double ego_speed);

// 参考点到含余量轮廓最远角点（车头或挂车尾）的距离，即碰撞多边形外接半径中
// 的自车分量。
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
