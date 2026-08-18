/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_

#include <Eigen/Dense>
#include <string>
#include <unordered_map>
#include <vector>
#include <memory>
#include "common/obstacle/obstacle.h"
#include "common/reference_line_info/reference_line_info.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.h"

namespace deepway {
namespace planning {

// EUDM 前向仿真的一个 realized scenario。候选轨迹只持有指针，需要读内容的
// 编译单元包含 eudm_adapter.h。
class EudmScenario;

// Define dimensions for compile-time optimization
constexpr int DIM_X = 4; // x, y, theta, v
constexpr int DIM_U = 2; // acc, steering_rate (or steering_angle depending on model)

// Eigen Type Definitions
using State = Eigen::Matrix<double, DIM_X, 1>;
using Control = Eigen::Matrix<double, DIM_U, 1>;
using Position = Eigen::Matrix<double, 2, 1>;  // x, y

// Jacobian Types
using MatrixA = Eigen::Matrix<double, DIM_X, DIM_X>;
using MatrixB = Eigen::Matrix<double, DIM_X, DIM_U>;

// Cost Derivative Types
using GradientX = Eigen::Matrix<double, DIM_X, 1>;
using GradientU = Eigen::Matrix<double, DIM_U, 1>;
using HessianXX = Eigen::Matrix<double, DIM_X, DIM_X>;
using HessianUU = Eigen::Matrix<double, DIM_U, DIM_U>;
using HessianUX = Eigen::Matrix<double, DIM_U, DIM_X>;

// Gain Types
using MatrixK = Eigen::Matrix<double, DIM_U, DIM_X>;
using VectorD = Eigen::Matrix<double, DIM_U, 1>;

struct AdmmData {
  double sigma;                   // Penalty parameter
  std::vector<State> z_x;         // Consensus variable for states
  std::vector<Control> z_u;       // Consensus variable for controls
  std::vector<State> lambda_x;    // Dual variable for states
  std::vector<Control> lambda_u;  // Dual variable for controls
};

struct StepAdmmData {
  double sigma;
  State z_x;
  Control z_u;
  State lambda_x;
  Control lambda_u;

  StepAdmmData() = default;

  StepAdmmData(double _sigma, const State& _zx, const Control& _zu,
               const State& _lambda_x, const Control& _lambda_u)
      : sigma(_sigma),
        z_x(_zx),
        z_u(_zu),
        lambda_x(_lambda_x),
        lambda_u(_lambda_u) {}
};

// Obstacle Structure
struct ObstacleEllipse {
  const Obstacle* obstacle_ptr;
  double a;                       // Semi-major axis (legacy ellipse path)
  double b;                       // Semi-minor axis (legacy ellipse path)
  std::vector<State> prediction;  // Predicted trajectory over horizon
  // Per-step Minkowski collision polygons (obstacle (+) reflected ego footprint),
  // populated by BuildCollisionPolygons; size == horizon + 1. Empty when the
  // polygon projection path is disabled. See constraint_projection.cc.
  std::vector<ConvexCollisionPoly> collision_polys;
  // 同上，但只含车身尺寸，不含任何安全余量。用于读绕行法向和量车身实际重叠：
  // 这两件事都只应由物理量决定，舒适上差几厘米不构成必须绕开的理由。
  std::vector<ConvexCollisionPoly> geo_polys;
};

// 一个候选 = EUDM 的一条 future 重采样后的初始解 + 求解它所需的全部上下文。
// 车道只是 future 的一个属性（用来定位参考线），不是任务的划分维度。
struct CandidateTrajectory {
  std::string lane_id;
  std::string label;
  std::vector<Control> controls;
  std::vector<State> reference;
  // ADMM 的约束全部建在参考线的 Frenet 系上（路沿、障碍物横向投影、权重调度），
  // EUDM 只给状态和控制，所以参考线仍是必需的。
  std::shared_ptr<ReferenceLineInfo> ref_line_info;
  // 该候选对应的 EUDM 推演，指向 frame->eudm_data()，仅本帧有效。
  const EudmScenario* eudm_scenario = nullptr;
  // 决策层是否允许本候选整车跨出车道（LANE_KEEPING / PLATOON_FOLLOWING 为
  // false）。不跑 EUDM 的场景保持 true：没有决策信息就不额外限制。
  bool eudm_allow_cross_lane = true;
  double eudm_cost = 0.0;
};

struct EvaluatorCandidate {
  std::string lane_id;
  std::string label;  // "follow", "cruise", or empty for default
  std::vector<State> states;   // [x, y, theta, v]
  std::vector<Control> controls; // [acc, steer]
  std::vector<State> reference;
  const EudmScenario* eudm_scenario = nullptr;  // 同 CandidateTrajectory
  double eudm_cost = 0.0;                       // 同 CandidateTrajectory
  double cost;
};

} // namespace planning
} // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
