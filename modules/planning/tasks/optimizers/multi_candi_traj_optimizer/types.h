/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_

#include <Eigen/Dense>
#include <string>
#include <unordered_map>
#include <vector>
#include "common/obstacle/obstacle.h"
#include "common/filter/mean_filter.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.h"

namespace deepway {
namespace planning {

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
};

struct ObstacleInfo {
  const Obstacle* obstacle_ptr = nullptr;
  double s = 0.0;      // 纵向位置（缓存中为障碍物起始s；查询结果中为与自车的距离）
  double v = 0.0;      // 速度（跟踪估算的初始速度 v0）
  double a = 0.0;      // 加速度（跟踪估算的加速度 a_est）
};

// Pre-computed obstacle SL boundary cache for a single obstacle across time steps
struct ObstacleSLEntry {
  ObstacleInfo obs_info;  // 障碍物指针及估算的 s、a_est（IDM 前馈用）
  bool is_static = false;
  // For static obstacles: single SL boundary (time-invariant)
  // For dynamic obstacles: SL boundaries indexed by time step
  std::vector<SLBoundary> sl_boundaries;
  // Pre-computed velocity at each time step, parallel to sl_boundaries
  // Static: velocities[0] = 0; Dynamic: velocities[i] = v(t_i) = v0 + a_est * t_i (clamped >= 0)
  std::vector<double> velocities;
  // Whether this obstacle is always behind ego or always off-lane (pre-filtered)
  bool filtered = false;
};

// Cache type: obstacle_id -> ObstacleSLEntry
using ObstacleSLCache = std::unordered_map<std::string, ObstacleSLEntry>;

struct CandidateTrajectory {
  std::string lane_id;
  std::string label;  // "follow", "cruise", or empty for default
  std::vector<Control> controls;
  std::vector<State> reference;

  CandidateTrajectory() = default;

  CandidateTrajectory(std::string _lane_id, std::vector<Control>&& _controls,
                      std::vector<State>&& _reference,
                      std::string _label = "")
      : lane_id(_lane_id),
        label(std::move(_label)),
        controls(std::move(_controls)),
        reference(std::move(_reference)) {}
};

struct EvaluatorCandidate {
  std::string lane_id;
  std::string label;  // "follow", "cruise", or empty for default
  std::vector<State> states;   // [x, y, theta, v]
  std::vector<Control> controls; // [acc, steer]
  std::vector<State> reference;
  double cost;
};

struct TrackedObstacleState {
  double prev_speed = 0.0;
  double estimated_acc = 0.0;
  double current_speed = 0.0;
  pnc::MeanFilter acc_filter;

  TrackedObstacleState() = default;
  explicit TrackedObstacleState(double speed, double acc,
                                std::uint_fast8_t filter_window_size)
      : prev_speed(speed),
        estimated_acc(acc),
        current_speed(speed),
        acc_filter(filter_window_size) {}
};

} // namespace planning
} // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TYPES_H_
