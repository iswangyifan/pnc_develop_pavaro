/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_ILQR_SOLVER_H_
#define PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_ILQR_SOLVER_H_

#include <vector>

#include "planning_task_config.pb.h"
#include "tasks/optimizers/trajectory_optimizer/type.h"
#include "tasks/optimizers/trajectory_optimizer/barrier_function.h"
#include "tasks/optimizers/trajectory_optimizer/vehicle_model.h"
#include "pnc_point.pb.h"
#include "truck_config.pb.h"


namespace deepway {
namespace planning {

class IlqrSolver {
 public:
  IlqrSolver() = default;
  ~IlqrSolver() = default;

  void Init(
      const IlqrSolverConfig& config, 
      const int num_of_disc,
      const double dt,
      const double horizon,
      const bool handle_lane_constraints);

  void UpdateWeight(
    const TrajectoryWeight& lqr_weight,
    const TrajectoryWeight& ilqr_weight);

  bool Optimize(
      const pnc::TrajectoryPoint& satrt_point,
      const std::vector<pnc::TrajectoryPoint>& coarse_trajectory,
      const CorridorConstraints& corridor,
      const LaneConstraints& left_lane_constraints,
      const LaneConstraints& right_lane_constraints,
      std::vector<pnc::TrajectoryPoint>* const opt_trajectory);

 private:
  void Nornalize(
      const StateSE2& origin,
      State* const state);

  void DeNornalize(
      const StateSE2& origin,
      State* const state);

  void UpdateLqrAndIlqrMatrix();

  bool CheckConstraints(
      const CorridorConstraints& corridor,
      const LaneConstraints& left_lane_constraints,
      const LaneConstraints& right_lane_constraints);
  
  void TransformToState(
      const pnc::TrajectoryPoint& tp,
      State* const state);

  void GetOptTrajectory(
      std::vector<pnc::TrajectoryPoint>* const opt_trajectory);

  void TransformToTrajectoryPoint(
      const State& state,
      pnc::TrajectoryPoint* const tp);

  void UpdateGoalsInfo(
      const std::vector<pnc::TrajectoryPoint>& coarse_trajectory);

  void CalNominalTrajectory(
      std::vector<State>* const states,
      std::vector<Control>* const controls);

  void ClampControl(Control* const control);

  bool IlqrIteration(
      const CorridorConstraints& corridor,
      const LaneConstraints& left_lane_constraints,
      const LaneConstraints& right_lane_constraints,
      std::vector<pnc::TrajectoryPoint>* const opt_trajectory);

  bool Backward(const double lambda);

  void Forward(const double alpha);

  double TotalCost(
      const std::vector<State>& states,
      const std::vector<Control>& controls,
      const CorridorConstraints& corridor);

  double ObjectiveCost(
      const std::vector<State>& states,
      const std::vector<Control>& controls);
    
  double DynamicsCost(
      const std::vector<State>& states,
      const std::vector<Control>& controls);

  double CorridorCost(const CorridorConstraints& corridor);

  double LaneCost();

  Constraint FindNeastLaneSegmentConstraint(
      const double x, 
      const double y, 
      const LaneConstraints& Lane_constraints);

  void Jacbian(
      const int node_index,
      const State& state,
      const Control& control,
      const NodeConstraints& node_constraints,
      State* const jacbian_state, 
      Control* const jacbian_control);

  void ObjectiveJacbian(
      const State& goal,
      const State& state,
      const Control& control,
      State* const jacbian_state, 
      Control* jacbian_control);

  void DynamicsJacbian(
      const State& state,
      const Control& control,
      State* const jacbian_state, 
      Control* jacbian_control);

  void CorridorJacbian(
      const int node_index,
      const NodeConstraints& node_constraints,
      State* const jacbian_state);

  void LaneJacbian(
      const int node_index,
      State* const jacbian_state);

  void Hessian(
      const int node_index,
      const State& state,
      const Control& control,
      const NodeConstraints& node_constraints,
      Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state, 
      Eigen::Matrix<double, kControlNum, kControlNum>* const hessian_control);

  void ObjectiveHessian(
      const State& state,
      const Control& control,
      Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state, 
      Eigen::Matrix<double, kControlNum, kControlNum>* const hessian_control);

  void DynamicsHessian(
      const State& state,
      const Control& control,
      Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state, 
      Eigen::Matrix<double, kControlNum, kControlNum>* const hessian_control);

  void CorridorHessian(
      const int node_index,
      const NodeConstraints& node_constraints,
      Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state);

  void LaneHessian(
      const int node_index,
      Eigen::Matrix<double, kStateNum, kStateNum>* const hessian_state); 

  double CalGradientNorm();

  void UpdateOptTrajectory(
      std::vector<pnc::TrajectoryPoint>* const opt_trajectory);

  void CalculateEnvelopeCircleInfo(
      const LaneConstraints& left_lane_constraints,
      const LaneConstraints& right_lane_constraints);
  
 private:
  int num_of_disc_ = 5;
  double horizon_ = 8.0;
  double dt_ = 0.2;
  int num_of_knots_;
  double rho_ = 1e-10;
  
  StateSE2 origin_;
  State start_state_;
  std::vector<State> goals_;
  // std::vector<Cost> cost_;
  std::vector<std::vector<EnvelopeCircleInfo>> envelope_circles_;

  bool handle_lane_constraints_;
  IlqrSolverConfig config_;
  DynamicConstraint dynamic_constraint_;
  TrajectoryWeight lqr_weight_;
  TrajectoryWeight ilqr_weight_;

  VehicleModel vehicle_model_;
  pnc::TruckConfig truck_config_;

  BarrierFunction<kStateNum> dynamic_barrier_;
  BarrierFunction<kControlNum> control_barrier_;
  BarrierFunction<kStateNum> corridor_barrier_;
  BarrierFunction<kStateNum> lane_boundary_barrier_;

  std::vector<SystemMatrix> As_;
  std::vector<InputMatrix> Bs_;

  std::vector<Eigen::Matrix<double, kStateNum, 1>> cost_Jx_;
  std::vector<Eigen::Matrix<double, kControlNum, 1>> cost_Ju_;
  std::vector<Eigen::Matrix<double, kStateNum, kStateNum>> cost_Hx_;
  std::vector<Eigen::Matrix<double, kControlNum, kControlNum>> cost_Hu_;

  double delta_V_[2];

  Eigen::Matrix<double, kStateNum, kStateNum> 
      ddx_ = Eigen::MatrixXd::Zero(kStateNum, kStateNum);
  Eigen::Matrix<double, kStateNum, kStateNum> 
      hessian_centric_acc_ = Eigen::MatrixXd::Zero(kStateNum, kStateNum);

  // variables in ilqr iteration
  std::vector<State> states_;
  std::vector<Control> controls_;

  std::vector<Eigen::Matrix<double, kControlNum, kStateNum>> Ks_;
  std::vector<Eigen::Matrix<double, kControlNum, 1>> ks_;

  // Q, R of Lqr and Ilqr
  Eigen::Matrix<double, kStateNum, kStateNum> 
      lqr_Q_ = Eigen::MatrixXd::Zero(kStateNum, kStateNum);
  Eigen::Matrix<double, kControlNum, kControlNum> 
      lqr_R_ = Eigen::MatrixXd::Zero(kControlNum, kControlNum);

  Eigen::Matrix<double, kStateNum, kStateNum> 
      ilqr_Q_ = Eigen::MatrixXd::Zero(kStateNum, kStateNum);
  Eigen::Matrix<double, kControlNum, kControlNum> 
      ilqr_R_ = Eigen::MatrixXd::Zero(kControlNum, kControlNum);
  
  std::vector<double> alpha_list_{1.0000, 0.5012, 0.2512, 0.1259, 0.0631, 0.0316, 0.0158, 0.0079, 0.0040, 0.0020, 0.0010};
  
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_TRAJECTORY_OPTIMIZER_ILQR_SOLVER_H_