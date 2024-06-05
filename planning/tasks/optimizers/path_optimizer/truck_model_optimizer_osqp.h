/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_TRUCK_MODEL_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_TRUCK_MODEL_OPTIMIZER_H_

#include <array>
#include <vector>
#include <unordered_map>
#include <limits>

#include "common/math/qp_solver/qp_solver.h"
#include "pnc_map/reference_line.h"
#include "planning/common/path/path_boundary.h"
#include "planning/common/path/path_data.h"
#include "task_config.pb.h"
#include "truck_config.pb.h"
#include "Eigen/Core"
#include "planning_status.pb.h"
#include "planning/common/planning_internal/planning_internal.h"

namespace deepway {
namespace planning {

class TruckModelOptimizerOSQP : public pnc::QPSolver {
 public:
  struct Partial {
    double l;
    double theta;
    double beta;
    double kappa;
    double constant;
  };

  struct EquilibriumPoint {
    double l;
    double theta;
    double beta;
    double kappa;
  };

  enum CornerType {
    FRONT_CORNER = 1,
    FRONT_AXLE = 2,
    REAR_AXLE = 3,
    REAR_CORNER = 4,
  };

 public:
  TruckModelOptimizerOSQP();
  ~TruckModelOptimizerOSQP() = default;

  void Init();
  void set_weights(const PathOptimizerWeights& weights);
  void SetSpeedInfo(const double init_speed, const double target_speed);

  bool OptimizePath(
      const ReferenceLine& reference_line,
      const pnc::PathPoint& start_point,
      const PathBoundary* const boundary);

  bool GetOptimizePath(PathData* const path_data);

  double cost() const {
    return cost_;
  }

  bool status() const {
    return status_;
  }

  const std::string& boundary_label() const {
    return boundary_label_;
  }

  void SetPassThroughTarget(const double x, const double y, const double theta);

  void set_is_replan(const bool is_replan) {
    is_replan_ = is_replan;
  }

  void set_lane_change_status(const LaneChangeStatus& lane_change_status) {
    lane_change_status_ = lane_change_status;
  }

  void set_internal(const std::shared_ptr<PlanningInternal>& internal) {
    internal_ = internal;
  }

  std::vector<std::pair<double, double>> smooth_kappas() const {
    return smooth_kappas_;
  } 

  std::vector<double> target_l() const {
    return target_l_;
  }

 protected:
  void CalculateKernelAndOffset(
      std::vector<c_float>* const P_data, 
      std::vector<c_int>* const P_indices, 
      std::vector<c_int>* const P_indptr, 
      std::vector<c_float>* const q) override;

  void CalculateAffineConstraint(
      std::vector<c_float>* const A_data, 
      std::vector<c_int>* const A_indices, 
      std::vector<c_int>* const A_indptr,
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds) override;

//   OSQPSettings* SolverDefaultSetting();
  void SetWarmStartX() override;

 private:
  void RsetTargetInfo();
  
  void CalculateTargetInfo(const ReferenceLine& reference_line);

  double CalculateLateralConvergenceRate();
  
  bool InitLocalVirables(
      const pnc::PathPoint& start_point,
      const PathBoundary* const boundary);

  void CalculateStartPointConstraint(
      const pnc::PathPoint& start_point);

  void CalculateReferencePoints(
      const ReferenceLine& reference_line);

  void CalculateEquilibriumPoints(
      const pnc::PathPoint& planning_start_point);

  Partial CalculateTrailerLaterOffsetCoeffByIndex(
      const size_t index);

  Partial CalculateTractorEdgeLaterOffsetCoeff(
      const size_t index, const CornerType& type);
  
  Partial CalculateTrailerEdgeLaterOffsetCoeff(
      const size_t index, const CornerType& type);

  void GetTractorCornerParams(
      const CornerType& type,
      double* const l, double* const w, double* const d);

  void GetTrailerCornerParams(
      const CornerType& type,
      double* const l, double* const w, double* const d);

  double CalculateBestLaterOffsetParam(const size_t index);

  void UintQuadraticForm(
    const size_t index, Eigen::MatrixXd* const H, Eigen::MatrixXd* const G);

  void CalculateTruckStateSpace(
      const double kappa, const double delta_s,
      Eigen::MatrixXd* const sys, Eigen::MatrixXd* const control, 
      Eigen::MatrixXd* const dis);

  double CalculateTractorStationByInIndex(
      const size_t index, const double length);

  double CalculateTrailerStationByInIndex(
      const size_t index, const double length);

  std::pair<double, double> CalculateBoundByS(
      const std::vector<std::pair<double, double>>& bounds,
      const double s);

  bool Check();

  void CalculateStateCostTerm(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const columns, 
      int* const value_index,
      std::vector<c_float>* const q);

  void CalculateControlCostTerm(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const columns, 
      int* const value_index);

  void AddStartPointConstraints(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds,
      int* const constraint_index);
  
  void AddKinematicsConstraints(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds,
      int* const constraint_index);

  void AddUpperAndLowerConstraints(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds,
      int* const constraint_index);

  void AddTractorEdgeInLaneAndNoConllision(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds,
      int* const constraint_index);

  void AddTrailerEdgeInLaneAndNoConllision(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds,
      int* const constraint_index);

  void AddTractorEdgeNoConllision(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds,
      int* const constraint_index);

  void AddTrailerEdgeNoConllision(
      std::vector<std::vector<std::pair<c_int, c_float>>>* const variables, 
      std::vector<c_float>* const lower_bounds, 
      std::vector<c_float>* const upper_bounds,
      int* const constraint_index);

  bool SmoothKappa(
      const std::vector<pnc::PathPoint>& path_points,
      std::vector<std::pair<double, double>>* const smooth_kappas);

  double FindSmoothKappa(
      const double s, 
      const std::vector<std::pair<double, double>>& smooth_kappas);

 private:
  std::shared_ptr<PlanningInternal> internal_;
  bool is_replan_ = false;
  LaneChangeStatus lane_change_status_;
  bool status_ = false;
  std::string boundary_label_;
  double cost_ = std::numeric_limits<double>::infinity();
  pnc::TruckConfig truck_config_;
  PathOptimizerWeights weights_;
  double half_width_ = 1.25;
  double init_speed_ = 0.0;
  double cruise_speed_ = 0.0;

  int num_of_knots_;
  int num_of_state_;

  double kappa_limit_;
  double dkappa_limit_;
  double boundary_start_s_;
  double boundary_delta_s_;
  double boundary_end_s_;
  double planning_end_s_;

    // target info
  bool has_pass_through_target_ = false;
  double pass_through_target_x_ = 0.0;
  double pass_through_target_y_ = 0.0;
  double pass_through_target_theta_ = 0.0;
  double pass_through_target_l_ = 0.0;
  double pass_through_target_theta_error_ = 0.0;
  int pass_through_target_index_ = std::numeric_limits<int>::max();
  // handle multiple scenario, such as LateralShift, PullOver/LaneChange happen together
  double target_lateral_shift_ = 0.0;
  std::vector<double> target_l_;

  std::unordered_map<int, double> index_delta_s_map_;
  pnc::PathPoint planning_start_point_;
  pnc::FrenetFramePoint start_point_constraint_;
  std::vector<pnc::PathPoint> reference_points_;
  const PathBoundary* path_boundary_ = nullptr;
  std::vector<EquilibriumPoint> equilibrium_points_;

  std::array<double, 4> scale_factor_ = {{1.0, 1.0, 1.0, 1.0}};

  std::vector<std::pair<double, double>> smooth_kappas_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_TRUCK_MODEL_OPTIMIZER_H_