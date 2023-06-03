/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_TRUCK_MODEL_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_TRUCK_MODEL_OPTIMIZER_H_

#include <array>
#include <vector>
#include <unordered_map>

#include "common/math/qp_solver/qp_solver.h"
#include "pnc_map/reference_line.h"
#include "planning/common/path/path_boundary.h"
#include "planning/common/path/path_data.h"
#include "task_config.pb.h"
#include "truck_config.pb.h"
#include "Eigen/Core"

namespace deepway {
namespace planning {

class TruckModelOptimizer : public pnc::QPSolver {
 public:
  struct Partial {
    double error_y;
    double error_theta;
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
    LEFT_FRONT_CORNER = 1,
    LEFT_FRONT_AXLE = 2,
    LEFT_REAR_AXLE = 3,
    LEFT_REAR_CORNER= 4,
    RIGHT_REAR_CORNER= 5,
    RIGHT_REAR_AXLE = 6,
    RIGHT_FRONT_AXLE = 7,
    RIGHT_FRONT_CORNER = 8,
  };

 public:
  TruckModelOptimizer();
  ~TruckModelOptimizer() = default;

  void Init();
  void set_weights(const PathOptimizerWeights& weights);
  void set_cruise_speed(const double speed);

  bool OptimizePath(
      const pnc_map::ReferenceLine& reference_line,
      const pnc::PathPoint& start_point,
      const PathBoundary& boundary);

  bool GetOptimizePath(PathData* const path_data);

 protected:
  void CalculateLoacalVirables(
      const pnc::PathPoint& start_point,
      const PathBoundary& boundary);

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
  void CalculateStartPointConstraint(
      const pnc::PathPoint& start_point);
      
  void CalculateTractorCornerTheta();
  void CalculateTrailerCornerTheta();

  void CalculateReferencePoints(
      const pnc_map::ReferenceLine& reference_line);

  void CalculateEquilibriumPoints(
      const pnc::PathPoint& planning_start_point);

  Partial CalculateTrailerLaterOffsetCoeffByIndex(const size_t index);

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

  double Denominator(
      const double kappa, const double length, const double theta) {
    return std::sqrt(length * length + 1.0 / (kappa * kappa) - 2.0 * 
                     length * std::sin(theta) / kappa);
  }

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

 private:
  pnc::TruckConfig truck_config_;
  PathOptimizerWeights weights_;
  double cruise_speed_ = 0.0;

  int num_of_knots_;
  int num_of_state_;
  double delta_s_;
  double kappa_limit_;
  double dkappa_limit_;
  double boundary_start_s_;
  double boundary_delta_s_;
  double boundary_end_s_;
  double planning_end_s_;

  std::unordered_map<int, double> index_delta_s_map_;
  pnc::PathPoint planning_start_point_;
  pnc::FrenetFramePoint start_point_constraint_;
  std::vector<pnc::PathPoint> reference_points_;
  PathBoundary path_boundary_;
  std::vector<EquilibriumPoint> equilibrium_points_;

  std::array<double, 8> tractor_corner_theta_;
  std::array<double, 8> trailer_corner_theta_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_TRUCK_MODEL_OPTIMIZER_H_