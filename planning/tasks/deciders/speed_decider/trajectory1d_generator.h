/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_SPEED_DECIDER_TRAJECTORY1D_GENERATOR_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DECIDER_TRAJECTORY1D_GENERATOR_H_

#include <memory>
#include <vector>

#include "common/math/polynomial_x_order.h"
#include "planning/common/speed/st_graph_data.h"
#include "planning/common/speed/st_boundary.h"
#include "planning_config.pb.h"
#include "planning/tasks/deciders/speed_decider/feasible_region.h"
#include "truck_config.pb.h"

namespace deepway {
namespace planning {


class Trajectory1dGenerator {

 public:
   Trajectory1dGenerator(
      const double cruising_speed,
      const SpeedDeciderConfig& speed_decider_config,
      const pnc::TruckConfig& truck_config,
      const std::array<double, 3>& init_s,
      const StGraphData& st_graph_data);

   ~Trajectory1dGenerator() = default;

  bool GenerateLonTrajectoryBoundle(
      std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle);

  bool TrajectoryEvaluate(
      std::vector<pnc::PolynomialXOrder*>* lon_trajectory_bundle,
      pnc::PolynomialXOrder* const ptr_final_poly);

 private:
  
  Trajectory1dGenerator() = default;
  Trajectory1dGenerator(const Trajectory1dGenerator& trajectory1d_generator);

  bool GenerateSpeedProfilesForCruising(
      std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle);

  void GenerateSpeedProfilesWithDecision(
      const STBoundary& st_boundary, 
      std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle);
  void GenerateSpeedProfilesForStopping(
      const STBoundary& st_boundary,
      std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle);

  void GenerateSpeedProfilesForFollow(
      const STBoundary& st_boundary,
      std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle);

  void GenerateSpeedProfilesForOvertake( 
      const STBoundary& st_boundary,
      std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle);
 
  bool GetStBoundarySurroundingPoints(
      const STBoundary& st_boundary, const double s_dist, 
      const double t_min_density, std::vector<STPoint>& st_points); 
  
  double CalLonTrajCost(
      const std::vector<std::pair<double, double>>& ref_s_dot,
      pnc::PolynomialXOrder* const ptr_s_poly);

  bool IsCollision(pnc::PolynomialXOrder* const ptr_s_poly); 

//   double LonVelocityCost(
//       pnc::PolynomialXOrder* ptr_s_poly, 
//       const std::vector<std::pair<double, double>>& ref_s_dot);

//   double LonCollisionCost(
//       pnc::PolynomialXOrder* const ptr_s_poly);
  
//   double LonAcceCost(
//       pnc::PolynomialXOrder* ptr_s_poly);
   
//   double LonJerkCost(
//       pnc::PolynomialXOrder* ptr_s_poly);

  std::vector<std::pair<double, double>> ComputeGuideVelocity();

  void CalQuinticPolyCurve(
      double start_s, double start_v, double start_a, double end_s,
      double end_v, double end_a, double dt, pnc::PolynomialXOrder* result);

  void CalQuarticPolyCurve(
      double start_s, double start_v, double start_a, 
      double end_v, double end_a, double dt, pnc::PolynomialXOrder* result);
  

 private:

  SpeedDeciderConfig speed_decider_config_;
  pnc::TruckConfig truck_config_;
  std::array<double, 3> init_s_;
  StGraphData st_graph_data_;
  const double cruising_speed_;
  bool has_stop_point_ = false;
  double stop_point_s_ = std::numeric_limits<double>::max();
  FeasibleRegion feasible_region_;
  
};
} // namespace planning
} // namespace deepway
#endif // PLANNING_TASKS_DECIDERS_SPEED_DECIDER_TRAJECTORY1D_GENERATOR_H_