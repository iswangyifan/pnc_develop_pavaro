/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_COMMON_LATTICE_TRAJECTORY1D_GENERATOR_H_
#define PLANNING_COMMON_LATTICE_TRAJECTORY1E_GENERATOR_H_
#include <memory>
#include <vector>

#include "common/math/polynomial_x_order.h"
#include "truck_config.pb.h"

#include "planning/common/lattice/feasible_region.h"
#include "planning/common/speed/st_graph_data.h"
#include "planning/common/speed/st_boundary.h"

namespace deepway {
namespace planning {


class Trajectory1dGenerator {

 public:
  Trajectory1dGenerator(
      const std::array<double, 3>& init_s,
      std::shared_ptr<StGraphData>ptr_st_graph_data);
  virtual ~Trajectory1dGenerator() = default;

  bool GenerateLongitudinalTrajetoryBoundle(
      const double speed_limit,
      std::vector<std::shared_ptr<pnc::PolynomialXOrder>>* ptr_lon_trajectory_bundle);

  void GenerateSpeedProfilesForStopping(
      const pnc::TruckConfig& truck_config, const STBoundary& st_boundary,
      std::vector<std::shared_ptr<pnc::PolynomialXOrder>>* ptr_lon_trajectory_bundle);

  bool GenerateSpeedProfilesForCruising(const double speed_limit,
        std::vector<std::shared_ptr<pnc::PolynomialXOrder>>* ptr_lon_trajectory_bundle);

  void GenerateSpeedProfilesForFollow(
      const double speed_limit, const pnc::TruckConfig& truck_config,
      const STBoundary& st_boundary,
      std::vector<std::shared_ptr<pnc::PolynomialXOrder>>* ptr_lon_trajectory_bundle);

  void GenerateSpeedProfilesForOvertake(
      const double speed_limit, const pnc::TruckConfig& truck_config, 
      const STBoundary& st_boundary,
      std::vector<std::shared_ptr<pnc::PolynomialXOrder>>* ptr_lon_trajectory_bundle);
 

  bool GetStBoundarySurroundingPoints(
      const STBoundary& st_boundary, const double s_dist, 
      const double t_min_density, std::vector<STPoint>& st_points); 
  
  bool TrajectoryEvaluate(
      std::vector<std::shared_ptr<pnc::PolynomialXOrder>>* lon_trajectory_bundle,
      std::shared_ptr<pnc::PolynomialXOrder> ptr_final_poly);

  double CalLonTrajCost(
      const std::shared_ptr<pnc::PolynomialXOrder>& ptr_s_poly,
      const std::vector<double>& ref_s_dot);

  double LonVelocityCost(
      const std::shared_ptr<pnc::PolynomialXOrder>& ptr_s_poly, 
      const std::vector<double>& ref_s_dot);

  double LonCollisionCost(
    const std::shared_ptr<pnc::PolynomialXOrder>& ptr_s_poly);
  
  double LonAcceCost(
    const std::shared_ptr<pnc::PolynomialXOrder>& ptr_s_poly);
   
  double LonJerkCost(
      const std::shared_ptr<pnc::PolynomialXOrder>& ptr_s_poly);

  std::vector<double> ComputeStopGuideVelocity();


   
  void CalQuinticPolyCurve(
      double x_0, double dx_0, double ddx_0, double x_1, 
      double dx_1, double ddx_1, double t, std::shared_ptr<pnc::PolynomialXOrder> s_poly);

  void CalQuarticPolyCurve(
      double x_0, double dx_0, double ddx_0, double dx_1,
      double ddx_1, double t, std::shared_ptr<pnc::PolynomialXOrder> s_poly);
  
//   void CalQuinticPolyCurve(
//       std::array<double, 3> init_s, std::array<double, 3>end_s,
//       double t, pnc::PolynomialXOrder* s_poly);
  
//   void CalQuarticPolyCurve(
//       std::array<double, 3> init_s, std::array<double, 3>end_s,
//       double t, pnc::PolynomialXOrder* s_poly);

  

  

 private:
  std::array<double, 3> init_s_;
  std::shared_ptr<StGraphData> ptr_st_graph_data_;
  bool has_stop_point_ = false;
  double stop_point_s_ = std::numeric_limits<double>::max();
  FeasibleRegion feasible_region_;
  
};
} // namespace planning
} // namespace deepway
#endif // PLANNING_COMMON_LATTICE_TRAJECTORY1D_GENETATOR_H_