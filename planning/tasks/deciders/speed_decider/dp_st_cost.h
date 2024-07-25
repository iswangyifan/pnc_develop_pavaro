/******************************************************************************
 * Copyright 2024 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_DP_ST_COST_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_DP_ST_COST_H_

#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "common/obstacle/obstacle.h"
#include "common/speed/st_boundary.h"
#include "tasks/deciders/speed_decider/st_graph_point.h"

#include "pnc_point.pb.h"


namespace deepway {
namespace planning {

class DpStCost {
 public:
  DpStCost(const double unit_t,
           const double total_t, 
           const double total_s, 
           const IndexedObstacles& obstacles, 
           const pnc::TrajectoryPoint& init_point);
  
  double GetObstacleCost(const StGraphPoint& st_graph_point);

  double GetSpatialPotentialCost(const StGraphPoint& st_graph_point);

  double GetReferenceCost(const STPoint& point,
                          const STPoint& reference_point) const;
  
  double GetSpeedCost(const STPoint& first, 
                      const STPoint& second,
                      const double speed_limit,
                      const double cruise_speed) const;
  
  double GetAccelCostByTwoPoints(const double pre_speed, 
                                 const STPoint& pre_point,
                                 const STPoint& curr_point);
  
  double GetAccelCostByThreePoints(const STPoint& first, 
                                   const STPoint& second,
                                   const STPoint& third);
  
  double GetJerkCostByTwoPoints(const double pre_speed, 
                                const double pre_acc,
                                const STPoint& pre_point,
                                const STPoint& curr_point);
  
  double GetJerkCostByThreePoints(const double first_speed,
                                  const STPoint& first,
                                  const STPoint& second,
                                  const STPoint& third);

  double GetJerkCostByFourPoints(const STPoint& first, 
                                 const STPoint& second,
                                 const STPoint& third, 
                                 const STPoint& fourth);

 private:
  double GetAccelCost(const double accel);
  double GetJerkCost(const double jerk);

  void AddToKeepClearRange(const IndexedObstacles& obstacles);
  static void SortAndMergeRange(std::vector<std::pair<double, double>>* keep_clear_range);
  bool InKeepClearRange(double s) const;

  const IndexedObstacles& obstacles_;
  const pnc::TrajectoryPoint& init_point_;
  double unit_t_ = 0.0;
  double total_t_ = 0.0;
  double total_s_ = 0.0;

  std::unordered_map<std::string, int> boundary_map_;
  std::vector<std::vector<std::pair<double, double>>> boundary_cost_;
  std::vector<std::pair<double, double>> keep_clear_range_;

  std::array<double, 400> accel_cost_;
  std::array<double, 800> jerk_cost_;
};

} // namespace planning
} // namespace deepway
#endif // PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_DP_ST_COST_H_