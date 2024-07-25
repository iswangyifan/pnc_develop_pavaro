/******************************************************************************
 * Copyright 2024 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_ST_GRAPH_POINT_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_ST_GRAPH_POINT_H_

#include "common/speed/st_point.h"
#include <limits>


namespace deepway {
namespace planning {

class StGraphPoint {
 public:
  std::uint32_t index_s() const;
  std::uint32_t index_t() const;

  const STPoint& point() const;
  const StGraphPoint* pre_point() const;

  double reference_cost() const;
  double obstacle_cost() const;
  double spatial_potential_cost() const;
  double total_cost() const;

  void Init(const std::uint32_t index_t, const std::uint32_t index_s,
            const STPoint& st_point);
  
  void SetReferenceCost(const double reference_cost);
  void SetObstacleCost(const double obs_cost);
  void SetSpatialPotentialCost(const double spatial_potential_cost);
  void SetTotalCost(const double total_cost);
  void SetPrePoint(const StGraphPoint& pre_point);
  double GetOptimalSpeed() const;
  void SetOptimalSpeed(const double optimal_speed);

 private:
  STPoint point_;
  const StGraphPoint* pre_point_ = nullptr;
  std::uint32_t index_s_         = 0;
  std::uint32_t index_t_         = 0;
  double optimal_speed_          = 0.0;
  double reference_cost_         = 0.0;
  double obstacle_cost_          = 0.0;
  double spatial_potential_cost_ = 0.0;
  double total_cost_ = std::numeric_limits<double>::infinity();
};

}  // namespace planning
}  // namespace deepway
#endif // PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_ST_GRAPH_POINT_H_