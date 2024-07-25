/******************************************************************************
 * Copyright 2024 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_GRIDDED_PATH_TIME_GRAPH_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_GRIDDED_PATH_TIME_GRAPH_H_

#include <future>
#include <vector>

#include "common/obstacle/obstacle.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/speed/speed_data.h"
#include "common/speed/st_graph_data.h"
#include "common/speed/st_boundary.h"
#include "common/util/point_factory.h"
#include "tasks/deciders/speed_decider/dp_st_cost.h"
#include "tasks/deciders/speed_decider/st_graph_point.h"

#include "pnc_point.pb.h"


namespace deepway {
namespace planning {
class GriddedPathTimeGraph {
 public:
  GriddedPathTimeGraph(const StGraphData& st_graph_data,
                       const IndexedObstacles& obstacles,
                       const pnc::TrajectoryPoint& init_point,
                       const std::shared_ptr<ReferenceLineInfo>& reference_line_info);

  bool Search(SpeedData* const speed_data);

 private:
  bool InitCostTable();
  bool InitSpeedLimitLookUp();
  bool CalculateTotalCost();
  bool RetrieveSpeedProfile(SpeedData* const speed_data);

  struct StGraphMessage {
    StGraphMessage(const uint32_t c_, const uint32_t r_) : c(c_), r(r_) {}
    uint32_t c;
    uint32_t r;
  };

  void CalculateCostAt(const std::shared_ptr<StGraphMessage>& msg);
  double CalculateEdgeCost(
    const STPoint& first, const STPoint& second, const STPoint& third,
    const STPoint& forth, const double speed_limit, const double cruise_speed);
  double CalculateEdgeCostForSecondCol(const uint32_t row, 
                                       const double speed_limit, 
                                       const double cruise_speed);
  double CalculateEdgeCostForThirdCol(const uint32_t curr_row, 
                                      const uint32_t pre_row, 
                                      const double speed_limit,
                                      const double cruise_speed);

  void GetRowRange(const StGraphPoint& point, 
                   size_t* next_highest_row, 
                   size_t* next_lowest_row);
  
  bool CheckOverlapOnDpStGraph(const std::vector<const STBoundary*>& boundaries,
                               const StGraphPoint& p1, 
                               const StGraphPoint& p2);

 private:
  const StGraphData& st_graph_data_;
  const IndexedObstacles& obstacles_;
  const pnc::TrajectoryPoint& init_point_;
  const std::shared_ptr<ReferenceLineInfo>& reference_line_info_;
  std::vector<double> spatial_distance_by_index_;
  std::vector<double> speed_limit_by_index_;

  std::shared_ptr<DpStCost> dp_st_cost_;

  double total_length_t_ = 0.0;
  double unit_t_ = 0.0;
  uint32_t dimension_t_ = 0.0;
  double total_length_s_ = 0.0;
  double dense_unit_s_ = 0.0;
  double sparse_unit_s_ = 0.0;
  uint32_t dense_dimension_s_ = 0.0;
  uint32_t sparse_dimension_s_ = 0.0;
  uint32_t dimension_s_ = 0.0;
  double max_acceleration_ = 0.0;
  double max_deceleration_ = 0.0;

  std::vector<std::vector<StGraphPoint>> cost_table_;
};


} // namespace planning
} // namespace deepway
#endif // PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_GRIDDED_PATH_TIME_GRAPH_H_