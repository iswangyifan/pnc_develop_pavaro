/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_SPEED_ST_GRAPH_DATA_H_
#define PLANNING_COMMON_SPEED_ST_GRAPH_DATA_H_

#include <vector>

#include "planning/common/speed/st_boundary.h"
#include "planning/common/speed/speed_limit.h"
#include "pnc_point.pb.h"

namespace deepway {
namespace planning {

class StGraphData {
 public:
  StGraphData() = default;
  ~StGraphData() = default;

  void LoadData(const std::vector<const STBoundary*>& st_boundaries,
                const double min_s_on_st_graph,
                const pnc::TrajectoryPoint& init_point,
                const SpeedLimit& speed_limit,
                const std::vector<std::string>& obstacles_id_set,
                const double cruise_speed,
                const double path_data_length);

  bool is_initialized() const;

  const std::vector<const STBoundary*>& st_boundaries() const;

  double min_s_on_st_graph() const;

  const pnc::TrajectoryPoint& init_point() const;

  double cruise_speed() const;

  double path_length() const;

  const std::vector<std::string>& obstacles_id_set() const;

  const SpeedLimit& speed_limit() const ;

 private:
  bool init_ = false;
  std::vector<const STBoundary*> st_boundaries_;
  std::vector<std::string> obstacles_id_set_;
  double min_s_on_st_graph_ = 0.0;
  pnc::TrajectoryPoint init_point_;
  SpeedLimit speed_limit_;
  double cruise_speed_ = 0.0;
  double path_data_length_ = 0.0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_SPEED_ST_GRAPH_DATA_H_
