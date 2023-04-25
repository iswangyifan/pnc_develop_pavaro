/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_REFERENCE_LINE_INFO_REFERENCE_LINE_INFO_H_
#define PLANNING_COMMON_REFERENCE_LINE_INFO_REFERENCE_LINE_INFO_H_

#include <string>
#include <vector>
#include <limits>
#include <unordered_map>

#include "planning/common/path/path_data.h"
#include "planning/common/speed/speed_data.h"
#include "planning/common/obstacle/obstacle.h"
#include "pnc_map/reference_line.h"
#include "planning/common/path/path_boundary.h"
#include "planning/common/speed/st_graph_data.h"
#include "pnc_point.pb.h"
#include "sl_boudary.pb.h"
#include "truck_state.pb.h"

namespace deepway {
namespace planning {

class ReferenceLineInfo {
 public:
  ReferenceLineInfo() = default;
  ~ReferenceLineInfo() = default;

  ReferenceLineInfo(const pnc::TruckState& truck_state,
                    const pnc::TrajectoryPoint& planning_start_point,
                    const pnc_map::ReferenceLine& reference_line);
  pnc::SLPoint TruckDistance();

  bool Init(const std::vector<Obstacle>& obstacles);
  bool AddObstacles(const std::vector<const Obstacle*>& obstacles);
  bool AddObstacle(const Obstacle* obstacle);

  const pnc::TruckState& truck_state() const;
  const pnc::TrajectoryPoint& planning_start_point() const;

  const pnc_map::ReferenceLine& reference_line() const {return reference_line_; };
  pnc_map::ReferenceLine* mutable_reference_line();

  const PathData& path_data() const;
  PathData* mutable_path_data();

  const SpeedData& speed_data() const;
  SpeedData* mutable_speed_data();

  const PathBoundary& path_boundary() const;
  PathBoundary* mutable_path_boundary() { return &path_boundary_; };

  const StGraphData& st_graph_data() const;
  StGraphData* mutable_st_graph_data();

  const Obstacle* FindObstacle(const std::string& id) const;
  const std::vector<Obstacle>& obstacles() const { return obstacles_; };

  bool drivable() const {
    return drivable_;
  }

  void set_drivable(const double drivable) {
    drivable_ = drivable;
  }

  void set_cost(const double cost) {
    cost_ = cost;
  }

  double cost() const {
    return cost_;
  }

  bool const is_change_lane() const {
    return is_change_lane_;
  }

  std::string path_id() const {}

  std::vector<pnc::TrajectoryPoint> trajectory() {}

 private:
  bool drivable_ = true;
  double cost_ = std::numeric_limits<double>::infinity();
  bool is_change_lane_ = false;
  
  pnc::TruckState truck_state_;
  pnc::TrajectoryPoint planning_start_point_;
  pnc_map::ReferenceLine reference_line_;
  std::unordered_map<std::string, Obstacle*> obstacle_map_;
  std::vector<Obstacle> obstacles_;
  SLBoundary adc_sl_boundary_;

  PathBoundary path_boundary_;
  StGraphData st_graph_data_;

  PathData path_data_;
  SpeedData speed_data_;

  std::vector<pnc::TrajectoryPoint> trajectory_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_REFERENCE_LINE_INFO_REFERENCE_LINE_INFO_H_
