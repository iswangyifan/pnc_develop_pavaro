/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_REFERENCE_LINE_INFO_REFERENCE_LINE_INFO_H_
#define PLANNING_COMMON_REFERENCE_LINE_INFO_REFERENCE_LINE_INFO_H_

#include <string>
#include <vector>
#include <limits>
#include <unordered_map>

#include "common/path/path_data.h"
#include "common/obstacle/path_decision.h"
#include "common/speed/speed_data.h"
#include "common/obstacle/obstacle.h"
#include "pnc_map/reference_line.h"
#include "common/path/path_boundary.h"
#include "common/planning_internal/planning_internal.h"
#include "common/speed/st_graph_data.h"
#include "planning.pb.h"
#include "pnc_point.pb.h"
#include "sl_boundary.pb.h"
#include "truck_state.pb.h"
#include "common/trajectory/discretized_trajectory.h"
#include "latency_stats.pb.h"

namespace deepway {
namespace planning {

// MCTO 选定候选里要退让或刹停的目标，供制动预充压判断用。
struct BrakeRiskObstacle {
  enum class Kind { kCutIn, kClosingSqueeze, kNoRoom, kStoppedInPath };
  std::string id;
  Kind kind = Kind::kCutIn;
  double conflict_time = 0.0;  // 首个冲突步的时刻，s
};

struct BrakeRiskInfo {
  bool fallback = false;  // MCTO 候选全拒或兜底刹停
  std::vector<BrakeRiskObstacle> obstacles;
};

class ReferenceLineInfo {
 public:
  ReferenceLineInfo() = default;
  ~ReferenceLineInfo() = default;

  ReferenceLineInfo(const pnc::TruckState& truck_state,
                    const pnc::TrajectoryPoint& planning_start_point,
                    const ReferenceLine& reference_line,
                    const std::shared_ptr<PlanningInternal> internal);

  bool Init(const std::vector<const Obstacle*>& obstacles);
  bool AddObstacles(const std::vector<const Obstacle*>& obstacles);
  bool IsIrrelevantObstacle(
      const Obstacle& obstacle,
      const pnc::LineSegments* const ref_line_segments = nullptr);

  const pnc::TruckState& truck_state() const;
  const pnc::TrajectoryPoint& planning_start_point() const;

  const ReferenceLine& reference_line() const;

  const PathData& path_data() const;
  PathData* mutable_path_data();

  const PathData& raw_path_data() const;
  PathData* mutable_raw_path_data();

  const SpeedData& speed_data() const;
  SpeedData* mutable_speed_data();

  bool dp_search_failed() const { return dp_search_failed_; }
  void set_dp_search_failed(const bool failed) { dp_search_failed_ = failed; }
  bool has_cross_yield() const { return has_cross_yield_; }
  void set_has_cross_yield(const bool has_cross_yield) {
    has_cross_yield_ = has_cross_yield;
  }

  const std::vector<PathBoundary>& path_boundary() const;
  std::vector<PathBoundary>* mutable_path_boundary();

  const StGraphData& st_graph_data() const;
  StGraphData* mutable_st_graph_data();
  
  PathDecision* path_decision();
  const PathDecision& path_decision() const;
 
  const double cruise_speed() const;
  void set_cruise_speed(const double speed);
  
  //TODO(mpt): should ro remove
  bool is_change_lane() { return is_change_lane_; };
  const bool drivable() const {
    return drivable_;
  }

  void set_drivable(const double drivable) {
    drivable_ = drivable;
  }

  void set_cost(const double cost) {
    cost_ = cost;
  }

  void AddCost(const double cost) {
    cost_ += cost;
  }

  double cost() const {
    return cost_;
  }

  bool const is_adc_on_reference_line() {
    return is_adc_on_reference_line_;
  }

  const std::string path_id() const;
  void set_trajectory(const DiscretizedTrajectory& trajectory);
  const DiscretizedTrajectory& trajectory() const;
  DiscretizedTrajectory* mutable_trajectory();

  const ADCTrajectory::TrajectoryType& trajectory_type() const {
    return trajectory_type_;
  }
  
  void set_trajectory_type(
      const ADCTrajectory::TrajectoryType trajectory_type) {
    trajectory_type_ = trajectory_type;
  }

  const bool& trailer_sl_boundary_vailed() const { 
    return trailer_sl_boundary_vailed_; 
  }
  const SLBoundary& tractor_sl_boundary() const { 
    return tractor_sl_boundary_; 
  }
  const SLBoundary& trailer_sl_boundary() const { 
    return trailer_sl_boundary_; 
  }
  
  bool CombinePathAndSpeedProfile(
      DiscretizedTrajectory* ptr_discretized_trajectory);

  // 路径点和速度点逐个对应（每个时间步一个点，如 MCTO）
  static bool IsPathAlignedWithSpeed(const std::vector<pnc::PathPoint>& path,
                                     const SpeedData& speed);
  // 停车原地打方向时路径点 s 不变，按 s 取会塌成一个曲率，改按时间插值
  static void KeepStationarySteer(const std::vector<pnc::PathPoint>& path,
                                  const SpeedData& speed, const double t,
                                  pnc::PathPoint* const path_point);

  Obstacle* AddObstacle(
      const Obstacle* obstacle,
      const pnc::LineSegments* const ref_line_segments = nullptr);

  Obstacle* GetBlockingObstacle() const { return blocking_obstacle_; }
  void SetBlockingObstacle(const std::string& blocking_obstacle_id);

  pnc::LatencyStats* mutable_latency_stats() { return &latency_stats_; }
  const pnc::LatencyStats& latency_stats() const { return latency_stats_; }

  double min_stop_distance() const { return min_stop_distance_; }
  void set_min_stop_distance(const double distance) {
    min_stop_distance_ = distance;
  }

  const BrakeRiskInfo& brake_risk_info() const { return brake_risk_info_; }
  BrakeRiskInfo* mutable_brake_risk_info() { return &brake_risk_info_; }

 private:
  pnc::LineSegments SampleLineSegments();
  bool IsTrajectoryOverlap(
    const Obstacle& obstacle,
    const pnc::LineSegments* const ref_line_segments = nullptr);
  
 private:
  bool drivable_ = false;
  double cost_ = 0.0;
  bool is_change_lane_ = false;
  bool is_adc_on_reference_line_ = false;
  double cruise_speed_ = -1.0;
  
  pnc::TruckState truck_state_;
  pnc::TrajectoryPoint planning_start_point_;
  ReferenceLine reference_line_;
  SLBoundary adc_sl_boundary_;
  
  bool trailer_sl_boundary_vailed_ = false;
  SLBoundary tractor_sl_boundary_;
  SLBoundary trailer_sl_boundary_;
  
  PathDecision path_decision_;
  Obstacle* blocking_obstacle_ = nullptr;

  std::vector<PathBoundary> path_boundary_;
  StGraphData st_graph_data_;

  PathData path_data_;
  SpeedData speed_data_;
  PathData raw_path_data_;
  bool dp_search_failed_ = false;
  bool has_cross_yield_ = false;

  DiscretizedTrajectory trajectory_;
  ADCTrajectory::TrajectoryType trajectory_type_;

  pnc::LatencyStats latency_stats_;
  double min_stop_distance_ = -1.0;
  BrakeRiskInfo brake_risk_info_;

  std::shared_ptr<PlanningInternal> internal_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_REFERENCE_LINE_INFO_REFERENCE_LINE_INFO_H_
