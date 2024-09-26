/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_LEAD_VEHICLE_H_
#define PLANNING_PLATOON_LEAD_VEHICLE_H_

#include <vector>
#include <string>
#include <list>

#include "platoon.pb.h"
#include "lead_vehicle.pb.h"
#include "pnc_point.pb.h"
#include "vehicle_signal.pb.h"
#include "pnc_map/reference_line.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/design_pattern/singleton.h"
#include "common/data_manager/data_manager.h"
#include "localization_pose.pb.h"

namespace deepway {
namespace planning {

class LeadVehicle {
 public:
  using PathPoint = pnc::PathPoint;
  using LocalizePose = pnc::LocalizePose;
  using LocalizationPose = pnc::LocalizationPose;

 public:

  bool UpdateInfo(const pnc::LeadVehicle& lead_vehicle);

  std::string lane_id() const;

  PathPoint current_path_point() const;

  void set_lane_id(const std::string& lane_id);

  bool CalculateLaneId(const std::list<ReferenceLine>& reference_lines);

  bool is_lane_change() const;

  pnc::TurnSignal lane_change_direction() const;

  PathPoint& lane_change_start_point() const;

  ReferenceLine& reference_line() const;

  ReferenceLineInfo& reference_line_info() const;

  void reset();

  std::vector<PathPoint>& histroy_trajectory() const;

  std::vector<PathPoint>& prediction_trajectroy() const;

  bool is_valided() const;

  LocalizationPose current_localize() const;

  double speed() const;

  double acceleration() const;

  double steer_angle() const;

  // double 

 private:
  void set_current_localize();

  void CleanHistoryTrajectory();

  void CleanPredictionTrajectory();

  void Valid();

 private:
  bool is_valided_ = false;
  pnc::LeadVehicle info_;

  std::vector<PathPoint> histroy_trajectory_;
  std::vector<PathPoint> prediction_trajectroy_;
  PathPoint current_path_point_;
  LocalizationPose current_localize_;

  std::string lane_id_;
  
  bool is_lane_change_;
  PathPoint lane_change_start_point_;
  pnc::TurnSignal lane_change_direction_ = pnc::TurnSignal::TURN_NONE;

  ReferenceLine reference_line_;
  ReferenceLineInfo reference_line_info_;

 private:
  LeadVehicle() {}
  DECLARE_SINGLETON(LeadVehicle)
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_LEAD_VEHICLE_H_