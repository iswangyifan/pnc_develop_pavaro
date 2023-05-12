/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_REFERENCE_LINE_REFERENCE_LINE_H_
#define PLANNING_COMMON_REFERENCE_LINE_REFERENCE_LINE_H_

#include <vector>
#include <string>

#include "common/math/box2d.h"
#include "sl_boundary.pb.h"
#include "pnc_point.pb.h"
#include "pnc_map.pb.h"

namespace deepway {
namespace pnc_map {

namespace {
  using WidthSection = std::pair<double, std::pair<double, double>>;
  using LaneMarkingTypeSection = std::pair<double, 
      std::pair<pnc::LaneMarkingType, pnc::LaneMarkingType>>;
  using AccommodationLaneTypeSection = std::pair<double, 
      std::pair<pnc::AccommodationLaneType, pnc::AccommodationLaneType>>;
}

class ReferenceLine {
 public:
  ReferenceLine() = default;
  ~ReferenceLine() = default;

  const std::string id() const;
  const std::string left_lane_id() const;
  const std::string right_lane_id() const;
  bool is_emergency_lane() const;
  bool is_death_lane() const;
  bool is_recommended_lane() const;
  double Length() const;
  const std::vector<pnc::PathPoint>& reference_points() const;
  
  bool GetLaneWidth(const double s, double& left, double& right) const;
  bool GetRoadWidth(const double s, double& left, double& right) const;

  const double max_speed_limit() const;
  const double min_speed_limit() const;

  const double GetSpeedLimitFromS(const double s) const;

  bool GetLaneMarkingType(
      const double s, pnc::LaneMarkingType& left,  pnc::LaneMarkingType& right);

  bool GetAccommodationLaneType(const double s, pnc::AccommodationLaneType& type);

  pnc::PathPoint GetReferencePoint(const double s) const;
  pnc::SLPoint GetSLPoint(const pnc::PathPoint& path_point);

  std::pair<std::array<double, 3>, std::array<double, 3>>
    GetFrenetPoint(const pnc::TrajectoryPoint& trajectory_point) const;

  pnc::SLPoint GetSLPoint(const double x, const double y) const;
  pnc::PathPoint GetCartesianPoint(const pnc::SLPoint& sl_point);

  bool MatchPoint(const pnc::PathPoint& point, pnc::PathPoint& match_point);

  bool MatchPoint(const double s, pnc::PathPoint& match_point);

  bool GetSLBoundary(const pnc::Box2d& box, planning::SLBoundary& sl_boundary) const {}

  bool IsOnLane(const planning::SLBoundary& sl_boundary) {}

  const pnc::LaneOrder lane_order() const;

  void set_id(const std::string& id) {
    id_ = id;
  }

  void set_left_lane_id(const std::string& id) {
    left_lane_id_ = id;
  }

  void set_right_lane_id(const std::string& id) {
    right_lane_id_ = id;
  }

  void set_path_points(const std::vector<pnc::PathPoint>& points) {
    path_points_ = points;
  }

  void set_lane_width(const double width) {
    lane_width_ = width;
  }

  void set_left_road_width(const double width) {
    left_road_width_ = width;
  }

  void set_right_road_width(const double width) {
    right_road_width_ = width;
  }

  void set_min_speed_limit(const double limit) {
    min_speed_limit_ = limit;
  }

  void set_max_speed_limit(const double limit) {
    max_speed_limit_ = limit;
  }

  void set_left_lane_marking_type(const pnc::LaneMarkingType& type) {
    left_lane_marking_type_ = type;
  }

  void set_right_lane_marking_type(const pnc::LaneMarkingType& type) {
    right_lane_marking_type_ = type;
  }

  void set_accommodation_lane_type(const pnc::AccommodationLaneType& type) {
    accommodation_lane_type_ = type;
  }

  void set_lane_order(const pnc::LaneOrder& order) {
    lane_order_ = order;
  }

  void set_is_emergency_lane(const bool value) {
    is_emergency_lane_ = value;
  }

  void set_is_death_lane(const bool value) {
    is_death_lane_ = value;
  }

  void set_is_recommended_lane(const bool value) {
    is_recommended_lane_ = value;
  }

 private:
  // private member function
 private:
  std::string id_;
  std::string left_lane_id_;
  std::string right_lane_id_;

  std::vector<pnc::PathPoint> path_points_;
  
  double lane_width_;
  double left_road_width_;
  double right_road_width_;

  double min_speed_limit_;
  double max_speed_limit_;

  pnc::LaneMarkingType left_lane_marking_type_;
  pnc::LaneMarkingType right_lane_marking_type_;
  pnc::AccommodationLaneType accommodation_lane_type_;
  pnc::LaneOrder lane_order_;

  bool is_emergency_lane_ = false;
  bool is_death_lane_ = false;
  bool is_recommended_lane_ = false;

  std::vector<WidthSection> lane_width_section_;
  std::vector<WidthSection> road_width_section_;

  std::vector<LaneMarkingTypeSection> lane_marking_type_section_;
  std::vector<AccommodationLaneTypeSection> accomodation_lane_type_section_;

  friend class ReferenceLineProvider;
};

} // namespace pnc_map
} // namespace deepway


#endif // PLANNING_COMMON_REFERENCE_LINE_REFERENCE_LINE_H_
