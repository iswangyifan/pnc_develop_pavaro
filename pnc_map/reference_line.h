/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_REFERENCE_LINE_REFERENCE_LINE_H_
#define PLANNING_COMMON_REFERENCE_LINE_REFERENCE_LINE_H_

#include <vector>
#include <string>

#include "common/math/box2d.h"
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

  std::string id() const;
  std::string left_lane_id() const;
  std::string right_lane_id() const;
  bool is_emergency_lane() const;
  bool is_death_lane() const;
  bool is_recommended_lane() const;
  double length() const { return length_; };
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
  pnc::SLPoint GetFrenetPoint(const pnc::PathPoint& path_point);

 std::pair<std::array<double, 3>, std::array<double, 3>>
    GetFrenetPoint(const pnc::TrajectoryPoint& trajectory_point) const;

  pnc::SLPoint GetFrenetPoint(const pnc::Box2d& box);
  pnc::PathPoint GetCartesianPoint(const pnc::SLPoint& sl_point);

  bool MatchPoint(const pnc::PathPoint& point, pnc::PathPoint& match_point);

  bool MatchPoint(const double s, pnc::PathPoint& match_point);

  const pnc::LaneOrder lane_order() const;

 private:
  // private member function
 private:
  std::string id_;
  std::string left_lane_id_;
  std::string right_lane_id_;

  std::vector<pnc::PathPoint> path_points_;
  
  double length_;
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
