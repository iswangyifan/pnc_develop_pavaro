/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line.h"

namespace deepway {
namespace pnc_map {

std::string ReferenceLine::id() const {
  return id_;
}

std::string ReferenceLine::left_lane_id() const {
  return left_lane_id_;
}

std::string ReferenceLine::right_lane_id() const {
  return right_lane_id_;
}

const std::vector<pnc::PathPoint>& 
ReferenceLine::reference_points() const {
  return path_points_;
}

bool ReferenceLine::is_emergency_lane() const {
  return is_emergency_lane_;
}

bool ReferenceLine::is_death_lane() const {
  return is_death_lane_;
}

bool ReferenceLine::is_recommended_lane() const {
  return is_emergency_lane_;
}
  
bool ReferenceLine::GetLaneWidth(
    const double s, double& left, double& right) const{
  if (lane_width_section_.empty()) {
    left = lane_width_ / 2.0;
    right = lane_width_ / 2.0;
    return true;
  } else {

  }
}

bool ReferenceLine::GetRoadWidth(
    const double s, double& left, double& right) const{
  if (road_width_section_.empty()) {
    left = left_road_width_;
    right = right_road_width_;
    return true;
  } else {

  }
}

const double ReferenceLine::max_speed_limit() const {
  return max_speed_limit_;
}
const double ReferenceLine::min_speed_limit() const {
  return min_speed_limit_;
}

bool ReferenceLine::GetLaneMarkingType(
    const double s, pnc::LaneMarkingType& left,  pnc::LaneMarkingType& right) {
  if (lane_marking_type_section_.empty()) {
    left = left_lane_marking_type_;
    right = right_lane_marking_type_;
    return true;
  } else {

  }
}

bool ReferenceLine::GetAccommodationLaneType(
    const double s, pnc::AccommodationLaneType& type) {
  if (accomodation_lane_type_section_.empty()) {
    type = accommodation_lane_type_;
    return true;
  } else {

  }
}

pnc::PathPoint ReferenceLine::GetReferencePoint(
    const double s) const {

}

pnc::SLPoint ReferenceLine::GetFrenetPoint(
    const pnc::PathPoint& path_point) {

}

std::pair<std::array<double, 3>, std::array<double, 3>>
ReferenceLine::GetFrenetPoint(
    const pnc::TrajectoryPoint& trajectory_point) const{

}

pnc::SLPoint ReferenceLine::GetFrenetPoint(
    const pnc::Box2d& box) {

}

pnc::PathPoint ReferenceLine::GetCartesianPoint(
    const pnc::SLPoint& sl_point) {

}

} // namespace pnc_map
} // namespace deepway
