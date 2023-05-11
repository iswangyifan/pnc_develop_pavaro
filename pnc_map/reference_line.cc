/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line.h"

namespace deepway {
namespace pnc_map {

const std::string ReferenceLine::id() const {
  return id_;
}

const std::string ReferenceLine::left_lane_id() const {
  return left_lane_id_;
}

const std::string ReferenceLine::right_lane_id() const {
  return right_lane_id_;
}

const std::vector<pnc::PathPoint>& 
ReferenceLine::reference_points() const {
  return path_points_;
}

double ReferenceLine::Length() const {
  if (path_points_.empty()) {
    return 0.0;
  }

  return path_points_.back().s() - path_points_.front().s();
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

std::pair<std::array<double, 3>, std::array<double, 3>>
ReferenceLine::GetFrenetPoint(
    const pnc::TrajectoryPoint& trajectory_point) const{

}

pnc::PathPoint ReferenceLine::GetCartesianPoint(
    const pnc::SLPoint& sl_point) {

}

pnc::SLPoint ReferenceLine::GetSLPoint(const double x, const double y) const {

}

} // namespace pnc_map
} // namespace deepway
