/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/reference_line.h"

#include <algorithm>
#include <iterator>
#include <limits>
#include <deque>

#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/logger.h"
#include "common/math/cartesian_frenet_conversion.h"

#ifndef ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
#define ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG 0
#endif

namespace deepway {
namespace planning {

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

double ReferenceLine::length() const {
  return length_;
}

bool ReferenceLine::is_emergency_lane() const {
  return is_emergency_lane_;
}

std::pair<bool, double> ReferenceLine::is_death_lane() const {
  return is_death_lane_;
}

bool ReferenceLine::is_recommended_lane() const {
  return is_recommended_lane_;
}

bool ReferenceLine::is_matched_routing_links() const {
  return is_matched_routing_links_;
}

const double ReferenceLine::max_speed_limit() const {
  return max_speed_limit_;
}

const double ReferenceLine::min_speed_limit() const {
  return min_speed_limit_;
}

double ReferenceLine::lane_width() const {
  return lane_width_;
}

const pnc::LaneOrder ReferenceLine::lane_order() const {
  return lane_order_;
}

const pnc::TravelDirection ReferenceLine::travel_direction() const {
  return travel_direction_;
}

const pnc::LaneType ReferenceLine::lane_type() const {
  return lane_type_;
}

const pnc::LaneMarkingQuality ReferenceLine::left_lane_marking_quality() const {
  return left_lane_marking_quality_;
}

const pnc::LaneMarkingQuality ReferenceLine::right_lane_marking_quality() const {
  return right_lane_marking_quality_;
}

const bool ReferenceLine::is_right_turn_lane() const {
  return is_right_turn_lane_;
}

bool ReferenceLine::is_from_platooning_member() const {
  return is_from_platooning_member_;
}

PlatooningRefLineProperty ReferenceLine::platoon_property() const {
  return platooning_property_;
}

void ReferenceLine::AddLaneWidth(
    const double s, const double l_w, const double r_w) {
  lane_width_section_.emplace_back(
      std::make_pair(s, std::make_pair(l_w, r_w)));
}

void ReferenceLine::AddRoadWidth(
    const double s, const double l_w, const double r_w) {
  road_width_section_.emplace_back(
      std::make_pair(s, std::make_pair(l_w, r_w)));
}

void ReferenceLine::SetTollGateAvmRoadBoundary(
    std::shared_ptr<const TollGateAvmRoadBoundaryData> boundary_data) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  if (boundary_data == nullptr) {
    ADEBUG << "ReferenceLine " << id_
           << " clears toll-gate AVM road boundary: null data";
  } else {
    ADEBUG << "ReferenceLine " << id_
           << " sets toll-gate AVM road boundary: left_points="
           << boundary_data->left_boundary.size()
           << ", right_points=" << boundary_data->right_boundary.size();
  }
#endif
  toll_gate_avm_road_boundary_data_ = std::move(boundary_data);
}

void ReferenceLine::AddRoadBoundary(const RoadBoundarySection& section) {
  road_boundary_section_.emplace_back(section);
}
  
bool ReferenceLine::GetLaneWidth(
    const double s, double* const left, double* const right) const{
  if (lane_width_section_.empty()) {
    *left = lane_width_ / 2.0;
    *right = lane_width_ / 2.0;
    return true;
  }
  LookUpWidthByS(lane_width_section_, s, left, right);
  return true;
}

bool ReferenceLine::GetRoadWidth(
    const double s, double* const left, double* const right) const{
  if (road_width_section_.empty()) {
    *left = left_road_width_;
    *right = right_road_width_;
    return true;
  }
  LookUpWidthByS(road_width_section_, s, left, right);
  return true;
}

bool ReferenceLine::GetTollGateAvmRoadBoundaryByRelativeS(
    const double relative_s,
    TollGateAvmRoadBoundaryObservation* const observation) const {
  if (observation == nullptr) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "ReferenceLine " << id_
           << " toll-gate AVM query rejected: observation is nullptr, "
           << "relative_s=" << relative_s;
#endif
    return false;
  }
  *observation = TollGateAvmRoadBoundaryObservation();
  if (!std::isfinite(relative_s) ||
      toll_gate_avm_road_boundary_data_ == nullptr) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "ReferenceLine " << id_
           << " toll-gate AVM query failed: invalid query or boundary data "
              "is unavailable, "
           << "relative_s=" << relative_s;
#endif
    return false;
  }
  auto interpolate_side = [relative_s](
                              const std::vector<TollGateAvmRoadBoundaryPoint>&
                                  boundary,
                              bool* const valid, pnc::Vec2d* const xy,
                              pnc::RoadBoundaryPointType* const type) {
    if (boundary.empty() || valid == nullptr || xy == nullptr ||
        type == nullptr) {
      return;
    }
    const auto upper = std::lower_bound(
        boundary.begin(), boundary.end(), relative_s,
        [](const TollGateAvmRoadBoundaryPoint& point,
           const double query_s) { return point.relative_s < query_s; });
    if (upper != boundary.end() &&
        std::fabs(upper->relative_s - relative_s) <= pnc::kMathEpsilon &&
        upper->type == pnc::ROAD_BOUNDARY_TYPE_CURB) {
      *valid = true;
      *xy = upper->xy;
      *type = upper->type;
      return;
    }
    if (upper == boundary.begin() || upper == boundary.end()) {
      return;
    }
    const auto lower = upper - 1;
    if (lower->type != pnc::ROAD_BOUNDARY_TYPE_CURB ||
        upper->type != pnc::ROAD_BOUNDARY_TYPE_CURB) {
      return;
    }
    const double delta_s = upper->relative_s - lower->relative_s;
    if (!std::isfinite(delta_s) || delta_s <= pnc::kMathEpsilon) {
      return;
    }
    const double ratio = (relative_s - lower->relative_s) / delta_s;
    if (!std::isfinite(ratio)) {
      return;
    }
    const double interpolated_x =
        lower->xy.x() + ratio * (upper->xy.x() - lower->xy.x());
    const double interpolated_y =
        lower->xy.y() + ratio * (upper->xy.y() - lower->xy.y());
    if (!std::isfinite(interpolated_x) ||
        !std::isfinite(interpolated_y)) {
      return;
    }
    *valid = true;
    *xy = pnc::Vec2d(interpolated_x, interpolated_y);
    *type = pnc::ROAD_BOUNDARY_TYPE_CURB;
  };
  interpolate_side(toll_gate_avm_road_boundary_data_->left_boundary,
                   &observation->left_valid,
                   &observation->left_xy, &observation->left_type);
  interpolate_side(toll_gate_avm_road_boundary_data_->right_boundary,
                   &observation->right_valid,
                   &observation->right_xy, &observation->right_type);
  const bool valid = observation->left_valid || observation->right_valid;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "ReferenceLine " << id_
         << " toll-gate AVM query: relative_s=" << relative_s
         << ", left_valid=" << observation->left_valid
         << ", left_xy=(" << observation->left_xy.x() << ", "
         << observation->left_xy.y() << ")"
         << ", right_valid=" << observation->right_valid
         << ", right_xy=(" << observation->right_xy.x() << ", "
         << observation->right_xy.y() << ")"
         << ", result=" << valid;
#endif
  return valid;
}

bool ReferenceLine::GetRoadBoundary(
    const double s, double* const left_width, double* const right_width,
    pnc::RoadBoundaryPointType* const left_type,
    pnc::RoadBoundaryPointType* const right_type) const {
  // 采样点间距约 1 m，超过这个距离说明 s 已出剖面。
  constexpr double kMaxSectionGap = 2.0;
  if (left_width == nullptr || right_width == nullptr ||
      left_type == nullptr || right_type == nullptr ||
      road_boundary_section_.empty() || !std::isfinite(s)) {
    return false;
  }
  auto it = std::lower_bound(
      road_boundary_section_.begin(), road_boundary_section_.end(), s,
      [](const RoadBoundarySection& e, const double query) {
        return e.s < query;
      });
  if (it == road_boundary_section_.end() ||
      (it != road_boundary_section_.begin() && s - (it - 1)->s < it->s - s)) {
    --it;
  }
  if (std::fabs(it->s - s) > kMaxSectionGap) {
    return false;
  }
  *left_width = it->left_width;
  *right_width = it->right_width;
  *left_type = it->left_type;
  *right_type = it->right_type;
  return true;
}

bool ReferenceLine::GetLaneMarkingType(
    const double s, pnc::LaneMarkingType* const left,  pnc::LaneMarkingType* const right) const {
  if (lane_marking_type_section_.empty()) {
    *left = left_lane_marking_type_;
    *right = right_lane_marking_type_;
    return true;
  } else {
    auto func = [](const LaneMarkingTypeSection& mc, const double s) {
      return mc.first < s;
    };
    auto it_lower = std::lower_bound(
        lane_marking_type_section_.begin(), lane_marking_type_section_.end(), s, func);
    if (it_lower == lane_marking_type_section_.begin()) {
      *left = lane_marking_type_section_.front().second.first;
      *right = lane_marking_type_section_.front().second.second;
      return true;
    }
    
    if (it_lower == lane_marking_type_section_.end()) {
      *left = lane_marking_type_section_.back().second.first;
      *right = lane_marking_type_section_.back().second.second;
      return true;
    }

    *left = (it_lower - 1)->second.first;
    *right = (it_lower - 1)->second.second;
    return true;
  }
}

bool ReferenceLine::GetRestrictedLaneType(
    const double s, pnc::RestrictedLaneType* const type) const {
  if (restricted_lane_type_section_.empty()) {
    *type = restricted_lane_type_;
    return true;
  } else {
    auto func = [](const RestrictedLaneTypeSection& ac, const double s) {
      return ac.first < s;
    };
    auto it_lower = std::lower_bound(
        restricted_lane_type_section_.begin(), 
        restricted_lane_type_section_.end(), s, func);
    if (it_lower == restricted_lane_type_section_.begin()) {
      *type = restricted_lane_type_section_.front().second;
      return true;
    }

    if (it_lower == restricted_lane_type_section_.end()) {
      *type = restricted_lane_type_section_.back().second;
      return true;
    }

    *type = (it_lower -1)->second;
    return true;
  }
}

bool ReferenceLine::GetLaneType(
    const double s, pnc::LaneType* const type) const {
  if (lane_type_section_.empty()) {
    *type = lane_type_;
    return true;
  } else {
    auto func = [](const LaneTypeSection& ac, const double s) {
      return ac.first.first < s;
    };
    auto it_lower = std::lower_bound(
        lane_type_section_.begin(), 
        lane_type_section_.end(), s, func);
    if (it_lower == lane_type_section_.begin()) {
      *type = lane_type_section_.front().second;
      return true;
    }

    if (it_lower == lane_type_section_.end()) {
      *type = lane_type_section_.back().second;
      return true;
    }

    *type = (it_lower -1)->second;
    return true;
  }
}

const std::vector<std::string>& ReferenceLine::GetHdMapLaneIds() const {
  return hd_map_lane_ids_;
}

const std::vector<std::string>& ReferenceLine::GetHdMapLinkIds() const {
  return hd_map_link_ids_;
}

pnc::PathPoint ReferenceLine::GetReferencePoint(
    const double s) const {
  if (path_points_.empty()) {
    return pnc::PathPoint();
  }

  if (num_of_points_ < 2) {
    return path_points_.front();
  }

  auto func = [](const pnc::PathPoint& pt, const double s) {
    return pt.s() < s;
  };

  auto it_lower = std::lower_bound(path_points_.begin(), path_points_.end(), s, func);
  if (it_lower == path_points_.begin()) {
    return path_points_.front();
  } else if (it_lower == path_points_.end()) {
    return path_points_.back();
  } else {
    return pnc::Interpolate(*(it_lower - 1), *it_lower, s);
  }
}

pnc::PathPoint ReferenceLine::GetReferencePoint(
    const double x, const double y) const {
  if (path_points_.empty()) {
    return pnc::PathPoint();
  }

  if (num_of_points_ < 2) {
    return path_points_.front();
  }
  
  pnc::SLPoint sl_point;
  XYToSL({x,y}, &sl_point);
  return GetReferencePoint(sl_point.s());
}

pnc::FrenetFramePoint ReferenceLine::GetFrenetPoint(
    const pnc::PathPoint& path_point) const {
  if (path_points_.empty()) {
    return pnc::FrenetFramePoint();
  }

  pnc::SLPoint sl_point;
  XYToSL(path_point, &sl_point);
  pnc::FrenetFramePoint frenet_frame_point;
  frenet_frame_point.set_s(sl_point.s());
  frenet_frame_point.set_l(sl_point.l());

  const double theta = path_point.theta();
  const double kappa = path_point.kappa();
  const double l = frenet_frame_point.l();

  pnc::PathPoint ref_point = GetReferencePoint(frenet_frame_point.s());

  const double theta_ref = ref_point.theta();
  const double kappa_ref = ref_point.kappa();
  const double dkappa_ref = ref_point.dkappa();

  const double dl = pnc::CartesianFrenetConverter::CalculateLateralDerivative(
      theta_ref, theta, l, kappa_ref);
  const double ddl =
      pnc::CartesianFrenetConverter::CalculateSecondOrderLateralDerivative(
          theta_ref, theta, kappa_ref, kappa, dkappa_ref, l);
  frenet_frame_point.set_dl(dl);
  frenet_frame_point.set_ddl(ddl);
  return frenet_frame_point;
}

std::pair<std::array<double, 3>, std::array<double, 3>>
ReferenceLine::ToFrenetFrame(
    const pnc::TrajectoryPoint& trajectory_point) const{
  pnc::SLPoint sl_point;
  XYToSL(trajectory_point.path_point(), &sl_point);

  std::array<double, 3> s_condition;
  std::array<double, 3> l_condition;
  pnc::PathPoint ref_point = GetReferencePoint(sl_point.s());
  pnc::CartesianFrenetConverter::cartesian_to_frenet(
      sl_point.s(), ref_point.x(), ref_point.y(), ref_point.theta(),
      ref_point.kappa(), ref_point.dkappa(), trajectory_point.path_point().x(),
      trajectory_point.path_point().y(), trajectory_point.v(), trajectory_point.a(),
      trajectory_point.path_point().theta(), trajectory_point.path_point().kappa(),
      &s_condition, &l_condition);

  return std::make_pair(s_condition, l_condition);
}

bool ReferenceLine::XYToSL(const pnc::Vec2d& xy_point, 
                           pnc::SLPoint* const sl_point) const {
  double s = 0.0;
  double l = 0.0;
  if (!segments_.GetProjection(xy_point, &s, &l)) {
    AERROR << "Cannot get nearest point fromt reference line.";
    return false;
  }
  sl_point->set_s(s);
  sl_point->set_l(l);
  return true;
}

bool ReferenceLine::XYToSLWithHint(const pnc::Vec2d& xy_point, double s_hint,
                                   pnc::SLPoint* const sl_point) const {
  double s = 0.0;
  double l = 0.0;
  if (!segments_.GetProjectionWithHint(xy_point, s_hint, &s, &l)) {
    return XYToSL(xy_point, sl_point);
  }
  sl_point->set_s(s);
  sl_point->set_l(l);
  return true;
}

bool ReferenceLine::SLToXY(const pnc::SLPoint& sl_point, 
                           pnc::Vec2d* const xy_point) const {
  if (segments_.size() < 1) {
    AERROR << "The reference line has too few points.";
    return false;
  }

  const auto matched_point = GetReferencePoint(sl_point.s());
  xy_point->set_x(matched_point.x() - sl_point.l() * std::sin(matched_point.theta()));
  xy_point->set_y(matched_point.y() + sl_point.l() * std::cos(matched_point.theta()));
  return true;
}

bool ReferenceLine::GetSLBoundary(
    const pnc::Box2d& box, planning::SLBoundary* const sl_boundary) const {
  std::vector<pnc::Vec2d> corners;
  box.GetAllCorners(&corners);
  return GetSLBoundary(corners, sl_boundary);
}

bool ReferenceLine::GetSLBoundaryFast(
    const pnc::Box2d& box, planning::SLBoundary* const sl_boundary) const {
  // 风险评估：检测是否需要退化到原版 GetSLBoundary
  // 风险场景：
  // 1. 参考线曲率较大（急弯）：4 角点投影可能无法准确包围 box
  // 2. box 与参考线夹角较大：4 角点投影可能无法准确包围 box

  // 先投影 box 中心点，获取参考线信息用于风险评估
  const pnc::Vec2d center = box.center();
  double center_s = 0.0, center_l = 0.0;
  if (!segments_.GetProjection(center, &center_s, &center_l)) {
    return GetSLBoundary(box, sl_boundary);  // 退化
  }

  // 获取投影点处的参考线信息
  pnc::PathPoint ref_point = GetReferencePoint(center_s);
  double ref_kappa = ref_point.kappa();
  double ref_theta = ref_point.theta();
  double box_heading = box.heading();

  // 计算 box 与参考线的夹角
  double angle_diff = std::fabs(pnc::NormalizeAngle(box_heading - ref_theta));

  // 风险阈值
  constexpr double kMaxKappa = 0.02;    // 曲率阈值（半径 50m）
  constexpr double kMaxAngleDiff = 0.26; // 夹角阈值（15°）

  // 风险评估：如果曲率大或夹角大，退化到原版
  if (std::fabs(ref_kappa) > kMaxKappa || angle_diff > kMaxAngleDiff) {
    return GetSLBoundary(box, sl_boundary);
  }

  // 低风险场景：只投影 4 个角点，利用 center_s 计算个性化 hint
  std::vector<pnc::Vec2d> corners;
  box.GetAllCorners(&corners);

  if (corners.size() < 3) {
    AERROR << "SL boundary needs at least 3 corners, got " << corners.size();
    return false;
  }

  double start_s = std::numeric_limits<double>::max();
  double end_s = std::numeric_limits<double>::lowest();
  double start_l = std::numeric_limits<double>::max();
  double end_l = std::numeric_limits<double>::lowest();

  // 将角点相对于 box 中心的偏移投影到参考线方向上，得到角点的 s 估计值
  double ref_cos = std::cos(ref_theta);
  double ref_sin = std::sin(ref_theta);

  for (const auto& point : corners) {
    double dx = point.x() - center.x();
    double dy = point.y() - center.y();
    double ds = dx * ref_cos + dy * ref_sin;
    double corner_hint = center_s + ds;

    double s = 0.0, l = 0.0;
    if (!segments_.GetProjectionWithHint(point, corner_hint, &s, &l)) {
      return GetSLBoundary(box, sl_boundary);  // 退化
    }
    start_s = std::fmin(start_s, s);
    end_s = std::fmax(end_s, s);
    start_l = std::fmin(start_l, l);
    end_l = std::fmax(end_l, l);
  }

  sl_boundary->set_start_s(start_s);
  sl_boundary->set_end_s(end_s);
  sl_boundary->set_start_l(start_l);
  sl_boundary->set_end_l(end_l);

  return true;
}

bool ReferenceLine::GetSLBoundaryFast(
    const pnc::Box2d& box, planning::SLBoundary* const sl_boundary,
    double s_hint) const {
  // 风险评估：检测是否需要退化到原版 GetSLBoundary
  // 风险场景：
  // 1. 参考线曲率较大（急弯）：增量搜索可能偏离真实最近点
  // 2. box 与参考线夹角较大：4 角点投影可能无法准确包围 box
  
  // 先投影 box 中心点，获取参考线信息用于风险评估
  const pnc::Vec2d center = box.center();
  
  // 使用增量搜索或全量搜索投影中心点
  bool use_hint = (s_hint > 0);
  double center_s = 0.0, center_l = 0.0;
  if (use_hint) {
    if (!segments_.GetProjectionWithHint(center, s_hint, &center_s, &center_l)) {
      return GetSLBoundary(box, sl_boundary);  // 退化
    }
  } else {
    if (!segments_.GetProjection(center, &center_s, &center_l)) {
      return GetSLBoundary(box, sl_boundary);  // 退化
    }
  }
  
  // 获取投影点处的参考线信息
  pnc::PathPoint ref_point = GetReferencePoint(center_s);
  double ref_kappa = ref_point.kappa();
  double ref_theta = ref_point.theta();
  double box_heading = box.heading();
  
  // 计算 box 与参考线的夹角
  double angle_diff = std::fabs(pnc::NormalizeAngle(box_heading - ref_theta));
  
  // 风险阈值
  constexpr double kMaxKappa = 0.02;  // 曲率阈值（半径 50m）
  constexpr double kMaxAngleDiff = 0.26;  // 夹角阈值（15°）
  
  // 风险评估：如果曲率大或夹角大，退化到原版
  bool high_risk = (std::fabs(ref_kappa) > kMaxKappa) || (angle_diff > kMaxAngleDiff);
  
  if (high_risk) {
    // 退化到原版 GetSLBoundary（8 点投影 + 全量搜索）
    return GetSLBoundary(box, sl_boundary);
  }
  
  // 低风险场景：使用快速版本（4 角点 + 增量搜索）
  std::vector<pnc::Vec2d> corners;
  box.GetAllCorners(&corners);
  
  if (corners.size() < 3) {
    AERROR << "SL boundary needs at least 3 corners, got " << corners.size();
    return false;
  }
  
  double start_s = std::numeric_limits<double>::max();
  double end_s = std::numeric_limits<double>::lowest();
  double start_l = std::numeric_limits<double>::max();
  double end_l = std::numeric_limits<double>::lowest();
  
  // 只投影 4 个角点，为每个角点计算个性化的增量搜索 hint
  // 将角点相对于 box 中心的偏移投影到参考线方向上，得到角点的 s 估计值
  // 这样每个角点的 hint 都接近其真实最近线段的 s 值，搜索半径只需 ±10 个线段
  double ref_cos = std::cos(ref_theta);
  double ref_sin = std::sin(ref_theta);
  
  for (const auto& point : corners) {
    double dx = point.x() - center.x();
    double dy = point.y() - center.y();
    // 偏移在参考线方向的投影
    double ds = dx * ref_cos + dy * ref_sin;
    double corner_hint = center_s + ds;

    double s = 0.0, l = 0.0;
    if (!segments_.GetProjectionWithHint(point, corner_hint, &s, &l)) {
      return GetSLBoundary(box, sl_boundary);  // 退化
    }
    start_s = std::fmin(start_s, s);
    end_s = std::fmax(end_s, s);
    start_l = std::fmin(start_l, l);
    end_l = std::fmax(end_l, l);
  }
  
  sl_boundary->set_start_s(start_s);
  sl_boundary->set_end_s(end_s);
  sl_boundary->set_start_l(start_l);
  sl_boundary->set_end_l(end_l);
  
  return true;
}

bool ReferenceLine::GetSLBoundary(
    const std::vector<pnc::Vec2d>& corners,
    planning::SLBoundary* const sl_boundary) const {
  if (corners.size() < 3) {
    AERROR << "SL boundary needs at least 3 corners, got " << corners.size();
    return false;
  }
  double start_s(std::numeric_limits<double>::max());
  double end_s(std::numeric_limits<double>::lowest());
  double start_l(std::numeric_limits<double>::max());
  double end_l(std::numeric_limits<double>::lowest());

  // The order must be counter-clockwise
  std::vector<pnc::SLPoint> sl_corners;
  for (const auto& point : corners) {
    pnc::SLPoint sl_point;
    if (!XYToSL(point, &sl_point)) {
      AERROR << "Failed to get projection for point: " << point.DebugString()
             << " on reference line.";
      return false;
    }
    sl_corners.push_back(std::move(sl_point));
  }

  std::vector<pnc::SLPoint> sl_mids;
  for (size_t i = 0; i < corners.size(); ++i) {
    const auto p_mid = (corners[i] + corners[(i + 1) % corners.size()]) * 0.5;
    pnc::SLPoint sl_point_mid;
    if (!XYToSL(p_mid, &sl_point_mid)) {
      AERROR << "Failed to get projection for point: " << p_mid.DebugString()
             << " on reference line.";
      return false;
    }
    sl_mids.push_back(std::move(sl_point_mid));
  }
  KeepOnOneBranch(corners, &sl_corners, &sl_mids);

  for (size_t i = 0; i < corners.size(); ++i) {
    auto index0 = i;
    auto index1 = (i + 1) % corners.size();
    const auto& sl_point_mid = sl_mids[i];

    pnc::Vec2d v0(sl_corners[index1].s() - sl_corners[index0].s(),
                  sl_corners[index1].l() - sl_corners[index0].l());

    pnc::Vec2d v1(sl_point_mid.s() - sl_corners[index0].s(),
                  sl_point_mid.l() - sl_corners[index0].l());

    *sl_boundary->add_boundary_point() = sl_corners[index0];

    // sl_point is outside of polygon; add to the vertex list
    if (v0.CrossProd(v1) < 0.0) {
      *sl_boundary->add_boundary_point() = sl_point_mid;
    }
  }

  for (const auto& sl_point : sl_boundary->boundary_point()) {
    start_s = std::fmin(start_s, sl_point.s());
    end_s = std::fmax(end_s, sl_point.s());
    start_l = std::fmin(start_l, sl_point.l());
    end_l = std::fmax(end_l, sl_point.l());
  }

  sl_boundary->set_start_s(start_s);
  sl_boundary->set_end_s(end_s);
  sl_boundary->set_start_l(start_l);
  sl_boundary->set_end_l(end_l);
  return true;
}

void ReferenceLine::KeepOnOneBranch(
    const std::vector<pnc::Vec2d>& corners,
    std::vector<pnc::SLPoint>* const sl_corners,
    std::vector<pnc::SLPoint>* const sl_mids) const {
  // s spread beyond the polygon's own size: points sit on different branches
  constexpr double kBranchSpreadMargin = 5.0;
  pnc::Vec2d center(0.0, 0.0);
  for (const auto& p : corners) {
    center += p;
  }
  center /= static_cast<double>(corners.size());
  double radius = 0.0;
  for (const auto& p : corners) {
    radius = std::max(radius, p.DistanceTo(center));
  }
  double min_s = std::numeric_limits<double>::max();
  double max_s = std::numeric_limits<double>::lowest();
  for (const auto* sls : {sl_corners, sl_mids}) {
    for (const auto& sl : *sls) {
      min_s = std::fmin(min_s, sl.s());
      max_s = std::fmax(max_s, sl.s());
    }
  }
  if (max_s - min_s <= 2.0 * radius + kBranchSpreadMargin) {
    return;
  }
  pnc::SLPoint center_sl;
  if (!XYToSL(center, &center_sl)) {
    return;
  }
  const double heading = GetReferencePoint(center_sl.s()).theta();
  const pnc::Vec2d dir(std::cos(heading), std::sin(heading));
  auto pull_back = [&](const pnc::Vec2d& p, pnc::SLPoint* const sl) {
    if (std::fabs(sl->s() - center_sl.s()) <= radius + kBranchSpreadMargin) {
      return;
    }
    const double s_hint = center_sl.s() + (p - center).InnerProd(dir);
    pnc::SLPoint near_sl;
    if (XYToSLWithHint(p, s_hint, &near_sl)) {
      *sl = near_sl;
    }
  };
  const size_t n = corners.size();
  for (size_t i = 0; i < n; ++i) {
    pull_back(corners[i], &(*sl_corners)[i]);
    pull_back((corners[i] + corners[(i + 1) % n]) * 0.5, &(*sl_mids)[i]);
  }
  ADEBUG << "SL boundary points on different branches, s spread "
         << max_s - min_s << " re-projected near s " << center_sl.s();
}

bool ReferenceLine::GetSpeedLimitFromS(const double s, double* const speed) const{
  if (speed_limit_.empty()) {
    *speed = max_speed_limit_;
    // AWARN << "There is no section speed limit, use the maximum speed limit of the lane";
    return true;
  }

  for (const auto& speed_limit : speed_limit_) {
    if (s >= speed_limit.start_s && s <= speed_limit.end_s) {
      *speed = speed_limit.speed_limit;
      return true;
    }
  }
  //TODO:
  if (s < speed_limit_.front().start_s) {
    *speed = speed_limit_.front().speed_limit;
    return true;
  }
  if (s > speed_limit_.back().end_s) {
    *speed = speed_limit_.back().speed_limit;
    return true;
  }
  constexpr double kDefaultLimit = 90.0 / 3.6;
  AWARN << "Using Default speed limit: " << kDefaultLimit << " m/s.";
  *speed = kDefaultLimit;
  return true;
}

void ReferenceLine::AddSpeedLimit(double start_s, double end_s,
                                  double speed_limit) {
  std::vector<SpeedLimit> new_speed_limit;
  for (const auto& limit : speed_limit_) {
    if (start_s >= limit.end_s || end_s <= limit.start_s) {
      new_speed_limit.emplace_back(limit);
    } else {
      // start_s < speed_limit.end_s && end_s > speed_limit.start_s
      double min_speed = std::min(limit.speed_limit, speed_limit);
      if (start_s >= limit.start_s) {
        new_speed_limit.emplace_back(limit.start_s, start_s, min_speed);
        if (end_s <= limit.end_s) {
          new_speed_limit.emplace_back(start_s, end_s, min_speed);
          new_speed_limit.emplace_back(end_s, limit.end_s, limit.speed_limit);
        } else {
          new_speed_limit.emplace_back(start_s, limit.end_s, min_speed);
        }
      } else {
        new_speed_limit.emplace_back(start_s, limit.start_s, speed_limit);
        if (end_s <= limit.end_s) {
          new_speed_limit.emplace_back(limit.start_s, end_s, min_speed);
          new_speed_limit.emplace_back(end_s, limit.end_s, limit.speed_limit);
        } else {
          new_speed_limit.emplace_back(limit.start_s, limit.end_s, min_speed);
        }
      }
      start_s = limit.end_s;
      end_s = std::max(end_s, limit.end_s);
    }
  }
  speed_limit_.clear();
  if (end_s > start_s) {
    new_speed_limit.emplace_back(start_s, end_s, speed_limit);
  }
  for (const auto& limit : new_speed_limit) {
    if (limit.start_s < limit.end_s) {
      speed_limit_.emplace_back(limit);
    }
  }
  std::sort(speed_limit_.begin(), speed_limit_.end(),
            [](const SpeedLimit& a, const SpeedLimit& b) {
              if (a.start_s != b.start_s) {
                return a.start_s < b.start_s;
              }
              if (a.end_s != b.end_s) {
                return a.end_s < b.end_s;
              }
              return a.speed_limit < b.speed_limit;
            });
}

void ReferenceLine::AddLaneMarkingType(
    const double start_s,
    const pnc::LaneMarkingType& left_lane_marking_type,
    const pnc::LaneMarkingType& right_lane_marking_type) {
  lane_marking_type_section_.emplace_back(std::make_pair(
      start_s, std::make_pair(left_lane_marking_type, right_lane_marking_type)));
}

void ReferenceLine::AddRestrictedLaneType(
    const double start_s,
    const pnc::RestrictedLaneType& restricted_lane_type) {
  restricted_lane_type_section_.emplace_back(
      std::make_pair(start_s, restricted_lane_type));
}

void ReferenceLine::AddLaneType(
    const double start_s,
    const double end_s,
    const pnc::LaneType& lane_type) {
  if (!lane_type_section_.empty() &&
      lane_type_section_.back().second == lane_type) {
    lane_type_section_.back().first.second = end_s;
  } else {
    lane_type_section_.emplace_back(
      std::make_pair(std::make_pair(start_s, end_s), lane_type));
  }

  if (lane_type == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
    is_right_turn_lane_ = true;
  }
}

void ReferenceLine::DistanceToTurn(
    const double s, 
    double* const distance,
    RightTurnPosition* const position) const {
  *distance = std::numeric_limits<double>::max();
  if (lane_type_section_.empty()) {
    if (lane_type_ == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
      *distance = 0.0;
      if (position) {
        *position = RightTurnPosition::INRIGHTTURN;
      }
    } else {
      *distance = std::numeric_limits<double>::max();
      if (position) {
        *position = RightTurnPosition::UNKNOWNPOSITION;
      }
    }
  } else {
    if (position) {
      *position = RightTurnPosition::UNKNOWNPOSITION;
    }
    for (const auto& lane_segs : lane_type_section_) {
      if (lane_segs.second == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
        if (lane_segs.first.first + pnc::kMathEpsilon < s &&
            lane_segs.first.second - pnc::kMathEpsilon > s) {
          *distance = 0.0;
          if (position) {
            *position = RightTurnPosition::INRIGHTTURN;
          }
        } else if (lane_segs.first.first - pnc::kMathEpsilon > s) {
          *distance = lane_segs.first.first - s;
          if (position) {
            *position = RightTurnPosition::RIGHTTURNFRONT;
          }
        } else {
          *distance = s - lane_segs.first.second;
          if (position) {
            *position = RightTurnPosition::RIGHTTURNBACK;
          }
        }
        // return;
      }
    }
  }
}

void ReferenceLine::DistanceToTurn(
    const double s, 
    std::vector<double>* const distance) const {
  if (distance == nullptr) {
    return;
  }
  distance->clear();

  double dis = std::numeric_limits<double>::max();
  if (lane_type_section_.empty()) {
    if (lane_type_ == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
      dis = 0.0;
    } else {
      dis = std::numeric_limits<double>::max();
    }
    distance->push_back(dis);
  } else {
    for (const auto& lane_segs : lane_type_section_) {
      if (lane_segs.second == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
        if (lane_segs.first.first + pnc::kMathEpsilon < s &&
            lane_segs.first.second - pnc::kMathEpsilon > s) {
          dis = 0.0;
        } else if (lane_segs.first.first - pnc::kMathEpsilon > s) {
          dis = lane_segs.first.first - s;
        } else {
          dis = s - lane_segs.first.second;
        }
        distance->push_back(dis);
      }
    }
  }
}


void ReferenceLine::DistanceToUTurn(
    const double s, double* const distance) const {
  *distance = std::numeric_limits<double>::max();
  if (lane_type_section_.empty()) {
    if (lane_type_ == pnc::LaneType::LAT_U_TURN_LANE) {
      *distance = 0.0;
    } else {
      *distance = std::numeric_limits<double>::max();
    }
  } else {
    for (const auto& lane_segs : lane_type_section_) {
      if (lane_segs.second == pnc::LaneType::LAT_U_TURN_LANE) {
        if (lane_segs.first.first + pnc::kMathEpsilon < s &&
            lane_segs.first.second - pnc::kMathEpsilon > s) {
          *distance = 0.0;
        } else if (lane_segs.first.first - pnc::kMathEpsilon > s) {
          *distance = lane_segs.first.first - s;
        } else {
          *distance = s - lane_segs.first.second;
        }
        // return;
      }
    }
  }
}

void ReferenceLine::DistanceToUTurn(
    const double s, 
    std::vector<double>* const distance) const {
  if (distance == nullptr) {
    return;
  }
  distance->clear();

  double dis = std::numeric_limits<double>::max();
  if (lane_type_section_.empty()) {
    if (lane_type_ == pnc::LaneType::LAT_U_TURN_LANE) {
      dis = 0.0;
    } else {
      dis = std::numeric_limits<double>::max();
    }
    distance->push_back(dis);
  } else {
    for (const auto& lane_segs : lane_type_section_) {
      if (lane_segs.second == pnc::LaneType::LAT_U_TURN_LANE) {
        if (lane_segs.first.first + pnc::kMathEpsilon < s &&
            lane_segs.first.second - pnc::kMathEpsilon > s) {
          dis = 0.0;
        } else if (lane_segs.first.first - pnc::kMathEpsilon > s) {
          dis = lane_segs.first.first - s;
        } else {
          dis = s - lane_segs.first.second;
        }
        distance->push_back(dis);
      }
    }
  }
}

void ReferenceLine::AddHdMapLaneIds(const std::string& lane_id) {
  hd_map_lane_ids_.emplace_back(lane_id);
}

void ReferenceLine::AddHdMapLinkIds(const std::string& link_id) {
  hd_map_link_ids_.emplace_back(link_id);
}

bool ReferenceLine::IsOnLane(const pnc::Vec2d& xy) const {
  pnc::SLPoint sl_point;
  if (!XYToSL(xy, &sl_point)) {
    return false;
  }
  return IsOnLane(sl_point);
}

bool ReferenceLine::IsOnLane(const pnc::SLPoint& sl_point) const {
  if (sl_point.s() <= 0.0 || sl_point.s() > length_) {
    return false;
  }

  double left_width = 0.0;
  double right_width = 0.0;

  if (!GetLaneWidth(sl_point.s(), &left_width, &right_width)) {
    return false;
  }

  return sl_point.l() >= -right_width && sl_point.l() <= left_width;
}

bool ReferenceLine::IsOnLane(const planning::SLBoundary& sl_boundary) const {
  if (sl_boundary.end_s() < 0 || sl_boundary.start_s() > length_) {
    return false;
  }
  double middle_s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
  double left_width = 0.0;
  double right_width = 0.0;
  GetLaneWidth(middle_s, &left_width, &right_width);
  return sl_boundary.start_l() <= left_width &&
         sl_boundary.end_l() >= -right_width;
}

bool ReferenceLine::IsOnLane(
    const planning::SLBoundary& sl_boundary,
    const double& lat_buffer) const {
  if (sl_boundary.end_s() < 0 || sl_boundary.start_s() > length_) {
    return false;
  }
  double middle_s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
  double left_width = 0.0;
  double right_width = 0.0;
  GetLaneWidth(middle_s, &left_width, &right_width);
  return sl_boundary.start_l() <= left_width - lat_buffer &&
         sl_boundary.end_l() >= -right_width + lat_buffer;
}

bool ReferenceLine::IsCompletelyInsideLane(
    const planning::SLBoundary& sl_boundary) const {
  if (sl_boundary.end_s() < 0 || sl_boundary.start_s() > length_) {
    return false;
  }
  double middle_s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
  double left_width = 0.0;
  double right_width = 0.0;
  GetLaneWidth(middle_s, &left_width, &right_width);
  return sl_boundary.start_l() > -right_width &&
         sl_boundary.end_l() < left_width;
}

bool ReferenceLine::IsCompletelyInsideLane(
    const planning::SLBoundary& sl_boundary, double lat_buffer) const {
  if (sl_boundary.end_s() < 0 || sl_boundary.start_s() > length_) {
    return false;
  }
  double middle_s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
  double left_width = 0.0;
  double right_width = 0.0;
  GetLaneWidth(middle_s, &left_width, &right_width);
  return sl_boundary.start_l() > -right_width - lat_buffer &&
         sl_boundary.end_l() < left_width + lat_buffer;
}

bool ReferenceLine::IsOnRoad(const pnc::Vec2d& xy) const {
  pnc::SLPoint sl_point;
  if (!XYToSL(xy, &sl_point)) {
    return false;
  }
  return IsOnRoad(sl_point);
}

bool ReferenceLine::IsOnRoad(const pnc::SLPoint& sl_point) const {
  if (sl_point.s() <= 0.0 || sl_point.s() > length_) {
    return false;
  }

  double left_width = 0.0;
  double right_width = 0.0;

  if (!GetRoadWidth(sl_point.s(), &left_width, &right_width)) {
    return false;
  }

  return sl_point.l() >= -right_width && sl_point.l() <= left_width;
}

bool ReferenceLine::IsOnRoad(const planning::SLBoundary& sl_boundary) const {
  if (sl_boundary.end_s() < 0 || sl_boundary.start_s() > length_) {
    return false;
  }
  double middle_s = (sl_boundary.start_s() + sl_boundary.end_s()) / 2.0;
  double left_width = 0.0;
  double right_width = 0.0;
  GetRoadWidth(middle_s, &left_width, &right_width);
  return sl_boundary.start_l() <= left_width &&
         sl_boundary.end_l() >= -right_width;
}

void ReferenceLine::LookUpWidthByS(
    const std::vector<WidthSection>& width_section, const double s,
    double* const left, double* const right) const {
  auto func = [](const WidthSection& ws, const double s) {
    return ws.first < s;
  };
  auto it_lower = std::lower_bound(width_section.begin(), width_section.end(), s, func);
  if (it_lower == width_section.begin()) {
    *left = width_section.front().second.first;
    *right = width_section.front().second.second;
    return;
  }
  if (it_lower == width_section.end()) {
    *left = width_section.back().second.first;
    *right = width_section.back().second.second;
    return;
  }

  double lower_s = (it_lower - 1)->first;
  double upper_s = it_lower->first;
  std::pair<double, double> lower_pair = (it_lower - 1)->second;
  std::pair<double, double> upper_pair = it_lower->second;

  *left = pnc::lerp(lower_pair.first, lower_s, upper_pair.first, upper_s, s);
  *right = pnc::lerp(lower_pair.second, lower_s, upper_pair.second, upper_s, s);
}

void ReferenceLine::set_id(const std::string& id) {
  id_ = id;
}

void ReferenceLine::set_left_lane_id(const std::string& id) {
  left_lane_id_ = id;
}

void ReferenceLine::set_right_lane_id(const std::string& id) {
  right_lane_id_ = id;
}

void ReferenceLine::set_path_points(
    const std::vector<pnc::PathPoint>& points) {
  path_points_ = points;
  num_of_points_ = static_cast<int>(path_points_.size());
  double s = 0.0;
  accumulated_s_.push_back(s);

  if (num_of_points_ < 2) {
    return;
  }
  segments_.clear();
  for (int i = 1; i < num_of_points_; ++i) {
    segments_.EmplaceBack(path_points_[i - 1], path_points_[i]);
    s += pnc::Distance(path_points_[i - 1], path_points_[i]);
    accumulated_s_.push_back(s);
  }
  segments_.BuildIndex();
  length_ = accumulated_s_.back();
}

void ReferenceLine::set_lane_width(const double width) {
  lane_width_ = width;
}

void ReferenceLine::set_left_road_width(const double width) {
  left_road_width_ = width;
}

void ReferenceLine::set_right_road_width(const double width) {
  right_road_width_ = width;
}

void ReferenceLine::set_min_speed_limit(const double limit) {
  min_speed_limit_ = limit;
}

void ReferenceLine::set_max_speed_limit(const double limit) {
  max_speed_limit_ = limit;
}

void ReferenceLine::set_left_lane_marking_type(
    const pnc::LaneMarkingType& type) {
  left_lane_marking_type_ = type;
}

void ReferenceLine::set_right_lane_marking_type(
    const pnc::LaneMarkingType& type) {
  right_lane_marking_type_ = type;
}

void ReferenceLine::set_left_lane_marking_quality(
    const pnc::LaneMarkingQuality& quality) {
  left_lane_marking_quality_ = quality;
}

void ReferenceLine::set_right_lane_marking_quality(
    const pnc::LaneMarkingQuality& quality) {
  right_lane_marking_quality_ = quality;
}

void ReferenceLine::set_restricted_lane_type(
    const pnc::RestrictedLaneType& type) {
  restricted_lane_type_ = type;
}

void ReferenceLine::set_lane_order(const pnc::LaneOrder& order) {
  lane_order_ = order;
}

void ReferenceLine::set_lane_type(const pnc::LaneType& type) {
  lane_type_ = type;
  if (type == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
    is_right_turn_lane_ = true;
  }
}

void ReferenceLine::set_travel_direction(
    const pnc::TravelDirection& direction) {
  travel_direction_ = direction;
}

void ReferenceLine::set_is_emergency_lane(const bool value) {
  is_emergency_lane_ = value;
}

void ReferenceLine::set_is_death_lane(const bool value,
                                      const double end_length) {
  is_death_lane_.first = value;
  is_death_lane_.second = end_length;
}

void ReferenceLine::set_is_recommended_lane(const bool value) {
  is_recommended_lane_ = value;
}

void ReferenceLine::set_is_matched_routing_links(const bool value) {
  is_matched_routing_links_ = value;
}

void ReferenceLine::set_is_from_platooning_member(const bool value) {
  is_from_platooning_member_ = value;
}

void ReferenceLine::set_platooning_property(
    const PlatooningRefLineProperty::Type& type, const std::string& virtual_id,
    const std::string& lane_id, const double history_path_start_s,
    const double history_path_end_s) {
  platooning_property_.type = type;
  platooning_property_.virtual_id = virtual_id;
  platooning_property_.lane_id = lane_id;
  platooning_property_.history_path_start_s = history_path_start_s;
  platooning_property_.history_path_end_s = history_path_end_s;
}

void ReferenceLine::FilterRoadWidth() {
  if (road_width_section_.empty()) {
    return;
  }
  int num = static_cast<int>(road_width_section_.size());
  std::vector<double> origin_left_width(num);
  std::vector<double> origin_right_width(num);

  for (int i = 0; i < num; ++i) {
    origin_left_width[i] = road_width_section_[i].second.first;
    origin_right_width[i] = road_width_section_[i].second.second;
  }

  std::vector<double> smooth_left_width;
  std::vector<double> smooth_right_width;
  maxSlidingWindow(origin_left_width, 40, &smooth_left_width);
  maxSlidingWindow(origin_right_width, 40, &smooth_right_width);
  for (int i = 0; i < num; ++i) {
    road_width_section_[i].second.first = smooth_left_width[i];
    road_width_section_[i].second.second = smooth_right_width[i];
  }
}

void ReferenceLine::maxSlidingWindow(
    const std::vector<double>& origin_nums,
    const int window_size,
    std::vector<double>* const result) {
  std::deque<int> mono_deque;
  if (result == nullptr || origin_nums.empty()) {
    return;
  }
  if (origin_nums.size() < window_size) {
    maxSlidingWindow(origin_nums, static_cast<int>(origin_nums.size()), result);
    return;
  }
  for (int i = 0; i < origin_nums.size(); ++i) {
    if (!mono_deque.empty() && mono_deque.front() == i - window_size) {
      mono_deque.pop_front();
    }
    while (!mono_deque.empty() &&
           origin_nums[mono_deque.back()] < origin_nums[i]) {
      mono_deque.pop_back();
    }
    mono_deque.push_back(i);
    if (i >= window_size - 1) {
      result->push_back(origin_nums[mono_deque.front()]);
    }
  }

  std::size_t num = result->size();
  for (std::size_t i = num; i < origin_nums.size(); ++i) {
    result->push_back(result->back());
  }
}

} // namespace planning
} // namespace deepway
