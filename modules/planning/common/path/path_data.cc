/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/path/path_data.h"

#include <algorithm>
#include <cmath>
#include <fstream>

#include "common/logger.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

double PathData::TotalLength() const {
  if (planned_path_.empty()) {
    return 0.0;
  }

  return planned_path_.back().s() - planned_path_.front().s();
}

bool PathData::GetPathPointByS(const double s, pnc::PathPoint* const pt) const {
  if (planned_path_.empty()) {
    AERROR << "planned path is empty.";
    return false;
  }
  if (pt == nullptr) {
    AERROR << "Input point ptr is nullptr.";
    return false;
  }
  auto it_lower = QueryLowerBound(planned_path_, s);
  if (it_lower == planned_path_.begin()) {
    *pt = planned_path_.front();
    return true;
  }
  if (it_lower == planned_path_.end()) {
    *pt = planned_path_.back();
    return true;
  }
  *pt = pnc::Interpolate(*(it_lower - 1), *it_lower, s);
  return true;
}

bool PathData::set_frenet_points(
    const std::vector<pnc::FrenetFramePoint>& points) {
  frenet_points_ = std::move(points);
  if (reference_points_.empty() || frenet_points_.empty()) {
    AERROR << "Reference points or frenent points is empty.";
    return false;
  }
  if (!FrenetPathToCartesianPath()) {
    AERROR << "Failed to transfer frenet path to cartesian path.";
    return false;
  }
  if (pnc::TruckStateProvider::is_trailer_jointed() &&
      FLAGS_path_plan_ignore_trailer) {
    UpdateTrailerState();
  }
  if (reference_points_.size() != planned_path_.size()) {
    AERROR << "Planned path size is not equal to reference points.";
    return false;
  }
  return true;
}

bool PathData::FrenetPathToCartesianPath() {
  planned_path_.clear();
  if (reference_points_.size() != frenet_points_.size()) {
    AERROR << "Reference path size is not equal to frenent points.";
    return false;
  }
  for (int i = 0; i < reference_points_.size(); ++i) {
    pnc::PathPoint pt =
        FrenetPointToCartesianPoint(frenet_points_[i], reference_points_[i]);
    planned_path_.push_back(pt);
  }
  UpdatePlannedPath();
  return true;
}

pnc::PathPoint PathData::FrenetPointToCartesianPoint(
    const pnc::FrenetFramePoint& frenet_point,
    const pnc::PathPoint& ref_point) {
  pnc::PathPoint pt;

  pt.set_x(ref_point.x() - frenet_point.l() * std::sin(ref_point.theta()));
  pt.set_y(ref_point.y() + frenet_point.l() * std::cos(ref_point.theta()));
  pt.set_s(ref_point.s());
  pt.set_theta(pnc::NormalizeAngle(ref_point.theta() +
                                   frenet_point.tractor_heading_error()));
  pt.set_theta_sub(
      pnc::NormalizeAngle(pt.theta() + frenet_point.trailer_heading_error()));
  pt.set_kappa(frenet_point.kappa());
  if (frenet_point.has_dkappa()) {
    pt.set_dkappa(frenet_point.dkappa());
  }
  return pt;
}

void PathData::UpdatePlannedPath() {
  if (planned_path_.empty()) {
    AERROR << "Planned path is empty.";
    return;
  }
  pnc::PathPoint& pt = planned_path_[0];
  if (!pt.has_dkappa()) {
    // reference_points_ 只由 PATH_OPTIMIZER 填充，该 task 未启用时为空。
    if (!reference_points_.empty() && reference_points_[0].has_dkappa()) {
      pt.set_dkappa(reference_points_[0].dkappa());
    } else {
      pt.set_dkappa(0.0);
    }
  }
  if (!std::isfinite(pt.dkappa())) {
    ADEBUG << "Reset non-finite start dkappa to 0.";
    pt.set_dkappa(0.0);
  }
  pt.set_ddkappa(0.0);

  double s = 0.0;
  planned_path_[0].set_s(s);
  for (int i = 1; i < planned_path_.size(); ++i) {
    const double delta_s = pnc::Distance(planned_path_[i - 1], planned_path_[i]);
    const bool finite_delta_s = std::isfinite(delta_s);
    if (!finite_delta_s) {
      ADEBUG << "Non-finite station gap at index " << i;
    }
    // Do not propagate a non-finite gap into the stations of the whole path.
    s += finite_delta_s ? delta_s : 0.0;
    planned_path_[i].set_s(s);
    // Duplicate stations at standstill/crawl or a frozen tail cannot define a
    // curvature rate; keep the published derivatives finite and neutral.
    const bool degenerate = !finite_delta_s || delta_s <= pnc::kMathEpsilon;
    if (!planned_path_[i].has_dkappa()) {
      const double dkappa =
          degenerate ? 0.0
                     : (planned_path_[i].kappa() -
                        planned_path_[i - 1].kappa()) / delta_s;
      planned_path_[i].set_dkappa(std::isfinite(dkappa) ? dkappa : 0.0);
    }
    // A provided dkappa (frozen tail or start point) may itself be non-finite.
    if (!std::isfinite(planned_path_[i].dkappa())) {
      ADEBUG << "Reset non-finite dkappa to 0 at index " << i;
      planned_path_[i].set_dkappa(0.0);
    }
    const double ddkappa =
        degenerate ? 0.0
                   : (planned_path_[i].dkappa() -
                      planned_path_[i - 1].dkappa()) / delta_s;
    planned_path_[i].set_ddkappa(std::isfinite(ddkappa) ? ddkappa : 0.0);
  }
}

std::vector<pnc::PathPoint>::const_iterator PathData::QueryLowerBound(
    const std::vector<pnc::PathPoint>& points, const double s) const {
  auto func = [](const pnc::PathPoint& pt, const double s) {
    return pt.s() < s;
  };
  return std::lower_bound(points.begin(), points.end(), s, func);
}

std::vector<pnc::PathPoint>::const_iterator PathData::QueryUpperBound(
    const std::vector<pnc::PathPoint>& points, const double s) const {
  auto func = [](const double s, const pnc::PathPoint& pt) {
    return pt.s() < s;
  };
  return std::upper_bound(points.begin(), points.end(), s, func);
}

std::string PathData::DebugString() const {
  std::stringstream ss;
  ss << "planed_path size: " << planned_path_.size() << "\n";
  for (int i = 0; i < planned_path_.size(); i++) {
    ss << "[" << i << "]  x: " << planned_path_[i].x()
       << "  y: " << planned_path_[i].y() << "  z: " << planned_path_[i].z()
       << "  theta: " << planned_path_[i].theta()
       << "  k: " << planned_path_[i].kappa()
       << "  dk: " << planned_path_[i].dkappa()
       << "  ddk: " << planned_path_[i].ddkappa()
       << "  s: " << planned_path_[i].s()
       << "  theta_sub: " << planned_path_[i].theta_sub() << "\n";
  }
  return ss.str();
}

void PathData::UpdateTrailerState() {
  if (planned_path_.empty()) {
    return;
  }
  
  int num = static_cast<int>(planned_path_.size());
  planned_path_.front().set_theta_sub(start_point_.theta_sub());
  for (int i = 0; i < num - 1; ++i) {
    const auto& cur_pt = planned_path_[i];
    auto& next_pt = planned_path_[i + 1];
    GetFutureTrailerTheta(cur_pt, &next_pt);
  }
}

void PathData::GetFutureTrailerTheta(
    const pnc::PathPoint& cur_pt, pnc::PathPoint* const next_pt) {

  static auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  static double trailer_wb = truck_config.trailer_config().wheel_base();
  static double tractor_rear_axle_to_hitch = truck_config.tractor_rear_axle_to_hitch();
  
  double trailer_theta = cur_pt.theta_sub();
  const double delta_tractor_heading = pnc::AngleDiff(cur_pt.theta(), next_pt->theta());
  const double delta_s = next_pt->s() - cur_pt.s();
  double delta_trailer_heading = 0.0;

  if (std::fabs(delta_tractor_heading) >= 0.0001) {
    constexpr int min_num = 3; 
    double arc_length = delta_s / 2.0 / std::sin(delta_tractor_heading / 2.0) * delta_tractor_heading;
    double step_arc_length = 0.1;
    int step_num = static_cast<int>(std::floor(arc_length / step_arc_length)) > min_num 
                       ? static_cast<int>(std::floor(arc_length / step_arc_length)) : min_num;
    step_arc_length = arc_length / step_num;
    double step_delta_heading = delta_tractor_heading / step_num;

    for (int i = 0; i < step_num; ++i) {
      double current_step_heanding = cur_pt.theta() + i * step_delta_heading;
      delta_trailer_heading = step_arc_length / trailer_wb * std::sin(current_step_heanding - trailer_theta) 
          - tractor_rear_axle_to_hitch * step_delta_heading / trailer_wb * std::cos(current_step_heanding - trailer_theta);
      trailer_theta += delta_trailer_heading;
    }
  } else {
    delta_trailer_heading = delta_s / trailer_wb * std::sin(cur_pt.theta() - trailer_theta) - 
        tractor_rear_axle_to_hitch * delta_tractor_heading / trailer_wb * std::cos(cur_pt.theta() - trailer_theta);
    trailer_theta += delta_trailer_heading;
  }
  
  next_pt->set_theta_sub(pnc::NormalizeAngle(trailer_theta));
}

}  // namespace planning
}  // namespace deepway
