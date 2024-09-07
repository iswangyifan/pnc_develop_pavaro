/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/topology_cognition/topology_cognition.h"


#include <unordered_set>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include <limits>

#include "pnc_point.pb.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "common/logger/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace planning {

namespace {
using deepway::pnc::PathPoint;
}

bool TopologyCognition::Init(
    const TopologyCognitionConfig& config) {
  config_ = config;
  return true;
}

bool TopologyCognition::Process(
    const std::list<ReferenceLine>& reference_lines) {

  RoadTopologyHelper::Instance()->clear();

  SortReferencePoints(reference_lines);

  double x_range_min, x_range_max;
  CalculateXRange(&x_range_min, &x_range_max);

  std::unordered_set<std::string> cross_lanes;
  for (double x = x_range_min; x < x_range_max; x += config_.x_step()) {
    for (int i = 0; i < num_of_reference_lines_ - 1; ++i) {
      std::string& id_1 = ids_[i];
      if (!IsXinRange(i, x)) {
        continue;
      }

      for (int j = i + 1; j < num_of_reference_lines_; ++j) {
        std::string& id_2 = ids_[j];
        auto itr = cross_lanes.find(id_1 + "+" + id_2);
        if (itr != cross_lanes.end()) {
          continue;
        }

        if (!IsXinRange(j, x)) {
          continue;
        }
        
        auto compare_x = [](const PathPoint& pt, const double x) {
          return pt.x() < x;
        };

        auto pt_1 = std::lower_bound(
            sorted_reference_lines_[i].begin(), sorted_reference_lines_[i].end(), x, compare_x);
        auto pt_2 = std::lower_bound(
            sorted_reference_lines_[j].begin(), sorted_reference_lines_[j].end(), x, compare_x);

        double distance = std::hypot(pt_1->x() - pt_2->x(), pt_1->y() - pt_2->y());
        double theta_error = std::fabs(pnc::NormalizeAngle(pt_1->theta() - pt_2->theta()));

        if (distance < config_.min_overlap_distance() + pnc::kMathEpsilon &&
            theta_error < (config_.overlap_heading() / 180.0 * M_PI)) {
          CalculateOverlapArea(reference_lines, i, pt_1->s(), j, pt_2->s());
          cross_lanes.insert(id_1 + "+" + id_2);
        }
      }
    }
  }
  return true;
}

void TopologyCognition::SortReferencePoints(
    const std::list<ReferenceLine>& reference_lines) {
  ids_.clear();
  sorted_reference_lines_.clear();

  auto compare_x = [](const PathPoint& pt1, const PathPoint& pt2) {
    return pt1.x() < pt2.x();
  };

  for (const auto& reference_line : reference_lines) {
    std::string id = reference_line.id();
    std::vector<PathPoint> sorted_points = reference_line.reference_points();
    std::sort(sorted_points.begin(), sorted_points.end(), compare_x);

    ids_.push_back(id);
    sorted_reference_lines_.push_back(sorted_points);
  }

  num_of_reference_lines_ = static_cast<int>(ids_.size());
}

void TopologyCognition::CalculateXRange(
    double* const x_min, double* const x_max) {
  *x_min = std::numeric_limits<double>::max();
  *x_max = std::numeric_limits<double>::lowest();
  for (const auto& path_points : sorted_reference_lines_) {
    *x_min = std::fmin(*x_min, path_points.front().x());
    *x_max = std::fmax(*x_max, path_points.back().x());
  }
}

void TopologyCognition::CalculateOverlapArea(
    const std::list<ReferenceLine>& reference_lines,
    const int line_1, const double s_1,
    const int line_2, const double s_2) {
  std::string id_1 = ids_[line_1];
  std::string id_2 = ids_[line_2];
  std::vector<PathPoint> reference_points_1;
  std::vector<PathPoint> reference_points_2;

  for (const auto& reference_line : reference_lines) {
    if (reference_line.id() == id_1) {
      reference_points_1 = reference_line.reference_points();
    }
    if (reference_line.id() == id_2) {
      reference_points_2 = reference_line.reference_points();
    }
  }

  if (reference_points_1.empty() || reference_points_2.empty()) {
    return;
  }

  auto compare_s = [](const PathPoint& pt, const double s) {
    return pt.s() < s;
  };

  auto it_1 = std::lower_bound(
      reference_points_1.begin(), reference_points_1.end(), s_1, compare_s);
  auto it_2 = std::lower_bound(
      reference_points_2.begin(), reference_points_2.end(), s_2, compare_s);

  if (it_1 == reference_points_1.end()) {
    --it_1;
  }

  if (it_2 == reference_points_2.end()) {
    --it_2;
  }
  
  int index_1 = static_cast<int>(std::distance(reference_points_1.begin(), it_1));
  int index_2 = static_cast<int>(std::distance(reference_points_2.begin(), it_2));
  while (index_1 >= 0 && index_2 >= 0) {
    PathPoint pt_1 = reference_points_1[index_1];
    PathPoint pt_2 = reference_points_2[index_2];
    --index_1;
    --index_2;
    double distance = std::hypot(pt_1.x() - pt_2.x(), pt_1.y() - pt_2.y());
    if (distance > config_.max_overlap_distance() - pnc::kMathEpsilon) {
      break;
    }
  }

  while (it_1 != reference_points_1.end() &&
         it_2 != reference_points_2.end()) {
    double distance = std::hypot(it_1->x() - it_2->x(), it_1->y() - it_2->y());
    ++it_1;
    ++it_2;
    if (distance > config_.max_overlap_distance() - pnc::kMathEpsilon) {
      break;
    }
  }

  double s_start_1 = reference_points_1[++index_1].s();
  double s_start_2 = reference_points_2[++index_2].s();
  double s_end_1 = (--it_1)->s();
  double s_end_2 = (--it_2)->s();

  RoadTopologyHelper::Instance()->insert(
      id_1, reference_points_1.back().s(), s_start_1, s_end_1,
      id_2, reference_points_2.back().s(), s_start_2, s_end_2);
}

bool TopologyCognition::IsXinRange(
    const int line_index, const double x) {
  return x >= sorted_reference_lines_[line_index].front().x() + pnc::kMathEpsilon &&
         x <= sorted_reference_lines_[line_index].back().x() - pnc::kMathEpsilon;
}

}  // namespace planning
}  // namespace deepway