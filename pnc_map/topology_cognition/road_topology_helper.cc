/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/topology_cognition/road_topology_helper.h"

#include <limits>
#include <cmath>
#include <algorithm>

namespace deepway {
namespace planning {

void RoadTopologyHelper::clear() {
  road_topology_.clear();
}

void RoadTopologyHelper::insert(
    const std::string& id_1, const double lane_length_1,
    const double start_s_1, const double end_s_1, 
    const std::string& id_2, const double lane_length_2,
    const double start_s_2, const double end_s_2) {
  OverlapInfo::Type type_1 = OverlapType(lane_length_1, start_s_1, end_s_1);
  insert(id_1, start_s_1, end_s_1, id_2, type_1);

  OverlapInfo::Type type_2 = OverlapType(lane_length_2, start_s_2, end_s_2);
  insert(id_2, start_s_2, end_s_2, id_1, type_2);
}

bool RoadTopologyHelper::IsOverlap(
    const std::string& id_1, const std::string& id_2) {
  auto iter_1 = road_topology_.find(id_1);
  if (iter_1 != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter_1->second;
    if (HasOverlap(id_2, overlap_infos)) {
      return true;
    }
  }

  auto iter_2 = road_topology_.find(id_2);
  if (iter_2 != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter_2->second;
    if (HasOverlap(id_1, overlap_infos)) {
      return true;
    }
  }

  return false;
}

bool RoadTopologyHelper::HasOverlap(const std::string& id) {
  auto iter = road_topology_.find(id);
  if (iter != road_topology_.end()) { 
    return true;
  }
  return false;
}

bool RoadTopologyHelper::HasOverlap(
    const std::string& id, const double s) {
  constexpr double kEpsilon = 1e-2;
  auto iter = road_topology_.find(id);
  if (iter != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter->second;
    for (const auto& overlap_info : overlap_infos) {
      if (s > overlap_info.start_s - kEpsilon && 
          s < overlap_info.end_s + kEpsilon) {
        return true;
      }
    }
  }
  return false;
}

std::vector<std::string> RoadTopologyHelper::GetOverlapLaneIds(
    const std::string& id) {
  std::vector<std::string> overlap_ids;
  auto iter = road_topology_.find(id);
  if (iter != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter->second;
    for (const auto& overlap_info : overlap_infos) {
      overlap_ids.push_back(overlap_info.id);
    }
  }
  return overlap_ids;
}

std::vector<std::string> RoadTopologyHelper::GetOverlapLaneIds(
    const std::string& id, const double s) {
  constexpr double kEpsilon = 1e-2;
  std::vector<std::string> overlap_ids;
  auto iter = road_topology_.find(id);
  if (iter != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter->second;
    for (const auto& overlap_info : overlap_infos) {
      if (s > overlap_info.start_s - kEpsilon && 
          s < overlap_info.end_s + kEpsilon) {
        overlap_ids.push_back(overlap_info.id);
      }
    }
  }
  return overlap_ids;
}

OverlapInfo::Type RoadTopologyHelper::OverlapType(
    const std::string& id_1, const std::string& id_2) {
  auto iter_1 = road_topology_.find(id_1);
  if (iter_1 != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter_1->second;
    for (const auto& overlap_info : overlap_infos) {
      if (overlap_info.id == id_2) {
        return overlap_info.type;
      }
    }
  }

  auto iter_2 = road_topology_.find(id_2);
  if (iter_2 != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter_2->second;
    for (const auto& overlap_info : overlap_infos) {
      if (overlap_info.id == id_1) {
        return overlap_info.type;
      }
    }
  }

  return OverlapInfo::Type::kNoOverlap;
}

void RoadTopologyHelper::DistanceIntoOverlap(
    const std::string& id, const double s, 
    double* const backward, double* const forward) {
  constexpr double kEpsilon = 1e-2;
  *backward = std::numeric_limits<double>::infinity();
  *forward = std::numeric_limits<double>::infinity();
  
  auto iter = road_topology_.find(id);
  if (iter != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter->second;
    for (const auto& overlap_info : overlap_infos) {
      if (overlap_info.end_s + kEpsilon < s) {
        *backward = std::fmin(*backward, s - overlap_info.end_s);
      } else if (overlap_info.start_s - kEpsilon > s) {
        *forward = std::fmin(*forward, overlap_info.start_s - s);
      } else {
        *backward = 0.0;
        *forward = 0.0;
      }
    }
  }
}

void RoadTopologyHelper::DistanceOutOverlap(
    const std::string& id, const double s, 
    double* const backward, double* const forward) {
  constexpr double kEpsilon = 1e-2;
  *backward = 0.0;
  *forward = 0.0;
  
  auto iter = road_topology_.find(id);
  if (iter != road_topology_.end()) {
    std::vector<OverlapInfo> overlap_infos = iter->second;
    for (const auto& overlap_info : overlap_infos) {
      if (overlap_info.start_s + kEpsilon < s &&
          overlap_info.end_s - kEpsilon > s ) {
        *backward = std::fmax(*backward, s - overlap_info.start_s);
        *forward = std::fmax(*forward, overlap_info.end_s - s);
      }
    }
  }
}

void RoadTopologyHelper::insert(
    const std::string& id,
    const double start_s, const double end_s,
    const std::string& overlap_id, 
    const OverlapInfo::Type& type) {
  auto iter = road_topology_.find(id);
  if (iter == road_topology_.end()) {
    // OverlapInfo overlap_info = OverlapInfo(overlap_id, start_s, end_s, type);
    std::vector<OverlapInfo> overlap_infos;
    overlap_infos.emplace_back(overlap_id, start_s, end_s, type);
    road_topology_[id] = overlap_infos;
  } else {
    std::vector<OverlapInfo> overlap_infos = iter->second;
    if (!HasOverlap(overlap_id, overlap_infos)) {
      overlap_infos.emplace_back(overlap_id, start_s, end_s, type);
      road_topology_[id] = overlap_infos;
    }
  }
}

OverlapInfo::Type RoadTopologyHelper::OverlapType(
    const double lane_length, const double start_s, const double end_s) {
  constexpr double kTolerance = 2.0;
  OverlapInfo::Type type = OverlapInfo::Type::kNoOverlap;
  if (start_s < kTolerance) {
    type = OverlapInfo::Type::kSplit;
  } else if (end_s > lane_length - kTolerance) {
    type = OverlapInfo::Type::KMerge;
  } else {
    type = OverlapInfo::Type::KCross;
  }
  return type;
}

bool RoadTopologyHelper::HasOverlap(
    const std::string& id, 
    const std::vector<OverlapInfo>& overlap_infos) {
  for (const auto& overlap_info : overlap_infos) {
    if (id == overlap_info.id) {
      return true;
    }
  }
  return false;
}

RoadTopology RoadTopologyHelper::road_topology() const {
  return road_topology_;
}

std::vector<double> RoadTopologyHelper::OverlapInfoRange(
    const std::string& id) {
  std::vector<double> res;
  auto itr = road_topology_.find(id);
  if (itr != road_topology_.end()) {
    for (const auto& overlap : itr->second) {
      res.push_back(overlap.start_s);
      res.push_back(overlap.end_s);
    }
  }
  if (!res.empty()) {
    std::sort(res.begin(), res.end());
  }
  return res;
}

}  // namespace planning
}  // namespace deepway
