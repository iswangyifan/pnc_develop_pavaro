/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_SPEED_SPEED_LIMIT_H_
#define PLANNING_COMMON_SPEED_SPEED_LIMIT_H_

#include <vector>
#include <algorithm>
#include <fstream>
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

class SpeedLimit final {
 public:
  SpeedLimit() = default;
  ~SpeedLimit() = default;
 
  void AppendSpeedLimit(const double s, const double v) {
    if (!speed_limit_points_.empty()) {
      if (s < speed_limit_points_.back().first) {
        AWARN << "Append s is little than the last s.";
        return;
      }
    }
    speed_limit_points_.emplace_back(s, v);
  }

  const std::vector<std::pair<double, double>>& speed_limit_points() const {
    return speed_limit_points_;
  }

  bool GetSpeedLimitByS(const double s, double* const speed_limit) const {
    if (speed_limit_points_.size() < 2) {
      return false;
    }
    if (speed_limit == nullptr) {
      return false;
    }
    if (s < speed_limit_points_.front().first) {
      AERROR << "Lookup s is little.";
      return false;
    }

    auto compare_s = [](const std::pair<double, double>& point, const double s) {
      return point.first < s;
    };

    auto it_lower = std::lower_bound(speed_limit_points_.begin(),
                                     speed_limit_points_.end(), s, compare_s);
    
    if (it_lower == speed_limit_points_.end()) {
      *speed_limit = (it_lower - 1)->second;
      return true;
    }
    *speed_limit = it_lower->second;
    return true;
  }

  void Clear() {
    speed_limit_points_.clear();
  }

  std::string DebugString() const {
    std::stringstream ss;
    ss <<"SpeedLimit:\n";
    for(const auto& it : speed_limit_points_){
      ss << "s: "<< it.first<<"  speed_limit: "<<it.second<<"\n";  
    }
    return ss.str();
  }

 private:
  // use a vector to represent speed limit
  // the first number is s, the second number is v
  // It means at distance s from the start point, the speed limit is v.
  std::vector<std::pair<double, double>> speed_limit_points_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_SPEED_SPEED_LIMIT_H_