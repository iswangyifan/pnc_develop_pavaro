/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PATTERNS_PATTERN_MANAGER_H_
#define PLANNING_PATTERNS_PATTERN_MANAGER_H_

#include <memory>
#include <string>
#include <unordered_map>

#include "patterns/pattern.h"
#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "pattern.pb.h"

namespace deepway {
namespace planning {

class PatternManager {
 public:
  PatternManager() = default;
  ~PatternManager() = default;

  bool Init(const std::shared_ptr<PlanningInternal>& internal);

  void Update(Frame& frame);

  Pattern* current_pattern() {
    return current_pattern_.get();
  }

  bool CalculatePlatoonStates(Frame& frame);
  
 private:
  bool RegisterPatterns();

  std::unique_ptr<Pattern> CreatePattern(const PatternType& pattern_type);

  void UpdatePlanningInternal(
      const PatternType& pattern_type);

  static bool IsTruckSubType(pnc::PerceptionObstacle::SubType sub_type);

  // 在 s >= min_s 的参考点里找离 xy 最近的点，返回它的 s，dist 为距离
  static double NearestSAhead(const ReferenceLine& reference_line,
                              const pnc::Vec2d& xy, double min_s,
                              double* dist);

  // 领航车被投到自车身后折回来的线上时，改按自车之后的线重算 s 范围
  static void ProjectLeaderAheadOfEgo(const ReferenceLine& reference_line,
                                      const pnc::Box2d& leader_box,
                                      double ego_s, double* start_s,
                                      double* end_s);

 private:
  PatternType default_pattern_type_;
  std::unique_ptr<Pattern> current_pattern_;
  std::unordered_map<PatternType, PatternConfig, std::hash<int>> pattern_config_map_;
  std::shared_ptr<PlanningInternal> internal_;
  int truck_cutin_frames_ = 0;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PATTERNS_PATTERN_MANAGER_H_