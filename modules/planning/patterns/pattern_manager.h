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

 private:
  PatternType default_pattern_type_;
  std::unique_ptr<Pattern> current_pattern_;
  std::unordered_map<PatternType, PatternConfig, std::hash<int>> pattern_config_map_;
  std::shared_ptr<PlanningInternal> internal_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PATTERNS_PATTERN_MANAGER_H_