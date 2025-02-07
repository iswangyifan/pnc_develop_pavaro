/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PATTERNS_PATTERN_H_
#define PLANNING_PATTERNS_PATTERN_H_

#include "scenarios/scenario_manager.h"

#include <memory>
#include <string>
#include <unordered_map>

#include "pattern.pb.h"
#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"

namespace deepway {
namespace planning {

class Pattern : public ScenarioManager {
 public:
  enum Status {
    UNKNOWN = 0,
    PROCESSING = 1,
    FINISHED = 2,
  };

 public:
  Pattern() = delete;
  virtual ~Pattern() = default;

  Pattern(const PatternConfig& config,
          std::shared_ptr<PlanningInternal>& internal);

  bool Init(std::shared_ptr<PlanningInternal>& internal);

  PatternType pattern_type() const {
    return config_.pattern_type();
  }

  Status status() const {
    return pattern_status_;
  }

  const std::string& name() const {
    return name_;
  }

  virtual Status Process(
      Frame* frame, DiscretizedTrajectory* const adc_trajectory);

  static bool LoadConfig(
      const std::string& config_file, PatternConfig* config);

  Pattern::Status StatusTrans(const Scenario::Status& status);

 protected:
  std::string name_;
  PatternConfig config_;
  Status pattern_status_ = Status::UNKNOWN;
  std::shared_ptr<PlanningInternal> internal_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PATTERNS_PATTERN_H_