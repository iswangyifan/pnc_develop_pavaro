/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_OBSTACLE_PATH_DECISION_H_
#define PLANNING_COMMON_OBSTACLE_PATH_DECISION_H_

#include <string>

#include "planning/common/indexed_list.h"
#include "planning/common/obstacle/obstacle.h"

namespace deepway {
namespace planning {

class PathDecision {
 public:
  PathDecision() = default;

  Obstacle *AddObstacle(const Obstacle &obstacle);

  const IndexedList<std::string, Obstacle> &obstacles() const;

  const Obstacle *Find(const std::string &object_id) const;

  Obstacle *Find(const std::string &object_id);

  bool SetLongitudinalDecision(const std::string& object_id,
                               const ObjectDecisionType& decision);
  bool SetLateralDecision(const std::string& object_id,
                          const ObjectDecisionType& decision);

  void SetSTBoundary(const std::string &id, const STBoundary &boundary);
  void EraseStBoundaries();

 private:
  IndexedObstacles obstacles_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_PATH_PATH_DATA_H_