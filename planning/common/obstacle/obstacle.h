/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_OBSTACLE_OBSTACLE_H_
#define PLANNING_COMMON_OBSTACLE_OBSTACLE_H_

#include <string>
#include <memory>
#include <list>

#include "common/math/box2d.h"
#include "common/math/polygon2d.h"
#include "planning/common/speed/st_boundary.h"
#include "pnc_point.pb.h"
#include "perception_obstacle.pb.h"
#include "prediction_obstacle.pb.h"
#include "object_decision.pb.h"
#include "sl_boudary.pb.h"

namespace deepway {
namespace planning {

class Obstacle {
 public:
  Obstacle() = default;
  ~Obstacle() = default;

  Obstacle(const std::string& id,
           const pnc::PerceptionObstacle& perception_obstacle,
           const bool is_static);
  
  Obstacle(const std::string& id,
           const pnc::PerceptionObstacle& perception_obstacle,
           const pnc::Trajectory& tajectory,
           const bool is_static);

  const std::string& id() const;
  void set_id();
  double speed() const;
  bool is_static() const;
  bool is_virtual() const;
  bool is_caution() const;

  pnc::Box2d bounding_box();
  pnc::Box2d GetBoundingBoxAtTime(const double t);
  pnc::Box2d GetBoundingBox(const pnc::TrajectoryPoint& point);
  pnc::Box2d GetBoundingBox(const pnc::PathPoint& point);

  pnc::TrajectoryPoint GetPointAtTime(const double t);

  pnc::Polygon2d polygon() const;

  pnc::Trajectory trajectory() const;
  bool HasTrajectory() const;
  pnc::PerceptionObstacle perception_obstacle() const;

  static std::list<std::unique_ptr<Obstacle>> CreateObstacles(
      const pnc::PredictionObstacles& prediction_obstacles);

  static std::unique_ptr<Obstacle> CreateStaticVirtualObstacle(
      const std::string& id, const pnc::Box2d& box);

  static bool IsVailedPerceptionObstacle(
      const pnc::PerceptionObstacle& perception_obstacle);
  
  bool HasLongitudinalDecision() const;
  bool HasLateralDecision() const;
  const ObjectDecisionType& longitudinal_decision() const;
  const ObjectDecisionType& lateral_decision() const;

  void set_longitudinal_decision(const ObjectDecisionType& type);
  void set_lateral_decision(const ObjectDecisionType& type);

  void set_sl_boundary(const SLBoundary& sl_boundary);
  const SLBoundary& sl_boundary() const;
  void set_st_boundary(const STBoundary& st_boundary);
  const STBoundary& st_boundary() const;

  bool IsIgnore() const;
  bool IsLongitudinalIgnore() const;
  bool IsLateralIgnore() const;

  STBoundary CalculateSTBoundary(const std::vector<pnc::PathPoint>& path);

 private:
  std::string id_;
  bool is_static_ = false;
  bool is_virtual_ = false;
  bool is_caution_ = false;
  double speed_ = 0.0;

  pnc::Box2d bounding_box_;
  pnc::Polygon2d polygon_;
  pnc::PerceptionObstacle perception_obstacle_;
  pnc::Trajectory trajectory_;

  SLBoundary sl_boundary_;
  STBoundary st_boundary_;

  ObjectDecisionType longitudinal_decision_;
  ObjectDecisionType lateral_decision_;
  
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_OBSTACLE_OBSTACLE_H_