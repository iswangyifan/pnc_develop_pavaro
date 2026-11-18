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
#include "common/speed/st_boundary.h"
#include "common/indexed_list.h"
#include "pnc_point.pb.h"
#include "perception_obstacle.pb.h"
#include "prediction_obstacle.pb.h"
#include "object_decision.pb.h"
#include "localization.pb.h"
#include "sl_boundary.pb.h"

namespace deepway {
namespace planning {

struct ProjectInfo {
  std::string lane_id;
  double s;
  double l;

  ProjectInfo() = default;

  ProjectInfo(const std::string& _id, const double _s, const double _l)
      : lane_id(_id)
      , s(_s)
      , l(_l) {}
};

enum ManeuverType {
  UNKNOWN = 0,
  STATIONARY = 1,
  MOVING = 2,
  LEFT_CHANGE = 3,
  STRAIGHT = 4,
  RIGHT_CHANGE = 5
};

class Obstacle {
 public:
  Obstacle() = default;
  ~Obstacle() = default;

  Obstacle(const std::string& id,
           const pnc::PerceptionObstacle& perception_obstacle,
           const bool is_static,
           const bool is_lead_vehicle = false,
           const bool is_occ = false);

  Obstacle(const std::string& id,
           const pnc::PerceptionObstacle& perception_obstacle,
           const pnc::Trajectory& tajectory,
           const bool is_static,
           const uint32_t maneuver_type,
           const bool is_lead_vehicle = false,
           const bool is_occ = false);

  const std::string& id() const { return id_; }
  void set_id(const std::string id) { id_ = id; }
  double speed() const { return speed_; }
  double acceleration() const { return acceleration_; }
  bool is_static() const { return is_static_; }
  // 仅多边形目标（长宽为 0），没有 box
  bool is_occ() const { return is_occ_; }
  // 几何用多边形：仅多边形目标恒为真，有长宽的目标看 FLAG
  bool use_polygon_geometry() const { return use_polygon_geometry_; }
  bool is_virtual() const { return is_virtual_; }
  bool is_caution() const { return is_caution_; }
  ManeuverType maneuver_type() const { return maneuver_type_; }
  bool is_lead_vehicle() const { return is_lead_vehicle_; }

  pnc::Box2d bounding_box() const { return bounding_box_; }
  pnc::Box2d GetBoundingBoxAtTime(const double t) const;
  pnc::Box2d GetBoundingBoxAtS(const double s) const;
  pnc::Box2d GetBoundingBox(const pnc::TrajectoryPoint& point) const;
  pnc::Box2d GetBoundingBox(const pnc::PathPoint& point) const;
  // 把多边形从当前位姿刚体搬到 point 处
  pnc::Polygon2d GetPolygon(const pnc::PathPoint& point) const;

  pnc::TrajectoryPoint GetPointAtTime(const double relative_time) const;

  // 融合多边形，已补偿到当前定位；非空时保证是凸的
  const pnc::Polygon2d& polygon() const { return polygon_; }

  const pnc::Trajectory trajectory() const { return trajectory_; }
  bool HasTrajectory() const {
    return !(trajectory_.trajectory_point().empty());
  }
  const pnc::PerceptionObstacle& perception_obstacle() const {
    return perception_obstacle_;
  }

  int32_t perception_id() const { return perception_id_; }

  static std::list<std::unique_ptr<Obstacle>> CreateObstacles(
      const pnc::PredictionObstacles& predictions);

  static std::unique_ptr<Obstacle> CreateStaticVirtualObstacles(
      const std::string& id, const pnc::Box2d& obstacle_box);

  static std::unique_ptr<Obstacle> CreateObstacle(
      const std::string& id, 
      const double speed, const double acc,
      const pnc::Box2d& obstacle_box,
      const std::vector<pnc::TrajectoryPoint>& trajectory,
      const ManeuverType& maneuver_type = ManeuverType::UNKNOWN,
      const bool is_lead_vehicle = false);

  static bool IsValidPerceptionObstacle(
      const pnc::PerceptionObstacle& perception_obstacle);

  // 长宽都为 0 且多边形点数不少于 3
  static bool IsPolygonOnlyObstacle(
      const pnc::PerceptionObstacle& perception_obstacle);

  // 感知目标在 planning 里的 id。99990–99999 留给编队车辆（99990 + 编队位 - 1），
  // 感知 id 撞上会和领航车混成一个，改成加 1000000（L4-44958）
  static std::string ObstacleId(int32_t perception_id);


  static bool IsValidTrajectoryPoint(const pnc::TrajectoryPoint& point);

  bool set_longitudinal_decision(const ObjectDecisionType& decision);

  bool set_lateral_decision(const ObjectDecisionType& decision);
  
  const ObjectDecisionType& longitudinal_decision() const {
    return longitudinal_decision_;
  }
  ObjectDecisionType* mutable_longitudinal_decision() {
    return &longitudinal_decision_;
  }
  const ObjectDecisionType& lateral_decision() const {
    return lateral_decision_;
  }

  void set_sl_boundary(const SLBoundary& sl_boundary) { 
    sl_boundary_ = sl_boundary;
  }
  const SLBoundary& sl_boundary() const { return sl_boundary_; }
  void set_st_boundary(const STBoundary& st_boundary) { 
    st_boundary_ = st_boundary;
  }
  const STBoundary& st_boundary() const { return st_boundary_; }

  bool IsIgnore() const;
  bool IsLongitudinalIgnore() const;
  bool IsLateralIgnore() const;
  bool IsLongitudinalDecision(const ObjectDecisionType& decision);
  bool IsLateralDecision(const ObjectDecisionType& decision);
  bool HasLongitudinalDecision() const;
  bool HasLateralDecision() const;

  std::string DebugString() const;

  STBoundary CalculateSTBoundary(const std::vector<pnc::PathPoint>& path);
  void EraseStBoundary() { st_boundary_ = STBoundary(); }
  
  void InsertProjectInfo(const ProjectInfo& project_info) {
    project_infos_.push_back(project_info);
  }

  std::vector<ProjectInfo> project_infos() const {
    return project_infos_;
  }

  void set_nearest_project_info(const ProjectInfo& nearest_project_info) {
    nearest_project_info_ = nearest_project_info;
  }

  ProjectInfo nearest_project_info() const {
    return nearest_project_info_;
  }

  double length() const {
    return perception_obstacle_.length();
  }


 private:
  // 多边形非凸时报 warn 再取凸包
  static pnc::Polygon2d BuildConvexPolygon(
      const pnc::PerceptionObstacle& perception_obstacle);

  // 感知位置停在激光帧时刻，挪到预测轨迹 t=0 处（规划时刻）。
  // 静止目标、带 V2V 的目标（领航车）不挪。
  static void AlignToPlanningTime(const pnc::Trajectory& trajectory,
                                  const bool is_static,
                                  pnc::PerceptionObstacle* const obstacle);

 private:
  std::string id_ = "";
  int32_t perception_id_ = 0;
  bool is_static_ = false;
  bool is_virtual_ = false;
  bool is_caution_ = false;
  bool is_occ_ = false;
  bool use_polygon_geometry_ = false;
  double speed_ = 0.0;
  double acceleration_ = 0.0;

  pnc::PerceptionObstacle perception_obstacle_;
  pnc::Box2d bounding_box_;
  pnc::Polygon2d polygon_;

  pnc::Trajectory trajectory_;

  SLBoundary sl_boundary_;
  STBoundary st_boundary_;

  ObjectDecisionType longitudinal_decision_;
  ObjectDecisionType lateral_decision_;
  
  ManeuverType maneuver_type_ = ManeuverType::UNKNOWN;

  bool is_lead_vehicle_ = false;

  ProjectInfo nearest_project_info_;
  std::vector<ProjectInfo> project_infos_;
};

typedef IndexedList<std::string, Obstacle> IndexedObstacles;
typedef ThreadSafeIndexedList<std::string, Obstacle> ThreadSafeIndexedObstacles;

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_OBSTACLE_OBSTACLE_H_