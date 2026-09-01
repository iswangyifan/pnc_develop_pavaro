/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_WORLD_MODEL_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_WORLD_MODEL_H_

#include <cstdint>
#include <string>
#include <vector>

#include "common/freespace/free_space.h"
#include "common/model/model_issue.h"
#include "common/scene/scene_context.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"

namespace deepway {
namespace safety_guardian {

enum class TargetSource : uint8_t {
  UNKNOWN = 0,
  OD,
  OCC,
  FUSION
};

// Contact side of an ego-body / object overlap. Kept here (not in the collision
// query engine) so WorldModel can own CollisionInfo without a circular include.
enum class CollisionContactRegion {
  UNKNOWN = 0,
  FRONT = 1,
  REAR = 2,
  LEFT = 3,
  RIGHT = 4,
  FRONT_LEFT = 5,
  FRONT_RIGHT = 6,
  REAR_LEFT = 7,
  REAR_RIGHT = 8,
};

struct WorldModelObstacle {
  enum class ObstacleType : uint32_t {
    UNKNOWN = 0,
    UNKNOWN_MOVABLE,
    UNKNOWN_UNMOVABLE,
    PEDESTRIAN,
    BICYCLE,
    VEHICLE
  };

  enum class ObstacleSubType : uint32_t {
    ST_UNKNOWN = 0,
    ST_UNKNOWN_MOVABLE,
    ST_UNKNOWN_UNMOVABLE,
    ST_CAR,
    ST_VAN,
    ST_TRUCK,
    ST_BUS,
    ST_CYCLIST,
    ST_MOTORCYCLIST,
    ST_TRICYCLIST,
    ST_PEDESTRIAN,
    ST_TRAFFICCONE,
    ST_CAT,
    ST_DOG,
    ST_TRAFFICCONE_DOWN,
    ST_SAFETY_TRIANGLE,
    ST_SECURITY_ARM_BARRIER,
    ST_VEGETATION,
    ST_FENCE,
    ST_BARRIER_CONE,
    ST_BARRIER_DELINEATOR,
    ST_BARRIER_WATER,
    ST_BARRIER_BUCKET,
    ST_BARRIER_CEMENT,
    ST_BARRIER_STONE,
    ST_BARRIER_NO_PARKING_SIGN,
    ST_BARRIER_TEMPORARY_SIGN,
    ST_BARRIER_TRIANGLE,
    ST_BARRIER_WHEEL_STOPPER,
    ST_BARRIER_PARKING_LOCK,
    ST_VAN_MICRO,
    ST_VAN_MEDIUM
  };

  struct BoxCorners {
    double box_lt_x = 0.0;
    double box_lt_y = 0.0;
    double box_rt_x = 0.0;
    double box_rt_y = 0.0;
    double box_lb_x = 0.0;
    double box_lb_y = 0.0;
    double box_rb_x = 0.0;
    double box_rb_y = 0.0;
  };

  struct SL_Coordinate {
    double SL_s = 0.0;
    double SL_l = 0.0;
    double SL_s_dot = 0.0;
    double SL_l_dot = 0.0;
  };

  struct TrajectoryPoint {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double v = 0.0;
    double a = 0.0;
    double relative_time = 0.0;
  };

  struct PredictionTrajectory {
    uint32_t maneuver_type = 0;
    double probability = 0.0;
    std::vector<TrajectoryPoint> points;
  };

  // Spatial occupancy of this obstacle relative to ego.
  struct Region {
    bool front_driving_area = false;
    bool front_blind_area = false;
    bool ego_body_area = false;
    bool ego_rear_area = false;
    bool ego_left_area = false;
    bool ego_right_area = false;
    bool ego_left_high_risk_area = false;
    bool ego_right_high_risk_area = false;
    bool left_crossing_area = false;
    bool right_crossing_area = false;
    bool left_front_cut_in_area = false;
    bool right_front_cut_in_area = false;
  };

  // Body-overlap collision result for this obstacle (filled by collision tasks).
  struct CollisionInfo {
    bool evaluated = false;  // Whether collision detection ran on this object.
    bool has_collision = false;

    CollisionContactRegion contact_region = CollisionContactRegion::UNKNOWN;

    // Unset / no-collision sentinel values stay large.
    double ttc_sec = 1.0e9;
    double collision_x = 1.0e9;
    double collision_y = 1.0e9;
    double path_s = 1.0e9;
    std::string contact_body = "TRACTOR";  // TRACTOR / TRAILER
    // Where the conclusion was reached: skip_* / coarse_aabb / coarse_window /
    // precise (see collision_decision_stage.h).
    std::string decision_stage;
  };

  // Basic identity and source.
  uint32_t id = 0;
  TargetSource source = TargetSource::UNKNOWN;

  // Classification and state.
  ObstacleType type = ObstacleType::UNKNOWN;
  ObstacleSubType sub_type = ObstacleSubType::ST_UNKNOWN;
  bool is_static = false;
  bool is_caution = false;

  // Pose in the world frame.
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double heading = 0.0;

  // Physical dimensions.
  double length = 0.0;
  double width = 0.0;
  double height = 0.0;

  // Geometric features.
  BoxCorners box_corners;
  SL_Coordinate sl_coordinate;
  Region region;

  // kinematics in the world frame.
  double vx = 0.0;
  double vy = 0.0;
  double ax = 0.0;
  double ay = 0.0;
  // False when perception did not provide acceleration (or it was empty).
  bool has_acceleration = false;
  double vel_x_rel = 0.0;
  double vel_y_rel = 0.0;
  double accel_x_rel = 0.0;
  double accel_y_rel = 0.0;

  // Risk and tracking metrics.
  double ttc_sec = 25.0;
  double thw_sec = 25.0;
  double confidence = 0.0;
  double age_sec = 0.0;
  double tracking_time = 0.0;
  // EmObstacle / PerceptionObstacle fusion_state bitmask (sensor association).
  int32_t fusion_state = 0;
  // EmObstacle.is_debug_obstacle: 0=reserve, 1=主功能目标, 2=被过滤目标.
  uint32_t is_debug_obstacle = 0;

  // Predicted trajectories.
  std::vector<PredictionTrajectory> prediction_trajectories;

  CollisionInfo collision_info;
};

struct WorldModelOccPoint {
  double x = 0.0;
  double y = 0.0;
};

struct WorldModelOccPolygon {
  // Body-overlap collision result (same schema as WorldModelObstacle::CollisionInfo).
  using CollisionInfo = WorldModelObstacle::CollisionInfo;

  uint32_t id = 0;
  bool has_id = false;
  double vx = 0.0;
  double vy = 0.0;
  bool has_velocity = false;
  double ax = 0.0;
  double ay = 0.0;
  bool has_acceleration = false;
  // Set by OccProcessTask: true when speed is within the static threshold.
  bool is_static = true;
  uint32_t type = 0;
  uint32_t sub_type = 0;
  double tracking_time = 0.0;
  int32_t platoon_veh_order = -1;
  std::string source;
  uint64_t occ_source_index = 0;
  bool has_occ_source_index = false;
  std::vector<WorldModelOccPoint> points;
  CollisionInfo collision_info;
};

struct WorldModelLanePoint {
  double x = 0.0;
  double y = 0.0;
};

struct WorldModelLaneLine {
  std::string id;
  std::string type;
  std::string source;
  std::vector<WorldModelLanePoint> points;
};

// Historical path points in the local localization frame. Used later to stitch
// with forward prediction for Frenet conversion (same idea as planning
// LeadVehicle history).
struct WorldModelHistoryPoint {
  double timestamp = 0.0;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double s = 0.0;
  double v = 0.0;
  double a = 0.0;
};

struct WorldModelHistoryTrajectory {
  bool HasPath() const { return valid && !points.empty(); }

  bool valid = false;
  // Lead vehicle id when this is a lead history; 0 for ego.
  int32_t id = 0;
  std::vector<WorldModelHistoryPoint> points;
};

struct WorldModel {
  bool HasOccPolygons() const {
    return has_occ_polygons && !occ_polygons.empty();
  }

  const std::vector<WorldModelOccPolygon>& QueryOccPolygons() const {
    return occ_polygons;
  }

  bool HasProcessedOccPolygons() const {
    return has_processed_occ_polygons && !processed_occ_polygons.empty();
  }

  const std::vector<WorldModelOccPolygon>& QueryProcessedOccPolygons() const {
    return processed_occ_polygons;
  }

  bool HasPredictionObstacles() const {
    return has_prediction_obstacles && !prediction_obstacles.empty();
  }

  const std::vector<WorldModelObstacle>& QueryPredictionObstacles() const {
    return prediction_obstacles;
  }

  bool HasProcessedPredictionObstacles() const {
    return has_processed_prediction_obstacles &&
           !processed_prediction_obstacles.empty();
  }

  const std::vector<WorldModelObstacle>& QueryProcessedPredictionObstacles()
      const {
    return processed_prediction_obstacles;
  }

  bool HasLaneLines() const {
    return has_lane_lines && !lane_lines.empty();
  }

  const std::vector<WorldModelLaneLine>& QueryLaneLines() const {
    return lane_lines;
  }

  bool HasFreespace() const { return freespace.valid; }

  bool HasEgoRegionMap() const { return has_ego_region_map && ego_region_map.valid; }

  const EgoRegionMap& QueryEgoRegionMap() const { return ego_region_map; }

  bool HasEgoHistoryPath() const {
    return has_ego_history_path && ego_history_path.HasPath();
  }

  bool HasLeadHistoryPath() const {
    return has_lead_history_path && lead_history_path.HasPath();
  }

  const WorldModelHistoryTrajectory& QueryEgoHistoryPath() const {
    return ego_history_path;
  }

  const WorldModelHistoryTrajectory& QueryLeadHistoryPath() const {
    return lead_history_path;
  }

  bool valid = false;
  bool has_prediction_obstacles = false;
  bool has_processed_prediction_obstacles = false;
  bool has_occ_polygons = false;
  bool has_processed_occ_polygons = false;
  bool has_lane_lines = false;
  bool has_ego_history_path = false;
  bool has_lead_history_path = false;
  bool has_ego_region_map = false;
  std::string invalid_reason;
  std::vector<ModelIssue> issues;
  std::vector<WorldModelObstacle> prediction_obstacles;
  std::vector<WorldModelObstacle> processed_prediction_obstacles;
  std::vector<WorldModelOccPolygon> occ_polygons;
  std::vector<WorldModelOccPolygon> processed_occ_polygons;
  std::vector<WorldModelLaneLine> lane_lines;
  WorldModelHistoryTrajectory ego_history_path;
  WorldModelHistoryTrajectory lead_history_path;
  EgoRegionMap ego_region_map;
  FreeSpace freespace;
  SceneContext scene_context;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_WORLD_MODEL_H_
