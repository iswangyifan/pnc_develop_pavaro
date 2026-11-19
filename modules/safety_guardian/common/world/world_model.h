/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_WORLD_MODEL_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_WORLD_MODEL_H_

#include <cstdint>
#include <string>
#include <vector>

#include "common/world/history_fit_prediction.h"
#include "common/world/native_speed_kalman.h"

#include "common/freespace/free_space.h"
#include "common/model/model_issue.h"
#include "common/scene/scene_context.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"
#include "common/world/lane_topology.h"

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

// Which ego motion extrapolation produced a CollisionInfo hit.
enum class EgoCollisionTrajectorySource : uint8_t {
  UNKNOWN = 0,
  PREDICTED = 1,  // ego_model.PredictedTrajectory()
  YAW_RATE = 2,   // ego_model.YawRatePredictedTrajectory()
};

struct WorldModelObstacle {
  // 与 PerceptionObstacle.Type 数值一一对应，world_model_task 里直接 cast。
  enum class ObstacleType : uint32_t {
    UNKNOWN = 0,
    VEHICLE = 1,
    BICYCLE = 2,
    BARRIER = 3,
    SIGN = 4,
    PEDESTRIAN = 5,
    ANIMAL = 6,
    // occ
    GROUND = 7,
    CURB = 8,
    VEGETATION = 9,
    TERRAIN = 10,
    GATE = 11,
    GENERAL_STATIC_OBSTACLE = 12,
    BUILDING = 13,
    POTHOLE = 14,
    SPEED_BUMP = 15,
    POLE = 16,
    // reserve
    UNKNOWN_MOVABLE = 17,
    UNKNOWN_UNMOVABLE = 18,
    RESERVE1 = 19,
    RESERVE2 = 20,
    RESERVE3 = 21,
    RESERVE4 = 22,
    MAX_OBJECT_TYPE = 23
  };

  // 与 PerceptionObstacle.SubType 数值一一对应。
  enum class ObstacleSubType : uint32_t {
    ST_UNKNOWN = 0,
    ST_CAR = 1,
    ST_LIGHT_TRUCK = 2,
    ST_TOW_TRUCK = 3,
    ST_TRAILER = 4,
    ST_FREIGHT_HAULER = 5,
    ST_ENGINEERING_TRUCK = 6,
    ST_BUS = 7,
    ST_FIRE_ENGINE = 8,
    ST_MOTORCYCLE = 9,
    ST_TRICYCLE = 10,
    ST_TRAFFIC_CONE = 11,
    ST_WATER_BARRIER = 12,
    ST_CRASH_BARREL = 13,
    ST_STONE_BOLLARD = 14,
    ST_LANE_DIVIDER_POST = 15,
    ST_OTHER_CONE = 16,
    ST_SIGN = 17,
    ST_WARNING_TRIANGLE = 18,
    ST_PEDESTRIAN = 19,
    ST_CART = 20,
    ST_LARGE_ANIMAL = 21,
    ST_SMALL_ANIMAL = 22,
    ST_NONSTANDARD_VEHICLE = 23,
    // occ
    ST_GROUND = 24,
    ST_CURB = 25,
    ST_VEGETATION = 26,
    ST_TERRAIN = 27,
    ST_BARRIER = 28,
    ST_GATE = 29,
    ST_GENERAL_STATIC_OBSTACLE = 30,
    ST_BUILDING = 31,
    ST_POTHOLE = 32,
    ST_SPEED_BUMP = 33,
    ST_POLE = 34,
    // reserve
    ST_RESERVE1 = 35,
    ST_RESERVE2 = 36,
    ST_RESERVE3 = 37,
    ST_RESERVE4 = 38,
    ST_RESERVE5 = 39,
    ST_RESERVE6 = 40,
    ST_RESERVE7 = 41,
    ST_RESERVE8 = 42,
    ST_RESERVE9 = 43,
    ST_RESERVE10 = 44,
    ST_MAX_OBJECT_TYPE = 45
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
    bool valid = false;
    double SL_s = 0.0;
    double SL_l = 0.0;
    // Absolute obstacle velocity projected onto the local path tangent.
    double SL_s_dot = 0.0;
    // Left-positive Frenet dl/dt: obstacle velocity along the path normal.
    double SL_l_dot = 0.0;
    // Path tangent heading at the projection, same frame as obstacle.heading.
    double path_heading = 0.0;
    // Reference tangent at ego position, for ego longitudinal motion.
    double ego_path_heading = 0.0;
  };

  // Contour sample closest to the path origin, ranked by sqrt(s^2 + l^2)
  // over corners and edge samples. gap_m is that point's station minus the
  // tractor-front station on the same reference. Without a usable reference,
  // both use the current vehicle longitudinal axis.
  struct FrontGapProjection {
    bool evaluated = false;
    bool valid = false;
    bool on_path = false;
    double near_x = 0.0;
    double near_y = 0.0;
    double near_s = 0.0;
    double ego_front_s = 0.0;
    double gap_m = 0.0;
  };
  FrontGapProjection front_gap;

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
    std::string contact_body = "TRACTOR";  // TRACTOR / TRAILER / MIRROR
    // Lateral body projection overlap at the synchronized future collision
    // poses, without collision buffers. Invalid for current-only collisions.
    bool future_overlap_valid = false;
    double future_lateral_overlap_m = 0.0;
    // Where the conclusion was reached: skip_* / coarse_aabb / coarse_window /
    // precise (see collision_decision_stage.h).
    std::string decision_stage;
    // Dual-ego-trajectory merge: which ego traj produced this hit.
    EgoCollisionTrajectorySource trajectory_source =
        EgoCollisionTrajectorySource::UNKNOWN;
    // Per ego trajectory body-collision TTC (1e9 = no hit / not evaluated);
    // ttc_sec above is the earlier of the two. Severity upgrades trust the
    // yaw-rate one only within collision.yaw_rate_upgrade_horizon_sec.
    double predicted_ttc_sec = 1.0e9;
    double yaw_rate_ttc_sec = 1.0e9;
    // A primary-trajectory body collision (earliest TTC below) that the
    // yaw-rate relief trajectory cancelled.
    bool yaw_rate_relieved = false;
    double yaw_rate_relieved_ttc_sec = 1.0e9;
  };

  // Basic identity and source.
  uint32_t id = 0;
  // Collision-monitor kind: FUSION for prediction/OD obstacles.
  // OCC polygons use WorldModelOccPolygon::target_source instead.
  TargetSource source = TargetSource::UNKNOWN;
  // A selected, fresh lead retains its upstream motion measurements. It shares
  // collision/risk geometry with perception vehicles without acceleration fit.
  bool is_platoon_lead = false;
  std::string platoon_target_id;

  // Classification and state.
  ObstacleType type = ObstacleType::UNKNOWN;
  ObstacleSubType sub_type = ObstacleSubType::ST_UNKNOWN;
  bool is_static = false;
  bool is_caution = false;
  // True when a forward social vehicle footprint overlaps the current ego lane.
  bool is_in_ego_lane = false;
  // Display attribute computed after selecting the processed motion direction.
  bool is_oncoming_vehicle = false;

  // The processing task aligns geometry using the same timestamp-matched ego
  // pose as measurement history, before enrichment.
  bool geometry_in_current_ego_frame = false;

  // Pose in the vehicle frame (x forward, y left).
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double heading = 0.0;

  // Physical dimensions.
  double length = 0.0;
  double width = 0.0;
  double height = 0.0;

  // PerceptionObstacle.polygon_point contour. Empty if upstream omitted it.
  struct PolygonPoint {
    double x = 0.0;
    double y = 0.0;
  };
  std::vector<PolygonPoint> polygon_points;

  // Geometric features.
  BoxCorners box_corners;
  SL_Coordinate sl_coordinate;
  Region region;

  // 速度/加速度，自车系（x 前、y 左；loc 原点在车上时与 loc 同一套）。
  // vx/vy：给 Frenet、静动分类等使用的速度，速率始终取原始感知值。
  // collision.obstacle_direction_source 只选择运动方向。
  double vx = 0.0;
  double vy = 0.0;
  // 感知原始速度（Kalman、拟合改写之前的快照），用于运动学匀速预测。
  double native_vx = 0.0;
  double native_vy = 0.0;
  // 车体系 CA Kalman 写回后的速度。虚拟目标和真实目标同一套滤波。
  // ax/ay 也是这套 Kalman 的加速度（与 vx/vy 选用无关）。
  double kalman_vx = 0.0;
  double kalman_vy = 0.0;
  // 历史位置拟合的运动方向，自车系弧度，不是车框航向。
  double fitted_heading = 0.0;
  NativeSpeedKalmanResult speed_accel_filter;
  HistoryFitPrediction frenet_fit;
  // 横摆角速度回正路径（自车系），只用于排除 frenet_fit/主轨迹算出的碰撞，
  // 不参与产生碰撞；不满足条件时 valid=false，reason 记录原因。
  HistoryFitPrediction yaw_rate_fit;
  std::vector<PredictionTrajectory> yaw_rate_relief_trajectories;
  std::string collision_prediction_source;
  std::string collision_prediction_reason;
  std::vector<PredictionTrajectory> collision_prediction_trajectories;
  bool collision_prediction_cached = false;
  bool history_fit_skipped = false;
  // R1 front lon-CA gate result for this frame (set by ProcessTask).
  bool lon_ca_active = false;
  double lon_ca_v0_mps = 0.0;
  double lon_ca_a_mps2 = 0.0;
  double lon_ca_heading = 0.0;
  std::string collision_prediction_config_source;
  bool collision_prediction_config_kinematic = true;
  double collision_prediction_horizon_sec = 0.0;
  // 本帧运动方向拟合是否有效（点数/时长/位移/一致性门都过）。
  bool has_fitted_direction = false;
  // 本帧实际采用的方向来源："native" | "kalman" | "fitted"。
  std::string direction_source;
  // 历史朝向线性回归的横摆角速度（rad/s，左正），仅在历史方向有效、
  // 朝向与运动方向一致且残差过门时有效。history_heading 为回归在最新
  // 采样时刻的平滑朝向，history_reference_heading 为目标投影处自车路径
  // 切向（无投影时 0），均为本帧自车系弧度。
  bool has_history_yaw_rate = false;
  double history_yaw_rate_radps = 0.0;
  double history_yaw_rate_residual_rad = 0.0;
  double history_heading = 0.0;
  double history_reference_heading = 0.0;
  struct HistoryEgoPoint {
    double x = 0.0;
    double y = 0.0;
  };
  // 1 s 历史点已变到本帧自车系，仅调试可视化。
  std::vector<HistoryEgoPoint> history_ego_frame;
  double history_timestamp_sec = 0.0;
  double history_span_sec = 0.0;
  bool history_motion_valid = false;
  bool history_dimensions_stable = false;
  double history_speed_mps = 0.0;
  double history_displacement_m = 0.0;
  double history_fit_residual_m = 0.0;
  std::string history_motion_state = "unknown";
  // Last confirmation source for the retained target state: history or legacy.
  std::string history_motion_state_source = "unknown";
  bool history_is_static = false;
  bool legacy_is_static = false;
  double ax = 0.0;
  double ay = 0.0;
  // Valid internal estimate, or validated upstream acceleration for a lead.
  // Ordinary perception acceleration is not used.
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
  uint32_t tracking_times = 0;
  // EmObstacle / PerceptionObstacle fusion_state bitmask (sensor association):
  // 1=fuod, 2=radar, 4=lod, 8=occ, 16=v2v, 32=camera.
  // PredictionObstacleProcessTask drops fusion_state==2 (radar-only) or 0
  // (unset) from processed when drop_radar_only is on, unless
  // is_debug_obstacle==1. fusion_state==8 (OCC only) and ==10 (OCC|radar) are
  // also dropped (consumed as OCC polygons) and shown as invalid_geometry.
  // Raw prediction_obstacles keep them.
  int32_t fusion_state = 0;
  // PerceptionObstacle.message_source: 0=社会, 1=领航(v2v)/保持, 2=领航(both).
  // Under HNP_CONTROL, 1/2 are deferred to platoon (dropped from processed and
  // prediction->OCC); otherwise they stay as social prediction obstacles.
  // Raw prediction_obstacles always keep them.
  uint32_t message_source = 0;
  // EmObstacle.is_debug_obstacle: 0=reserve, 1=主功能目标, 2=被过滤目标.
  // is_debug==2 is not dropped by itself; it is dropped with fusion 0 or 2.
  // Ledger ≥IMMINENT defaults to ==1 and fusion_state!=8 (OCC-only); 0, 2,
  // and fusion_state==8 are capped to WARNING unless
  // classified_risk.allow_non_primary_imminent_control is true.
  uint32_t is_debug_obstacle = 0;
  bool is_virtual = false;
  bool has_measurement_timestamp = false;
  double measurement_timestamp_sec = 0.0;
  // Own motion applied after pose alignment to reach the current ego pose
  // time (current ego frame). History subtracts it to keep the measured pose.
  double time_alignment_dt_sec = 0.0;
  double time_alignment_dx_m = 0.0;
  double time_alignment_dy_m = 0.0;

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

  int32_t id = 0;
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
  uint32_t tracking_times = 0;
  int32_t platoon_veh_order = -1;
  // Same bitmask as WorldModelObstacle::fusion_state (1=fuod, 2=radar, 4=lod,
  // 8=occ, 16=v2v, 32=camera). Set when ingested from prediction (typically
  // 8 or 10); native OCC topic leaves default 0.
  int32_t fusion_state = 0;
  // Topic / ingest path string (debug). Not TargetSource.
  std::string source;
  // Collision-monitor kind for this OCC polygon.
  TargetSource target_source = TargetSource::OCC;
  bool is_virtual = false;
  uint64_t occ_source_index = 0;
  bool has_occ_source_index = false;
  std::vector<WorldModelOccPoint> points;
  CollisionInfo collision_info;
};

// Perception OCC BARRIER / ST_BARRIER polyline (iron railing). Kept by
// OccProcessTask even with degenerate area; SearchSpace occupies it like a
// hard road boundary. Other OCC polygons are not used by SearchSpace.
constexpr uint32_t kOccGuardrailType = 3;
constexpr uint32_t kOccGuardrailSubType = 28;

inline bool IsOccGuardrail(const WorldModelOccPolygon& polygon) {
  return polygon.type == kOccGuardrailType &&
         polygon.sub_type == kOccGuardrailSubType;
}

struct WorldModelLanePoint {
  double x = 0.0;
  double y = 0.0;
  // Matches pnc::RoadBoundaryPointType when has_boundary_type is true.
  bool has_boundary_type = false;
  int boundary_type = 0;
};

// 0=NONE, 4=VIRTUAL are crossable; 1=CURB, 2=BARRIER, 3=NATURAL, 5=DITCH
// are not. Missing type keeps the legacy "treat as hard" behavior.
inline bool IsNonCrossableRoadBoundaryType(int type) {
  return type == 1 || type == 2 || type == 3 || type == 5;
}

inline bool IsHardRoadBoundaryPoint(const WorldModelLanePoint& point) {
  return !point.has_boundary_type ||
         IsNonCrossableRoadBoundaryType(point.boundary_type);
}

inline bool IsHardRoadBoundarySegment(const WorldModelLanePoint& start,
                                    const WorldModelLanePoint& end) {
  return IsHardRoadBoundaryPoint(start) && IsHardRoadBoundaryPoint(end);
}

struct WorldModelLaneLine {
  std::string id;
  std::string type;
  std::string source;
  std::vector<WorldModelLanePoint> points;
};

// Historical path points in the world / localization frame (EgoState::world_*).
// Debug overlay keeps this frame. Geometry that overlaps obstacles (rear
// corridor) converts into loc first.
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
  bool HasUnalignedObstacleGeometry() const {
    for (const auto& issue : issues) {
      if (issue.code == "PREDICTION_POSE_ALIGNMENT_UNAVAILABLE" ||
          issue.code == "OCC_POSE_ALIGNMENT_UNAVAILABLE" ||
          (issue.code == "INPUT_POSE_ALIGNMENT_UNAVAILABLE" &&
           issue.target_id.compare(0, 5, "lead_") == 0)) return true;
    }
    return false;
  }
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

  bool HasLaneTopology() const {
    return has_lane_topology && lane_topology.valid &&
           !lane_topology.infos.empty();
  }

  const WorldModelLaneTopologySet& QueryLaneTopology() const {
    return lane_topology;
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

  // /pnc/ref_lines LEAD_VEHICLE polyline in vehicle frame.
  bool HasLeadReferenceLine() const {
    return has_lead_reference_line && lead_reference_line.points.size() >= 2;
  }

  const WorldModelHistoryTrajectory& QueryEgoHistoryPath() const {
    return ego_history_path;
  }

  const WorldModelHistoryTrajectory& QueryLeadHistoryPath() const {
    return lead_history_path;
  }

  const WorldModelLaneLine& QueryLeadReferenceLine() const {
    return lead_reference_line;
  }

  bool valid = false;
  bool has_prediction_obstacles = false;
  bool has_processed_prediction_obstacles = false;
  bool has_occ_polygons = false;
  bool has_processed_occ_polygons = false;
  bool has_lane_lines = false;
  bool has_lane_topology = false;
  bool has_ego_history_path = false;
  bool has_lead_history_path = false;
  bool has_lead_reference_line = false;
  bool has_ego_region_map = false;
  std::string invalid_reason;
  std::vector<ModelIssue> issues;
  std::vector<WorldModelObstacle> prediction_obstacles;
  std::vector<WorldModelObstacle> processed_prediction_obstacles;
  std::vector<WorldModelOccPolygon> occ_polygons;
  std::vector<WorldModelOccPolygon> processed_occ_polygons;
  std::vector<WorldModelLaneLine> lane_lines;
  // Any lane_mark reporting quality == MARKING_INVALID drops the whole EM
  // boundary geometry this frame: the road boundary comes from the same lane
  // perception, so one invalid mark makes every edge unusable. The counts stay
  // published so a suppressed frame is explainable from the log.
  bool lane_marking_quality_invalid = false;
  int lane_mark_count = 0;
  int lane_mark_invalid_count = 0;
  WorldModelLaneTopologySet lane_topology;
  WorldModelHistoryTrajectory ego_history_path;
  WorldModelHistoryTrajectory lead_history_path;
  WorldModelLaneLine lead_reference_line;
  EgoRegionMap ego_region_map;
  FreeSpace freespace;
  SceneContext scene_context;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_WORLD_MODEL_H_
