/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/debug/debug_frame_jsonl_writer.h"
#include <cstdlib>

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

namespace deepway {
namespace safety_guardian {
namespace {

std::string JsonEscape(const std::string& text) {
  std::ostringstream stream;
  for (const char ch : text) {
    switch (ch) {
      case '"':
        stream << "\\\"";
        break;
      case '\\':
        stream << "\\\\";
        break;
      case '\b':
        stream << "\\b";
        break;
      case '\f':
        stream << "\\f";
        break;
      case '\n':
        stream << "\\n";
        break;
      case '\r':
        stream << "\\r";
        break;
      case '\t':
        stream << "\\t";
        break;
      default:
        stream << ch;
        break;
    }
  }
  return stream.str();
}

void WriteNumber(double value, std::ostream* output) {
  if (output == nullptr) {
    return;
  }
  if (std::isfinite(value)) {
    *output << value;
  } else {
    *output << "null";
  }
}

void WriteStringList(const std::vector<std::string>& values,
                     std::ostream* output);

void WritePoint(const DebugPoint2D& point, std::ostream* output) {
  *output << "{\"x\":";
  WriteNumber(point.x, output);
  *output << ",\"y\":";
  WriteNumber(point.y, output);
  *output << "}";
}

void WritePointList(const std::vector<DebugPoint2D>& points,
                    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    WritePoint(points[i], output);
  }
  *output << "]";
}

void WritePolygonList(
    const std::vector<std::vector<DebugPoint2D>>& polygons,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < polygons.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    WritePointList(polygons[i], output);
  }
  *output << "]";
}

void WriteFrenetFit(const FrenetFitDebug& fit, std::ostream* output) {
  *output << "{\"valid\":" << (fit.valid ? "true" : "false")
          << ",\"in_roi\":" << (fit.in_roi ? "true" : "false")
          << ",\"truncated\":" << (fit.truncated ? "true" : "false")
          << ",\"mode\":\"" << JsonEscape(fit.mode)
          << "\",\"reason\":\"" << JsonEscape(fit.reason)
          << "\",\"reference_id\":\"" << JsonEscape(fit.reference_id)
          << "\",\"reference_type\":\"" << JsonEscape(fit.reference_type)
          << "\",\"motion_model\":\"" << JsonEscape(fit.motion_model) << "\"";
  auto number = [&](const char* key, double value) {
    *output << ",\"" << key << "\":";
    WriteNumber(value, output);
  };
  number("reference_timestamp_sec", fit.reference_timestamp_sec);
  number("s_dot", fit.s_dot); number("l_dot", fit.l_dot);
  number("s_residual_m", fit.s_residual_m);
  number("l_residual_m", fit.l_residual_m); number("span_sec", fit.span_sec);
  *output << ",\"lateral_decay_applied\":"
          << (fit.lateral_decay_applied ? "true" : "false")
          << ",\"lateral_decay_reason\":\""
          << JsonEscape(fit.lateral_decay_reason) << "\"";
  number("lateral_decay_weight", fit.lateral_decay_weight);
  number("roi_rear_s", fit.roi_rear_s); number("roi_front_s", fit.roi_front_s);
  number("roi_half_width_m", fit.roi_half_width_m);
  number("heading_diff_deg", fit.heading_diff_deg);
  number("yaw_rate_radps", fit.yaw_rate_radps);
  number("relative_heading_deg", fit.relative_heading_deg);
  auto points =[&](const char* key, const std::vector<FrenetFitPoint>& values) {
    *output << ",\"" << key << "\":[";
    for (std::size_t i = 0; i < values.size(); ++i) {
      if (i != 0) *output << ",";
      *output << "{\"x\":"; WriteNumber(values[i].x, output);
      *output << ",\"y\":"; WriteNumber(values[i].y, output);
      *output << ",\"t\":"; WriteNumber(values[i].t, output);
      *output << ",\"s\":"; WriteNumber(values[i].s, output);
      *output << ",\"l\":"; WriteNumber(values[i].l, output);
      *output << "}";
    }
    *output << "]";
  };
  points("history", fit.history); points("reference", fit.reference);
  points("prediction", fit.prediction);
  *output << "}";
}

void WritePlanningTrajectory(
    const std::vector<DebugTrajectoryPoint>& trajectory,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < trajectory.size(); ++i) {
    const auto& point = trajectory[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"x\":";
    WriteNumber(point.x, output);
    *output << ",\"y\":";
    WriteNumber(point.y, output);
    *output << ",\"theta\":";
    WriteNumber(point.theta, output);
    *output << ",\"s\":";
    WriteNumber(point.s, output);
    *output << ",\"v\":";
    WriteNumber(point.v, output);
    *output << ",\"a\":";
    WriteNumber(point.a, output);
    *output << ",\"relative_time\":";
    WriteNumber(point.relative_time, output);
    *output << "}";
  }
  *output << "]";
}

void WriteTrajectorySeries(const DebugTrajectorySeries& trajectory,
                           std::ostream* output) {
  *output << "{\"valid\":"
          << (trajectory.valid ? "true" : "false")
          << ",\"source\":\"" << JsonEscape(trajectory.source)
          << "\",\"coordinate_frame\":\""
          << JsonEscape(trajectory.coordinate_frame)
          << "\",\"lane_id\":";
  if (trajectory.has_lane_id) {
    *output << trajectory.lane_id;
  } else {
    *output << "null";
  }
  *output << ",\"sample_dt_sec\":";
  WriteNumber(trajectory.sample_dt_sec, output);
  *output << ",\"horizon_sec\":";
  WriteNumber(trajectory.horizon_sec, output);
  *output << ",\"points\":[";
  for (std::size_t i = 0; i < trajectory.points.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    const auto& point = trajectory.points[i];
    *output << "{\"x\":";
    WriteNumber(point.x, output);
    *output << ",\"y\":";
    WriteNumber(point.y, output);
    *output << ",\"theta\":";
    WriteNumber(point.theta, output);
    *output << ",\"s\":";
    WriteNumber(point.s, output);
    *output << ",\"v\":";
    WriteNumber(point.v, output);
    *output << ",\"a\":";
    WriteNumber(point.a, output);
    *output << ",\"relative_time\":";
    WriteNumber(point.relative_time, output);
    if (!point.tractor_polygon.empty() || point.trailer_valid ||
        !point.trailer_polygon.empty()) {
      *output << ",\"tractor_polygon\":";
      WritePointList(point.tractor_polygon, output);
      *output << ",\"trailer_valid\":"
              << (point.trailer_valid ? "true" : "false")
              << ",\"trailer_polygon\":";
      WritePointList(point.trailer_polygon, output);
    }
    *output << "}";
  }
  *output << "]";
  *output << "}";
}

void WriteCollisionInfo(const DebugCollisionInfo& collision,
                        std::ostream* output) {
  *output << "{\"evaluated\":" << (collision.evaluated ? "true" : "false")
          << ",\"has_collision\":"
          << (collision.has_collision ? "true" : "false")
          << ",\"contact_region\":\"" << JsonEscape(collision.contact_region)
          << "\",\"ttc_sec\":";
  WriteNumber(collision.ttc_sec, output);
  *output << ",\"collision_x\":";
  WriteNumber(collision.collision_x, output);
  *output << ",\"collision_y\":";
  WriteNumber(collision.collision_y, output);
  *output << ",\"path_s\":";
  WriteNumber(collision.path_s, output);
  *output << ",\"future_overlap_valid\":"
          << (collision.future_overlap_valid ? "true" : "false")
          << ",\"future_lateral_overlap_m\":";
  WriteNumber(collision.future_lateral_overlap_m, output);
  *output << ",\"contact_body\":\"" << JsonEscape(collision.contact_body)
          << "\",\"decision_stage\":\"" << JsonEscape(collision.decision_stage)
          << "\",\"trajectory_source\":\""
          << JsonEscape(collision.trajectory_source) << "\""
          << ",\"yaw_rate_relieved\":"
          << (collision.yaw_rate_relieved ? "true" : "false")
          << ",\"yaw_rate_relieved_ttc_sec\":";
  WriteNumber(collision.yaw_rate_relieved_ttc_sec, output);
  *output << ",\"predicted_ttc_sec\":";
  WriteNumber(collision.predicted_ttc_sec, output);
  *output << ",\"yaw_rate_ttc_sec\":";
  WriteNumber(collision.yaw_rate_ttc_sec, output);
  *output << "}";
}

void WriteObstacleRegion(const DebugObstacleRegion& region,
                         std::ostream* output) {
  *output << "{\"front_driving_area\":"
          << (region.front_driving_area ? "true" : "false")
          << ",\"front_blind_area\":"
          << (region.front_blind_area ? "true" : "false")
          << ",\"ego_body_area\":" << (region.ego_body_area ? "true" : "false")
          << ",\"ego_rear_area\":" << (region.ego_rear_area ? "true" : "false")
          << ",\"ego_left_area\":" << (region.ego_left_area ? "true" : "false")
          << ",\"ego_right_area\":"
          << (region.ego_right_area ? "true" : "false")
          << ",\"ego_left_high_risk_area\":"
          << (region.ego_left_high_risk_area ? "true" : "false")
          << ",\"ego_right_high_risk_area\":"
          << (region.ego_right_high_risk_area ? "true" : "false")
          << ",\"left_crossing_area\":"
          << (region.left_crossing_area ? "true" : "false")
          << ",\"right_crossing_area\":"
          << (region.right_crossing_area ? "true" : "false")
          << "}";
}

void WriteObstacles(const std::vector<DebugObstacle>& obstacles,
                    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < obstacles.size(); ++i) {
    const auto& obstacle = obstacles[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"id\":" << obstacle.id << ",\"x\":";
    WriteNumber(obstacle.x, output);
    *output << ",\"y\":";
    WriteNumber(obstacle.y, output);
    *output << ",\"heading\":";
    WriteNumber(obstacle.heading, output);
    *output << ",\"vx\":";
    WriteNumber(obstacle.vx, output);
    *output << ",\"vy\":";
    WriteNumber(obstacle.vy, output);
    *output << ",\"native_vx\":";
    WriteNumber(obstacle.native_vx, output);
    *output << ",\"native_vy\":";
    WriteNumber(obstacle.native_vy, output);
    *output << ",\"kalman_vx\":";
    WriteNumber(obstacle.kalman_vx, output);
    *output << ",\"kalman_vy\":";
    WriteNumber(obstacle.kalman_vy, output);
    *output << ",\"fitted_heading\":";
    WriteNumber(obstacle.fitted_heading, output);
    *output << ",\"tangential_accel_mps2\":";
    WriteNumber(obstacle.tangential_accel_mps2, output);
    *output << ",\"history_yaw_rate_radps\":";
    WriteNumber(obstacle.history_yaw_rate_radps, output);
    *output << ",\"history_yaw_rate_residual_rad\":";
    WriteNumber(obstacle.history_yaw_rate_residual_rad, output);
    *output << ",\"req_decel_mps2\":";
    WriteNumber(obstacle.req_decel_mps2, output);
    *output << ",\"frenet_fit\":";
    WriteFrenetFit(obstacle.frenet_fit, output);
    *output << ",\"yaw_rate_fit\":";
    WriteFrenetFit(obstacle.yaw_rate_fit, output);
    *output << ",\"has_fitted_direction\":"
            << (obstacle.has_fitted_direction ? "true" : "false");
    *output << ",\"direction_source\":\"" << JsonEscape(obstacle.direction_source)
            << "\",\"history_ego_frame\":";
    WritePointList(obstacle.history_ego_frame, output);
    *output << ",\"history_timestamp_sec\":";
    WriteNumber(obstacle.history_timestamp_sec, output);
    *output << ",\"history_span_sec\":";
    WriteNumber(obstacle.history_span_sec, output);
    *output << ",\"history_motion_valid\":";
    *output << (obstacle.history_motion_valid ? "true" : "false");
    *output << ",\"history_dimensions_stable\":";
    *output << (obstacle.history_dimensions_stable ? "true" : "false");
    *output << ",\"history_speed_mps\":";
    WriteNumber(obstacle.history_speed_mps, output);
    *output << ",\"history_displacement_m\":";
    WriteNumber(obstacle.history_displacement_m, output);
    *output << ",\"history_fit_residual_m\":";
    WriteNumber(obstacle.history_fit_residual_m, output);
    *output << ",\"history_motion_state\":";
    *output << "\"" << JsonEscape(obstacle.history_motion_state) << "\"";
    *output << ",\"history_motion_state_source\":\""
            << JsonEscape(obstacle.history_motion_state_source) << "\"";
    *output << ",\"history_is_static\":";
    *output << (obstacle.history_is_static ? "true" : "false");
    *output << ",\"legacy_is_static\":";
    *output << (obstacle.legacy_is_static ? "true" : "false");

    *output << ",\"has_acceleration\":"
            << (obstacle.has_acceleration ? "true" : "false");
    *output << ",\"ax\":";
    WriteNumber(obstacle.ax, output);
    *output << ",\"ay\":";
    WriteNumber(obstacle.ay, output);
    *output << ",\"accel_x_rel\":";
    WriteNumber(obstacle.accel_x_rel, output);
    *output << ",\"accel_y_rel\":";
    WriteNumber(obstacle.accel_y_rel, output);
    if (obstacle.has_raw_kinematics) {
      *output << ",\"raw_vx\":";
      WriteNumber(obstacle.raw_vx, output);
      *output << ",\"raw_vy\":";
      WriteNumber(obstacle.raw_vy, output);
      *output << ",\"raw_has_acceleration\":"
              << (obstacle.raw_has_acceleration ? "true" : "false");
      *output << ",\"raw_ax\":";
      WriteNumber(obstacle.raw_ax, output);
      *output << ",\"raw_ay\":";
      WriteNumber(obstacle.raw_ay, output);
    }
    *output << ",\"s\":";
    WriteNumber(obstacle.s, output);
    *output << ",\"l\":";
    WriteNumber(obstacle.l, output);
    *output << ",\"s_dot\":";
    WriteNumber(obstacle.s_dot, output);
    *output << ",\"l_dot\":";
    WriteNumber(obstacle.l_dot, output);
    const auto& gap = obstacle.front_gap;
    *output << ",\"front_gap\":{\"evaluated\":"
            << (gap.evaluated ? "true" : "false")
            << ",\"valid\":" << (gap.valid ? "true" : "false")
            << ",\"on_path\":" << (gap.on_path ? "true" : "false")
            << ",\"near_x\":";
    WriteNumber(gap.near_x, output);
    *output << ",\"near_y\":";
    WriteNumber(gap.near_y, output);
    *output << ",\"near_s\":";
    WriteNumber(gap.near_s, output);
    *output << ",\"ego_front_s\":";
    WriteNumber(gap.ego_front_s, output);
    *output << ",\"gap_m\":";
    WriteNumber(gap.gap_m, output);
    *output << '}';
    *output << ",\"length\":";
    WriteNumber(obstacle.length, output);
    *output << ",\"width\":";
    WriteNumber(obstacle.width, output);
    *output << ",\"type\":" << static_cast<uint32_t>(obstacle.type)
          << ",\"sub_type\":"
          << static_cast<uint32_t>(obstacle.sub_type)
            << ",\"is_static\":"
            << (obstacle.is_static ? "true" : "false")
            << ",\"classification\":\""
            << JsonEscape(obstacle.classification)
            << "\",\"classification_reason\":\""
            << JsonEscape(obstacle.classification_reason)
            << "\",\"is_in_ego_lane\":"
            << (obstacle.is_in_ego_lane ? "true" : "false")
            << ",\"is_oncoming_vehicle\":"
            << (obstacle.is_oncoming_vehicle ? "true" : "false")
            << ",\"used_by_freespace\":"
            << (obstacle.used_by_freespace ? "true" : "false")
            << ",\"used_by_lateral_escape\":"
            << (obstacle.used_by_lateral_escape ? "true" : "false")
            << ",\"tracking_times\":" << obstacle.tracking_times;
    *output << ",\"fusion_state\":" << obstacle.fusion_state;
    *output << ",\"message_source\":" << obstacle.message_source;
    *output << ",\"is_debug_obstacle\":" << obstacle.is_debug_obstacle;
    *output << ",\"is_virtual\":" << (obstacle.is_virtual ? "true" : "false");
    *output << ",\"has_measurement_timestamp\":"
            << (obstacle.has_measurement_timestamp ? "true" : "false")
            << ",\"measurement_timestamp_sec\":";
    WriteNumber(obstacle.measurement_timestamp_sec, output);
    *output << ",\"time_alignment_dt_sec\":";
    WriteNumber(obstacle.time_alignment_dt_sec, output);
    *output << ",\"polygon\":";
    WritePointList(obstacle.polygon, output);
    *output << ",\"polygon_points\":";
    WritePointList(obstacle.polygon_points, output);
    *output << ",\"prediction_trajectories\":[";
    for (std::size_t trajectory_index = 0;
         trajectory_index < obstacle.prediction_trajectories.size();
         ++trajectory_index) {
      const auto& trajectory =
          obstacle.prediction_trajectories[trajectory_index];
      if (trajectory_index > 0) {
        *output << ",";
      }
      *output << "{\"maneuver_type\":" << trajectory.maneuver_type
              << ",\"probability\":";
      WriteNumber(trajectory.probability, output);
      *output << ",\"points\":[";
      for (std::size_t point_index = 0; point_index < trajectory.points.size();
           ++point_index) {
        const auto& point = trajectory.points[point_index];
        if (point_index > 0) {
          *output << ",";
        }
        *output << "{\"x\":";
        WriteNumber(point.x, output);
        *output << ",\"y\":";
        WriteNumber(point.y, output);
        *output << ",\"theta\":";
        WriteNumber(point.theta, output);
        *output << ",\"v\":";
        WriteNumber(point.v, output);
        *output << ",\"relative_time\":";
        WriteNumber(point.relative_time, output);
        *output << "}";
      }
      *output << "]}";
    }
    *output << "]";
    *output << ",\"collision_prediction_source\":\"" << JsonEscape(obstacle.collision_prediction_source)
            << "\",\"collision_prediction_reason\":\"" << JsonEscape(obstacle.collision_prediction_reason) << "\"";
    *output << ",\"collision_prediction_trajectories\":[";
    for (std::size_t trajectory_index = 0;
         trajectory_index < obstacle.collision_prediction_trajectories.size();
         ++trajectory_index) {
      const auto& trajectory =
          obstacle.collision_prediction_trajectories[trajectory_index];
      if (trajectory_index > 0) {
        *output << ",";
      }
      *output << "{\"maneuver_type\":" << trajectory.maneuver_type
              << ",\"probability\":";
      WriteNumber(trajectory.probability, output);
      *output << ",\"points\":[";
      for (std::size_t point_index = 0; point_index < trajectory.points.size();
           ++point_index) {
        const auto& point = trajectory.points[point_index];
        if (point_index > 0) {
          *output << ",";
        }
        *output << "{\"x\":";
        WriteNumber(point.x, output);
        *output << ",\"y\":";
        WriteNumber(point.y, output);
        *output << ",\"theta\":";
        WriteNumber(point.theta, output);
        *output << ",\"v\":";
        WriteNumber(point.v, output);
        *output << ",\"relative_time\":";
        WriteNumber(point.relative_time, output);
        *output << "}";
      }
      *output << "]}";
    }
    *output << "]";
    *output << ",\"collision_info\":";
    WriteCollisionInfo(obstacle.collision_info, output);
    *output << ",\"region\":";
    WriteObstacleRegion(obstacle.region, output);
    *output << "}";
  }
  *output << "]";
}

void WriteOccPolygons(const std::vector<DebugOccPolygon>& polygons,
                      std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < polygons.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"id\":" << polygons[i].id
            << ",\"has_id\":" << (polygons[i].has_id ? "true" : "false")
            << ",\"vx\":";
    WriteNumber(polygons[i].vx, output);
    *output << ",\"vy\":";
    WriteNumber(polygons[i].vy, output);
    *output << ",\"has_velocity\":"
            << (polygons[i].has_velocity ? "true" : "false")
            << ",\"is_static\":"
            << (polygons[i].is_static ? "true" : "false")
            << ",\"type\":" << polygons[i].type
            << ",\"sub_type\":" << polygons[i].sub_type
            << ",\"tracking_times\":" << polygons[i].tracking_times
            << ",\"platoon_veh_order\":"
            << polygons[i].platoon_veh_order
            << ",\"fusion_state\":" << polygons[i].fusion_state
            << ",\"source\":\"" << JsonEscape(polygons[i].source)
            << "\",\"is_virtual\":"
            << (polygons[i].is_virtual ? "true" : "false")
            << ",\"points\":";
    WritePointList(polygons[i].points, output);
    *output << ",\"collision_info\":";
    WriteCollisionInfo(polygons[i].collision_info, output);
    *output << "}";
  }
  *output << "]";
}

void WriteEgoRegionMap(const DebugEgoRegionMap& region_map,
                       std::ostream* output) {
  *output << "{\"valid\":" << (region_map.valid ? "true" : "false")
          << ",\"invalid_reason\":\"" << JsonEscape(region_map.invalid_reason)
          << "\",\"has_trailer\":"
          << (region_map.has_trailer ? "true" : "false")
          << ",\"articulation_angle_rad\":";
  WriteNumber(region_map.articulation_angle_rad, output);
  *output << ",\"articulation_angle_valid\":"
          << (region_map.articulation_angle_valid ? "true" : "false")
          << ",\"polygons\":[";
  for (std::size_t i = 0; i < region_map.polygons.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"name\":\"" << JsonEscape(region_map.polygons[i].name)
            << "\",\"points\":";
    WritePointList(region_map.polygons[i].points, output);
    *output << "}";
  }
  *output << "]}";
}

void WriteLaneLines(const std::vector<DebugLaneLine>& lane_lines,
                    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < lane_lines.size(); ++i) {
    const auto& lane_line = lane_lines[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"id\":\"" << JsonEscape(lane_line.id)
            << "\",\"type\":\"" << JsonEscape(lane_line.type)
            << "\",\"source\":\"" << JsonEscape(lane_line.source)
            << "\",\"points\":";
    WritePointList(lane_line.points, output);
    if (!lane_line.boundary_types.empty()) {
      *output << ",\"boundary_types\":[";
      for (std::size_t j = 0; j < lane_line.boundary_types.size(); ++j) {
        if (j > 0) {
          *output << ",";
        }
        *output << "\"" << JsonEscape(lane_line.boundary_types[j]) << "\"";
      }
      *output << "]";
    }
    if (!lane_line.lane_topology.empty()) {
      *output << ",\"lane_topology\":[";
      for (std::size_t j = 0; j < lane_line.lane_topology.size(); ++j) {
        if (j > 0) {
          *output << ",";
        }
        const auto& topology = lane_line.lane_topology[j];
        *output << "{\"lane_id\":" << topology.lane_id
                << ",\"overlap_lane_id\":" << topology.overlap_lane_id
                << ",\"start_s\":";
        WriteNumber(topology.start_s, output);
        *output << ",\"end_s\":";
        WriteNumber(topology.end_s, output);
        *output << ",\"lane_length\":";
        WriteNumber(topology.lane_length, output);
        *output << ",\"lane_split\":"
                << (topology.lane_split ? "true" : "false")
                << ",\"lane_merge\":"
                << (topology.lane_merge ? "true" : "false")
                << ",\"lane_cross\":"
                << (topology.lane_cross ? "true" : "false")
                << ",\"lane_overlap\":"
                << (topology.lane_overlap ? "true" : "false")
                << ",\"valid\":"
                << (topology.valid ? "true" : "false") << "}";
      }
      *output << "]";
    }
    *output << "}";
  }
  *output << "]";
}

void WriteLateralEscapeSide(const DebugLateralEscapeSide& side,
                            std::ostream* output) {
  *output << "{\"candidate_id\":\"" << JsonEscape(side.candidate_id)
          << "\",\"direction\":\"" << JsonEscape(side.direction)
          << "\",\"selected\":" << (side.selected ? "true" : "false")
          << ",\"evaluated\":" << (side.evaluated ? "true" : "false")
          << ",\"drivable\":" << (side.drivable ? "true" : "false")
          << ",\"valid\":" << (side.valid ? "true" : "false")
          << ",\"dynamics_valid\":"
          << (side.dynamics_valid ? "true" : "false")
          << ",\"trailer_trajectory_valid\":"
          << (side.trailer_trajectory_valid ? "true" : "false")
          << ",\"lateral_shift_m\":";
  WriteNumber(side.lateral_shift_m, output);
  *output
          << ",\"obstacle_clearance_m\":";
  WriteNumber(side.obstacle_clearance_m, output);
  *output << ",\"restricted_line_clearance_m\":";
  WriteNumber(side.restricted_line_clearance_m, output);
  *output << ",\"max_abs_curvature\":";
  WriteNumber(side.max_abs_curvature, output);
  *output << ",\"max_lateral_acceleration_mps2\":";
  WriteNumber(side.max_lateral_acceleration_mps2, output);
  *output << ",\"max_abs_steering_feedforward_deg\":";
  WriteNumber(side.max_abs_steering_feedforward_deg, output);
  *output << ",\"max_abs_steering_rate_degps\":";
  WriteNumber(side.max_abs_steering_rate_degps, output);
  *output << ",\"max_abs_articulation_angle_deg\":";
  WriteNumber(side.max_abs_articulation_angle_deg, output);
  *output << ",\"max_abs_articulation_rate_degps\":";
  WriteNumber(side.max_abs_articulation_rate_degps, output);
  *output << ",\"trailer_obstacle_clearance_m\":";
  WriteNumber(side.trailer_obstacle_clearance_m, output);
  *output << ",\"trailer_restricted_line_clearance_m\":";
  WriteNumber(side.trailer_restricted_line_clearance_m, output);
  *output << ",\"evaluation_count\":" << side.evaluation_count
          << ",\"swept_polygon_count\":" << side.swept_polygon_count
          << ",\"lane_segment_count\":" << side.lane_segment_count
          << ",\"lane_precise_distance_count\":"
          << side.lane_precise_distance_count
          << ",\"obstacle_precise_distance_count\":"
          << side.obstacle_precise_distance_count
          << ",\"swept_polygon_build_ms\":";
  WriteNumber(side.swept_polygon_build_ms, output);
  *output << ",\"lane_check_ms\":";
  WriteNumber(side.lane_check_ms, output);
  *output << ",\"obstacle_clearance_ms\":";
  WriteNumber(side.obstacle_clearance_ms, output);
  *output << ",\"avoidance_path_build_ms\":";
  WriteNumber(side.avoidance_path_build_ms, output);
  *output << ",\"blocked_reason\":\""
          << JsonEscape(side.blocked_reason) << "\",\"avoidance_path\":";
  WritePlanningTrajectory(side.avoidance_path, output);
  *output << "}";
}

void WriteLateralEscapeCandidates(
    const std::vector<DebugLateralEscapeSide>& candidates,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    WriteLateralEscapeSide(candidates[i], output);
  }
  *output << "]";
}

void WriteSwayChannelDebug(const PlannerSwayChannelDebug& channel,
                           std::ostream* output) {
  *output << "{\"active\":" << (channel.active ? "true" : "false")
          << ",\"raw\":";
  WriteNumber(channel.raw, output);
  *output << ",\"filtered\":";
  WriteNumber(channel.filtered, output);
  *output << ",\"events\":" << channel.events << ",\"peak_to_peak\":";
  WriteNumber(channel.peak_to_peak, output);
  *output << ",\"state\":" << channel.state
          << ",\"warn\":" << (channel.warn ? "true" : "false")
          << ",\"brake_gate\":" << (channel.brake_gate ? "true" : "false")
          << "}";
}

void WriteRoadDepartureDebug(const RoadDepartureDebug& debug,
                             std::ostream* output) {
  *output << "{\"gate_enabled\":" << (debug.gate_enabled ? "true" : "false")
          << ",\"gate_active\":" << (debug.gate_active ? "true" : "false")
          << ",\"radius_valid\":" << (debug.radius_valid ? "true" : "false")
          << ",\"radius_m\":";
  WriteNumber(debug.radius_m, output);
  *output << ",\"lane_id\":" << debug.lane_id
          << ",\"has_lane_id\":" << (debug.has_lane_id ? "true" : "false")
          << ",\"geometry_source\":" << debug.geometry_source
          << ",\"inside_side\":" << debug.inside_side
          << ",\"arming_sec\":";
  WriteNumber(debug.arming_sec, output);
  *output << ",\"capped\":" << (debug.capped ? "true" : "false")
          << ",\"cap_reason\":\"" << JsonEscape(debug.cap_reason) << "\""
          << ",\"leader_untrust_enabled\":"
          << (debug.leader_untrust_enabled ? "true" : "false")
          << ",\"leader_untrust_side\":\""
          << JsonEscape(debug.leader_untrust_side) << "\""
          << ",\"leader_untrust_begin_m\":";
  WriteNumber(debug.leader_untrust_begin_m, output);
  *output << ",\"leader_untrust_end_m\":";
  WriteNumber(debug.leader_untrust_end_m, output);
  *output << ",\"leader_untrust_beyond_m\":";
  WriteNumber(debug.leader_untrust_beyond_m, output);
  *output << ",\"leader_x_m\":";
  WriteNumber(debug.leader_x_m, output);
  *output << ",\"leader_y_m\":";
  WriteNumber(debug.leader_y_m, output);
  *output << ",\"leader_valid\":" << (debug.leader_valid ? "true" : "false")
          << ",\"geometry_untrusted\":"
          << (debug.geometry_untrusted ? "true" : "false")
          << ",\"platoon_plan_hug\":"
          << (debug.platoon_plan_hug ? "true" : "false")
          << ",\"narrow_corridor\":"
          << (debug.narrow_corridor ? "true" : "false")
          << ",\"narrow_clearance_valid\":"
          << (debug.narrow_clearance_valid ? "true" : "false")
          << ",\"narrow_left_room_m\":";
  WriteNumber(debug.narrow_left_room_m, output);
  *output << ",\"narrow_right_room_m\":";
  WriteNumber(debug.narrow_right_room_m, output);
  *output << ",\"lane_quality_gate_enabled\":"
          << (debug.lane_quality_gate_enabled ? "true" : "false")
          << ",\"lane_quality_untrusted\":"
          << (debug.lane_quality_untrusted ? "true" : "false")
          << ",\"lane_mark_count\":" << debug.lane_mark_count
          << ",\"lane_mark_invalid_count\":" << debug.lane_mark_invalid_count
          << ",\"toll_suppressed\":"
          << (debug.toll_suppressed ? "true" : "false")
          << ",\"toll_scenario\":"
          << (debug.toll_scenario ? "true" : "false");
  *output << ",\"plan_cross_check_enabled\":"
          << (debug.plan_cross_check_enabled ? "true" : "false")
          << ",\"plan_available\":"
          << (debug.plan_available ? "true" : "false")
          << ",\"plan_risk\":" << (debug.plan_risk ? "true" : "false")
          << ",\"plan_ttc_sec\":";
  WriteNumber(debug.plan_ttc_sec, output);
  *output << ",\"plan_exceed_m\":";
  WriteNumber(debug.plan_exceed_m, output);
  *output << ",\"plan_tracking_ok\":"
          << (debug.plan_tracking_ok ? "true" : "false")
          << ",\"plan_tracking_error_m\":";
  WriteNumber(debug.plan_tracking_error_m, output);
  *output << ",\"escalate_deferred\":"
          << (debug.escalate_deferred ? "true" : "false")
          << ",\"severity_capped_at_imminent\":"
          << (debug.severity_capped_at_imminent ? "true" : "false")
          << ",\"predicted_hit\":"
          << (debug.predicted_hit ? "true" : "false")
          << ",\"predicted_ttc_sec\":";
  WriteNumber(debug.predicted_ttc_sec, output);
  *output << ",\"predicted_exceed_m\":";
  WriteNumber(debug.predicted_exceed_m, output);
  *output << ",\"predicted_escalation_ttc_sec\":";
  WriteNumber(debug.predicted_escalation_ttc_sec, output);
  *output << ",\"current_body_hit\":"
          << (debug.current_body_hit ? "true" : "false") << "}";
}

void WriteDynamicsChannelDebug(const DynamicsChannelDebug& channel,
                               std::ostream* output) {
  *output << "{\"enabled\":" << (channel.enabled ? "true" : "false")
          << ",\"triggered\":" << (channel.triggered ? "true" : "false")
          << ",\"held\":" << (channel.held ? "true" : "false") << ",\"code\":\""
          << JsonEscape(channel.code) << "\",\"metric_name\":\""
          << JsonEscape(channel.metric_name) << "\",\"metric\":";
  WriteNumber(channel.metric, output);
  *output << ",\"metric_unit\":\"" << JsonEscape(channel.metric_unit)
          << "\",\"duration_sec\":";
  WriteNumber(channel.duration_sec, output);
  *output << ",\"info\":\"" << JsonEscape(channel.info) << "\"}";
}

void WriteTrajectorySanityChannelDebug(
    const TrajectorySanityChannelDebug& channel, std::ostream* output) {
  *output << "{\"enabled\":" << (channel.enabled ? "true" : "false")
          << ",\"evaluated\":" << (channel.evaluated ? "true" : "false")
          << ",\"triggered\":" << (channel.triggered ? "true" : "false")
          << ",\"code\":\"" << JsonEscape(channel.code) << "\",\"reason\":\""
          << JsonEscape(channel.reason) << "\",\"info\":\""
          << JsonEscape(channel.info) << "\"}";
}

void WriteTrajectorySanityDebug(const TrajectorySanityDebug& debug,
                                std::ostream* output) {
  *output << "{\"enabled\":" << (debug.enabled ? "true" : "false")
          << ",\"warn_active\":" << (debug.warn_active ? "true" : "false")
          << ",\"input\":{\"channel\":";
  WriteTrajectorySanityChannelDebug(debug.input.channel, output);
  *output << ",\"hnp_control\":" << (debug.input.hnp_control ? "true" : "false")
          << ",\"grace_active\":"
          << (debug.input.grace_active ? "true" : "false")
          << ",\"grace_remain_sec\":";
  WriteNumber(debug.input.grace_remain_sec, output);
  *output << ",\"planning_fresh\":"
          << (debug.input.planning_fresh ? "true" : "false")
          << ",\"has_message\":"
          << (debug.input.has_message ? "true" : "false")
          << ",\"has_behavior\":"
          << (debug.input.has_behavior ? "true" : "false")
          << ",\"miss_streak\":" << debug.input.miss_streak
          << ",\"miss_required\":" << debug.input.miss_required << "}"
          << ",\"geometry\":{\"channel\":";
  WriteTrajectorySanityChannelDebug(debug.geometry.channel, output);
  *output << ",\"point_count\":" << debug.geometry.point_count
          << ",\"non_finite\":"
          << (debug.geometry.non_finite ? "true" : "false")
          << ",\"time_not_monotonic\":"
          << (debug.geometry.time_not_monotonic ? "true" : "false")
          << ",\"s_not_monotonic\":"
          << (debug.geometry.s_not_monotonic ? "true" : "false")
          << ",\"horizon_time_sec\":";
  WriteNumber(debug.geometry.horizon_time_sec, output);
  *output << ",\"max_time_gap_sec\":";
  WriteNumber(debug.geometry.max_time_gap_sec, output);
  *output << ",\"max_distance_gap_m\":";
  WriteNumber(debug.geometry.max_distance_gap_m, output);
  *output << ",\"max_speed_mps\":";
  WriteNumber(debug.geometry.max_speed_mps, output);
  *output << ",\"min_speed_mps\":";
  WriteNumber(debug.geometry.min_speed_mps, output);
  *output << ",\"max_abs_accel_mps2\":";
  WriteNumber(debug.geometry.max_abs_accel_mps2, output);
  *output << ",\"max_abs_kappa\":";
  WriteNumber(debug.geometry.max_abs_kappa, output);
  *output << "}"
          << ",\"lead_follow\":{\"channel\":";
  WriteTrajectorySanityChannelDebug(debug.lead_follow.channel, output);
  *output << ",\"platoon_follow_mode\":"
          << (debug.lead_follow.platoon_follow_mode ? "true" : "false")
          << ",\"follow_id_ok\":"
          << (debug.lead_follow.follow_id_ok ? "true" : "false")
          << ",\"has_lead_ref\":"
          << (debug.lead_follow.has_lead_ref ? "true" : "false")
          << ",\"suppress_deviation_side\":"
          << (debug.lead_follow.suppress_deviation_side ? "true" : "false")
          << ",\"deviation_source\":\""
          << JsonEscape(debug.lead_follow.deviation_source)
          << "\",\"suppress_safety_steering\":"
          << (debug.lead_follow.suppress_safety_steering ? "true" : "false")
          << ",\"max_abs_l_m\":";
  WriteNumber(debug.lead_follow.max_abs_l_m, output);
  *output << ",\"l_thresh_m\":";
  WriteNumber(debug.lead_follow.l_thresh_m, output);
  *output << ",\"streak\":" << debug.lead_follow.streak
          << ",\"required\":" << debug.lead_follow.required << "}}";
}

void WriteDynamicsMonitorDebug(const DynamicsMonitorDebug& debug,
                               std::ostream* output) {
  *output << "{\"enabled\":" << (debug.enabled ? "true" : "false")
          << ",\"chassis\":{\"valid\":"
          << (debug.chassis.valid ? "true" : "false")
          << ",\"fl_valid\":"
          << (debug.chassis.front_left_wheel_speed_valid ? "true" : "false")
          << ",\"fr_valid\":"
          << (debug.chassis.front_right_wheel_speed_valid ? "true" : "false")
          << ",\"rl_valid\":"
          << (debug.chassis.rear_left_wheel_speed_valid ? "true" : "false")
          << ",\"rr_valid\":"
          << (debug.chassis.rear_right_wheel_speed_valid ? "true" : "false")
          << ",\"fl_kph\":";
  WriteNumber(debug.chassis.front_left_wheel_speed_kph, output);
  *output << ",\"fr_kph\":";
  WriteNumber(debug.chassis.front_right_wheel_speed_kph, output);
  *output << ",\"rl_kph\":";
  WriteNumber(debug.chassis.rear_left_wheel_speed_kph, output);
  *output << ",\"rr_kph\":";
  WriteNumber(debug.chassis.rear_right_wheel_speed_kph, output);
  *output << ",\"steer_valid\":"
          << (debug.chassis.steer_angle_valid ? "true" : "false")
          << ",\"steer_rad\":";
  WriteNumber(debug.chassis.steer_angle_rad, output);
  *output << ",\"steer_rate_valid\":"
          << (debug.chassis.steer_angle_speed_valid ? "true" : "false")
          << ",\"steer_rate_radps\":";
  WriteNumber(debug.chassis.steer_angle_speed_radps, output);
  *output << ",\"wiper_valid\":"
          << (debug.chassis.wiper_valid ? "true" : "false")
          << ",\"wiper\":" << debug.chassis.wiper << "}"
          << ",\"ego\":{\"valid\":" << (debug.ego.valid ? "true" : "false")
          << ",\"speed_mps\":";
  WriteNumber(debug.ego.speed_mps, output);
  *output << ",\"ay_mps2\":";
  WriteNumber(debug.ego.ay_mps2, output);
  *output << ",\"yaw_rate_radps\":";
  WriteNumber(debug.ego.yaw_rate_radps, output);
  *output << "}"
          << ",\"slippery\":";
  WriteDynamicsChannelDebug(debug.slippery, output);
  *output << ",\"rollover\":";
  WriteDynamicsChannelDebug(debug.rollover, output);
  *output << ",\"drifting\":";
  WriteDynamicsChannelDebug(debug.drifting, output);
  *output << ",\"braking\":";
  WriteDynamicsChannelDebug(debug.braking, output);
  *output << ",\"rollover_extras\":{\"ltr\":";
  WriteNumber(debug.rollover_extras.ltr, output);
  *output << ",\"com_height_m\":";
  WriteNumber(debug.rollover_extras.com_height_m, output);
  *output << ",\"mass_kg\":";
  WriteNumber(debug.rollover_extras.mass_kg, output);
  *output << ",\"mass_src\":\"" << JsonEscape(debug.rollover_extras.mass_src)
          << "\",\"hit_frames\":" << debug.rollover_extras.hit_frames
          << ",\"required_frames\":" << debug.rollover_extras.required_frames
          << ",\"speed_ok\":"
          << (debug.rollover_extras.speed_ok ? "true" : "false")
          << ",\"yaw_ok\":"
          << (debug.rollover_extras.yaw_ok ? "true" : "false") << "}"
          << ",\"drifting_extras\":{\"yaw_ref\":";
  WriteNumber(debug.drifting_extras.yaw_ref, output);
  *output << ",\"yaw_err\":";
  WriteNumber(debug.drifting_extras.yaw_err, output);
  *output << ",\"understeer\":"
          << (debug.drifting_extras.understeer ? "true" : "false")
          << ",\"speed_ok\":"
          << (debug.drifting_extras.speed_ok ? "true" : "false")
          << ",\"ay_ok\":" << (debug.drifting_extras.ay_ok ? "true" : "false")
          << ",\"steer_rate_ok\":"
          << (debug.drifting_extras.steer_rate_ok ? "true" : "false")
          << ",\"yaw_err_ok\":"
          << (debug.drifting_extras.yaw_err_ok ? "true" : "false")
          << ",\"continuous_sec\":";
  WriteNumber(debug.drifting_extras.continuous_sec, output);
  *output << "}"
          << ",\"slippery_extras\":{\"vehicle_speed_kph\":";
  WriteNumber(debug.slippery_extras.vehicle_speed_kph, output);
  *output << ",\"fl_slip\":";
  WriteNumber(debug.slippery_extras.fl_slip, output);
  *output << ",\"fr_slip\":";
  WriteNumber(debug.slippery_extras.fr_slip, output);
  *output << ",\"rl_slip\":";
  WriteNumber(debug.slippery_extras.rl_slip, output);
  *output << ",\"rr_slip\":";
  WriteNumber(debug.slippery_extras.rr_slip, output);
  *output << ",\"fl_cnt\":" << debug.slippery_extras.fl_cnt
          << ",\"fr_cnt\":" << debug.slippery_extras.fr_cnt
          << ",\"rl_cnt\":" << debug.slippery_extras.rl_cnt
          << ",\"rr_cnt\":" << debug.slippery_extras.rr_cnt
          << ",\"rate_thr\":";
  WriteNumber(debug.slippery_extras.rate_thr, output);
  *output << ",\"count_thr\":" << debug.slippery_extras.count_thr
          << ",\"wiper_boost\":"
          << (debug.slippery_extras.wiper_boost ? "true" : "false")
          << ",\"wiper_high_sec\":";
  WriteNumber(debug.slippery_extras.wiper_high_sec, output);
  *output << "}}";
}

void WritePlannerSwayDebug(const PlannerSwayDebug& debug, std::ostream* output) {
  *output << "{\"valid\":" << (debug.valid ? "true" : "false")
          << ",\"tracking_valid\":" << (debug.tracking_valid ? "true" : "false")
          << ",\"path_valid\":" << (debug.path_valid ? "true" : "false")
          << ",\"l_m\":";
  WriteNumber(debug.l_m, output);
  *output << ",\"psi_deg\":";
  WriteNumber(debug.psi_deg, output);
  *output << ",\"yaw_rate_dps\":";
  WriteNumber(debug.yaw_rate_dps, output);
  *output << ",\"d_fl_m\":";
  WriteNumber(debug.d_fl_m, output);
  *output << ",\"d_fr_m\":";
  WriteNumber(debug.d_fr_m, output);
  *output << ",\"corner_dev_m\":";
  WriteNumber(debug.corner_dev_m, output);
  *output << ",\"corner_excess_m\":";
  WriteNumber(debug.corner_excess_m, output);
  *output << ",\"corner_signed_m\":";
  WriteNumber(debug.corner_signed_m, output);
  *output << ",\"corner_dev_hold_frames\":" << debug.corner_dev_hold_frames
          << ",\"corner_mag_warn\":"
          << (debug.corner_mag_warn ? "true" : "false")
          << ",\"corner_mag_brake\":"
          << (debug.corner_mag_brake ? "true" : "false")
          << ",\"yaw_abs_hold_frames\":" << debug.yaw_abs_hold_frames
          << ",\"yaw_mag_warn\":" << (debug.yaw_mag_warn ? "true" : "false")
          << ",\"yaw_mag_brake\":" << (debug.yaw_mag_brake ? "true" : "false")
          << ",\"corner_same_sign_sec\":";
  WriteNumber(debug.corner_same_sign_sec, output);
  *output << ",\"mag_same_sign_blocked\":"
          << (debug.mag_same_sign_blocked ? "true" : "false")
          << ",\"path_kappa\":";
  WriteNumber(debug.path_kappa, output);
  *output << ",\"path_kappa_valid\":"
          << (debug.path_kappa_valid ? "true" : "false")
          << ",\"type_b_curve_blocked\":"
          << (debug.type_b_curve_blocked ? "true" : "false")
          << ",\"type_b_curve_hold_active\":"
          << (debug.type_b_curve_hold_active ? "true" : "false")
          << ",\"yaw_peak_window_dps\":";
  WriteNumber(debug.yaw_peak_window_dps, output);
  *output << ",\"single_swing_warn\":"
          << (debug.single_swing_warn ? "true" : "false")
          << ",\"intent_suppress_bc\":"
          << (debug.intent_suppress_bc ? "true" : "false")
          << ",\"type_a_suppressed\":"
          << (debug.type_a_suppressed ? "true" : "false") << ",\"heading\":";
  WriteSwayChannelDebug(debug.heading, output);
  *output << ",\"lat\":";
  WriteSwayChannelDebug(debug.lat, output);
  *output << ",\"corner\":";
  WriteSwayChannelDebug(debug.corner, output);
  *output << ",\"or_warn\":" << (debug.or_warn ? "true" : "false")
          << ",\"or_brake\":" << (debug.or_brake ? "true" : "false")
          << ",\"fired_mask\":" << debug.fired_mask << ",\"fired\":\""
          << JsonEscape(debug.fired) << "\"}";
}

void WriteOccCollisionDebug(const OccCollisionDebug& debug,
                            std::ostream* output) {
  *output << "{\"evaluated\":" << (debug.evaluated ? "true" : "false")
          << ",\"raw_occ_polygon_count\":"
          << debug.raw_occ_polygon_count
          << ",\"valid_occ_polygon_count\":"
          << debug.valid_occ_polygon_count
          << ",\"dynamic_occ_polygon_count\":"
          << debug.dynamic_occ_polygon_count
          << ",\"trajectory_point_count\":"
          << debug.trajectory_point_count
          << ",\"checked_segment_count\":"
          << debug.checked_segment_count
          << ",\"checked_pair_count\":" << debug.checked_pair_count
          << ",\"buffered_precise_distance_count\":"
          << debug.buffered_precise_distance_count
          << ",\"body_precise_distance_count\":"
          << debug.body_precise_distance_count
          << ",\"stop_corridor_segment_check_count\":"
          << debug.stop_corridor_segment_check_count
          << ",\"stop_corridor_precise_distance_count\":"
          << debug.stop_corridor_precise_distance_count
          << ",\"candidate_update_count\":"
          << debug.candidate_update_count
          << ",\"skipped_behind_count\":" << debug.skipped_behind_count
          << ",\"build_occ_polygons_ms\":";
  WriteNumber(debug.build_occ_polygons_ms, output);
  *output << ",\"collect_trajectory_ms\":";
  WriteNumber(debug.collect_trajectory_ms, output);
  *output << ",\"occ_projection_ms\":";
  WriteNumber(debug.occ_projection_ms, output);
  *output << ",\"buffered_distance_ms\":";
  WriteNumber(debug.buffered_distance_ms, output);
  *output << ",\"body_distance_ms\":";
  WriteNumber(debug.body_distance_ms, output);
  *output << ",\"stop_corridor_distance_ms\":";
  WriteNumber(debug.stop_corridor_distance_ms, output);
  *output << "}";
}

void WritePredictionObstacleCollisionDebug(
    const PredictionObstacleCollisionDebug& debug, std::ostream* output) {
  *output << "{\"evaluated\":" << (debug.evaluated ? "true" : "false")
          << ",\"use_kinematic_trajectory\":"
          << (debug.use_kinematic_trajectory ? "true" : "false")
          << ",\"obstacle_count\":" << debug.obstacle_count
          << ",\"static_obstacle_count\":" << debug.static_obstacle_count
          << ",\"dynamic_obstacle_count\":" << debug.dynamic_obstacle_count
          << ",\"skipped_far_ahead_count\":" << debug.skipped_far_ahead_count
          << ",\"skipped_behind_count\":" << debug.skipped_behind_count
          << ",\"static_path_query_count\":" << debug.static_path_query_count
          << ",\"static_path_ms\":";
  WriteNumber(debug.static_path_ms, output);
  *output << ",\"dynamic_future_query_count\":"
          << debug.dynamic_future_query_count
          << ",\"dynamic_horizon_reject_count\":"
          << debug.dynamic_horizon_reject_count
          << ",\"dynamic_horizon_pass_count\":"
          << debug.dynamic_horizon_pass_count
          << ",\"dynamic_window_reject_count\":"
          << debug.dynamic_window_reject_count
          << ",\"dynamic_window_pass_count\":"
          << debug.dynamic_window_pass_count
          << ",\"dynamic_sample_refine_count\":"
          << debug.dynamic_sample_refine_count
          << ",\"dynamic_precise_distance_count\":"
          << debug.dynamic_precise_distance_count
          << ",\"dynamic_future_ms\":";
  WriteNumber(debug.dynamic_future_ms, output);
  *output << ",\"total_ms\":";
  WriteNumber(debug.total_ms, output);
  *output << "}";
}

void WriteLateralIntervals(const std::vector<LateralLInterval>& intervals,
                           std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < intervals.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"l_min\":";
    WriteNumber(intervals[i].l_min, output);
    *output << ",\"l_max\":";
    WriteNumber(intervals[i].l_max, output);
    *output << "}";
  }
  *output << "]";
}

void WritePathCollisionTargets(const std::vector<PathCollisionTarget>& targets,
                               std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < targets.size(); ++i) {
    if (i > 0) *output << ",";
    const auto& target = targets[i];
    *output << "{\"source\":\""
            << (target.source == PathCollisionTargetSource::PREDICTION
                    ? "PREDICTION" : "OCC")
            << "\",\"obstacle_id\":" << target.obstacle_id
            << ",\"object_index\":" << target.object_index
            << ",\"ttc_sec\":";
    WriteNumber(target.time_sec, output);
    *output << ",\"path_s\":";
    WriteNumber(target.path_s, output);
    *output << ",\"contact_valid\":"
            << (target.contact_detail.valid ? "true" : "false")
            << ",\"contact_region\":\""
            << CollisionContactRegionToString(target.contact_detail.region)
            << "\",\"contact_body\":\""
            << JsonEscape(target.contact_detail.body) << "\"}";
  }
  *output << "]";
}

void WritePlanningPathCollision(const PlanningPathCollisionResult& result,
                                std::ostream* output) {
  *output << "{\"evaluated\":" << (result.evaluated ? "true" : "false")
          << ",\"frame_sequence_num\":" << result.frame_sequence_num
          << ",\"trajectory_available\":"
          << (result.trajectory_available ? "true" : "false")
          << ",\"has_imminent_collision\":"
          << (result.has_imminent_collision ? "true" : "false")
          << ",\"clear\":" << (result.IsClear() ? "true" : "false")
          << ",\"targets\":";
  WritePathCollisionTargets(result.targets, output);
  *output << "}";
}

void WriteLateralAdmission(const LateralAdmissionDebug& admission,
                           std::ostream* output) {
  *output << "{\"evaluated\":" << (admission.evaluated ? "true" : "false")
          << ",\"allowed\":" << (admission.allowed ? "true" : "false")
          << ",\"brake_check_valid\":"
          << (admission.brake_check_valid ? "true" : "false")
          << ",\"brake_has_collision\":"
          << (admission.brake_has_collision ? "true" : "false")
          << ",\"brake_deceleration_mps2\":";
  WriteNumber(admission.brake_deceleration_mps2, output);
  *output << ",\"brake_response_time_sec\":";
  WriteNumber(admission.brake_response_time_sec, output);
  *output << ",\"brake_horizon_sec\":";
  WriteNumber(admission.brake_horizon_sec, output);
  *output << ",\"reason\":\"" << JsonEscape(admission.reason)
          << "\",\"remaining_targets\":";
  WritePathCollisionTargets(admission.remaining_targets, output);
  *output << "}";
}

void WriteLateralFreeL(const LateralFreeLSpace& space, std::ostream* output) {
  *output << "{\"valid\":" << (space.valid ? "true" : "false")
          << ",\"invalid_reason\":\"" << JsonEscape(space.invalid_reason)
          << "\",\"ego_s_m\":";
  WriteNumber(space.ego_s_m, output);
  *output << ",\"window_back_m\":";
  WriteNumber(space.window_back_m, output);
  *output << ",\"window_front_m\":";
  WriteNumber(space.window_front_m, output);
  *output << ",\"horizon_sec\":";
  WriteNumber(space.horizon_sec, output);
  *output << ",\"lateral_horizon_sec\":";
  WriteNumber(space.lateral_horizon_sec, output);
  *output << ",\"vru_lateral_horizon_sec\":";
  WriteNumber(space.vru_lateral_horizon_sec, output);
  *output << ",\"crossing_heading_deg\":";
  WriteNumber(space.crossing_heading_deg, output);
  *output << ",\"sample_dt_sec\":";
  WriteNumber(space.sample_dt_sec, output);
  *output << ",\"sample_count\":" << space.sample_count
          << ",\"ref_point_count\":" << space.ref_point_count
          << ",\"moving_obstacle_count\":" << space.moving_obstacle_count
          << ",\"lateral_frozen_trajectory_count\":"
          << space.lateral_frozen_trajectory_count
          << ",\"crossing_trajectory_count\":"
          << space.crossing_trajectory_count
          << ",\"boundary_sample_count\":" << space.boundary_sample_count
          << ",\"has_left_boundary\":"
          << (space.has_left_boundary ? "true" : "false")
          << ",\"has_right_boundary\":"
          << (space.has_right_boundary ? "true" : "false")
          << ",\"ignored_virtual_boundary_ids\":";
  WriteStringList(space.ignored_virtual_boundary_ids, output);
  *output << ",\"ego_half_width_m\":";
  WriteNumber(space.ego_half_width_m, output);
  *output << ",\"lat_search_buffer_m\":";
  WriteNumber(space.lat_search_buffer_m, output);
  *output << ",\"lat_search_min_width_m\":";
  WriteNumber(space.lat_search_min_width_m, output);
  *output << ",\"lateral_domain_m\":";
  WriteNumber(space.lateral_domain_m, output);
  *output << ",\"obstacle_buffer_m\":";
  WriteNumber(space.obstacle_buffer_m, output);
  *output << ",\"vru_obstacle_buffer_m\":";
  WriteNumber(space.vru_obstacle_buffer_m, output);
  *output << ",\"ego_l_m\":";
  WriteNumber(space.ego_l_m, output);
  *output << ",\"occupied\":";
  WriteLateralIntervals(space.occupied, output);
  *output << ",\"passable\":";
  WriteLateralIntervals(space.passable, output);
  *output << ",\"lat_search_space\":";
  WriteLateralIntervals(space.lat_search_space, output);
  *output << "}";
}

void WriteSearchSpace(const TrajectorySearchSpace& space, std::ostream* output) {
  *output << "{\"lateral_free_l\":";
  WriteLateralFreeL(space.lateral_free_l, output);
  *output << "}";
}

void WriteLateralEscape(const DebugLateralEscape& lateral_escape,
                        std::ostream* output) {
  *output << "{\"admission\":";
  WriteLateralAdmission(lateral_escape.admission, output);
  *output << ",\"avoidance_state\":\""
          << JsonEscape(lateral_escape.avoidance_state)
          << "\",\"avoidance_mode\":\""
          << JsonEscape(lateral_escape.avoidance_mode)
          << "\",\"avoidance_reason\":\""
          << JsonEscape(lateral_escape.avoidance_reason)
          << "\",\"planning_clear_exit_count\":"
          << lateral_escape.planning_clear_exit_count
          << ",\"elka_confirm_count\":" << lateral_escape.elka_confirm_count
          << ",\"enabled\":" << (lateral_escape.enabled ? "true" : "false")
          << ",\"evaluated\":" << (lateral_escape.evaluated ? "true" : "false")
          << ",\"selected_direction\":\""
          << JsonEscape(lateral_escape.selected_direction)
          << "\",\"selected_candidate_id\":\""
          << JsonEscape(lateral_escape.selected_candidate_id)
          << "\",\"current_target_valid\":"
          << (lateral_escape.current_target_valid ? "true" : "false")
          << ",\"sticky_target_l_m\":";
  WriteNumber(lateral_escape.sticky_target_l_m, output);
  *output << ",\"current_target_l_m\":";
  WriteNumber(lateral_escape.current_target_l_m, output);
  *output << ",\"current_target_dl_m\":";
  WriteNumber(lateral_escape.current_target_dl_m, output);
  *output << ",\"trajectory_point_count\":"
          << lateral_escape.trajectory_point_count
          << ",\"search_trajectory_point_count\":"
          << lateral_escape.search_trajectory_point_count
          << ",\"obstacle_polygon_count\":"
          << lateral_escape.obstacle_polygon_count
          << ",\"filtered_obstacle_polygon_count\":"
          << lateral_escape.filtered_obstacle_polygon_count
          << ",\"lane_line_count\":" << lateral_escape.lane_line_count
          << ",\"collect_trajectory_ms\":";
  WriteNumber(lateral_escape.collect_trajectory_ms, output);
  *output << ",\"build_search_trajectory_ms\":";
  WriteNumber(lateral_escape.build_search_trajectory_ms, output);
  *output << ",\"collect_obstacles_ms\":";
  WriteNumber(lateral_escape.collect_obstacles_ms, output);
  *output << ",\"filter_obstacles_ms\":";
  WriteNumber(lateral_escape.filter_obstacles_ms, output);
  *output << ",\"left_search_ms\":";
  WriteNumber(lateral_escape.left_search_ms, output);
  *output << ",\"right_search_ms\":";
  WriteNumber(lateral_escape.right_search_ms, output);
  *output << ",\"left\":";
  WriteLateralEscapeSide(lateral_escape.left, output);
  *output << ",\"right\":";
  WriteLateralEscapeSide(lateral_escape.right, output);
  *output << ",\"candidates\":";
  WriteLateralEscapeCandidates(lateral_escape.candidates, output);
  *output << "}";
}

void WritePlatoonObjects(const std::vector<DebugPlatoonObject>& objects,
                         std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < objects.size(); ++i) {
    const auto& object = objects[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"id\":\"" << JsonEscape(object.id)
            << "\",\"role\":\"" << JsonEscape(object.role)
            << "\",\"source\":\"" << JsonEscape(object.source)
            << "\",\"valid\":" << (object.valid ? "true" : "false")
            << ",\"x\":";
    WriteNumber(object.x, output);
    *output << ",\"y\":";
    WriteNumber(object.y, output);
    *output << ",\"heading\":";
    WriteNumber(object.heading, output);
    *output << ",\"speed_mps\":";
    WriteNumber(object.speed_mps, output);
    *output << ",\"acceleration_mps2\":";
    WriteNumber(object.acceleration_mps2, output);
    *output << ",\"polygon\":";
    WritePointList(object.polygon, output);
    *output << ",\"tractor_polygon\":";
    WritePointList(object.tractor_polygon, output);
    *output << ",\"hitch_point\":";
    if (object.hitch_point_valid) {
      WritePoint(object.hitch_point, output);
    } else {
      *output << "null";
    }
    *output << ",\"trailer_valid\":"
            << (object.trailer_valid ? "true" : "false");
    *output << ",\"trailer_heading\":";
    if (object.trailer_valid) {
      WriteNumber(object.trailer_heading, output);
    } else {
      *output << "null";
    }
    *output << ",\"trailer_polygon\":";
    WritePointList(object.trailer_polygon, output);
    *output << ",\"prediction_trajectories\":[";
    for (std::size_t trajectory_index = 0;
         trajectory_index < object.prediction_trajectories.size();
         ++trajectory_index) {
      const auto& trajectory =
          object.prediction_trajectories[trajectory_index];
      if (trajectory_index > 0) {
        *output << ",";
      }
      *output << "{\"maneuver_type\":" << trajectory.maneuver_type
              << ",\"probability\":";
      WriteNumber(trajectory.probability, output);
      *output << ",\"points\":[";
      for (std::size_t point_index = 0; point_index < trajectory.points.size();
           ++point_index) {
        const auto& point = trajectory.points[point_index];
        if (point_index > 0) {
          *output << ",";
        }
        *output << "{\"x\":";
        WriteNumber(point.x, output);
        *output << ",\"y\":";
        WriteNumber(point.y, output);
        *output << ",\"theta\":";
        WriteNumber(point.theta, output);
        *output << ",\"v\":";
        WriteNumber(point.v, output);
        *output << ",\"relative_time\":";
        WriteNumber(point.relative_time, output);
        *output << "}";
      }
      *output << "]}";
    }
    *output << "]";
    *output << "}";
  }
  *output << "]";
}

void WriteRiskTriggers(const std::vector<DebugRiskTrigger>& triggers,
                       std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < triggers.size(); ++i) {
    const auto& trigger = triggers[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"source\":\"" << JsonEscape(trigger.source)
            << "\",\"severity\":\"" << JsonEscape(trigger.severity)
            << "\",\"target_id\":\"" << JsonEscape(trigger.target_id)
            << "\",\"label\":\"" << JsonEscape(trigger.label)
            << "\",\"x\":";
    WriteNumber(trigger.x, output);
    *output << ",\"y\":";
    WriteNumber(trigger.y, output);
    *output << "}";
  }
  *output << "]";
}

void WriteCollisionEvents(const std::vector<CollisionEventDebug>& events,
                          std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < events.size(); ++i) {
    const auto& event = events[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"valid\":" << (event.valid ? "true" : "false")
            << ",\"source\":\"" << CollisionEventSourceToString(event.source)
            << "\",\"severity\":\"" << RiskSeverityToString(event.severity)
            << "\",\"trajectory_source\":\""
            << JsonEscape(event.trajectory_source)
            << "\",\"target_id\":\"" << JsonEscape(event.target_id)
            << "\",\"ttc_sec\":";
    WriteNumber(event.ttc_sec, output);
    *output << ",\"track_duration_sec\":";
    WriteNumber(event.track_duration_sec, output);
    *output << ",\"contact_valid\":"
            << (event.contact_valid ? "true" : "false");
    *output << ",\"contact_x\":";
    WriteNumber(event.contact_x, output);
    *output << ",\"contact_y\":";
    WriteNumber(event.contact_y, output);
    *output << ",\"contact_region\":\""
            << JsonEscape(event.contact_region) << "\"";
    *output << ",\"contact_body\":\""
            << JsonEscape(event.contact_body) << "\"";
    *output << ",\"articulation_angle_rad\":";
    WriteNumber(event.articulation_angle_rad, output);
    *output << ",\"ego_x\":";
    WriteNumber(event.ego_x, output);
    *output << ",\"ego_y\":";
    WriteNumber(event.ego_y, output);
    *output << ",\"ego_heading\":";
    WriteNumber(event.ego_heading, output);
    *output << ",\"ego_s\":";
    WriteNumber(event.ego_s, output);
    *output << ",\"path_s_begin\":";
    WriteNumber(event.path_s_begin, output);
    *output << ",\"path_s_end\":";
    WriteNumber(event.path_s_end, output);
    *output << ",\"obstacle_x\":";
    WriteNumber(event.obstacle_x, output);
    *output << ",\"obstacle_y\":";
    WriteNumber(event.obstacle_y, output);
    *output << ",\"obstacle_heading\":";
    WriteNumber(event.obstacle_heading, output);
    *output << ",\"risk_distance_m\":";
    WriteNumber(event.risk_distance_m, output);
    *output << ",\"overlap\":" << (event.overlap ? "true" : "false");
    *output << ",\"trigger_type\":\"" << JsonEscape(event.trigger_type)
            << "\"";
    *output << ",\"contour_distance_m\":";
    WriteNumber(event.contour_distance_m, output);
    *output << ",\"buffered_contour_distance_m\":";
    WriteNumber(event.buffered_contour_distance_m, output);
    *output << ",\"stop_corridor_distance_m\":";
    WriteNumber(event.stop_corridor_distance_m, output);
    *output << ",\"probability\":";
    WriteNumber(event.probability, output);
    *output << ",\"maneuver_type\":" << event.maneuver_type
            << ",\"reason\":\"" << JsonEscape(event.reason) << "\"}";
  }
  *output << "]";
}

void WriteStringList(const std::vector<std::string>& values,
                     std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    *output << "\"" << JsonEscape(values[i]) << "\"";
  }
  *output << "]";
}

void WriteSuggestedAction(const DebugSuggestedAction& action,
                          std::ostream* output) {
  *output << "{\"lateral_not_action\":\""
          << LateralNotActionToString(action.lateral_not_action)
          << "\",\"lon_not_action\":\""
          << LonNotActionToString(action.lon_not_action) << "\"";
  if (action.has_min_lateral_offset_m) {
    *output << ",\"min_lateral_offset_m\":";
    WriteNumber(action.min_lateral_offset_m, output);
  }
  if (action.has_target_deceleration_mps2) {
    *output << ",\"target_deceleration_mps2\":";
    WriteNumber(action.target_deceleration_mps2, output);
  }
  *output << "}";
}

void WriteRiskDetails(const DebugRiskDetails& details, std::ostream* output) {
  *output << "{\"kind\":\"" << JsonEscape(details.kind) << "\"";
  if (details.kind == "ObstacleCollisionDetails") {
    *output << ",\"obstacle_id\":" << details.obstacle_id
            << ",\"target_id\":\"" << JsonEscape(details.target_id)
            << "\",\"obstacle_type\":" << details.obstacle_type
            << ",\"direction\":\"" << RiskDirectionToString(details.direction)
            << "\",\"ttc_sec\":";
    WriteNumber(details.ttc_sec, output);
    *output << ",\"time_to_overlap_sec\":";
    WriteNumber(details.time_to_overlap_sec, output);
    *output << ",\"longitudinal_distance_m\":";
    WriteNumber(details.longitudinal_distance_m, output);
    *output << ",\"lateral_distance_m\":";
    WriteNumber(details.lateral_distance_m, output);
    *output << ",\"center_distance_m\":";
    WriteNumber(details.center_distance_m, output);
    *output << ",\"d_rss_m\":";
    WriteNumber(details.d_rss_m, output);
    *output << ",\"req_decel_mps2\":";
    WriteNumber(details.req_decel_mps2, output);
    *output << ",\"confidence\":";
    WriteNumber(details.confidence, output);
    *output << ",\"capped\":" << (details.capped ? "true" : "false");
    if (!details.cap_reason.empty()) {
      *output << ",\"cap_reason\":\"" << JsonEscape(details.cap_reason) << "\"";
    }
    if (!details.gate.empty()) {
      *output << ",\"gate\":\"" << JsonEscape(details.gate) << "\"";
    }
    if (!details.contact.empty()) {
      *output << ",\"contact\":\"" << JsonEscape(details.contact) << "\"";
    }
    if (std::isfinite(details.gap_m) && details.gap_m < 1.0e8) {
      *output << ",\"gap_m\":";
      WriteNumber(details.gap_m, output);
    }
    if (details.has_opening_exempt) {
      *output << ",\"opening_exempt\":"
              << (details.opening_exempt ? "true" : "false");
    }
    if (details.has_grade_arms) {
      *output << ",\"ttc_hit\":" << (details.ttc_hit ? "true" : "false")
              << ",\"gap_hit\":" << (details.gap_hit ? "true" : "false")
              << ",\"decel_hit\":" << (details.decel_hit ? "true" : "false");
    }
  } else if (details.kind == "ObstacleNearDetails") {
    *output << ",\"obstacle_id\":" << details.obstacle_id
            << ",\"obstacle_type\":" << details.obstacle_type
            << ",\"hit_left\":" << (details.hit_left ? "true" : "false")
            << ",\"hit_right\":" << (details.hit_right ? "true" : "false")
            << ",\"gap_m\":";
    WriteNumber(details.gap_m, output);
    *output << ",\"ttc_lat_sec\":";
    WriteNumber(details.ttc_lat_sec, output);
    if (std::isfinite(details.ttc_coll_sec) &&
        details.ttc_coll_sec < 1.0e8) {
      *output << ",\"ttc_coll_sec\":";
      WriteNumber(details.ttc_coll_sec, output);
    }
    *output << ",\"v_close_mps\":";
    WriteNumber(details.v_close_mps, output);
    if (!details.gate.empty()) {
      *output << ",\"gate\":\"" << JsonEscape(details.gate) << "\"";
    }
    if (!details.contact.empty()) {
      *output << ",\"contact\":\"" << JsonEscape(details.contact) << "\"";
    }
    if (std::isfinite(details.body_gap_m) && details.body_gap_m < 1.0e8) {
      *output << ",\"body_gap_m\":";
      WriteNumber(details.body_gap_m, output);
    }
    if (details.has_cutout) {
      *output << ",\"cutout\":" << (details.cutout ? "true" : "false");
    }
    if (!details.imm_rear_mode.empty()) {
      *output << ",\"imm_rear_mode\":\"" << JsonEscape(details.imm_rear_mode)
              << "\"";
    }
    *output << ",\"lon_departing\":"
            << (details.lon_departing ? "true" : "false");
    if (details.has_lon_gap_rate) {
      *output << ",\"lon_gap_rate_mps\":";
      WriteNumber(details.lon_gap_rate_mps, output);
    }
    if (details.has_behind_imm_rear) {
      *output << ",\"behind_imm_rear\":"
              << (details.behind_imm_rear ? "true" : "false");
    }
    *output << ",\"capped\":" << (details.capped ? "true" : "false");
    if (!details.cap_reason.empty()) {
      *output << ",\"cap_reason\":\"" << JsonEscape(details.cap_reason) << "\"";
    }
    if (details.confidence > 0.0) {
      *output << ",\"confidence\":";
      WriteNumber(details.confidence, output);
    }
  } else if (details.kind == "EgoPlanningDetails") {
    *output << ",\"side\":\"" << JsonEscape(details.side)
            << "\",\"metric_name\":\"" << JsonEscape(details.metric_name)
            << "\",\"metric_value\":";
    WriteNumber(details.metric_value, output);
    *output << ",\"metric_unit\":\"" << JsonEscape(details.metric_unit)
            << "\",\"duration_sec\":";
    WriteNumber(details.duration_sec, output);
    *output << ",\"oscillation_count\":" << details.oscillation_count;
  } else if (details.kind == "EgoDynamicsDetails") {
    *output << ",\"metric_name\":\"" << JsonEscape(details.metric_name)
            << "\",\"metric_value\":";
    WriteNumber(details.metric_value, output);
    *output << ",\"metric_unit\":\"" << JsonEscape(details.metric_unit)
            << "\",\"duration_sec\":";
    WriteNumber(details.duration_sec, output);
  }
  *output << "}";
}

void WriteRiskEvidences(const std::vector<DebugRiskEvidence>& evidences,
                        std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < evidences.size(); ++i) {
    const auto& evidence = evidences[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"evidence_id\":\""
            << JsonEscape(evidence.evidence_id)
            << "\",\"evidence_key\":\""
            << JsonEscape(evidence.evidence_key)
            << "\",\"type\":\"" << RiskTypeToString(evidence.type)
            << "\",\"severity\":\""
            << RiskSeverityToString(evidence.severity)
            << "\",\"details\":";
    WriteRiskDetails(evidence.details, output);
    *output << ",\"suggested_action\":";
    WriteSuggestedAction(evidence.suggested_action, output);
    *output << ",\"reason\":\"" << JsonEscape(evidence.reason)
            << "\",\"upgraded_by_observer_emergency\":"
            << (evidence.upgraded_by_observer_emergency ? "true"
                                                            : "false")
            << "}";
  }
  *output << "]";
}

void WritePlatoonStatus(const DebugPlatoonStatus& platoon,
                        std::ostream* output) {
  *output << "{\"function_mode\":\"" << JsonEscape(platoon.function_mode)
          << "\",\"scenario\":\"" << JsonEscape(platoon.scenario)
          << "\",\"stage\":\"" << JsonEscape(platoon.stage)
          << "\",\"role\":\"" << JsonEscape(platoon.role)
          << "\",\"platoon_state\":\""
          << JsonEscape(platoon.platoon_state)
          << "\",\"target_vehicle_id\":\""
          << JsonEscape(platoon.target_vehicle_id)
          << "\",\"lead_vehicle_id\":\""
          << JsonEscape(platoon.lead_vehicle_id)
          << "\",\"target_speed_mps\":";
  WriteNumber(platoon.target_speed_mps, output);
  *output << ",\"lead_speed_mps\":";
  WriteNumber(platoon.lead_speed_mps, output);
  *output << ",\"relative_speed_mps\":";
  WriteNumber(platoon.relative_speed_mps, output);
  *output << ",\"thw_sec\":";
  WriteNumber(platoon.thw_sec, output);
  *output << ",\"target_thw_sec\":";
  WriteNumber(platoon.target_thw_sec, output);
  *output << ",\"inter_distance_m\":";
  WriteNumber(platoon.inter_distance_m, output);
  *output << ",\"target_inter_distance_m\":";
  WriteNumber(platoon.target_inter_distance_m, output);
  *output << ",\"ttc_sec\":";
  WriteNumber(platoon.ttc_sec, output);
  *output << "}";
}

void WritePlanningStatus(const DebugPlanningStatus& planning,
                         std::ostream* output) {
  *output << "{\"mode\":\"" << JsonEscape(planning.mode)
          << "\",\"scenario\":\"" << JsonEscape(planning.scenario)
          << "\",\"stage\":\"" << JsonEscape(planning.stage)
          << "\",\"trajectory_type\":\""
          << JsonEscape(planning.trajectory_type)
          << "\",\"target_lane_id\":\""
          << JsonEscape(planning.target_lane_id)
          << "\",\"path_id\":\"" << JsonEscape(planning.path_id)
          << "\",\"is_replan\":"
          << (planning.is_replan ? "true" : "false")
          << ",\"error_code\":\"" << JsonEscape(planning.error_code)
          << "\",\"timestamp_sec\":";
  WriteNumber(planning.timestamp_sec, output);
  *output << ",\"delay_ms\":";
  WriteNumber(planning.delay_ms, output);
  *output << "}";
}

void WriteControlStatus(const DebugControlStatus& control,
                        std::ostream* output) {
  *output << "{\"timestamp_sec\":";
  WriteNumber(control.timestamp_sec, output);
  *output << ",\"delay_ms\":";
  WriteNumber(control.delay_ms, output);
  *output << ",\"steering_cmd_deg\":";
  WriteNumber(control.steering_cmd_deg, output);
  *output << ",\"steering_actual_deg\":";
  WriteNumber(control.steering_actual_deg, output);
  *output << ",\"steering_torque_nm\":";
  WriteNumber(control.steering_torque_nm, output);
  *output << ",\"acceleration_cmd_mps2\":";
  WriteNumber(control.acceleration_cmd_mps2, output);
  *output << ",\"acceleration_actual_mps2\":";
  WriteNumber(control.acceleration_actual_mps2, output);
  *output << ",\"decelerate_mps2\":";
  WriteNumber(control.decelerate_mps2, output);
  *output << ",\"decelerate_isvalid\":"
          << (control.decelerate_isvalid ? "true" : "false");
  *output << ",\"brake_cmd\":"
          << (control.brake_cmd ? "true" : "false")
          << ",\"brake_pedal_percent\":";
  WriteNumber(control.brake_pedal_percent, output);
  *output << ",\"brake_pedal_actual\":";
  WriteNumber(control.brake_pedal_actual, output);
  *output << ",\"emergency_brake\":"
          << (control.emergency_brake ? "true" : "false")
          << ",\"lateral_error_m\":";
  WriteNumber(control.lateral_error_m, output);
  *output << ",\"heading_error_deg\":";
  WriteNumber(control.heading_error_deg, output);
  *output << ",\"speed_error_mps\":";
  WriteNumber(control.speed_error_mps, output);
  *output << ",\"solver_status\":\""
          << JsonEscape(control.solver_status) << "\"}";
}

void WriteModelIssues(const std::vector<DebugModelIssue>& issues,
                      std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < issues.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    const auto& issue = issues[i];
    *output << "{\"code\":\"" << JsonEscape(issue.code)
            << "\",\"reason\":\"" << JsonEscape(issue.reason)
            << "\",\"target_id\":\"" << JsonEscape(issue.target_id)
            << "\",\"metric_name\":\""
            << JsonEscape(issue.metric_name) << "\",\"metric_value\":";
    WriteNumber(issue.metric_value, output);
    *output << ",\"metric_unit\":\"" << JsonEscape(issue.metric_unit)
            << "\",\"duration_sec\":";
    WriteNumber(issue.duration_sec, output);
    *output << "}";
  }
  *output << "]";
}

void WritePrimaryDriverModel(const DebugPrimaryDriverModel& model,
                             std::ostream* output) {
  const auto& summary = model.planning_trajectory;
  *output << "{\"planning_trajectory\":{\"checked\":"
          << (summary.checked ? "true" : "false")
          << ",\"valid\":" << (summary.valid ? "true" : "false")
          << ",\"point_count\":" << summary.point_count
          << ",\"horizon_time_sec\":";
  WriteNumber(summary.horizon_time_sec, output);
  *output << ",\"horizon_distance_m\":";
  WriteNumber(summary.horizon_distance_m, output);
  *output << ",\"max_time_gap_sec\":";
  WriteNumber(summary.max_time_gap_sec, output);
  *output << ",\"max_distance_gap_m\":";
  WriteNumber(summary.max_distance_gap_m, output);
  *output << ",\"max_speed_mps\":";
  WriteNumber(summary.max_speed_mps, output);
  *output << ",\"min_speed_mps\":";
  WriteNumber(summary.min_speed_mps, output);
  *output << ",\"max_abs_accel_mps2\":";
  WriteNumber(summary.max_abs_accel_mps2, output);
  *output << ",\"max_abs_kappa\":";
  WriteNumber(summary.max_abs_kappa, output);
  *output << ",\"reason\":\"" << JsonEscape(summary.reason)
          << "\"},\"issues\":";
  WriteModelIssues(model.issues, output);
  *output << "}";
}

void WriteEgoModel(const DebugEgoModel& model, std::ostream* output) {
  *output << "{\"issues\":";
  WriteModelIssues(model.issues, output);
  *output << "}";
}

void WriteEgoPredictedTrajectorySamples(
    const std::vector<DebugEgoPredictedTrajectorySample>& samples,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < samples.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    const auto& sample = samples[i];
    *output << "{\"relative_time\":";
    WriteNumber(sample.relative_time, output);
    *output << ",\"path_s\":";
    WriteNumber(sample.path_s, output);
    *output << ",\"x\":";
    WriteNumber(sample.x, output);
    *output << ",\"y\":";
    WriteNumber(sample.y, output);
    *output << ",\"theta\":";
    WriteNumber(sample.theta, output);
    *output << ",\"kappa\":";
    WriteNumber(sample.kappa, output);
    *output << ",\"v\":";
    WriteNumber(sample.v, output);
    *output << ",\"a\":";
    WriteNumber(sample.a, output);
    *output << ",\"tractor_polygon\":";
    WritePointList(sample.tractor_polygon, output);
    *output << ",\"mirror_polygon\":";
    WritePolygonList(sample.mirror_polygon, output);
    *output << ",\"trailer_valid\":"
            << (sample.trailer_valid ? "true" : "false")
            << ",\"trailer_polygon\":";
    WritePointList(sample.trailer_polygon, output);
    *output << ",\"coarse_envelope_valid\":"
            << (sample.coarse_envelope_valid ? "true" : "false")
            << ",\"coarse_window_t_begin\":";
    WriteNumber(sample.coarse_window_t_begin, output);
    *output << ",\"coarse_window_t_end\":";
    WriteNumber(sample.coarse_window_t_end, output);
    *output << ",\"tractor_coarse_envelope\":";
    WritePointList(sample.tractor_coarse_envelope, output);
    *output << ",\"trailer_coarse_envelope\":";
    WritePointList(sample.trailer_coarse_envelope, output);
    *output << "}";
  }
  *output << "]";
}

void WriteEgoPredictedPathPoints(
    const std::vector<DebugEgoPredictedPathPoint>& path_points,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < path_points.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    const auto& point = path_points[i];
    *output << "{\"x\":";
    WriteNumber(point.x, output);
    *output << ",\"y\":";
    WriteNumber(point.y, output);
    *output << ",\"theta\":";
    WriteNumber(point.theta, output);
    *output << ",\"kappa\":";
    WriteNumber(point.kappa, output);
    *output << ",\"s\":";
    WriteNumber(point.s, output);
    *output << ",\"theta_sub\":";
    if (point.theta_sub_valid) {
      WriteNumber(point.theta_sub, output);
    } else {
      *output << "null";
    }
    *output << "}";
  }
  *output << "]";
}

void WriteEgoPredictedTrajectory(const DebugEgoPredictedTrajectory& path,
                                 std::ostream* output) {
  *output << "{\"source\":\"" << JsonEscape(path.source)
          << "\",\"path_valid\":" << (path.path_valid ? "true" : "false")
          << ",\"path_points\":";
  WriteEgoPredictedPathPoints(path.path_points, output);
  *output << ",\"trajectory_valid\":"
          << (path.trajectory_valid ? "true" : "false")
          << ",\"sample_dt_sec\":";
  WriteNumber(path.sample_dt_sec, output);
  *output << ",\"horizon_sec\":";
  WriteNumber(path.horizon_sec, output);
  *output << ",\"coarse_window_sec\":";
  WriteNumber(path.coarse_window_sec, output);
  *output << ",\"trajectory_samples\":";
  WriteEgoPredictedTrajectorySamples(path.trajectory_samples, output);
  *output << "}";
}

void WriteHistoryTrajectory(const DebugHistoryTrajectory& path,
                            std::ostream* output) {
  *output << "{\"valid\":" << (path.valid ? "true" : "false")
          << ",\"id\":" << path.id << ",\"points\":";
  WritePlanningTrajectory(path.points, output);
  *output << "}";
}

void WriteControlPermissionBlockers(
    const std::vector<DebugControlPermissionBlocker>& blockers,
    std::ostream* output);

void WriteInputHealth(const DebugInputHealth& input_health,
                      std::ostream* output) {
  *output << "{\"required_inputs_ready\":"
          << (input_health.required_inputs_ready ? "true" : "false")
          << ",\"allow_control_release\":"
          << (input_health.allow_control_release ? "true" : "false")
          << ",\"observation_ready\":"
          << (input_health.observation_ready ? "true" : "false")
          << ",\"longitudinal_ready\":"
          << (input_health.longitudinal_ready ? "true" : "false")
          << ",\"lateral_ready\":"
          << (input_health.lateral_ready ? "true" : "false")
          << ",\"reason\":\"" << JsonEscape(input_health.reason)
          << "\",\"observation_blockers\":";
  WriteControlPermissionBlockers(input_health.observation_blockers, output);
  *output << ",\"longitudinal_blockers\":";
  WriteControlPermissionBlockers(input_health.longitudinal_blockers, output);
  *output << ",\"lateral_blockers\":";
  WriteControlPermissionBlockers(input_health.lateral_blockers, output);
  *output << ",\"localization_delay_ms\":";
  WriteNumber(input_health.localization_delay_ms, output);
  *output << ",\"chassis_delay_ms\":";
  WriteNumber(input_health.chassis_delay_ms, output);
  *output << ",\"planning_delay_ms\":";
  WriteNumber(input_health.planning_delay_ms, output);
  *output << ",\"prediction_delay_ms\":";
  WriteNumber(input_health.prediction_delay_ms, output);
  *output << ",\"occ_delay_ms\":";
  WriteNumber(input_health.occ_delay_ms, output);
  *output << ",\"control_delay_ms\":";
  WriteNumber(input_health.control_delay_ms, output);
  *output << ",\"stale_topics\":";
  WriteStringList(input_health.stale_topics, output);
  *output << ",\"sensor_lost\":"
          << (input_health.sensor_lost ? "true" : "false")
          << ",\"map_quality\":\"" << JsonEscape(input_health.map_quality)
          << "\",\"issues\":";
  WriteModelIssues(input_health.issues, output);
  *output << "}";
}

void WriteControlPermissionBlockers(
    const std::vector<DebugControlPermissionBlocker>& blockers,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < blockers.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"code\":\"" << JsonEscape(blockers[i].code)
            << "\",\"reason\":\"" << JsonEscape(blockers[i].reason)
            << "\"}";
  }
  *output << "]";
}

void WriteControlPermission(const DebugControlPermissionDecision& permission,
                            std::ostream* output) {
  *output << "{\"configured_level\":\""
          << JsonEscape(permission.configured_level)
          << "\",\"health_ceiling\":\""
          << JsonEscape(permission.health_ceiling)
          << "\",\"effective_level\":\""
          << JsonEscape(permission.effective_level)
          << "\",\"released_level\":\""
          << JsonEscape(permission.released_level)
          << "\",\"configured_level_value\":"
          << permission.configured_level_value
          << ",\"health_ceiling_value\":" << permission.health_ceiling_value
          << ",\"effective_level_value\":" << permission.effective_level_value
          << ",\"released_level_value\":" << permission.released_level_value
          << ",\"state_duration_sec\":";
  WriteNumber(permission.state_duration_sec, output);
  *output << ",\"recovery_progress_sec\":";
  WriteNumber(permission.recovery_progress_sec, output);
  *output << ",\"transition_reason\":\""
          << JsonEscape(permission.transition_reason)
          << "\",\"longitudinal_blockers\":";
  WriteControlPermissionBlockers(permission.longitudinal_blockers, output);
  *output << ",\"lateral_blockers\":";
  WriteControlPermissionBlockers(permission.lateral_blockers, output);
  *output << "}";
}

void WriteTopicStates(const std::vector<DebugTopicState>& topics,
                      std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < topics.size(); ++i) {
    const auto& topic = topics[i];
    if (i > 0) {
      *output << ",";
    }
    *output << "{\"name\":\"" << JsonEscape(topic.name)
            << "\",\"category\":\"" << JsonEscape(topic.category)
            << "\",\"received\":" << (topic.received ? "true" : "false")
            << ",\"stale\":" << (topic.stale ? "true" : "false")
            << ",\"last_receive_time_sec\":";
    WriteNumber(topic.last_receive_time_sec, output);
    *output << ",\"message_timestamp_sec\":";
    WriteNumber(topic.message_timestamp_sec, output);
    *output << ",\"delay_ms\":";
    WriteNumber(topic.delay_ms, output);
    *output << ",\"element_count\":" << topic.element_count << "}";
  }
  *output << "]";
}

}  // namespace

std::string RiskSeverityToString(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::WARNING:
      return "WARNING";
    case RiskSeverity::IMMINENT:
      return "IMMINENT";
    case RiskSeverity::CRITICAL:
      return "CRITICAL";
    case RiskSeverity::NONE:
    default:
      return "NONE";
  }
}

std::string RiskTypeToString(RiskType type) {
  switch (type) {
    case RiskType::EGO_TRAJECTORY_SANITY:
      return "EGO_TRAJECTORY_SANITY";
    case RiskType::EGO_SWAY:
      return "EGO_SWAY";
    case RiskType::EGO_CROSSLANE:
      return "EGO_CROSSLANE";
    case RiskType::EGO_HARD_STEERING:
      return "EGO_HARD_STEERING";
    case RiskType::EGO_ROAD_DEPARTURE:
      return "EGO_ROAD_DEPARTURE";
    case RiskType::EGO_SLIPPERY_ROAD:
      return "EGO_SLIPPERY_ROAD";
    case RiskType::EGO_ROLLOVER:
      return "EGO_ROLLOVER";
    case RiskType::EGO_DRIFTING:
      return "EGO_DRIFTING";
    case RiskType::EGO_INSUFFICIENT_BRAKING:
      return "EGO_INSUFFICIENT_BRAKING";
    case RiskType::FRONT_VEHICLE:
      return "FRONT_VEHICLE";
    case RiskType::FRONT_VRU:
      return "FRONT_VRU";
    case RiskType::FRONT_BLIND_ZONE:
      return "FRONT_BLIND_ZONE";
    case RiskType::SIDE_SQUEEZE:
      return "SIDE_SQUEEZE";
    case RiskType::SIDE_VRU:
      return "SIDE_VRU";
    case RiskType::REAR_FAST_APPROACH:
      return "REAR_FAST_APPROACH";
    case RiskType::WRONG_WAY:
      return "WRONG_WAY";
    case RiskType::PLATOON_LEAD_FCW:
      return "PLATOON_LEAD_FCW";
    case RiskType::OCC_BODY_COLLISION:
      return "OCC_BODY_COLLISION";
    case RiskType::UNKNOWN:
    default:
      return "UNKNOWN";
  }
}

std::string CollisionEventSourceToString(CollisionEventSource source) {
  switch (source) {
    case CollisionEventSource::PREDICTION:
      return "PREDICTION";
    case CollisionEventSource::OCC:
      return "OCC";
    case CollisionEventSource::NONE:
    default:
      return "NONE";
  }
}

std::string LateralNotActionToString(LateralNotAction action) {
  switch (action) {
    case LateralNotAction::NOT_LEFT:
      return "NOT_LEFT";
    case LateralNotAction::NOT_RIGHT:
      return "NOT_RIGHT";
    case LateralNotAction::NOT_BOTH:
      return "NOT_BOTH";
    case LateralNotAction::NONE:
    default:
      return "NONE";
  }
}

std::string LonNotActionToString(LonNotAction action) {
  switch (action) {
    case LonNotAction::NOT_BRAKE:
      return "NOT_BRAKE";
    case LonNotAction::NONE:
    default:
      return "NONE";
  }
}

std::string RiskDirectionToString(RiskDirection direction) {
  switch (direction) {
    case RiskDirection::FRONT:
      return "FRONT";
    case RiskDirection::REAR:
      return "REAR";
    case RiskDirection::LEFT:
      return "LEFT";
    case RiskDirection::RIGHT:
      return "RIGHT";
    case RiskDirection::NONE:
    default:
      return "NONE";
  }
}

std::string ResponseTrajectoryTypeToString(ResponseTrajectoryType type) {
  switch (type) {
    case ResponseTrajectoryType::WARNING:
      return "WARNING";
    case ResponseTrajectoryType::BRAKE:
      return "BRAKE";
    case ResponseTrajectoryType::LATERAL_LEFT:
      return "LATERAL_LEFT";
    case ResponseTrajectoryType::LATERAL_RIGHT:
      return "LATERAL_RIGHT";
    case ResponseTrajectoryType::EMERGENCY_BRAKE:
      return "EMERGENCY_BRAKE";
    case ResponseTrajectoryType::NONE:
    default:
      return "NONE";
  }
}

void WriteSelectedTrajectory(const SelectedTrajectory& trajectory,
                             std::ostream* output) {
  *output << "{\"valid\":" << (trajectory.valid ? "true" : "false")
          << ",\"collision_avoidable\":"
          << (trajectory.collision_avoidable ? "true" : "false")
          << ",\"type\":\""
          << ResponseTrajectoryTypeToString(trajectory.type)
          << "\",\"trajectory_id\":" << trajectory.trajectory_id
          << ",\"create_time_sec\":";
  WriteNumber(trajectory.create_time_sec, output);
  *output << ",\"valid_until_sec\":";
  WriteNumber(trajectory.valid_until_sec, output);
  *output << ",\"horizon_sec\":";
  WriteNumber(trajectory.horizon_sec, output);
  *output << ",\"severity\":\""
          << RiskSeverityToString(trajectory.severity)
          << "\",\"source\":\"" << RiskTypeToString(trajectory.source)
          << "\",\"target_id\":\"" << JsonEscape(trajectory.target_id)
          << "\",\"direction\":" << trajectory.direction
          << ",\"lateral_shift_m\":";
  WriteNumber(trajectory.lateral_shift_m, output);
  *output << ",\"sticky_target_valid\":"
          << (trajectory.sticky_target_valid ? "true" : "false")
          << ",\"sticky_target_l_m\":";
  WriteNumber(trajectory.sticky_target_l_m, output);
  *output << ",\"current_target_valid\":"
          << (trajectory.current_target_valid ? "true" : "false")
          << ",\"current_target_l_m\":";
  WriteNumber(trajectory.current_target_l_m, output);
  *output << ",\"current_target_dl_m\":";
  WriteNumber(trajectory.current_target_dl_m, output);
  *output << ",\"deceleration_mps2\":";
  WriteNumber(trajectory.deceleration_mps2, output);
  const auto& strong = trajectory.strong_brake;
  *output << ",\"strong_brake\":{\"enabled\":" << (strong.enabled ? "true" : "false")
          << ",\"allowed\":" << (strong.allowed ? "true" : "false")
          << ",\"rear_checked\":" << (strong.rear_checked ? "true" : "false")
          << ",\"rear_valid\":" << (strong.rear_valid ? "true" : "false")
          << ",\"rear_collision\":" << (strong.rear_collision ? "true" : "false")
          << ",\"target_id\":\"" << JsonEscape(strong.target_id)
          << "\",\"reason\":\"" << JsonEscape(strong.reason)
          << "\",\"overlap_m\":";
  WriteNumber(strong.overlap_m, output);
  *output << ",\"curvature_check_distance_m\":";
  WriteNumber(strong.curvature_check_distance_m, output);
  *output << ",\"requested_decel_mps2\":";
  WriteNumber(strong.requested_decel_mps2, output);
  *output << ",\"allowed_decel_mps2\":";
  WriteNumber(strong.allowed_decel_mps2, output);
  *output << ",\"average_radius_m\":[";
  for (std::size_t i = 0; i < strong.average_radius_m.size(); ++i) {
    if (i) *output << ",";
    WriteNumber(strong.average_radius_m[i], output);
  }
  *output << "]}";
  *output << ",\"reason\":\"" << JsonEscape(trajectory.reason)
          << "\",\"points\":[";
  for (std::size_t i = 0; i < trajectory.points.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    const auto& point = trajectory.points[i];
    *output << "{\"x\":";
    WriteNumber(point.x, output);
    *output << ",\"y\":";
    WriteNumber(point.y, output);
    *output << ",\"theta\":";
    WriteNumber(point.theta, output);
    *output << ",\"s\":";
    WriteNumber(point.s, output);
    *output << ",\"v\":";
    WriteNumber(point.v, output);
    *output << ",\"relative_time\":";
    WriteNumber(point.relative_time, output);
    *output << ",\"acceleration\":";
    WriteNumber(point.acceleration, output);
    *output << ",\"curvature\":";
    WriteNumber(point.curvature, output);
    *output << ",\"steering_feedforward\":";
    WriteNumber(point.steering_feedforward, output);
    *output << "}";
  }
  *output << "]}";
}

void WriteTrajectoryTrackingControl(
    const TrajectoryTrackingControl& control,
    std::ostream* output) {
  *output << "{\"evaluated\":"
          << (control.evaluated ? "true" : "false")
          << ",\"tracking_valid\":"
          << (control.tracking_valid ? "true" : "false")
          << ",\"trajectory_id\":" << control.trajectory_id
          << ",\"timestamp_sec\":";
  WriteNumber(control.timestamp_sec, output);
  *output << ",\"nearest_point_index\":"
          << control.nearest_point_index
          << ",\"target_point_index\":"
          << control.target_point_index
          << ",\"lookahead_m\":";
  WriteNumber(control.lookahead_m, output);
  *output << ",\"speed_mps\":";
  WriteNumber(control.speed_mps, output);
  *output << ",\"speed_kph\":";
  WriteNumber(control.speed_kph, output);
  *output << ",\"yaw_rate_radps\":";
  WriteNumber(control.yaw_rate_radps, output);
  *output << ",\"measured_steer_deg\":";
  WriteNumber(control.measured_steer_deg, output);
  *output << ",\"vehicle_mass_kg\":";
  WriteNumber(control.vehicle_mass_kg, output);
  *output << ",\"cross_track_error_m\":";
  WriteNumber(control.cross_track_error_m, output);
  *output << ",\"heading_error_deg\":";
  WriteNumber(control.heading_error_deg, output);
  *output << ",\"preview_heading_error_deg\":";
  WriteNumber(control.preview_heading_error_deg, output);
  *output << ",\"heading_error_combine_deg\":";
  WriteNumber(control.heading_error_combine_deg, output);
  *output << ",\"preview_time_sec\":";
  WriteNumber(control.preview_time_sec, output);
  *output << ",\"lat_err_k\":";
  WriteNumber(control.lat_err_k, output);
  *output << ",\"heading_err_gain\":";
  WriteNumber(control.heading_err_gain, output);
  *output << ",\"target_x\":";
  WriteNumber(control.target_x, output);
  *output << ",\"target_y\":";
  WriteNumber(control.target_y, output);
  *output << ",\"target_heading\":";
  WriteNumber(control.target_heading, output);
  *output << ",\"target_curvature\":";
  WriteNumber(control.target_curvature, output);
  *output << ",\"curvature_feedforward_preview_time_sec\":";
  WriteNumber(control.curvature_feedforward_preview_time_sec, output);
  *output << ",\"curvature_feedforward_kappa\":";
  WriteNumber(control.curvature_feedforward_kappa, output);
  *output << ",\"curvature_feedforward_wheelbase_m\":";
  WriteNumber(control.curvature_feedforward_wheelbase_m, output);
  *output << ",\"lateral_integral_deg\":";
  WriteNumber(control.lateral_integral_deg, output);
  *output << ",\"heading_steering_raw_deg\":";
  WriteNumber(control.heading_steering_raw_deg, output);
  *output << ",\"heading_steering_limit_deg\":";
  WriteNumber(control.heading_steering_limit_deg, output);
  *output << ",\"lateral_error_input_m\":";
  WriteNumber(control.lateral_error_input_m, output);
  *output << ",\"lateral_error_input_limit_m\":";
  WriteNumber(control.lateral_error_input_limit_m, output);
  *output << ",\"feedforward_steering_deg\":";
  WriteNumber(control.feedforward_steering_deg, output);
  *output << ",\"curvature_feedforward_steering_deg\":";
  WriteNumber(control.curvature_feedforward_steering_deg, output);
  *output << ",\"feedback_steering_deg\":";
  WriteNumber(control.feedback_steering_deg, output);
  *output << ",\"stanley_steering_deg\":";
  WriteNumber(control.stanley_steering_deg, output);
  *output << ",\"yaw_rate_error\":";
  WriteNumber(control.yaw_rate_error, output);
  *output << ",\"yaw_rate_kp\":";
  WriteNumber(control.yaw_rate_kp, output);
  *output << ",\"yaw_rate_err_gain\":";
  WriteNumber(control.yaw_rate_err_gain, output);
  *output << ",\"yaw_rate_pid_output\":";
  WriteNumber(control.yaw_rate_pid_output, output);
  *output << ",\"yaw_rate_feedback_raw_deg\":";
  WriteNumber(control.yaw_rate_feedback_raw_deg, output);
  *output << ",\"yaw_rate_feedback_deg\":";
  WriteNumber(control.yaw_rate_feedback_deg, output);
  *output << ",\"yaw_rate_blend_weight\":";
  WriteNumber(control.yaw_rate_blend_weight, output);
  *output << ",\"steer_d_term_raw_deg\":";
  WriteNumber(control.steer_d_term_raw_deg, output);
  *output << ",\"steer_d_term_limit_deg\":";
  WriteNumber(control.steer_d_term_limit_deg, output);
  *output << ",\"steer_d_term_deg\":";
  WriteNumber(control.steer_d_term_deg, output);
  *output << ",\"steering_offset_deg\":";
  WriteNumber(control.steering_offset_deg, output);
  *output << ",\"requested_steering_deg\":";
  WriteNumber(control.requested_steering_deg, output);
  *output << ",\"max_abs_steer_deg\":";
  WriteNumber(control.max_abs_steer_deg, output);
  *output << ",\"max_steer_rate_degps\":";
  WriteNumber(control.max_steer_rate_degps, output);
  *output << ",\"rate_limit_origin_deg\":";
  WriteNumber(control.rate_limit_origin_deg, output);
  *output << ",\"limited_steering_deg\":";
  WriteNumber(control.limited_steering_deg, output);
  *output << ",\"steering_rate_degps\":";
  WriteNumber(control.steering_rate_degps, output);
  *output << ",\"steering_clamped\":"
          << (control.steering_clamped ? "true" : "false")
          << ",\"steering_rate_clamped\":"
          << (control.steering_rate_clamped ? "true" : "false")
          << ",\"stop_flg\":"
          << (control.stop_flg ? "true" : "false")
          << ",\"activation_seeded\":"
          << (control.activation_seeded ? "true" : "false")
          << ",\"rejection_reason\":\""
          << JsonEscape(control.rejection_reason) << "\"}";
}

void WriteTaskTrace(const TaskTraceDebugList& traces,
                    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < traces.size(); ++i) {
    if (i > 0) *output << ",";
    const auto& trace = traces[i];
    *output << "{\"name\":\"" << JsonEscape(trace.name)
            << "\",\"success\":" << (trace.success ? "true" : "false")
            << ",\"duration_ms\":";
    WriteNumber(trace.duration_ms, output);
    *output << ",\"evidence_before\":" << trace.evidence_count_before
            << ",\"evidence_after\":" << trace.evidence_count_after
            << ",\"trajectories_before\":"
            << trace.selected_trajectory_count_before
            << ",\"trajectories_after\":"
            << trace.selected_trajectory_count_after
            << ",\"risk_before\":\"" << JsonEscape(trace.risk_before)
            << "\",\"risk_after\":\"" << JsonEscape(trace.risk_after)
            << "\",\"brake_before\":" << (trace.brake_before ? "true" : "false")
            << ",\"brake_after\":" << (trace.brake_after ? "true" : "false")
            << ",\"steer_before\":" << (trace.steer_before ? "true" : "false")
            << ",\"steer_after\":" << (trace.steer_after ? "true" : "false")
            << ",\"summary\":\"" << JsonEscape(trace.summary) << "\"}";
  }
  *output << "]";
}

void WriteCapabilityLimitsDecision(const DebugCapabilityLimitsDecision& item,
                                 std::ostream* output) {
  *output << "{\"valid\":" << (item.valid ? "true" : "false")
          << ",\"decelerate_requested\":" << (item.decelerate_requested ? "true" : "false")
          << ",\"steering_requested\":" << (item.steering_requested ? "true" : "false")
          << ",\"requested_decelerate\":"; WriteNumber(item.requested_decelerate, output);
  *output << ",\"final_decelerate\":"; WriteNumber(item.final_decelerate, output);
  *output << ",\"min_allowed_decelerate\":"; WriteNumber(item.min_allowed_decelerate, output);
  *output << ",\"max_allowed_decelerate\":"; WriteNumber(item.max_allowed_decelerate, output);
  *output << ",\"decelerate_clamped\":" << (item.decelerate_clamped ? "true" : "false")
          << ",\"requested_steering\":"; WriteNumber(item.requested_steering, output);
  *output << ",\"final_steering\":"; WriteNumber(item.final_steering, output);
  *output << ",\"max_abs_steering\":"; WriteNumber(item.max_abs_steering, output);
  *output << ",\"steering_clamped\":" << (item.steering_clamped ? "true" : "false")
          << ",\"requested_steering_rate\":"; WriteNumber(item.requested_steering_rate, output);
  *output << ",\"final_steering_rate\":"; WriteNumber(item.final_steering_rate, output);
  *output << ",\"max_abs_steering_rate\":"; WriteNumber(item.max_abs_steering_rate, output);
  *output << ",\"steering_rate_clamped\":" << (item.steering_rate_clamped ? "true" : "false") << "}";
}

void WriteDebugActionObject(const DebugAction& action, std::ostream* output) {
  *output << "{\"emergency_brake\":"
          << (action.emergency_brake ? "true" : "false")
          << ",\"emergency_steering\":"
          << (action.emergency_steering ? "true" : "false")
          << ",\"decelerate_isvalid\":"
          << (action.decelerate_isvalid ? "true" : "false")
          << ",\"steering_isvalid\":"
          << (action.steering_isvalid ? "true" : "false")
          << ",\"decelerate\":";
  WriteNumber(action.decelerate, output);
  *output << ",\"steering\":";
  WriteNumber(action.steering, output);
  *output << ",\"steering_rate\":";
  WriteNumber(action.steering_rate, output);
  *output << "}";
}

void WriteAlarmsObject(const DebugAlarms& alarms, std::ostream* output) {
  *output << "{\"front_veh_collision_warn\":"
          << (alarms.front_veh_collision_warn ? "true" : "false")
          << ",\"front_vru_collision_warn\":"
          << (alarms.front_vru_collision_warn ? "true" : "false")
          << ",\"front_blind_zone_warn\":"
          << (alarms.front_blind_zone_warn ? "true" : "false")
          << ",\"side_squeeze_warn\":"
          << (alarms.side_squeeze_warn ? "true" : "false")
          << ",\"side_vru_warn\":" << (alarms.side_vru_warn ? "true" : "false")
          << ",\"rear_fast_approach_veh_warn\":"
          << (alarms.rear_fast_approach_veh_warn ? "true" : "false")
          << ",\"wrong_way_veh_warn\":"
          << (alarms.wrong_way_veh_warn ? "true" : "false")
          << ",\"road_departure_warn\":"
          << (alarms.road_departure_warn ? "true" : "false")
          << ",\"ego_rollover_warn\":"
          << (alarms.ego_rollover_warn ? "true" : "false")
          << ",\"front_warn\":" << (alarms.front_warn ? "true" : "false")
          << ",\"left_warn\":" << (alarms.left_warn ? "true" : "false")
          << ",\"right_warn\":" << (alarms.right_warn ? "true" : "false")
          << ",\"rear_warn\":" << (alarms.rear_warn ? "true" : "false")
          << ",\"ego_inssufficient_braking_warn\":"
          << (alarms.ego_inssufficient_braking_warn ? "true" : "false")
          << ",\"ego_drifting_warn\":"
          << (alarms.ego_drifting_warn ? "true" : "false")
          << ",\"ego_sway_warn\":" << (alarms.ego_sway_warn ? "true" : "false")
          << ",\"ego_sway_brake\":" << (alarms.ego_sway_brake ? "true" : "false")
          << ",\"ego_crosslane_warn\":"
          << (alarms.ego_crosslane_warn ? "true" : "false")
          << ",\"ego_hard_steering_warn\":"
          << (alarms.ego_hard_steering_warn ? "true" : "false")
          << ",\"road_slippery_warn\":"
          << (alarms.road_slippery_warn ? "true" : "false")
          << ",\"trajectory_sanity_warn\":"
          << (alarms.trajectory_sanity_warn ? "true" : "false")
          << ",\"reserved_1\":" << (alarms.reserved_1 ? "true" : "false")
          << ",\"reserved_2\":" << (alarms.reserved_2 ? "true" : "false")
          << ",\"reserved_3\":" << (alarms.reserved_3 ? "true" : "false")
          << ",\"reserved_4\":" << (alarms.reserved_4 ? "true" : "false")
          << ",\"reserved_5\":" << (alarms.reserved_5 ? "true" : "false")
          << "}";
}

void WriteSafetyCoDriver(const DebugSafetyCoDriver& codriver,
                         std::ostream* output) {
  *output << "{\"timestamp_sec\":";
  WriteNumber(codriver.timestamp_sec, output);
  *output << ",\"guardian_state\":\""
          << JsonEscape(codriver.guardian_state)
          << "\",\"control_permission\":";
  WriteControlPermission(codriver.control_permission, output);
  *output << ",\"risk_evidence_count\":"
          << codriver.risk_evidence_count
          << ",\"has_highest_risk\":"
          << (codriver.has_highest_risk ? "true" : "false")
          << ",\"highest_risk\":{\"evidence_id\":\""
          << JsonEscape(codriver.highest_risk.evidence_id)
          << "\",\"evidence_key\":\""
          << JsonEscape(codriver.highest_risk.evidence_key)
          << "\",\"type\":\""
          << RiskTypeToString(codriver.highest_risk.type)
          << "\",\"severity\":\""
          << RiskSeverityToString(codriver.highest_risk.severity)
          << "\",\"details\":";
  WriteRiskDetails(codriver.highest_risk.details, output);
  *output << ",\"suggested_action\":";
  WriteSuggestedAction(codriver.highest_risk.suggested_action, output);
  *output << ",\"reason\":\""
          << JsonEscape(codriver.highest_risk.reason)
          << "\"},\"selected_trajectory_id\":"
          << codriver.selected_trajectory_id
          << ",\"action_snapshot\":";
  WriteDebugActionObject(codriver.action_snapshot, output);
  *output << ",\"final_output_snapshot\":";
  WriteDebugActionObject(codriver.final_output_snapshot, output);
  *output << ",\"final_output_released\":"
          << (codriver.final_output_released ? "true" : "false")
          << ",\"output_guard_applied\":"
          << (codriver.output_guard_applied ? "true" : "false")
          << ",\"hnp_output_suppressed\":"
          << (codriver.hnp_output_suppressed ? "true" : "false")
          << ",\"alarms\":";
  WriteAlarmsObject(codriver.alarms, output);
  *output << ",\"published_alarms\":";
  WriteAlarmsObject(codriver.published_alarms, output);
  *output << ",\"reason\":\"" << JsonEscape(codriver.reason) << "\"}";
}

void WriteWorldModelStats(const DebugWorldModelStats& stats,
                          std::ostream* output) {
  *output << "{\"valid\":" << (stats.valid ? "true" : "false")
          << ",\"invalid_reason\":\""
          << JsonEscape(stats.invalid_reason)
          << "\",\"planning_trajectory_point_count\":"
          << stats.planning_trajectory_point_count
          << ",\"control_adjusted_planning_trajectory_point_count\":"
          << stats.control_adjusted_planning_trajectory_point_count
          << ",\"prediction_obstacle_count\":"
          << stats.prediction_obstacle_count
          << ",\"processed_prediction_obstacle_count\":"
          << stats.processed_prediction_obstacle_count
          << ",\"static_prediction_obstacle_count\":"
          << stats.static_prediction_obstacle_count
          << ",\"dynamic_prediction_obstacle_count\":"
          << stats.dynamic_prediction_obstacle_count
          << ",\"occ_polygon_count\":" << stats.occ_polygon_count
          << ",\"processed_occ_polygon_count\":"
          << stats.processed_occ_polygon_count
          << ",\"static_occ_polygon_count\":"
          << stats.static_occ_polygon_count
          << ",\"dynamic_occ_polygon_count\":"
          << stats.dynamic_occ_polygon_count
          << ",\"freespace_valid\":"
          << (stats.freespace_valid ? "true" : "false")
          << ",\"freespace_invalid_reason\":\""
          << JsonEscape(stats.freespace_invalid_reason)
          << "\",\"freespace_sample_count\":"
          << stats.freespace_sample_count
          << ",\"freespace_static_obstacle_count\":"
          << stats.freespace_static_obstacle_count
          << ",\"freespace_center_corridor_blocked\":"
          << (stats.freespace_center_corridor_blocked ? "true" : "false")
          << ",\"freespace_nearest_center_blocked_s\":";
  WriteNumber(stats.freespace_nearest_center_blocked_s, output);
  *output << ",\"lateral_escape_obstacle_polygon_count\":"
          << stats.lateral_escape_obstacle_polygon_count
          << ",\"lateral_escape_filtered_obstacle_polygon_count\":"
          << stats.lateral_escape_filtered_obstacle_polygon_count
          << ",\"issues\":";
  WriteModelIssues(stats.issues, output);
  *output << "}";
}

void WriteFreeSpaceLateralInterval(
    const DebugFreeSpaceLateralInterval& interval, std::ostream* output) {
  *output << "{\"l_min\":";
  WriteNumber(interval.l_min, output);
  *output << ",\"l_max\":";
  WriteNumber(interval.l_max, output);
  *output << "}";
}

void WriteFreeSpaceLateralIntervals(
    const std::vector<DebugFreeSpaceLateralInterval>& intervals,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < intervals.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    WriteFreeSpaceLateralInterval(intervals[i], output);
  }
  *output << "]";
}

void WriteFreeSpaceBlockedIntervals(
    const std::vector<DebugFreeSpaceBlockedInterval>& intervals,
    std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < intervals.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    const auto& interval = intervals[i];
    *output << "{\"l_min\":";
    WriteNumber(interval.l_min, output);
    *output << ",\"l_max\":";
    WriteNumber(interval.l_max, output);
    *output << ",\"source_type\":\"" << JsonEscape(interval.source_type)
            << "\",\"source_id\":\"" << JsonEscape(interval.source_id)
            << "\"}";
  }
  *output << "]";
}

void WriteFreeSpaceSamples(const std::vector<DebugFreeSpaceSample>& samples,
                           std::ostream* output) {
  *output << "[";
  for (std::size_t i = 0; i < samples.size(); ++i) {
    if (i > 0) {
      *output << ",";
    }
    const auto& sample = samples[i];
    *output << "{\"valid\":" << (sample.valid ? "true" : "false")
            << ",\"invalid_reason\":\""
            << JsonEscape(sample.invalid_reason) << "\",\"s\":";
    WriteNumber(sample.s, output);
    *output << ",\"x\":";
    WriteNumber(sample.x, output);
    *output << ",\"y\":";
    WriteNumber(sample.y, output);
    *output << ",\"theta\":";
    WriteNumber(sample.theta, output);
    *output << ",\"has_road_boundary\":"
            << (sample.has_road_boundary ? "true" : "false")
            << ",\"road_right_l\":";
    WriteNumber(sample.road_right_l, output);
    *output << ",\"road_left_l\":";
    WriteNumber(sample.road_left_l, output);
    *output << ",\"blocked_intervals\":";
    WriteFreeSpaceBlockedIntervals(sample.blocked_intervals, output);
    *output << ",\"free_intervals\":";
    WriteFreeSpaceLateralIntervals(sample.free_intervals, output);
    *output << ",\"center_blocked\":"
            << (sample.center_blocked ? "true" : "false")
            << ",\"center_clearance_m\":";
    WriteNumber(sample.center_clearance_m, output);
    *output << ",\"widest_interval_width_m\":";
    WriteNumber(sample.widest_interval_width_m, output);
    *output << ",\"widest_interval\":";
    WriteFreeSpaceLateralInterval(sample.widest_interval, output);
    *output << "}";
  }
  *output << "]";
}

void WriteFreeSpace(const DebugFreeSpace& freespace, std::ostream* output) {
  *output << "{\"valid\":" << (freespace.valid ? "true" : "false")
          << ",\"invalid_reason\":\""
          << JsonEscape(freespace.invalid_reason)
          << "\",\"used_default_road_boundary\":"
          << (freespace.used_default_road_boundary ? "true" : "false")
          << ",\"sample_step_m\":";
  WriteNumber(freespace.sample_step_m, output);
  *output << ",\"max_s_m\":";
  WriteNumber(freespace.max_s_m, output);
  *output << ",\"static_obstacle_count\":"
          << freespace.static_obstacle_count
          << ",\"center_corridor_blocked\":"
          << (freespace.center_corridor_blocked ? "true" : "false")
          << ",\"nearest_center_blocked_s\":";
  WriteNumber(freespace.nearest_center_blocked_s, output);
  *output << ",\"samples\":";
  WriteFreeSpaceSamples(freespace.samples, output);
  *output << "}";
}

std::string DebugFrameToJson(const SafetyGuardianDebugFrame& frame) {
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6);
  stream << "{\"schema\":\"" << SafetyGuardianDebugFrame::Schema() << "\"";
  if (const char* run_id = std::getenv("SAFETY_CLOSE_RUN_ID"); run_id && *run_id) {
    const char* scheduled = std::getenv("SAFETY_CLOSE_IGNORE_DRIVER_OVERRIDE");
    stream << ",\"safety_close_run_id\":\"" << JsonEscape(run_id) << "\""
           << ",\"safety_close_scheduled\":"
           << (scheduled && std::string(scheduled) == "true" ? "true" : "false");
  }
  stream << ",\"frame_index\":" << frame.frame_index;
  stream << ",\"timestamp_sec\":";
  WriteNumber(frame.timestamp_sec, &stream);
  stream << ",\"process_time_ms\":";
  WriteNumber(frame.process_time_ms, &stream);

  stream << ",\"ego\":{\"valid\":"
         << (frame.ego.valid ? "true" : "false") << ",\"x\":";
  WriteNumber(frame.ego.x, &stream);
  stream << ",\"y\":";
  WriteNumber(frame.ego.y, &stream);
  stream << ",\"heading\":";
  WriteNumber(frame.ego.heading, &stream);
  stream << ",\"speed_mps\":";
  WriteNumber(frame.ego.speed_mps, &stream);
  stream << ",\"acceleration_mps2\":";
  WriteNumber(frame.ego.acceleration_mps2, &stream);
  stream << ",\"lateral_acceleration_mps2\":";
  WriteNumber(frame.ego.lateral_acceleration_mps2, &stream);
  stream << ",\"yaw_rate_radps\":";
  WriteNumber(frame.ego.yaw_rate_radps, &stream);
  stream << ",\"yaw_rate_sanitize_valid\":"
         << (frame.ego.yaw_rate_sanitize_valid ? "true" : "false")
         << ",\"yaw_rate_sanitize_clamped\":"
         << (frame.ego.yaw_rate_sanitize_clamped ? "true" : "false");
  stream << ",\"yaw_rate_sanitize_raw_radps\":";
  WriteNumber(frame.ego.yaw_rate_sanitize_raw_radps, &stream);
  stream << ",\"yaw_rate_sanitize_ema_radps\":";
  WriteNumber(frame.ego.yaw_rate_sanitize_ema_radps, &stream);
  stream << ",\"yaw_rate_sanitize_result_radps\":";
  WriteNumber(frame.ego.yaw_rate_sanitize_result_radps, &stream);
  stream << ",\"yaw_rate_rollout_mode_effective\":"
         << frame.ego.yaw_rate_rollout_mode_effective;
  stream << ",\"yaw_rate_kappa_blend_source\":\""
         << JsonEscape(frame.ego.yaw_rate_kappa_blend_source) << "\"";
  stream << ",\"yaw_rate_curve_u\":";
  WriteNumber(frame.ego.yaw_rate_curve_u, &stream);
  stream << ",\"yaw_rate_kappa_blend_hold_sec_effective\":";
  WriteNumber(frame.ego.yaw_rate_kappa_blend_hold_sec_effective, &stream);
  stream << ",\"yaw_rate_blend_time_sec_effective\":";
  WriteNumber(frame.ego.yaw_rate_blend_time_sec_effective, &stream);
  stream << ",\"yaw_rate_kappa_blend_max_weight_effective\":";
  WriteNumber(frame.ego.yaw_rate_kappa_blend_max_weight_effective, &stream);
  stream << ",\"global_state\":";
  if (frame.ego.has_global_state) {
    stream << frame.ego.global_state;
  } else {
    stream << "null";
  }
  stream << ",\"global_state_name\":\"" << JsonEscape(frame.ego.global_state_name)
         << "\"";
  stream << ",\"hnp_work_status\":";
  if (frame.ego.has_hnp_work_status) {
    stream << frame.ego.hnp_work_status;
  } else {
    stream << "null";
  }
  stream << ",\"hnp_status_name\":\"" << JsonEscape(frame.ego.hnp_status_name)
         << "\"";
  stream << ",\"ipts_function_mode_req\":";
  if (frame.ego.has_ipts_function_mode_req) {
    stream << frame.ego.ipts_function_mode_req;
  } else {
    stream << "null";
  }
  stream << ",\"ipts_function_mode_req_name\":\""
         << JsonEscape(frame.ego.ipts_function_mode_req_name) << "\"";
  stream << ",\"emergency_light_signal\":";
  if (frame.ego.has_emergency_light_signal) {
    stream << (frame.ego.emergency_light_signal ? "true" : "false");
  } else {
    stream << "null";
  }
  stream << ",\"left_turn_signal\":";
  if (frame.ego.has_left_turn_signal) {
    stream << (frame.ego.left_turn_signal ? "true" : "false");
  } else {
    stream << "null";
  }
  stream << ",\"right_turn_signal\":";
  if (frame.ego.has_right_turn_signal) {
    stream << (frame.ego.right_turn_signal ? "true" : "false");
  } else {
    stream << "null";
  }
  stream << ",\"leader_veh_safe_stop_req\":";
  if (frame.ego.has_leader_veh_safe_stop_req) {
    stream << (frame.ego.leader_veh_safe_stop_req ? "true" : "false");
  } else {
    stream << "null";
  }
  stream << ",\"polygon\":";
  WritePointList(frame.ego.polygon, &stream);
  stream << ",\"mirror_polygon\":";
  WritePolygonList(frame.ego.mirror_polygon, &stream);
  stream << ",\"hitch_point\":";
  if (frame.ego.hitch_point_valid) {
    WritePoint(frame.ego.hitch_point, &stream);
  } else {
    stream << "null";
  }
  stream << ",\"trailer_valid\":"
         << (frame.ego.trailer_valid ? "true" : "false");
  stream << ",\"trailer_heading\":";
  if (frame.ego.trailer_valid) {
    WriteNumber(frame.ego.trailer_heading, &stream);
  } else {
    stream << "null";
  }
  stream << ",\"trailer_polygon\":";
  WritePointList(frame.ego.trailer_polygon, &stream);
  stream << "}";

  stream << ",\"planning_trajectory\":";
  WritePlanningTrajectory(frame.planning_trajectory, &stream);

  stream << ",\"control_adjusted_planning_trajectory\":";
  WritePlanningTrajectory(frame.control_adjusted_planning_trajectory, &stream);

  stream << ",\"yaw_rate_predicted_trajectory\":";
  WriteTrajectorySeries(frame.yaw_rate_predicted_trajectory, &stream);

  stream << ",\"yaw_rate_const_predicted_trajectory\":";
  WriteTrajectorySeries(frame.yaw_rate_const_predicted_trajectory, &stream);

  stream << ",\"ego_lane_centerline_trajectory\":";
  WriteTrajectorySeries(frame.ego_lane_centerline_trajectory, &stream);

  stream << ",\"ego_predicted_trajectory\":";
  WriteEgoPredictedTrajectory(frame.ego_predicted_trajectory, &stream);

  stream << ",\"ego_history_path\":";
  WriteHistoryTrajectory(frame.ego_history_path, &stream);

  stream << ",\"lead_history_path\":";
  WriteHistoryTrajectory(frame.lead_history_path, &stream);

  stream << ",\"lane_lines\":";
  WriteLaneLines(frame.lane_lines, &stream);

  stream << ",\"world_model\":";
  WriteWorldModelStats(frame.world_model, &stream);

  stream << ",\"freespace\":";
  WriteFreeSpace(frame.freespace, &stream);

  stream << ",\"primary_driver_model\":";
  WritePrimaryDriverModel(frame.primary_driver_model, &stream);

  stream << ",\"ego_model\":";
  WriteEgoModel(frame.ego_model, &stream);

  stream << ",\"lateral_escape\":";
  WriteLateralEscape(frame.lateral_escape, &stream);

  stream << ",\"search_space\":";
  WriteSearchSpace(frame.search_space, &stream);

  stream << ",\"platoon_objects\":";
  WritePlatoonObjects(frame.platoon_objects, &stream);

  stream << ",\"prediction_obstacles\":";
  WriteObstacles(frame.prediction_obstacles, &stream);

  stream << ",\"occ_polygons\":";
  WriteOccPolygons(frame.occ_polygons, &stream);

  stream << ",\"processed_occ_polygons\":";
  WriteOccPolygons(frame.processed_occ_polygons, &stream);

  stream << ",\"ego_region_map\":";
  WriteEgoRegionMap(frame.ego_region_map, &stream);

  stream << ",\"occ_collision\":";
  WriteOccCollisionDebug(frame.occ_collision, &stream);

  stream << ",\"lane_deviation\":{\"valid\":"
         << (frame.lane_deviation.valid ? "true" : "false") << ",\"side\":\""
         << JsonEscape(frame.lane_deviation.side) << "\",\"source\":\""
         << JsonEscape(frame.lane_deviation.source)
         << "\",\"source_mask\":" << frame.lane_deviation.source_mask
         << ",\"chassis_left_turn\":"
         << (frame.lane_deviation.chassis_left_turn ? "true" : "false")
         << ",\"chassis_right_turn\":"
         << (frame.lane_deviation.chassis_right_turn ? "true" : "false")
         << ",\"planning_turn_signal\":"
         << frame.lane_deviation.planning_turn_signal
         << ",\"intent_active\":"
         << (frame.lane_deviation.intent_active ? "true" : "false") << "}";

  stream << ",\"planner_sway\":";
  WritePlannerSwayDebug(frame.planner_sway, &stream);

  stream << ",\"road_departure\":";
  WriteRoadDepartureDebug(frame.road_departure, &stream);

  stream << ",\"dynamics_monitor\":";
  WriteDynamicsMonitorDebug(frame.dynamics_monitor, &stream);

  stream << ",\"trajectory_sanity\":";
  WriteTrajectorySanityDebug(frame.trajectory_sanity, &stream);

  stream << ",\"prediction_obstacle_collision\":";
  WritePredictionObstacleCollisionDebug(frame.prediction_obstacle_collision,
                                        &stream);
  stream << ",\"planning_path_collision\":";
  WritePlanningPathCollision(frame.planning_path_collision, &stream);

  stream << ",\"risk_evidences\":";
  WriteRiskEvidences(frame.risk_evidences, &stream);

  stream << ",\"risk_triggers\":";
  WriteRiskTriggers(frame.risk_triggers, &stream);

  stream << ",\"collision_events\":";
  WriteCollisionEvents(frame.collision_events, &stream);

  stream << ",\"risk\":{\"severity\":\""
         << RiskSeverityToString(frame.risk_severity)
         << "\",\"type\":\"" << RiskTypeToString(frame.risk_source)
         << "\",\"reason\":\"" << JsonEscape(frame.reason) << "\"}";

  stream << ",\"action_trace\":{\"primary_risk_evidence_id\":\""
         << JsonEscape(frame.primary_risk_evidence_id)
         << "\",\"controlling_evidence_id\":\""
         << JsonEscape(frame.controlling_evidence_id)
         << "\",\"selected_trajectory_id\":"
         << frame.selected_trajectory_id << "}";

  stream << ",\"selected_trajectory\":";
  WriteSelectedTrajectory(frame.selected_trajectory, &stream);
  stream << ",\"trajectory_tracking_control\":";
  WriteTrajectoryTrackingControl(frame.trajectory_tracking_control, &stream);

  stream << ",\"action\":{\"emergency_brake\":"
         << (frame.action.emergency_brake ? "true" : "false")
         << ",\"emergency_steering\":"
         << (frame.action.emergency_steering ? "true" : "false")
         << ",\"decelerate_isvalid\":"
         << (frame.action.decelerate_isvalid ? "true" : "false")
         << ",\"steering_isvalid\":"
         << (frame.action.steering_isvalid ? "true" : "false")
         << ",\"decelerate\":";
  WriteNumber(frame.action.decelerate, &stream);
  stream << ",\"steering\":";
  WriteNumber(frame.action.steering, &stream);
  stream << ",\"steering_rate\":";
  WriteNumber(frame.action.steering_rate, &stream);
  stream << "}";

  stream << ",\"safety_codriver\":";
  WriteSafetyCoDriver(frame.safety_codriver, &stream);

  stream << ",\"trailer_probe\":{";
  const auto& probe = frame.trailer_probe;
  stream << "\"trailer_enabled_conf\":"
         << (probe.trailer_enabled_conf ? "true" : "false")
         << ",\"present\":" << (probe.present ? "true" : "false")
         << ",\"present_source\":\"" << JsonEscape(probe.present_source)
         << "\",\"hmi_towing\":";
  if (probe.has_hmi_towing) {
    stream << probe.hmi_towing;
  } else {
    stream << "null";
  }
  stream << ",\"hmi_vehicle_length_m\":";
  WriteNumber(probe.hmi_vehicle_length_m, &stream);
  stream << ",\"detection_valid\":"
         << (probe.detection_valid ? "true" : "false")
         << ",\"detection_angle_deg\":";
  WriteNumber(probe.detection_angle_deg, &stream);
  stream << ",\"articulation_deg\":";
  WriteNumber(probe.articulation_deg, &stream);
  stream << ",\"angle_source\":\"" << JsonEscape(probe.angle_source)
         << "\",\"effective_total_length_m\":";
  WriteNumber(probe.effective_total_length_m, &stream);
  stream << ",\"trailer_rear_m\":";
  WriteNumber(probe.trailer_rear_m, &stream);
  stream << ",\"history_rejected\":"
         << (probe.history_rejected ? "true" : "false")
         << ",\"history_end_age_sec\":";
  WriteNumber(probe.history_end_age_sec, &stream);
  stream << ",\"history_end_gap_m\":";
  WriteNumber(probe.history_end_gap_m, &stream);
  stream << ",\"history_reset_count\":" << probe.history_reset_count;
  stream << "}";

  stream << ",\"task_trace\":";
  WriteTaskTrace(frame.task_trace, &stream);
  stream << ",\"capability_limits_decision\":";
  WriteCapabilityLimitsDecision(frame.capability_limits_decision, &stream);
  stream << ",\"platoon\":";
  WritePlatoonStatus(frame.platoon, &stream);

  stream << ",\"planning_status\":";
  WritePlanningStatus(frame.planning_status, &stream);

  stream << ",\"control_status\":";
  WriteControlStatus(frame.control_status, &stream);

  stream << ",\"input_health\":";
  WriteInputHealth(frame.input_health, &stream);

  stream << ",\"topic_states\":";
  WriteTopicStates(frame.topic_states, &stream);

  stream << ",\"scene_context\":{\"valid\":"
         << (frame.scene_context.valid ? "true" : "false");

  auto write_scene_mark = [&](const char* key, const DebugSceneMark& m) {
    stream << ",\"" << key << "\":{\"state\":\"" << JsonEscape(m.state)
           << "\",\"distance_m\":";
    WriteNumber(m.distance_m, &stream);
    stream << ",\"distance_valid\":"
           << (m.distance_valid ? "true" : "false")
           << ",\"data_time_sec\":";
    WriteNumber(m.data_time_sec, &stream);
    stream << ",\"age_sec\":";
    WriteNumber(m.age_sec, &stream);
    stream << ",\"source\":\"" << JsonEscape(m.source) << "\"}";
  };
  write_scene_mark("toll_station", frame.scene_context.toll_station);
  write_scene_mark("intersection", frame.scene_context.intersection);
  write_scene_mark("ramp", frame.scene_context.ramp);
  write_scene_mark("tunnel", frame.scene_context.tunnel);

  stream << ",\"primary_scene\":\""
         << JsonEscape(frame.scene_context.primary_scene)
         << "\",\"primary_state\":\""
         << JsonEscape(frame.scene_context.primary_state)
         << "\",\"primary_distance_m\":";
  WriteNumber(frame.scene_context.primary_distance_m, &stream);
  stream << ",\"primary_distance_valid\":"
         << (frame.scene_context.primary_distance_valid ? "true" : "false")
         << ",\"primary_source\":\""
         << JsonEscape(frame.scene_context.primary_source)
         << "\",\"data_time_sec\":";
  WriteNumber(frame.scene_context.data_time_sec, &stream);
  stream << ",\"age_sec\":";
  WriteNumber(frame.scene_context.age_sec, &stream);
  stream << "}";

  stream << "}";
  return stream.str();
}

void WriteDebugFrameJsonl(const SafetyGuardianDebugFrame& frame,
                          std::ostream* output) {
  if (output == nullptr) {
    return;
  }
  *output << DebugFrameToJson(frame) << "\n";
}

}  // namespace safety_guardian
}  // namespace deepway
