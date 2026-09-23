/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "../locp_controller.h"

#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace safety {

// =============================================================================
// Stage 1: Extract sensor data from LocalView and validate inputs.
// =============================================================================
// Preserves the exact execution order of the original monolithic Process():
// lane manager / corridor / funnel / OCC road-filter are updated first, then
// chassis+localization validation, sensor extraction, curvature estimation,
// config + OCC availability checks. On any early-exit path the stage already
// wrote the debug output and the error code, so Process() just returns.

LocpPrepareStatus LocpController::PrepareInputData(LocpSensorData& sensor,
                                                   pnc::SafetyOutput& safety) {
  const bool is_platoon_following =
      local_view_.platoon_state &&
      local_view_.platoon_state->state() ==pnc::PlatoonState::FOLLOW_PLATOONING;
  
  if (is_platoon_following) {
    locp_lane_manager_.UpdateRoadBoundaryOnly(local_view_);
    AINFO << "locp lane manager: platoon following mode, "
             "using road boundaries only";
  } else {
    locp_lane_manager_.Update(local_view_);
  }

  // ---- Phase 1: Occupancy Grid ----
  locp_lane_manager_.UpdateLaneLines(local_view_);
  locp_lane_manager_.ComputeDrivableCorridor();

  // ---- Phase 2: Lead Funnel (from /pnc/ref_lines) ----
  const auto& corridor_grid = locp_lane_manager_.occupancy_grid();
  if (!corridor_grid.valid && lead_funnel_enabled_) {
    UpdateLeadFunnel();
    if (!lead_funnel_.valid) {
      AINFO << "locp lead funnel: no LEAD_VEHICLE ref_lines, "
            << "keeping default corridor";
    }
  }

  // Compute OCC road filter boundaries.
  // Priority: road edges (curb) > lead funnel + 0.3m margin > default (no filter).
  const auto& lane_lines = locp_lane_manager_.lane_lines();
  if (lane_lines.left_edge.valid && lane_lines.right_edge.valid) {
    occ_filter_left_y_ = lane_lines.left_edge.c0;
    occ_filter_right_y_ = lane_lines.right_edge.c0;
  } else if (lead_funnel_.valid) {
    occ_filter_left_y_ = lead_funnel_.left_boundary_m + 0.3;
    occ_filter_right_y_ = lead_funnel_.right_boundary_m - 0.3;
  } else {
    occ_filter_left_y_ = 10.0;
    occ_filter_right_y_ = -10.0;
  }
  AINFO << "locp occ road filter: left_y=" << occ_filter_left_y_
        << " right_y=" << occ_filter_right_y_;

  const auto current_localize_pose = pnc::TruckStateProvider::localize_pose();
  if (!local_view_.chassis_info || !local_view_.localization) {
    AERROR << "locp missing chassis_info or localization";
    safety.set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    WriteLocpDebug(&safety, debug_data_);
    return LocpPrepareStatus::kSkip;
  }

  const double steer =
      local_view_.chassis_info->steer_info().steer_angle_actual();
  const double ego_yaw_rate = local_view_.localization->angular_velocity().z();
  const double ego_lateral_acceleration =
      local_view_.localization->linear_acceleration().y();
  const double ego_lateral_speed =
      local_view_.localization->linear_velocity().y();
  constexpr double kRadiansToDegrees = 180.0 / M_PI;
  const double curvature_speed_mps =
      std::fabs(pnc::TruckStateProvider::speed());

  EgoCurvatureEstimatorInput curvature_input;
  curvature_input.steering_angle_deg = steer * kRadiansToDegrees;
  curvature_input.yaw_rate_rad_per_s = ego_yaw_rate;
  curvature_input.speed_mps = curvature_speed_mps;

  debug_data_.steering_angle_deg = curvature_input.steering_angle_deg;
  debug_data_.yaw_rate_rad_per_s = curvature_input.yaw_rate_rad_per_s;
  debug_data_.ego_speed_mps = curvature_speed_mps;
  debug_data_.vehicle_speed_kph = curvature_speed_mps * 3.6;
  debug_data_.localization_x = current_localize_pose.x;
  debug_data_.localization_y = current_localize_pose.y;
  debug_data_.localization_heading = current_localize_pose.heading;
  debug_data_.ego_lateral_acceleration = ego_lateral_acceleration;
  debug_data_.curvature_output = ego_curvature_estimator_.Update(curvature_input);
  
  if (FLAGS_locp_debug_mode) {
    std::vector<EgoPredictedState> predicted_states;
    if (debug_data_.curvature_output.Valid()) {
      EgoMotionPredictionInput prediction_input;
      prediction_input.speed_mps = curvature_speed_mps;
      prediction_input.yaw_rate_rad_per_s = ego_yaw_rate;
      prediction_input.curvature_1pm =
          debug_data_.curvature_output.curvature_1pm;
      prediction_input.curvature_rate_1pmps =
          debug_data_.curvature_output.curvature_rate_1pmps;
      predicted_states = ego_motion_predictor_.Predict(prediction_input);
    }
    WriteLocpEnvelopeDebug(&safety, predicted_states);
  }

  if (!config_.enable_locp_function()) {
    AINFO << "skip LocpController by config.";
    WriteLocpDebug(&safety, debug_data_);
    return LocpPrepareStatus::kSkip;
  }
  AINFO << "steer angle : " << steer * 57.3 << " degree";
  AINFO << "ego speed : " << pnc::TruckStateProvider::speed() * 3.6 << " kph";
  AINFO << "ego yaw rate : " << ego_yaw_rate;
  AINFO << "ego heading : "
        << current_localize_pose.heading << " rad, " <<  current_localize_pose.heading  * 57.3 << " degree";
  AINFO << "ego lateral acceleration : " << ego_lateral_acceleration;
  AINFO << "ego lateral speed : " << ego_lateral_speed;

  if (!local_view_.occ_obstacles) {
    AERROR << "occ obstacles is nullptr!";
    safety.set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    WriteLocpDebug(&safety, debug_data_);
    return LocpPrepareStatus::kSkip;
  }
  if (!local_view_.occ_obstacles->has_header()) {
    AERROR << "occ obstacles is not ready!";
    safety.set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    if (!FLAGS_locp_test) {
      WriteLocpDebug(&safety, debug_data_);
      return LocpPrepareStatus::kSkip;
    }
  }

  // ---- Pack sensor data for downstream stages ----
  sensor.speed_mps = curvature_speed_mps;
  sensor.accel_mpss = local_view_.localization
      ? local_view_.localization->linear_acceleration().x()
      : 0.0;
  sensor.yaw_rate_rad_per_s = ego_yaw_rate;
  sensor.lateral_accel_mpss = ego_lateral_acceleration;
  sensor.lateral_speed_mps = ego_lateral_speed;
  sensor.steer_angle_rad = steer;
  sensor.curvature = debug_data_.curvature_output;
  sensor.localization_x = current_localize_pose.x;
  sensor.localization_y = current_localize_pose.y;
  sensor.localization_heading = current_localize_pose.heading;
  sensor.is_platoon_following = is_platoon_following;

  // Nearest lead-vehicle distance used for the polygon forward boundary.
  sensor.lead_vehicle_distance_m = 10.0;
  if (local_view_.lead_vehicles) {
    for (const auto& lead_vehicle :
         local_view_.lead_vehicles->lead_vehicles()) {
      if (!lead_vehicle.has_position()) {
        continue;
      }
      const double lead_x = lead_vehicle.position().x();
      const double lead_y = lead_vehicle.position().y();
      if (!std::isfinite(lead_x) || !std::isfinite(lead_y) ||
          lead_x <= 0.0) {
        continue;
      }
      const double lead_manhattan_distance =
          std::fabs(lead_x) + std::fabs(lead_y);
      sensor.lead_vehicle_distance_m =
          std::min(sensor.lead_vehicle_distance_m, lead_manhattan_distance);
    }
  }

  return LocpPrepareStatus::kReady;
}

// =============================================================================
// Stage 2: Update environment — polygon center boundary + occupancy grid build.
// =============================================================================

void LocpController::UpdateEnvironment(const LocpSensorData& sensor,
                                       LocpEnvironment& env,
                                       pnc::SafetyOutput* safety) {
  const double polygon_center_forward_boundary_m =
      std::max(std::max(sensor.speed_mps * 1.2 + vehicle_length_, 10.0),
               sensor.lead_vehicle_distance_m - 1.0);
  const double polygon_center_rear_boundary_m =
      rear_axle_to_center_ - 0.5 * vehicle_length_;
  AINFO << "locp polygon center boundary: rear="
        << polygon_center_rear_boundary_m
        << " forward=" << polygon_center_forward_boundary_m
        << " lead_vehicle_distance_m=" << sensor.lead_vehicle_distance_m;

  // ---- Phase 1: Build occupancy grid with actual speed and lead dist ----
  if (occupancy_grid_enabled_) {
    locp_lane_manager_.BuildOccupancyGrid(
        sensor.speed_mps, sensor.accel_mpss, sensor.lead_vehicle_distance_m,
        grid_rear_range_m_, grid_forward_speed_factor_,
        grid_forward_min_m_, grid_mid_point_speed_factor_);
  }

  env.polygon_center_forward_boundary_m = polygon_center_forward_boundary_m;
  env.polygon_center_rear_boundary_m = polygon_center_rear_boundary_m;
}

void LocpController::MarkOccupiedCells(
    const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles) {
  if (!occupancy_grid_enabled_) return;

  OccupancyGrid& grid = locp_lane_manager_.mutable_occupancy_grid();
  if (!grid.valid || grid.cells.empty()) return;

  // Reset all cells to unoccupied
  for (auto& cell : grid.cells) {
    cell.occupied = false;
  }

  // For each OCC obstacle, check which grid cells it overlaps
  // Filter out OCC targets outside road boundary.
  for (const auto& obstacle : occ_obstacles) {
    if (occ_road_filter_enabled_) {
      double poly_center_y = 0.0;
      for (const auto& pt : obstacle.points()) {
        poly_center_y += pt.y();
      }
      if (!obstacle.points().empty()) {
        poly_center_y /= static_cast<double>(obstacle.points().size());
      }
      if (poly_center_y > occ_filter_left_y_ ||
          poly_center_y < occ_filter_right_y_) {
        continue;
      }
    }

    // NOTE: Mask all obstacles in cells applied here.
    for (auto& cell : grid.cells) {
      if (cell.occupied) continue;  // already marked
      if (PolygonOverlapsCell(obstacle,
                               cell.x_min, cell.x_max,
                               cell.y_min, cell.y_max)) {
        cell.occupied = true;
        AINFO << "locp occupancy grid: cell " << static_cast<int>(cell.type)
              << " OCCUPIED by obs_id=" << obstacle.id()
              << " x=[" << cell.x_min << "," << cell.x_max << "]"
              << " y=[" << cell.y_min << "," << cell.y_max << "]";
      }
    }
  }
}

// Check current time and predicted time of obstacle take cells
bool LocpController::CanEvadeLeft() const {
  const auto& grid = locp_lane_manager_.occupancy_grid();
  if (!grid.valid) return true;  // no grid → allow evasion (fallback safe)
  for (const auto& cell : grid.cells) {
    if (cell.type == OccupancyGridCell::Type::REAR_LEFT ||
        cell.type == OccupancyGridCell::Type::FWD_LEFT) {
      // Phase 3 double condition: current not occupied AND predicted not occupied
      if (cell.occupied || cell.predicted_occupied) {
        return false;
      }
    }
  }
  return true;
}

bool LocpController::CanEvadeRight() const {
  const auto& grid = locp_lane_manager_.occupancy_grid();
  if (!grid.valid) return true;  // no grid → allow evasion
  for (const auto& cell : grid.cells) {
    if (cell.type == OccupancyGridCell::Type::REAR_RIGHT ||
        cell.type == OccupancyGridCell::Type::FWD_RIGHT) {
      // Phase 3 double condition: current not occupied AND predicted not occupied
      if (cell.occupied || cell.predicted_occupied) {
        return false;
      }
    }
  }
  return true;
}

bool LocpController::PolygonOverlapsCell(
    const pnc::EmOccObstacle& obstacle,
    double cell_x_min, double cell_x_max,
    double cell_y_min, double cell_y_max) {
  if (obstacle.points().empty()) return false;

  // Compute polygon AABB
  double poly_x_min = std::numeric_limits<double>::max();
  double poly_x_max = -std::numeric_limits<double>::max();
  double poly_y_min = std::numeric_limits<double>::max();
  double poly_y_max = -std::numeric_limits<double>::max();

  for (const auto& pt : obstacle.points()) {
    poly_x_min = std::min(poly_x_min, pt.x());
    poly_x_max = std::max(poly_x_max, pt.x());
    poly_y_min = std::min(poly_y_min, pt.y());
    poly_y_max = std::max(poly_y_max, pt.y());
  }

  // AABB overlap test
  const bool x_overlap = poly_x_min < cell_x_max && poly_x_max > cell_x_min;
  const bool y_overlap = poly_y_min < cell_y_max && poly_y_max > cell_y_min;
  return x_overlap && y_overlap;
}

// Phase 2: Lead Funnel (from /pnc/ref_lines)
// Extract LEAD_VEHICLE type reference lines from planning to build
// drivable corridor when lane lines are unavailable.

void LocpController::UpdateLeadFunnel() {
  lead_funnel_.valid = false;

  if (!local_view_.reference_lines) {
    AINFO << "locp lead funnel: no reference_lines available";
    return;
  }

  const auto current_pose = pnc::TruckStateProvider::localize_pose();
  double ego_half_w = vehicle_width_ * 0.5;
  double lead_half_width = ego_half_w + 0.3;

  const double kLongitudinalMin = -10.0;  
  const double kLongitudinalMax = 15.0;   
  // Collect lead vehicle trajectory points from reference_lines
  std::vector<double> left_ys, right_ys;
  double max_left = -1e5, min_right = 1e5;
  double max_left_ey = 0, max_left_ex = 0;
  double min_right_ey = 0, min_right_ex = 0;

  for (const auto& ref_line : local_view_.reference_lines->reference_lines) {
    // Only use LEAD_VEHICLE type reference lines (planning is following lead vehicle)
    if (ref_line.type != ReferenceLine::kLEADVEHICLE) continue;

    for (const auto& pt : ref_line.reference_points) {
      double ex = pt.x();   
      double ey = pt.y();   
  
      if (ex < kLongitudinalMin || ex > kLongitudinalMax) continue;

      double left_candidate = ey + lead_half_width;
      double right_candidate = ey - lead_half_width;
      left_ys.push_back(left_candidate);
      right_ys.push_back(right_candidate);
      // // 
      // if (std::fabs(ey) > 0.5) {
      //   AINFO << "LeadFunnel point: ex=" << ex << " ey=" << ey
      //         << " left_cand=" << left_candidate
      //         << " right_cand=" << right_candidate;
      // }

      if (left_candidate > max_left) {
        max_left = left_candidate;
        max_left_ey = ey;
        max_left_ex = ex;
      }
      if (right_candidate < min_right) {
        min_right = right_candidate;
        min_right_ey = ey;
        min_right_ex = ex;
      }
    }
  }

  if (left_ys.empty()) {
    AINFO << "locp lead funnel: no LEAD_VEHICLE ref_lines found";
    return;
  }
  AINFO << "LeadFunnel result: max_left=" << max_left
        << " from ey=" << max_left_ey << " at ex=" << max_left_ex;
  AINFO << "LeadFunnel result: min_right=" << min_right
        << " from ey=" << min_right_ey << " at ex=" << min_right_ex;

  // Ensure ego is inside the funnel
  max_left = std::max(max_left, ego_half_w + 0.3);
  min_right = std::min(min_right, -ego_half_w - 0.3);

  // ---- Clamp to half-lane width ----
  // The lead vehicle reference line can be offset when the lead vehicle is
  // following a different trajectory (e.g. turning across lanes, or slight
  // lateral offset in platoon).  Without lane markings, the funnel would
  // incorrectly suggest an unrealistically wide corridor.  Clamp the lane
  // boundaries to a reasonable half-lane width so the system does not
  // believe there is extra evasion space on either side.
  constexpr double kMaxFunnelHalfLaneM = 1.8;
  max_left  = std::min(max_left, kMaxFunnelHalfLaneM);
  min_right = std::max(min_right, -kMaxFunnelHalfLaneM);
  AINFO << "LeadFunnel clamped: max_left=" << max_left
        << " min_right=" << min_right;

  // Ego lane boundaries = funnel from lead vehicle trail.
  // max_left and min_right already include 0.3m margin for ego.
  lead_funnel_.left_lane_boundary_m = max_left;
  lead_funnel_.right_lane_boundary_m = min_right;

  // OCC filter boundary: lane + 0.2 narrow margin
  constexpr double kOccFilterMargin = 0.2;
  lead_funnel_.left_boundary_m = max_left + kOccFilterMargin;
  lead_funnel_.right_boundary_m = min_right - kOccFilterMargin;

  // Virtualize left_left and right_right for grid (same pattern as ComputeDrivableCorridor):
  // left_left  = left_lane + 3.5
  // right_right = right_lane - 3.5
  constexpr double kVirtualLaneWidth = 3.5;
  lead_funnel_.left_left_m = max_left + kVirtualLaneWidth;
  lead_funnel_.right_right_m = min_right - kVirtualLaneWidth;

  lead_funnel_.valid = true;
  lead_funnel_.confidence = std::min(1.0,
      static_cast<double>(left_ys.size()) / 20.0);
  lead_funnel_.trail_count = 1;  // ref_lines from planning are already aggregated/denoised

  locp_lane_manager_.ComputeFunnelCorridor(lead_funnel_);

  AINFO << "locp lead funnel (ref_lines): applied to corridor, "
        << "left_bd=" << lead_funnel_.left_boundary_m
        << " left_lane=" << lead_funnel_.left_lane_boundary_m
        << " right_lane=" << lead_funnel_.right_lane_boundary_m
        << " right_bd=" << lead_funnel_.right_boundary_m
        << " left_left=" << lead_funnel_.left_left_m
        << " right_right=" << lead_funnel_.right_right_m
        << " confidence=" << lead_funnel_.confidence;
}

// Phase 3: Obstacle Prediction

void LocpController::EvaluateGridPrediction() {
  OccupancyGrid& grid = locp_lane_manager_.mutable_occupancy_grid();
  if (!grid.valid || grid.cells.empty()) return;

  // Reset predicted states
  for (auto& cell : grid.cells) {
    cell.predicted_occupied = false;
    cell.predicted_occupy_time_sec = 999.0;
  }

  if (!local_view_.prediction_obstacles) return;

  const auto current_pose = pnc::TruckStateProvider::localize_pose();
  double ego_x = current_pose.x;
  double ego_y = current_pose.y;
  double ego_heading = current_pose.heading;
  const double ego_speed_mps = std::fabs(pnc::TruckStateProvider::speed());
  const double ego_accel_mpss = local_view_.localization
      ? local_view_.localization->linear_acceleration().x()
      : 0.0;

  int pred_obstacle_count = 0;
  for (const auto& obs :
       local_view_.prediction_obstacles->prediction_obstacle()) {
    const int obs_id = obs.has_perception_obstacle()
        ? obs.perception_obstacle().id() : -1;
    
    if (obs.has_perception_obstacle()) {
      const auto& perc = obs.perception_obstacle();
      // if (obs_id == 5050) {
      //    AINFO << "[DEBUG_5050_T0] obs_id=" << obs_id
      //        << " pos=(" << perc.position().x() << ", " << perc.position().y() << ")"
      //        << " width=" << perc.width() << " length=" << perc.length();
      //  }
      const double hw = std::max(0.5, perc.width() * 0.5);
      const double hl = std::max(0.5, perc.length() * 0.5);
      ObstaclePredictedState t0_state;
      t0_state.relative_time_sec = 0.0;
      t0_state.x = perc.position().x();
      t0_state.y = perc.position().y();
      t0_state.half_width = hw;
      t0_state.half_length = hl;
      for (auto& cell : grid.cells) {
        if (cell.predicted_occupied) continue;
        if (ObstacleOverlapsCell(t0_state,
                                  cell.x_min, cell.x_max,
                                  cell.y_min, cell.y_max)) {
          cell.predicted_occupied = true;
          cell.predicted_occupy_time_sec = 0.0;
          AINFO << "locp grid prediction: cell " << static_cast<int>(cell.type)
                << " PREDICTED_OCCUPIED at t=0 by obs_id=" << obs_id
                << " (current position)"
                << " x=[" << cell.x_min << "," << cell.x_max << "]"
                << " y=[" << cell.y_min << "," << cell.y_max << "]";
          //break; checkout all cell 
        }
      }
    }

    auto states = obstacle_predictor_.Predict(obs, ego_x, ego_y, ego_heading);
    if (states.empty()) continue;
    ++pred_obstacle_count;

    for (auto& cell : grid.cells) {
      if (cell.predicted_occupied) continue;
      for (const auto& state : states) {
        if (state.relative_time_sec > obstacle_prediction_horizon_sec_)
          break;
        
        const double t = state.relative_time_sec;
        ObstaclePredictedState corrected_state = state;
        corrected_state.x -= ego_speed_mps * t + 0.5 * ego_accel_mpss * t * t;
        if (ObstacleOverlapsCell(corrected_state,
                                  cell.x_min, cell.x_max,
                                  cell.y_min, cell.y_max)) {
          cell.predicted_occupied = true;
          cell.predicted_occupy_time_sec = std::min(
              cell.predicted_occupy_time_sec, state.relative_time_sec);
          AINFO << "locp grid prediction: cell " << static_cast<int>(cell.type)
                << " PREDICTED_OCCUPIED by obs_id=" << obs_id
                << " at t=" << cell.predicted_occupy_time_sec << "s"
                << " x=[" << cell.x_min << "," << cell.x_max << "]"
                << " y=[" << cell.y_min << "," << cell.y_max << "]";
          break;
        }
      }
    }
  }

  AINFO << "locp grid prediction: evaluated " << pred_obstacle_count
        << " obstacles";
}

bool LocpController::ObstacleOverlapsCell(
    const ObstaclePredictedState& state,
    double cell_x_min, double cell_x_max,
    double cell_y_min, double cell_y_max) {
  // Simple AABB overlap test with obstacle bounding box
  double obs_x_min = state.x - state.half_length;
  double obs_x_max = state.x + state.half_length;
  double obs_y_min = state.y - state.half_width;
  double obs_y_max = state.y + state.half_width;

  const bool x_overlap = obs_x_min < cell_x_max && obs_x_max > cell_x_min;
  const bool y_overlap = obs_y_min < cell_y_max && obs_y_max > cell_y_min;
  // if (state.relative_time_sec == 0.0) {
  //   bool touches_right_cell = (obs_y_max > cell_y_min && obs_y_min < cell_y_max && cell_y_min < -1.0);
  //   if (touches_right_cell) {
  //     AINFO << "[DEBUG_Overlap] obs_box: y[" << obs_y_min << "," << obs_y_max << "]"
  //           << " | cell_y[" << cell_y_min << "," << cell_y_max << "]"
  //           << " | y_overlap=" << y_overlap
  //           << " | half_width=" << state.half_width
  //           << " | center_y=" << state.y;
  //   }
  // }
  return x_overlap && y_overlap;
}

}  // namespace safety
}  // namespace deepway
