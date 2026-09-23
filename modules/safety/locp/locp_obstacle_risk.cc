/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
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
// Stage 3: Detect obstacles via 5-circle near-field, LTCP targets, prediction
// polygons, occupancy-grid marking and grid prediction.
// =============================================================================

void LocpController::DetectObstacles(const LocpSensorData& sensor,
                                     LocpObstacleResult& obstacles,
                                     pnc::SafetyOutput* safety) {
  const double kEgoSpeed = sensor.speed_mps;
  const double ego_accel_mpss = sensor.accel_mpss;
  const double lead_vehicle_distance_m = sensor.lead_vehicle_distance_m;

  std::vector<EgoEnvelopeOccPolygon> envelope_candidate_polygons;

  // ---- Build separate OCC and LTCP obstacle lists ----
  // OCC targets come from occupancy grid perception.
  // LTCP targets come from safety_related_obstacles indices 8-15.
  // All go through the same 5-circle + envelope pipeline, but:
  //   - warn targets use indices {9,11,13,15} → risk capped at ATTENTION (alarm only)
  //   - brake targets use indices {9,11,13,15} → can trigger ACTIVE (steering)
  // Note: warn and brake currently use the same index set. The distinction is
  // in how the resulting risk is applied (warn is capped at ATTENTION).
  pnc::EmOccObstacles occ_obstacles;
  pnc::EmOccObstacles ltcp_warn_obstacles;
  pnc::EmOccObstacles ltcp_brake_obstacles;

  if (occ_detection_enabled_) {
    auto occ_obstacles_raw = local_view_.occ_obstacles->occ_obstacles();
    for (const auto& obs : occ_obstacles_raw) {
      *occ_obstacles.add_occ_obstacles() = obs;
    }
  }

  // Helper to populate an EmOccObstacles list from a set of LTCP indices.
  auto populate_ltcp = [&](pnc::EmOccObstacles* dst,
                           const std::vector<int>& indices) {
    if (!front_ltcp_trigger_enabled_ || !local_view_.safety_related_obstacles) {
      return;
    }
    const auto& sro = *local_view_.safety_related_obstacles;
    for (int idx : indices) {
      if (idx < 0 || idx >= sro.perception_obstacle_size()) continue;
      const auto& perc = sro.perception_obstacle(idx);
      if (perc.id() == 0) continue;

      if (perc.type() != pnc::PerceptionObstacle::VEHICLE) {
        continue;
      }

      auto* occ = dst->add_occ_obstacles();
      occ->set_id(perc.id());
      for (const auto& pt : perc.polygon_point()) {
        auto* point = occ->add_points();
        point->set_x(pt.x());
        point->set_y(pt.y());
      }
      if (perc.has_velocity()) *occ->mutable_velocity() = perc.velocity();
      if (perc.has_acceleration()) *occ->mutable_acceleration() = perc.acceleration();
      occ->set_type(perc.type());
      occ->set_sub_type(perc.sub_type());
      occ->set_tracking_time(0.0);
    }
  };

  populate_ltcp(&ltcp_warn_obstacles, {9, 11, 13, 15}); // used control targets
  populate_ltcp(&ltcp_brake_obstacles, {9, 11, 13, 15});

  // ---- 5-circle near-field: OCC targets ----
  ProcessOccObstacles(kEgoSpeed, lead_vehicle_distance_m,
                      occ_obstacles.occ_obstacles(),
                      &envelope_candidate_polygons,
                      /*add_envelope_polygons=*/true,
                      &left_occ_lat_distance_, &left_occ_lon_distance_,
                      &right_occ_lat_distance_, &right_occ_lon_distance_,
                      /*skip_road_filter=*/false);

  // ---- Trailer Rear 5-circle model (when tractor-trailer is aligned) ----
  // Check if tractor-trailer articulation angle is within alignment threshold
  // Get articulation angle from trailer detection (perception).
  // Topic: /perception/em/inner/lidar_trailer_detection
  double articulation_angle_deg = 0.0;
  double articulation_angle_rad = 0.0;
  if (local_view_.trailer_detection &&
      local_view_.trailer_detection->valid() &&
      local_view_.trailer_detection->has_theta()) {
    constexpr double kRadToDeg = 180.0 / M_PI;
    articulation_angle_rad = local_view_.trailer_detection->theta();
    articulation_angle_deg =
        std::fabs(articulation_angle_rad) * kRadToDeg;
    AINFO << "Trailer articulation angle: rad=" << articulation_angle_rad
          << ", deg=" << articulation_angle_deg;
  }

  // Only run trailer rear 5-circle model when:
  //   1. The config flag is enabled (calibration kill switch)
  //   2. The vehicle physically has a trailer attached (reported by chassis)
  //   3. The articulation angle is within the alignment threshold.
  const bool trailer_physically_present = pnc::TruckStateProvider::is_trailer_jointed();
  if (!trailer_rear_circle_enabled_ || !trailer_physically_present) {
    AINFO << "Trailer rear 5-circle disabled or no trailer jointed, skipping";
    trailer_risk_available_ = false;
  } else if (IsTractorTrailerAligned(articulation_angle_deg)) {
    AINFO << "Tractor-trailer aligned (angle=" << articulation_angle_deg
          << " deg), enabling trailer rear 5-circle model";

    ProcessTrailerRearObstacles(
        kEgoSpeed, ltcp_brake_obstacles.occ_obstacles(),
        &envelope_candidate_polygons,
        /*add_envelope_polygons=*/true,
        &trailer_left_lat_distance_, &trailer_left_lon_distance_,
        &trailer_right_lat_distance_, &trailer_right_lon_distance_);
        trailer_risk_available_ = true;

    // Merge trailer rear risk with tractor 5-circle risk so that the
    // dominant (closest) lateral/longitudinal distance is used for the
    // near-field risk assessment.
    double merged_left_lat = 10.0;
    double merged_left_lon = 25.0;
    double merged_right_lat = -10.0;
    double merged_right_lon = 25.0;
    MergeTrailerRiskWithTractor(
        left_occ_lat_distance_, left_occ_lon_distance_,
        right_occ_lat_distance_, right_occ_lon_distance_,
        trailer_left_lat_distance_, trailer_left_lon_distance_,
        trailer_right_lat_distance_, trailer_right_lon_distance_,
        &merged_left_lat, &merged_left_lon, &merged_right_lat,
        &merged_right_lon);
    left_occ_lat_distance_ = merged_left_lat;
    left_occ_lon_distance_ = merged_left_lon;
    right_occ_lat_distance_ = merged_right_lat;
    right_occ_lon_distance_ = merged_right_lon;
    AINFO << "Merged risk after trailer: left_occ_lat="
          << left_occ_lat_distance_
          << ", right_occ_lat=" << right_occ_lat_distance_;
  } else {
    AINFO << "Tractor-trailer NOT aligned (angle=" << articulation_angle_deg
          << " deg > threshold=" << trailer_alignment_threshold_deg_
          << "), skipping trailer rear model";
    trailer_risk_available_ = false;
  }

  // ---- 5-circle near-field: LTCP warn targets (alarm only, 5-1)
  ProcessOccObstacles(kEgoSpeed, lead_vehicle_distance_m,
                      ltcp_warn_obstacles.occ_obstacles(),
                      &envelope_candidate_polygons,
                      /*add_envelope_polygons=*/false,
                      &ltcp_warn_left_lat_distance_, &ltcp_warn_left_lon_distance_,
                      &ltcp_warn_right_lat_distance_, &ltcp_warn_right_lon_distance_,
                      /*skip_road_filter=*/true);

  // ---- 5-circle near-field: LTCP brake targets (steering avoidance, 5-2) ----
  ProcessOccObstacles(kEgoSpeed, lead_vehicle_distance_m,
                      ltcp_brake_obstacles.occ_obstacles(),
                      &envelope_candidate_polygons,
                      /*add_envelope_polygons=*/true,
                      &ltcp_brake_left_lat_distance_, &ltcp_brake_left_lon_distance_,
                      &ltcp_brake_right_lat_distance_, &ltcp_brake_right_lon_distance_,
                      /*skip_road_filter=*/true);

  // ---- LTCP brake target envelope collision detection (forward targets 9, 11) ----
  // Only forward LTCP targets (9=left, 11=right) participate in envelope
  // collision triggering LOCP steering intervention.  Rear targets (13, 15)
  // are excluded because steering to avoid a rear-approaching threat is
  // counterproductive — braking is more appropriate for rear scenarios.
  if (ltcp_envelope_collision_enabled_ && front_ltcp_trigger_enabled_
      && local_view_.safety_related_obstacles && local_view_.prediction_obstacles) {
    const auto& sro = *local_view_.safety_related_obstacles;
    std::vector<int> ltcp_target_ids;
    for (int ltcp_idx : {9, 11}) {
      if (ltcp_idx >= 0 && ltcp_idx < sro.perception_obstacle_size()) {
        const auto& perc = sro.perception_obstacle(ltcp_idx);
        if (perc.id() == 0) continue;
        ltcp_target_ids.push_back(perc.id());
      }
    }
    if (!ltcp_target_ids.empty()) {
      const double ego_half_w = vehicle_width_ * 0.5;
      int ltcp_added_count = 0;
      for (int target_id : ltcp_target_ids) {
        // Match target_id to prediction_obstacles
        const pnc::PredictionObstacle* target_pred = nullptr;
        for (const auto& po : local_view_.prediction_obstacles->prediction_obstacle()) {
          if (po.has_perception_obstacle() && po.perception_obstacle().id() == target_id) {
            target_pred = &po;
            break;
          }
        }
        if (!target_pred || target_pred->prediction_trajectory_size() == 0) continue;

        // Obstacle dimensions from perception_obstacle
        const auto& perc = target_pred->perception_obstacle();
        const double half_length = std::max(0.5, perc.length() * 0.5);
        const double half_width  = std::max(0.5, perc.width()  * 0.5);
        const double obs_cur_y   = perc.position().y();

        // ---- Intrusion filter: current lateral overlap > threshold ----
        const double overlap = std::min(ego_half_w, obs_cur_y + half_width)
                             - std::max(-ego_half_w, obs_cur_y - half_width);
        if (overlap > intrusion_threshold_m_) {
          AINFO << "locp ltcp envelope: intrusion filter skipped target id="
                << target_id << " overlap=" << overlap
                << "m > threshold=" << intrusion_threshold_m_ << "m";
          continue;
        }

        // Build predicted polygons from EM highest-probability trajectory
        const auto& traj =
            target_pred->prediction_trajectory(0).trajectory();
        int added_for_target = 0;
        for (int j = 0; j < traj.trajectory_point_size(); ++j) {
          const auto& tp = traj.trajectory_point(j);
          if (tp.relative_time() > ltcp_envelope_collision_horizon_sec_) break;
          if (tp.relative_time() <= 0.0) continue;  // t>0 only
          EgoEnvelopeOccPolygon pred_polygon;
          pred_polygon.relative_time_sec = tp.relative_time();
          pred_polygon.original_index = -1;
          const double cos_h = std::cos(tp.path_point().theta());
          const double sin_h = std::sin(tp.path_point().theta());
          const double hl = half_length;
          const double hw = half_width;
          pred_polygon.points = {
              pnc::Vec2d(tp.path_point().x() + hl * cos_h - hw * sin_h,
                         tp.path_point().y() + hl * sin_h + hw * cos_h),
              pnc::Vec2d(tp.path_point().x() + hl * cos_h + hw * sin_h,
                         tp.path_point().y() + hl * sin_h - hw * cos_h),
              pnc::Vec2d(tp.path_point().x() - hl * cos_h + hw * sin_h,
                         tp.path_point().y() - hl * sin_h - hw * cos_h),
              pnc::Vec2d(tp.path_point().x() - hl * cos_h - hw * sin_h,
                         tp.path_point().y() - hl * sin_h + hw * cos_h),
          };
          envelope_candidate_polygons.push_back(std::move(pred_polygon));
          ++added_for_target;
        }
        ltcp_added_count += added_for_target;
        AINFO << "locp ltcp envelope: added " << added_for_target
              << " predicted polygons for target id=" << target_id;
      }
      AINFO << "locp ltcp envelope: total added " << ltcp_added_count
            << " polygons from " << ltcp_target_ids.size() << " targets";
    }
  }

  // ---- Phase 1: Mark occupancy grid cells ----
  if (occupancy_grid_enabled_ && occ_detection_enabled_) {
    MarkOccupiedCells(occ_obstacles.occ_obstacles());
  }
  
  // ---- Phase 3: Obstacle prediction for grid cells ----
  if (occupancy_grid_enabled_ && obstacle_prediction_enabled_) {
    EvaluateGridPrediction();
  }

  AINFO << "occ summary: left(lat=" << left_occ_lat_distance_
         << ", lon=" << left_occ_lon_distance_ << ") right(lat="
         << right_occ_lat_distance_ << ", lon=" << right_occ_lon_distance_
         << ")";
  AINFO << "ltcp warn summary: left(lat=" << ltcp_warn_left_lat_distance_
         << ", lon=" << ltcp_warn_left_lon_distance_ << ") right(lat="
         << ltcp_warn_right_lat_distance_ << ", lon=" << ltcp_warn_right_lon_distance_
         << ")";
  AINFO << "ltcp brake summary: left(lat=" << ltcp_brake_left_lat_distance_
         << ", lon=" << ltcp_brake_left_lon_distance_ << ") right(lat="
         << ltcp_brake_right_lat_distance_ << ", lon=" << ltcp_brake_right_lon_distance_
         << ")";

  obstacles.candidate_polygons = std::move(envelope_candidate_polygons);
  obstacles.ltcp_brake_obstacles = std::move(ltcp_brake_obstacles);
}

// =============================================================================
// Stage 4: Assess risk from obstacle clearances, envelope collision, LTCP
// overrides and planner-trajectory collision injection.
// =============================================================================

void LocpController::AssessRisk(const LocpSensorData& sensor,
                                const LocpObstacleResult& obstacles,
                                LocpRiskAssessment& risk,
                                pnc::SafetyOutput* safety) {
  const double curvature_speed_mps = sensor.speed_mps;
  const double ego_yaw_rate = sensor.yaw_rate_rad_per_s;

  const auto& envelope_candidate_polygons = obstacles.candidate_polygons;
  const auto& ltcp_brake_obstacles = obstacles.ltcp_brake_obstacles;

  double ego_speed = pnc::TruckStateProvider::speed();
  AINFO << "ego_speed_mps: " << ego_speed;
  
  int ltcp_selected_obs_id = 0; 

  input_.risk = safety::RiskLevel::NONE;
  input_.v_kph = ego_speed * 3.6;
  input_.turn_signal = false;
  input_.brake_pedal = false;
  input_.lane_boundary_valid = true;
  input_.system_health = true;
  input_.lat_ttc = 5.0;
  input_.right_lat_ttc = 5.0;
  input_.right_lat_dist = right_occ_lat_distance_;
  input_.triggered_by_trajectory_collision = false;

  const auto evaluate_lat_risk = [this](double lateral_clearance) {
    if (lateral_clearance < config_.immient_lat_dis()) {
      AINFO << "lateral_clearance=" << lateral_clearance
             << " < imminent_lat_dis=" << config_.immient_lat_dis();
      return safety::RiskLevel::IMMINENT;
    }
    if (lateral_clearance < config_.attention_lat_dis()) {
      AINFO << "lateral_clearance=" << lateral_clearance
             << " < attention_lat_dis=" << config_.attention_lat_dis();
      return safety::RiskLevel::ATTENTION;
    }
    return safety::RiskLevel::NONE;
  };

  EgoEnvelopeCollisionResult envelope_collision;
  if (ego_envelope_collision_enabled_ &&
      !envelope_candidate_polygons.empty() &&
      debug_data_.curvature_output.Valid()) {
    EgoMotionPredictionInput prediction_input;
    prediction_input.speed_mps = curvature_speed_mps;
    prediction_input.yaw_rate_rad_per_s = ego_yaw_rate;
    prediction_input.curvature_1pm =
        debug_data_.curvature_output.curvature_1pm;
    prediction_input.curvature_rate_1pmps =
        debug_data_.curvature_output.curvature_rate_1pmps;
    std::vector<EgoPredictedState> predicted_states;
    if (ltcp_envelope_collision_enabled_ &&
        local_view_.adc_trajectory &&
        local_view_.adc_trajectory->trajectory_point_size() > 0) {
      // Mode A: Use planning trajectory for ego states (t>0 up to horizon)
      for (const auto& tp : local_view_.adc_trajectory->trajectory_point()) {
        if (tp.relative_time() > ltcp_envelope_collision_horizon_sec_) break;
        EgoPredictedState state;
        state.relative_time_sec = tp.relative_time();
        state.rear_axle_x = tp.path_point().x();
        state.rear_axle_y = tp.path_point().y();
        state.heading_rad = tp.path_point().has_theta()
                                ? tp.path_point().theta() : 0.0;
        state.yaw_rate_rad_per_s = 0.0;
        state.curvature_1pm = 0.0;
        predicted_states.push_back(std::move(state));
      }
      AINFO << "locp ltcp envelope: using planning trajectory for ego ("
            << predicted_states.size() << " states, horizon "
            << ltcp_envelope_collision_horizon_sec_ << "s)";
    } else {
      // Mode B / fallback: Use EgoMotionPredictor (kinematic model)
      predicted_states = ego_motion_predictor_.Predict(prediction_input);
    }
    envelope_collision = ego_envelope_collision_checker_.Check(
        predicted_states, envelope_candidate_polygons);
  }

  // ---- Envelope collision debounce (3-frame holdover on target loss) ----
  // When LTCP envelope collision is detected, store the result.  If the
  // collision disappears (e.g. prediction tracking glitch), hold the last
  // collision for kHoldFrames frames to prevent abrupt lat_dist / risk
  // revert that would flip intervention_direction and potentially release
  // steering while the obstacle is still present.
  if (envelope_collision.collision &&
      envelope_collision.ttc_sec <= collision_ttc_threshold_sec_) {
    envelope_collision_debounce_.Store(envelope_collision);
  } else if (envelope_collision_debounce_.active()) {
    AINFO << "locp envelope collision debounce: holding collision for "
          << envelope_collision_debounce_.hold_count << " more frames"
          << " (collision_x=" << envelope_collision_debounce_.stable.collision_x
          << " collision_y=" << envelope_collision_debounce_.stable.collision_y
          << " ttc_sec=" << envelope_collision_debounce_.stable.ttc_sec
          << " side="
          << static_cast<int>(envelope_collision_debounce_.stable.side)
          << ")";
    envelope_collision_debounce_.Apply(envelope_collision);
    envelope_collision_debounce_.Decay();
  }

  if (envelope_collision.collision &&
      envelope_collision.ttc_sec <= collision_ttc_threshold_sec_) {
    const bool collision_on_left =
        envelope_collision.side == CollisionSide::kLeft;
    const double minimum_signed_lateral_distance =
        vehicle_width_ * 0.5 + 0.01;
    const double collision_lateral_magnitude =
        std::max(std::fabs(envelope_collision
                               .collision_lateral_distance_to_trajectory_m),
                 minimum_signed_lateral_distance);
    input_.risk = safety::RiskLevel::IMMINENT;
    input_.lat_dist =
        collision_on_left ? collision_lateral_magnitude
                          : -collision_lateral_magnitude;
    input_.lat_ttc = envelope_collision.ttc_sec;
    input_.right_lat_ttc =
        collision_on_left ? no_collision_ttc_sec_
                          : envelope_collision.ttc_sec;
    input_.triggered_by_trajectory_collision = true;
    debug_data_.target_obstacle_x = envelope_collision.collision_x;
    debug_data_.target_obstacle_y = envelope_collision.collision_y;
    debug_data_.lat_dist = input_.lat_dist;
    debug_data_.predicted_ttc_sec = envelope_collision.ttc_sec;

    if (trajectory_generated_) {
      const double now_ms = pnc::Time::NowInMilliSeconds();
      const double traj_elapsed_ms = now_ms - exe_start_time_;
      const double traj_return_gate_ms = std::min(
          0.25 * 1.2 * 1000.0,  // ~300ms, was 0.25 * old TrajectoryPlanner::GetDuration()
          200.0);
      
      const double intervention_dir = output_.intervention_direction;
      const bool collision_on_obstacle_side =
          (collision_on_left && intervention_dir < -1e-6) ||
          (!collision_on_left && intervention_dir > 1e-6);
      const bool is_false_positive =
          collision_on_obstacle_side &&
          envelope_collision.ttc_sec < 0.05;

      if (traj_elapsed_ms > traj_return_gate_ms && !is_false_positive) {
        AWARN << "locp trajectory collision detected at ttc_sec="
              << envelope_collision.ttc_sec
              << " side=" << static_cast<int>(envelope_collision.side)
              << " collision_x=" << envelope_collision.collision_x
              << " collision_y=" << envelope_collision.collision_y
              << "; forcing trajectory re-planning "
                 "(trajectory_generated_ reset to false, "
                 "traj_elapsed_ms=" << traj_elapsed_ms << ")"
              << " traj_return_gate_ms=" << traj_return_gate_ms;
        trajectory_generated_ = false;
      } else if (is_false_positive) {
        AINFO << "locp trajectory collision is false positive"
              << " (collision on obstacle side at ttc≈0,"
              << " vehicle is already moving away):"
              << " skipping re-planning,"
              << " traj_elapsed_ms=" << traj_elapsed_ms
              << " collision_on_obstacle_side=" << collision_on_obstacle_side
              << " intervention_dir=" << intervention_dir;
      }
    }

    // Inject envelope collision info into OCC, LTCP warn, and LTCP brake
    // lat distances so that the clearance-based risk assessment can see them.
    // Must happen before input_.right_lat_dist uses right_occ_lat_distance_.
    const double collision_y = envelope_collision.collision_y;
    const double collision_x = envelope_collision.collision_x;
    if (collision_on_left) {
      if (std::isfinite(collision_y) && collision_y < left_occ_lat_distance_) {
        left_occ_lat_distance_ = collision_y;
        left_occ_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y < ltcp_warn_left_lat_distance_) {
        ltcp_warn_left_lat_distance_ = collision_y;
        ltcp_warn_left_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y < ltcp_brake_left_lat_distance_) {
        ltcp_brake_left_lat_distance_ = collision_y;
        ltcp_brake_left_lon_distance_ = collision_x;
      }
    } else {
      if (std::isfinite(collision_y) && collision_y > right_occ_lat_distance_) {
        right_occ_lat_distance_ = collision_y;
        right_occ_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y > ltcp_warn_right_lat_distance_) {
        ltcp_warn_right_lat_distance_ = collision_y;
        ltcp_warn_right_lon_distance_ = collision_x;
      }
      if (std::isfinite(collision_y) && collision_y > ltcp_brake_right_lat_distance_) {
        ltcp_brake_right_lat_distance_ = collision_y;
        ltcp_brake_right_lon_distance_ = collision_x;
      }
    }

    // Now set right_lat_dist using the injected value.
    input_.right_lat_dist =
        collision_on_left ? right_occ_lat_distance_ : input_.lat_dist;
  }
  AINFO << "locp envelope collision: enabled="
        << ego_envelope_collision_enabled_
        << " candidate_polygons=" << envelope_candidate_polygons.size()
        << " collision=" << envelope_collision.collision
        << " ttc_sec=" << debug_data_.predicted_ttc_sec
        << " side=" << static_cast<int>(envelope_collision.side)
        << " polygon_index="
        << envelope_collision.collision_polygon_index
        << " collision_x=" << envelope_collision.collision_x
        << " collision_y=" << envelope_collision.collision_y
        << " collision_lateral_distance_to_trajectory_m="
        << envelope_collision.collision_lateral_distance_to_trajectory_m
        << " triggered_by_trajectory_collision="
        << input_.triggered_by_trajectory_collision
        << " minimum_clearance_m="
        << envelope_collision.minimum_clearance_m;

  const double left_lateral_clearance =
      left_occ_lat_distance_ - vehicle_width_ / 2.0;
  const double right_lateral_clearance =
      -right_occ_lat_distance_ - vehicle_width_ / 2.0;

  const auto left_raw_risk = evaluate_lat_risk(left_lateral_clearance);
  const auto right_raw_risk = evaluate_lat_risk(right_lateral_clearance);
  auto left_risk = UpdateSideRisk(left_raw_risk, &left_risk_filter_);
  auto right_risk = UpdateSideRisk(right_raw_risk, &right_risk_filter_);

  bool dominant_left_side = false;
  if (left_risk != right_risk) {
    dominant_left_side = left_risk > right_risk;
  } else {
    dominant_left_side = left_lateral_clearance <= right_lateral_clearance;
  }

  // Keep obstacle position and intervention direction aligned with the
  // debounced side risk - but only when envelope collision did NOT already
  // set these from a trajectory-based prediction (which is more accurate).
  const bool envelope_already_set_risk =
      envelope_collision.collision &&
      envelope_collision.ttc_sec <= collision_ttc_threshold_sec_;
  if (!envelope_already_set_risk) {
    if (left_raw_risk == safety::RiskLevel::NONE &&
        right_raw_risk == safety::RiskLevel::NONE) {
      input_.lat_dist = 0.0;
    } else {
      input_.lat_dist = dominant_left_side ? left_occ_lat_distance_
                                           : right_occ_lat_distance_;
    }
    if (left_risk == safety::RiskLevel::IMMINENT &&
        right_risk == safety::RiskLevel::IMMINENT) {
      input_.risk = safety::RiskLevel::ATTENTION;
      AWARN << "bilateral imminent lateral risk detected after debounce; "
               "downgrading controller input to ATTENTION";
    } else {
      input_.risk = (left_risk > right_risk) ? left_risk : right_risk;
    }
  }
  input_.ego_half_width_m = vehicle_width_ * 0.5;

  AINFO << "locp lateral summary: ego_speed_kph=" << input_.v_kph
        << " left_clearance=" << left_lateral_clearance
        << " right_clearance=" << right_lateral_clearance
        << " dominant_side=" << (dominant_left_side ? "left" : "right")
        << " lat_dist_to_obstacle=" << input_.lat_dist
        << " left_risk=" << RiskLevelName(left_risk)
        << " right_risk=" << RiskLevelName(right_risk)
        << " input_risk=" << RiskLevelName(input_.risk);

  AINFO << " left_pending=" << RiskLevelName(left_risk_filter_.pending)
        << " left_count=" << left_risk_filter_.count
        << " left_raw_risk=" << RiskLevelName(left_raw_risk)
        << " right_raw_risk=" << RiskLevelName(right_raw_risk)
        << " right_pending=" << RiskLevelName(right_risk_filter_.pending)
        << " right_count=" << right_risk_filter_.count;

  // ---- LTCP distance debounce (3-frame holdover on target loss) ----
  ltcp_warn_distance_debounce_.ApplyDecay(
      ltcp_warn_left_lat_distance_, ltcp_warn_left_lon_distance_,
      ltcp_warn_right_lat_distance_, ltcp_warn_right_lon_distance_);
  ltcp_brake_distance_debounce_.ApplyDecay(
      ltcp_brake_left_lat_distance_, ltcp_brake_left_lon_distance_,
      ltcp_brake_right_lat_distance_, ltcp_brake_right_lon_distance_);

  // ---- LTCP warn risk assessment (alarm only, 5-1) ----
  // Uses LTCP warn targets [8,10,12,14] via 5-circle + envelope.
  // These can override input_ into the state machine, but are capped at
  // ATTENTION so they can trigger WARNING but never ACTIVE (steering).
  const double ltcp_warn_left_clearance =
      ltcp_warn_left_lat_distance_ - vehicle_width_ / 2.0;
  const double ltcp_warn_right_clearance =
      -ltcp_warn_right_lat_distance_ - vehicle_width_ / 2.0;
  const auto ltcp_warn_left_raw_risk = evaluate_lat_risk(ltcp_warn_left_clearance);
  const auto ltcp_warn_right_raw_risk = evaluate_lat_risk(ltcp_warn_right_clearance);
  const auto ltcp_warn_risk = (ltcp_warn_left_raw_risk > ltcp_warn_right_raw_risk)
                                  ? ltcp_warn_left_raw_risk
                                  : ltcp_warn_right_raw_risk;
  const bool ltcp_warn_dominant_left =
      (ltcp_warn_left_raw_risk > ltcp_warn_right_raw_risk)
          ? true
          : (ltcp_warn_left_raw_risk < ltcp_warn_right_raw_risk)
                ? false
                : (ltcp_warn_left_clearance <= ltcp_warn_right_clearance);

  AINFO << "ltcp warn summary: left_clearance=" << ltcp_warn_left_clearance
        << " right_clearance=" << ltcp_warn_right_clearance
        << " left_risk=" << RiskLevelName(ltcp_warn_left_raw_risk)
        << " right_risk=" << RiskLevelName(ltcp_warn_right_raw_risk)
        << " overall_risk=" << RiskLevelName(ltcp_warn_risk)
        << " (capped at ATTENTION, no steering)";

  // ---- LTCP brake risk assessment (steering avoidance, 5-2) ----
  // Uses LTCP brake targets [9,11,13,15] via 5-circle + envelope.
  // These CAN override input_ and trigger the state machine into ACTIVE.
  const double ltcp_brake_left_clearance =
      ltcp_brake_left_lat_distance_ - vehicle_width_ / 2.0;
  const double ltcp_brake_right_clearance =
      -ltcp_brake_right_lat_distance_ - vehicle_width_ / 2.0;
  const auto ltcp_brake_left_raw_risk = evaluate_lat_risk(ltcp_brake_left_clearance);
  const auto ltcp_brake_right_raw_risk = evaluate_lat_risk(ltcp_brake_right_clearance);
  const auto ltcp_brake_risk = (ltcp_brake_left_raw_risk > ltcp_brake_right_raw_risk)
                                   ? ltcp_brake_left_raw_risk
                                   : ltcp_brake_right_raw_risk;

  // LTCP brake dominant side: based on LTCP brake distances, not OCC.
  const bool ltcp_brake_dominant_left =
      (ltcp_brake_left_raw_risk > ltcp_brake_right_raw_risk)
          ? true
          : (ltcp_brake_left_raw_risk < ltcp_brake_right_raw_risk)
                ? false
                : (ltcp_brake_left_clearance <= ltcp_brake_right_clearance);

  AINFO << "ltcp brake summary: left_clearance=" << ltcp_brake_left_clearance
        << " right_clearance=" << ltcp_brake_right_clearance
        << " left_risk=" << RiskLevelName(ltcp_brake_left_raw_risk)
        << " right_risk=" << RiskLevelName(ltcp_brake_right_raw_risk)
        << " overall_risk=" << RiskLevelName(ltcp_brake_risk)
        << " (can trigger steering)";

  // ---- LTCP override: feed into state machine ----
  // Priority: brake > warn > OCC.
  bool ltcp_brake_triggered = false;
  bool ltcp_warn_triggered = false;
  
  if (front_ltcp_trigger_enabled_) {
    if (ltcp_brake_risk > input_.risk) {
      ltcp_brake_triggered = true;
      input_.risk = ltcp_brake_risk;
      input_.lat_dist = ltcp_brake_dominant_left ? ltcp_brake_left_lat_distance_
                                                 : ltcp_brake_right_lat_distance_;
      dominant_left_side = ltcp_brake_dominant_left;
      AINFO << "locp ltcp brake override: risk=" << RiskLevelName(ltcp_brake_risk)
            << " lat_dist=" << input_.lat_dist
            << " dominant_side=" << (ltcp_brake_dominant_left ? "left" : "right");
            //
      if (ltcp_brake_dominant_left) {
          // 
          for (const auto& obs : ltcp_brake_obstacles.occ_obstacles()) {
              if (obs.id() > 0 && obs.points_size() > 0 && obs.points(0).y() > 0) {
                  ltcp_selected_obs_id = obs.id();
                  break;
              }
          }
      } else {
          for (const auto& obs : ltcp_brake_obstacles.occ_obstacles()) {
              if (obs.id() > 0 && obs.points_size() > 0 && obs.points(0).y() < 0) {
                  ltcp_selected_obs_id = obs.id();
                  break;
              }
          }
      }
      AINFO << "ltcp_selected_obs_id after brake assignment = " << ltcp_selected_obs_id;
    } else if (ltcp_warn_risk > input_.risk) {
      // Warn targets can participate in the state machine but are capped at
      // ATTENTION, so the state machine will transition to WARNING at most
      // (never ACTIVE, which requires IMMINENT).
      // Also require vehicle speed to be within the LTCP operating window
      // (same range as steering: locp_steering_min/max_vehicle_speed).
      const auto capped_warn_risk =
          (ltcp_warn_risk >= safety::RiskLevel::IMMINENT)
              ? safety::RiskLevel::ATTENTION
              : ltcp_warn_risk;
      if (capped_warn_risk > input_.risk &&
          CheckLtcpWarnEnabled(input_.v_kph)) {
        ltcp_warn_triggered = true;
        input_.risk = capped_warn_risk;
        input_.lat_dist = ltcp_warn_dominant_left ? ltcp_warn_left_lat_distance_
                                                  : ltcp_warn_right_lat_distance_;
        dominant_left_side = ltcp_warn_dominant_left;
        AINFO << "locp ltcp warn override: raw_risk=" << RiskLevelName(ltcp_warn_risk)
              << " capped_risk=" << RiskLevelName(capped_warn_risk)
              << " lat_dist=" << input_.lat_dist
              << " dominant_side=" << (ltcp_warn_dominant_left ? "left" : "right");
      }
    } else {
        // 
        const double kDefaultLat = 10.0;
        const double kTolerance = 0.1;
        bool has_left_threat = (std::fabs(ltcp_brake_left_lat_distance_ - kDefaultLat) > kTolerance);
        bool has_right_threat = (std::fabs(ltcp_brake_right_lat_distance_ + kDefaultLat) > kTolerance);

        if (has_left_threat || has_right_threat) {
            double old_lat_dist = input_.lat_dist;
            bool old_dominant_left = dominant_left_side;

            if (has_left_threat && has_right_threat) {
                if (std::fabs(ltcp_brake_left_lat_distance_) < std::fabs(ltcp_brake_right_lat_distance_)) {
                    input_.lat_dist = ltcp_brake_left_lat_distance_;
                    dominant_left_side = true;
                } else {
                    input_.lat_dist = ltcp_brake_right_lat_distance_;
                    dominant_left_side = false;
                }
            } else if (has_left_threat) {
                input_.lat_dist = ltcp_brake_left_lat_distance_;
                dominant_left_side = true;
            } else {
                input_.lat_dist = ltcp_brake_right_lat_distance_;
                dominant_left_side = false;
            }

            double predicted_direction = (input_.lat_dist < 0) ? 1.0 : -1.0;
            bool new_dir_left = (predicted_direction > 0);
            bool can_evade = new_dir_left ? CanEvadeLeft() : CanEvadeRight();

            if (!can_evade) {
                input_.lat_dist = old_lat_dist;
                dominant_left_side = old_dominant_left;
                AINFO << "Five-circle threat direction (" << (new_dir_left ? "left" : "right")
                      << ") blocked by occupancy grid, keeping previous lat_dist=" << old_lat_dist;
            } else {
                if (last_state_ == LocpState::ACTIVE || last_state_ == LocpState::ASSIST_READY) {
                    if (input_.risk < RiskLevel::ATTENTION) {
                        input_.risk = RiskLevel::ATTENTION;
                    }
                }
                AINFO << "LTCP risk dropped but five-circle still detects threat, "
                      << "using lat_dist=" << input_.lat_dist
                      << " dominant_side=" << (dominant_left_side ? "left" : "right");
            }
        }
    }
  }
  // Populate debug obstacle position from the actual trigger source.
  // envelope_already_set_risk: debug_data_ already set by envelope collision.
  if (!envelope_already_set_risk) {
    if (ltcp_brake_triggered && local_view_.safety_related_obstacles) {
      // LTCP brake: use perception_obstacle.position() directly (same as ltcp_manager dominant_x/y).
      const int idx = dominant_left_side ? 9 : 11;  // front-left-brake : front-right-brake
      const auto& sro = *local_view_.safety_related_obstacles;
      if (idx >= 0 && idx < sro.perception_obstacle_size()) {
        const auto& perc = sro.perception_obstacle(idx);
        debug_data_.target_obstacle_x = perc.position().x();
        debug_data_.target_obstacle_y = perc.position().y();
      }
    } else if (ltcp_warn_triggered && local_view_.safety_related_obstacles) {
      // LTCP warn: use perception_obstacle.position() directly.
      // Note: warn data is actually populated from indices {9,11,13,15} (same as brake),
      const int idx = dominant_left_side ? 9 : 11;  // front-left-brake : front-right-brake
      const auto& sro = *local_view_.safety_related_obstacles;
      if (idx >= 0 && idx < sro.perception_obstacle_size()) {
        const auto& perc = sro.perception_obstacle(idx);
        debug_data_.target_obstacle_x = perc.position().x();
        debug_data_.target_obstacle_y = perc.position().y();
      }
    } else {
      // OCC default: use 5-circle collision vertex (lat/lon).
      debug_data_.target_obstacle_x =
          dominant_left_side ? left_occ_lon_distance_ : right_occ_lon_distance_;
      debug_data_.target_obstacle_y =
          dominant_left_side ? left_occ_lat_distance_ : right_occ_lat_distance_;
    }
  }
  debug_data_.vehicle_speed_kph = input_.v_kph;
  debug_data_.lat_dist = input_.lat_dist;

  CheckLocpEnable(&input_, dominant_left_side);

  risk.left_raw = left_raw_risk;
  risk.right_raw = right_raw_risk;
  risk.left = left_risk;
  risk.right = right_risk;
  risk.input = input_.risk;
  risk.dominant_left = dominant_left_side;
}

void LocpController::ResetSideRiskFilters() {
  left_risk_filter_ = RiskDebounceState{};
  right_risk_filter_ = RiskDebounceState{};
}

RiskLevel LocpController::UpdateSideRisk(
    RiskLevel raw_risk, RiskDebounceState* filter_state) {
  if (raw_risk == filter_state->stable) {
    filter_state->pending = raw_risk;
    filter_state->count = 0;
    return filter_state->stable;
  }

  if (raw_risk >= RiskLevel::IMMINENT &&
      raw_risk > filter_state->stable) {
    filter_state->stable = raw_risk;
    filter_state->pending = raw_risk;
    filter_state->count = 0;
    return filter_state->stable;
  }

  if (raw_risk != filter_state->pending) {
    filter_state->pending = raw_risk;
    filter_state->count = 1;
  } else {
    ++filter_state->count;
  }

  const uint32_t required_cycles =
      raw_risk > filter_state->stable
          ? side_attention_confirm_cycles_
          : side_risk_fall_confirm_cycles_;
  if (filter_state->count >= required_cycles) {
    filter_state->stable = raw_risk;
    filter_state->count = 0;
  }
  return filter_state->stable;
}

// Unified pre-state-machine enable check

bool LocpController::CheckLtcpWarnEnabled(double vehicle_speed_kph) {
  // LTCP warn uses the wider speed range: locp_min/max_vehicle_speed (10-80).
  // Independent hysteresis from the steering window (10-40).
  const double min_kph = config_.locp_min_vehicle_speed();
  const double max_kph = config_.locp_max_vehicle_speed();
  const bool config_valid =
      std::isfinite(min_kph) && std::isfinite(max_kph) &&
      min_kph >= 0.0 && max_kph > min_kph;

  const bool previous = ltcp_warn_speed_available_;
  if (!config_valid || !std::isfinite(vehicle_speed_kph)) {
    ltcp_warn_speed_available_ = false;
  } else {
    if (ltcp_warn_speed_available_) {
      const double disable_min = min_kph - ltcp_warn_speed_hysteresis_kph_;
      const double disable_max = max_kph + ltcp_warn_speed_hysteresis_kph_;
      if (vehicle_speed_kph < disable_min || vehicle_speed_kph > disable_max) {
        ltcp_warn_speed_available_ = false;
      }
    } else {
      const double enable_min = min_kph + ltcp_warn_speed_hysteresis_kph_;
      const double enable_max = max_kph - ltcp_warn_speed_hysteresis_kph_;
      if (vehicle_speed_kph >= enable_min && vehicle_speed_kph <= enable_max) {
        ltcp_warn_speed_available_ = true;
      }
    }
  }

  if (ltcp_warn_speed_available_ != previous) {
    AINFO << "locp ltcp warn speed availability changed: available="
          << ltcp_warn_speed_available_ << " vehicle_speed_kph="
          << vehicle_speed_kph
          << " min_kph=" << min_kph << " max_kph=" << max_kph
          << " hysteresis_kph=" << ltcp_warn_speed_hysteresis_kph_;
  }
  return ltcp_warn_speed_available_;
}

void LocpController::CheckLocpEnable(LocpInput* input,
                                      bool dominant_left_side) {
  if (input == nullptr) return;

  // ---- Condition 1: speed outside steering window ----
  const bool speed_ok = UpdateSteeringSpeedAvailability(input->v_kph);

  // ---- Condition 2: evasion space available ----
  const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
  const bool bounds_valid = lane_bounds.valid && !lane_bounds.disable_limit;
  const double fallback = std::isfinite(config_.max_offset_no_boundary()) &&
      config_.max_offset_no_boundary() > 0.0
      ? config_.max_offset_no_boundary() : 0.35;
  const double hard_margin =
      config_.locp_hard_boundary_critical_clearance_m();

  const double available_space = dominant_left_side
      ? (bounds_valid
             ? std::max(0.0, lane_bounds.max_right_allowed_m - hard_margin)
             : fallback)
      : (bounds_valid
             ? std::max(0.0, lane_bounds.max_left_allowed_m - hard_margin)
             : fallback);

  // Road edge (curb) awareness: when the evasion direction's boundary is
  // a hard road edge (right_edge/left_edge valid), require significantly
  // more clearance to avoid tire/rim damage or trailer swing into the curb.
  // Road edges are unforgiving — unlike lane markings which can be safely
  // crossed, curbs cause immediate physical damage.
  constexpr double kMinEvasionClearanceM = 0.15;
  constexpr double kMinEvasionClearanceEdgeM = 0.80;
  const bool evasion_side_is_edge = dominant_left_side
      ? locp_lane_manager_.lane_lines().right_edge.valid
      : locp_lane_manager_.lane_lines().left_edge.valid;
  const double min_clearance = evasion_side_is_edge
      ? kMinEvasionClearanceEdgeM
      : kMinEvasionClearanceM;
  const bool space_ok = (available_space >= min_clearance);
  AINFO << "locp edge clearance: target_side="
        << (dominant_left_side ? "left" : "right")
        << " evasion_side_is_edge=" << (evasion_side_is_edge ? "yes" : "no")
        << " available_space=" << available_space
        << " min_clearance=" << min_clearance
        << " space_ok=" << (space_ok ? "true" : "false");

  // ---- Condition 3: grid not blocking evasion ----
  bool grid_ok = true;
  if (occupancy_grid_enabled_ && dominant_left_side) {
    grid_ok = CanEvadeRight();
  } else if (occupancy_grid_enabled_ && !dominant_left_side) {
    grid_ok = CanEvadeLeft();
  }
   // ---- Condition 4: rear braking-target TTC check ----
  // Only check braking targets (index 13 = rear-left-brake, 15 = rear-right-brake).
  // Compute longitudinal TTC: if a rear braking target is on the evasion side
  // and its TTC is less than 5 seconds, suppress LOCP to prevent steering into
  // an approaching rear vehicle.
  constexpr double kRearTtcSuppressThresholdSec = 5.0;
  constexpr double kRearMinClosingSpeedMps = 0.1;
  bool rear_ok = true;
  if (local_view_.safety_related_obstacles) {
    const auto& sro = *local_view_.safety_related_obstacles;
    // Braking-target index on the evasion side:
    //   dominant_left_side=true  (obstacle on left, evade right) → index 15 = rear-right-brake
    //   dominant_left_side=false (obstacle on right, evade left) → index 13 = rear-left-brake
    const int brake_idx = dominant_left_side ? 15 : 13;
    if (brake_idx >= 0 && brake_idx < sro.perception_obstacle_size()) {
      const auto& perc = sro.perception_obstacle(brake_idx);
      if (perc.id() != 0) {
        const double x_m = perc.position().x();         // longitudinal distance (negative = rear)
        const double vx_obs_mps = perc.velocity().x();  // obstacle absolute speed (m/s)
        const double ego_speed_mps = input->v_kph / 3.6;
        // Step 1: only care when the rear obstacle is faster than ego (catching up)
        if (x_m < 0.0 && vx_obs_mps > ego_speed_mps) {
          const double vx_rel_mps = vx_obs_mps - ego_speed_mps;  // closing speed (>0)
          const double dist_m = -x_m;                            // distance behind ego (>0)
          const double ttc_sec = dist_m / vx_rel_mps;            // TTC = distance / closing speed
          if (ttc_sec < kRearTtcSuppressThresholdSec) {
            AWARN << "locp suppressed by rear "
                  << (dominant_left_side ? "right" : "left")
                  << " braking target (idx=" << brake_idx
                  << ", id=" << perc.id()
                  << ", x_m=" << x_m << ", vx_rel_mps=" << vx_rel_mps
                  << ", ttc=" << ttc_sec << "s < "
                  << kRearTtcSuppressThresholdSec << "s)";
            rear_ok = false;
          }
        }
      }
    }
  }

   // ---- Condition 5: sharp curve suppression ----
  bool curve_ok = true;
  if (local_view_.adc_trajectory) {
      const auto& adc_traj = *local_view_.adc_trajectory;
      double avg_kappa = 0.0;
      int count = 0;
      for (const auto& tp : adc_traj.trajectory_point()) {
          if (tp.relative_time() < 0.0) continue;
          if (tp.relative_time() > 1.0) break;
          if (tp.path_point().has_kappa()) {
              avg_kappa += std::fabs(tp.path_point().kappa());
              ++count;
          }
      }
      if (count > 0) {
          avg_kappa /= count;
          const double eps = 1e-9;
          if (avg_kappa > eps) {
              double radius = 1.0 / avg_kappa;
              // 
              const double kSharpCurveRadiusThreshold =
                  config_.has_locp_sharp_curve_radius_threshold()
                      ? config_.locp_sharp_curve_radius_threshold()
                      : 150.0;
              if (radius < kSharpCurveRadiusThreshold) {
                  curve_ok = false;
                  AWARN << "LOCP suppressed due to sharp curve: radius=" << radius
                        << "m < threshold=" << kSharpCurveRadiusThreshold << "m";
                }
            }
        }
    }

  if (!speed_ok || !space_ok || !grid_ok || !rear_ok || !curve_ok) {
    AWARN << "locp enable check FAILED: "
          << "target_side=" << (dominant_left_side ? "left" : "right")
          << " speed_ok=" << speed_ok << "(" << input->v_kph << "kph)"
          << " space_ok=" << space_ok << "(" << available_space << "m,"
          << " min_clr=" << min_clearance << ")"
          << " edge=" << (evasion_side_is_edge ? "yes" : "no")
          << " grid_ok=" << grid_ok
          << " rear_ok=" << rear_ok
          << " curve_ok=" << curve_ok
          << " risk=" << RiskLevelName(input->risk);
    input->locp_active_suppressed = true;
  } else {
    input->locp_active_suppressed = false;
  }
}

// Process OCC obstacles: 5-circle near-field + envelope construction

// =============================================================================
// Unified 5-circle near-field collision model (forward + rear)
// =============================================================================

void LocpController::ProcessFiveCircleModel(
    const FiveCircleModelParams& params,
    double ego_speed_mps,
    const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
    std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
    bool add_envelope_polygons,
    double* left_lat, double* left_lon,
    double* right_lat, double* right_lon) {

  if (envelope_candidate_polygons == nullptr) return;
  if (left_lat == nullptr || left_lon == nullptr ||
      right_lat == nullptr || right_lon == nullptr) return;

  *left_lat  = 10.0;
  *left_lon  = params.default_lon;
  *right_lat = -10.0;
  *right_lon = params.default_lon;

  if (occ_obstacles.empty()) {
    AINFO << params.log_prefix << " 5-circle: no obstacles, skip.";
    return;
  }

  // ---- Speed-dependent compensation ----
  const double kLoopDelay = 1.0 / FLAGS_safety_loop_rate;
  const double kSteeringActuationDelay = 0.1;
  const double kErrorToleranceTime = 0.1;
  const double kEgoDistanceInLoop = std::min(ego_speed_mps * 0.06, 1.0);
  const double kLongitudinalPush =
      std::min(ego_speed_mps *
                   (kLoopDelay + kSteeringActuationDelay + kErrorToleranceTime),
               5.0);

  // Radii with speed-dependent compensation
  const std::array<double, 5> r = {
    params.radii[0] + kEgoDistanceInLoop,
    params.radii[1] + kEgoDistanceInLoop,
    params.radii[2] + kEgoDistanceInLoop,
    params.radii[3] + kEgoDistanceInLoop,
    params.radii[4] + kEgoDistanceInLoop
  };

  auto in_circle = [](double px, double py, double cx, double cy, double r2) {
    double dx = px - cx, dy = py - cy;
    return dx * dx + dy * dy <= r2;
  };

  // ---- Polygon centre filter (forward model only) ----
  // Compute forward boundary dynamically when lead_vehicle_distance is used.
  // For the unified function we use the values from params directly – the
  // caller (the wrapper) pre-computes them.

  for (const auto& occ_obstacle : occ_obstacles) {
    const auto& polygon_points = occ_obstacle.points();
    double polygon_center_x = 0.0;
    double polygon_center_y = 0.0;
    for (const auto& occ_point : polygon_points) {
      polygon_center_x += occ_point.x();
      polygon_center_y += occ_point.y();
    }
    if (!polygon_points.empty()) {
      const double inv = 1.0 / static_cast<double>(polygon_points.size());
      polygon_center_x *= inv;
      polygon_center_y *= inv;
    }

    // ---- Polygon centre filter (forward model) ----
    if (params.enable_polygon_center_filter) {
      if (polygon_points.empty() ||
          polygon_center_x > params.polygon_center_forward_boundary ||
          polygon_center_x < params.polygon_center_rear_boundary ||
          std::fabs(polygon_center_y) > params.polygon_lateral_boundary) {
        continue;
      }
    }

    // ---- Road boundary filter ----
    if (params.enable_road_filter &&
        (polygon_center_y > occ_filter_left_y_ ||
         polygon_center_y < occ_filter_right_y_)) {
      AINFO << params.log_prefix
            << " road filter: skipped polygon center_y=" << polygon_center_y
            << " (bounds: left=" << occ_filter_left_y_
            << " right=" << occ_filter_right_y_ << ")";
      continue;
    }

    // ---- Intrusion filter ----
    if (params.enable_intrusion_filter) {
      double poly_min_y = polygon_points[0].y();
      double poly_max_y = polygon_points[0].y();
      for (const auto& pt : polygon_points) {
        poly_min_y = std::min(poly_min_y, pt.y());
        poly_max_y = std::max(poly_max_y, pt.y());
      }
      const double ego_half_w = vehicle_width_ * 0.5;
      const double overlap =
          std::min(ego_half_w, poly_max_y) -
          std::max(-ego_half_w, poly_min_y);
      if (overlap > intrusion_threshold_m_) {
        std::ostringstream pts_dump;
        pts_dump << "[";
        for (size_t i = 0; i < polygon_points.size(); ++i) {
          if (i > 0) pts_dump << ",";
          pts_dump << "(" << polygon_points[i].x()
                   << "," << polygon_points[i].y() << ")";
        }
        pts_dump << "]";
        AINFO << params.log_prefix
              << " intrusion filter: skipped polygon, overlap="
              << overlap << "m > threshold=" << intrusion_threshold_m_
              << "m (ego_half_w=" << ego_half_w
              << " poly_y=[" << poly_min_y << "," << poly_max_y << "]"
              << " obs_id=" << occ_obstacle.id()
              << " n_pts=" << polygon_points.size()
              << " pts=" << pts_dump.str() << ")";
        continue;
      }
    }

    // ---- Collision detection against 5 circles ----
    // Build is_colliding lambda with the centres and radii from params.
    // The centres already include speed-compensation offset (computed by
    // the wrapper for forward model, or static for rear model).
    auto is_colliding = [&](double px, double py) {
      return in_circle(px, py, params.centers_x[0], 0.0, r[0] * r[0]) ||
             in_circle(px, py, params.centers_x[1], 0.0, r[1] * r[1]) ||
             in_circle(px, py, params.centers_x[2], 0.0, r[2] * r[2]) ||
             in_circle(px, py, params.centers_x[3], 0.0, r[3] * r[3]) ||
             in_circle(px, py, params.centers_x[4], 0.0, r[4] * r[4]);
    };

    EgoEnvelopeOccPolygon envelope_polygon{};
    for (const auto& occ_point : polygon_points) {
      const double point_x = occ_point.x();
      const double point_y = occ_point.y();

      envelope_polygon.points.emplace_back(point_x, point_y);

      // ---- Point x-range filter (rear model) ----
      if (point_x > params.point_x_max || point_x < params.point_x_min) {
        continue;
      }

      if (!is_colliding(point_x, point_y)) continue;

      const double half_w = vehicle_width_ * 0.5;
      const double lat_threshold =
          std::max(0.0, half_w - intrusion_threshold_m_);

      if (point_y > lat_threshold) {
        if (point_y < *left_lat) {
          *left_lat = point_y;
          *left_lon = point_x;
        }
      } else if (point_y < -lat_threshold) {
        if (point_y > *right_lat) {
          *right_lat = point_y;
          *right_lon = point_x;
        }
      }
    }
    if (envelope_polygon.points.size() > 2U && add_envelope_polygons) {
      envelope_candidate_polygons->push_back(std::move(envelope_polygon));
    }
  }
}

// =============================================================================
// Forward 5-circle model wrapper (tractor / occ obstacles)
// =============================================================================

void LocpController::ProcessOccObstacles(
    double ego_speed_mps,
    double lead_vehicle_distance_m,
    const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
    std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
    bool add_envelope_polygons,
    double* left_lat, double* left_lon,
    double* right_lat, double* right_lon,
    bool skip_road_filter) {
  if (envelope_candidate_polygons == nullptr) return;
  if (left_lat == nullptr || left_lon == nullptr ||
      right_lat == nullptr || right_lon == nullptr) return;

  // ---- Speed-dependent push for forward circle centres ----
  const double kLoopDelay = 1.0 / FLAGS_safety_loop_rate;
  const double kSteeringActuationDelay = 0.1;
  const double kErrorToleranceTime = 0.1;
  const double kLongitudinalForwardPush =
      std::min(ego_speed_mps *
                   (kLoopDelay + kSteeringActuationDelay + kErrorToleranceTime),
               5.0);
  const double kCompensationStep = kLongitudinalForwardPush / 4.0;

  // ---- Polygon boundary (forward model specific) ----
  const double polygon_center_forward_boundary_m =
      std::max(std::max(ego_speed_mps * 1.2 + vehicle_length_, 10.0),
               lead_vehicle_distance_m - 1.0);
  const double polygon_center_rear_boundary_m =
      rear_axle_to_center_ - 0.5 * vehicle_length_;

  FiveCircleModelParams params;
  params.default_lon = 25.0;
  params.centers_x = {0.0,
                      1.5 + kCompensationStep,
                      3.0 + 2.0 * kCompensationStep,
                      4.5 + 3.0 * kCompensationStep,
                      6.0 + kLongitudinalForwardPush};
  params.radii = {2.5, 2.6, 2.7, 2.8, 3.0};
  params.point_x_min = -1e9;
  params.point_x_max = 1e9;
  params.enable_polygon_center_filter = true;
  params.polygon_center_forward_boundary = polygon_center_forward_boundary_m;
  params.polygon_center_rear_boundary = polygon_center_rear_boundary_m;
  params.polygon_lateral_boundary = 6.0;
  params.enable_road_filter = (occ_road_filter_enabled_ && !skip_road_filter);
  params.enable_intrusion_filter = intrusion_filter_enabled_;
  params.log_prefix = "occ";

  ProcessFiveCircleModel(params, ego_speed_mps, occ_obstacles,
                         envelope_candidate_polygons, add_envelope_polygons,
                         left_lat, left_lon, right_lat, right_lon);
}

// =============================================================================
// Trailer Rear 5-Circle Model Implementation
// =============================================================================

bool LocpController::IsTractorTrailerAligned(double articulation_angle_deg) const {
  return std::fabs(articulation_angle_deg) <= trailer_alignment_threshold_deg_;
}


void LocpController::MergeTrailerRiskWithTractor(
    double tractor_left_lat, double tractor_left_lon,
    double tractor_right_lat, double tractor_right_lon,
    double trailer_left_lat, double trailer_left_lon,
    double trailer_right_lat, double trailer_right_lon,
    double* merged_left_lat, double* merged_left_lon,
    double* merged_right_lat, double* merged_right_lon) {

  if (merged_left_lat == nullptr || merged_left_lon == nullptr ||
      merged_right_lat == nullptr || merged_right_lon == nullptr) {
    return;
  }

  // Take more dangerous values
  // For left side: smaller lat distance = more dangerous
  *merged_left_lat = std::min(tractor_left_lat, trailer_left_lat);
  // For right side: larger (less negative) lat distance = more dangerous
  *merged_right_lat = std::max(tractor_right_lat, trailer_right_lat);

  // Use the longitudinal distance corresponding to the more dangerous
  // lat distance
  if (*merged_left_lat == trailer_left_lat) {
    *merged_left_lon = trailer_left_lon;
  } else {
    *merged_left_lon = tractor_left_lon;
  }

  if (*merged_right_lat == trailer_right_lat) {
    *merged_right_lon = trailer_right_lon;
  } else {
    *merged_right_lon = tractor_right_lon;
  }

  AINFO << "Trailer risk merged: left_lat=" << *merged_left_lat
        << " (tractor=" << tractor_left_lat
        << ", trailer=" << trailer_left_lat << ")"
        << ", right_lat=" << *merged_right_lat
        << " (tractor=" << tractor_right_lat
        << ", trailer=" << trailer_right_lat << ")";
}

void LocpController::ProcessTrailerRearObstacles(
    double ego_speed_mps,
    const google::protobuf::RepeatedPtrField<pnc::EmOccObstacle>& occ_obstacles,
    std::vector<EgoEnvelopeOccPolygon>* envelope_candidate_polygons,
    bool add_envelope_polygons,
    double* left_lat, double* left_lon,
    double* right_lat, double* right_lon) {

  if (occ_obstacles.empty()) {
    AINFO << "Trailer rear: no obstacles, returning safe sentinels";
    if (left_lat) *left_lat = 10.0;
    if (left_lon) *left_lon = -25.0;
    if (right_lat) *right_lat = -10.0;
    if (right_lon) *right_lon = -25.0;
    return;
  }

  const double spacing = trailer_rear_max_extension_ / 4.0;

  FiveCircleModelParams params;
  params.default_lon = -25.0;
  params.centers_x = {-rear_axle_to_center_,
                      -rear_axle_to_center_ - spacing,
                      -rear_axle_to_center_ - 2.0 * spacing,
                      -rear_axle_to_center_ - 3.0 * spacing,
                      -rear_axle_to_center_ - 4.0 * spacing};
  params.radii = {trailer_rear_circle_base_radius_,
                  trailer_rear_circle_base_radius_ + 0.1,
                  trailer_rear_circle_base_radius_ + 0.2,
                  trailer_rear_circle_base_radius_ + 0.3,
                  trailer_rear_circle_base_radius_ + 0.5};
  params.point_x_min = -7.0;
  params.point_x_max = -rear_axle_to_center_ + 1.0;
  params.enable_polygon_center_filter = false;
  params.enable_road_filter = false;
  params.enable_intrusion_filter = false;
  params.log_prefix = "trailer_rear";

  ProcessFiveCircleModel(params, ego_speed_mps, occ_obstacles,
                         envelope_candidate_polygons, add_envelope_polygons,
                         left_lat, left_lon, right_lat, right_lon);

  AINFO << "Trailer rear result: left_lat=" << *left_lat
        << ", right_lat=" << *right_lat;
}

}  // namespace safety
}  // namespace deepway
