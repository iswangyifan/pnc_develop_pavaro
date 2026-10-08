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
// Stage 5: Run state machine, steering speed gate and
// side-switch cooldown.
// =============================================================================

void LocpController::RunStateMachine(const LocpSensorData& sensor,
                                     LocpStateDecision& decision) {
  const double ego_speed = sensor.speed_mps;

  // Pass Frenet recovery status to the state machine so ShouldExitActive
  // can wait for recovery completion before exiting ACTIVE.
  input_.recovery_completed = frenet_recovery_completed_;

  // Save the previous intervention direction before the state machine
  // update.  When lat_dist ≈ 0 the state machine re-derives direction
  // from lat_dist's sign and will flip it (e.g. 1 → -1), which triggers
  // intervention_direction_changed in the Frenet planner → resets
  // frenet_recovery_completed_ → ShouldExitActive deadlocks and the
  // system is stuck in ACTIVE forever.
  const double prev_intervention_dir = output_.intervention_direction;

  state_machine_.Update(input_, output_);

  // When lat_dist ≈ 0 (no clear obstacle on either side) and the
  // vehicle is still in ACTIVE, preserve the direction from before
  // the update.  This allows the Frenet RECOVERY trajectory to
  // continue steering back to centerline and eventually complete,
  // after which ShouldExitActive will naturally exit ACTIVE.
  if (std::fabs(input_.lat_dist) < 1e-3 &&
      output_.state == LocpState::ACTIVE &&
      std::fabs(prev_intervention_dir) > 0.0) {
    output_.intervention_direction = prev_intervention_dir;
  }

  const bool steering_speed_available =
      UpdateSteeringSpeedAvailability(input_.v_kph);

  const bool entering_active =
      last_state_ != LocpState::ACTIVE && output_.state == LocpState::ACTIVE;
  if (entering_active) {
    // Side-switch cooldown: when the vehicle has just been pushed away
    // from one side by LOCP, the main controller needs time to
    // stabilize before an intervention toward the opposite side is
    // allowed.  This prevents the LEFT→RIGHT→LEFT ping-pong.
    //
    // Emergency override: if the clearance on the new side is
    // critically low (a genuine obstacle, not just main controller
    // overshoot), bypass the cooldown.
    constexpr double kSideSwitchCooldownSec = 3.0;
    constexpr double kSideSwitchEmergencyClearanceM = 0.3;
    if (last_active_exit_time_ms_ > 0.0) {
      const double elapsed_since_last_exit_sec =
          (pnc::Time::NowInMilliSeconds() - last_active_exit_time_ms_) /
          1000.0;
      const bool opposite_side =
          last_active_intervention_direction_ *
                  output_.intervention_direction <
              -0.5;
      const double clearance_on_intervention_side =
          std::fabs(input_.lat_dist) - input_.ego_half_width_m;
      const bool emergency_override =
          clearance_on_intervention_side <
          kSideSwitchEmergencyClearanceM;
      if (opposite_side &&
          elapsed_since_last_exit_sec < kSideSwitchCooldownSec &&
          !emergency_override) {
        AWARN << "locp side-switch cooldown: rejecting ACTIVE entry, "
              << "last_dir=" << last_active_intervention_direction_
              << " new_dir=" << output_.intervention_direction
              << " elapsed=" << elapsed_since_last_exit_sec
              << "s < cooldown=" << kSideSwitchCooldownSec << "s"
              << " clearance=" << clearance_on_intervention_side
              << "m >= emergency=" << kSideSwitchEmergencyClearanceM
              << "m";
        output_.state = LocpState::WARNING;
        output_.intervention_direction = 0.0;
        output_.allow_steering = false;
        output_.allow_braking = false;
      } else if (opposite_side && emergency_override) {
        AWARN << "locp side-switch cooldown: emergency override, "
              << "clearance=" << clearance_on_intervention_side
              << "m < emergency=" << kSideSwitchEmergencyClearanceM
              << "m, allowing ACTIVE entry";
      }
    }

    if (output_.state == LocpState::ACTIVE) {
      steering_intervention_allowed_ = steering_speed_available;
      AINFO << "locp steering speed gate at ACTIVE entry: allowed="
            << steering_intervention_allowed_
            << " vehicle_speed_kph=" << input_.v_kph;
    }
  } else if (output_.state == LocpState::ACTIVE &&
             steering_intervention_allowed_ &&
             !steering_speed_available) {
    steering_intervention_allowed_ = false;
    AWARN << "locp steering disabled for current ACTIVE episode by speed "
             "window: vehicle_speed_kph="
          << input_.v_kph;
    ResetTrajectoryState();
  } else if (output_.state != LocpState::ACTIVE) {
    steering_intervention_allowed_ = false;
  }
  if (output_.state != last_state_) {
    AINFO << "locp state transition: " << LocpStateName(last_state_) << " -> "
          << LocpStateName(output_.state);
    if (last_state_ == LocpState::ACTIVE &&
        output_.state != LocpState::ACTIVE) {
      AINFO << "locp leaving ACTIVE: resetting trajectory state";
      last_active_exit_time_ms_ = pnc::Time::NowInMilliSeconds();
      last_active_intervention_direction_ =
          output_.intervention_direction;
      output_.intervention_direction = 0.0;
      ResetTrajectoryState();
    }
    last_state_ = output_.state;
  }

  AINFO << "locp output state: " << LocpStateName(output_.state)
        << " allow_steering=" << output_.allow_steering
        << " allow_braking=" << output_.allow_braking
        << " intervention_direction=" << output_.intervention_direction;

  const bool turn_light =
      local_view_.chassis_info->vehicle_body_info().left_turn_signal();
  AINFO << "turn_light=" << turn_light;

  decision.steering_speed_available = steering_speed_available;
  decision.entering_active = entering_active;
  decision.turn_light = turn_light;
}

// =============================================================================
// Stage 6: Generate steering command via trajectory planning + cascade PID.
// =============================================================================

void LocpController::GenerateSteeringCommand(const LocpSensorData& sensor, 
                                             const LocpRiskAssessment& risk,
                                             const LocpStateDecision& decision, 
                                             LocpSteeringResult& steering,
                                             pnc::SafetyOutput* safety) {
  const double ego_speed = sensor.speed_mps;
  const RiskLevel left_risk = risk.left;
  const RiskLevel right_risk = risk.right;
  const bool entering_active = decision.entering_active;
  const bool turn_light = decision.turn_light;
  auto& locp_safety_level = debug_data_.safety_level;

  const bool active_locp_control = output_.state == LocpState::ACTIVE;
  const bool active_steering_control =
      active_locp_control && steering_intervention_allowed_;

  double debug_desired_d = 0.0;
  double& debug_delta_timer = debug_data_.delta_timer;
  double debug_duration = 0.0;
  double& debug_y_ref = debug_data_.y_ref;
  double& debug_ay_ref = debug_data_.ay_ref;
  double& debug_y_local = debug_data_.y_local;
  double debug_heading_local = 0.0;
  double debug_pre_clamp_deg = 0.0;
  double debug_post_clamp_deg = 0.0;
  int& zero_reason_code = debug_data_.zero_reason_code;

  if (active_locp_control || (turn_light && FLAGS_locp_test)) {
    double desired_d = desired_d_lut_.Lookup(input_.v_kph);

    if (output_.intervention_direction < 0) {
      desired_d = -desired_d;
    }

    // ---- Dynamic target scaling
    const bool risk_is_none =
        (left_risk == RiskLevel::NONE && right_risk == RiskLevel::NONE &&
         risk.input == RiskLevel::NONE);
    if (!risk_is_none) {
      const double nominal_d = std::fabs(desired_d);
      const double lat_clearance =
          std::fabs(input_.lat_dist) - input_.ego_half_width_m;
      const double kTargetClearanceRatio = 1.5;
      const double kMaxScale = 2.0;
      if (lat_clearance < nominal_d * kTargetClearanceRatio) {
        // Scale from 1.0x (clearance = 1.5*nominal) to 2.0x (clearance → 0)
        const double effective_clearance = std::max(0.01, lat_clearance);
        const double scale = std::clamp(
            nominal_d * kTargetClearanceRatio / effective_clearance,
            1.0, kMaxScale);
        desired_d = std::copysign(nominal_d * scale, desired_d);
        AINFO << "locp dynamic target: clearance=" << lat_clearance
              << " nominal_d=" << nominal_d
              << " scaled_d=" << std::fabs(desired_d)
              << " scale=" << scale;
      }
    }

    debug_desired_d = desired_d;
    AINFO << "locp trajectory request: desired_direction="
          << (output_.intervention_direction > 0 ? "left" : "right")
          << " desired_d=" << desired_d;
    const auto& v_kph = input_.v_kph;
    const auto& lane_bounds = locp_lane_manager_.trajectory_bounds();
    const bool boundary_valid = lane_bounds.valid && !lane_bounds.disable_limit;
    const double fallback_offset = std::isfinite(config_.max_offset_no_boundary()) &&
        config_.max_offset_no_boundary() > 0.0
        ? config_.max_offset_no_boundary() : 0.35;
    // add lateral buffer  
    const double hard_boundary_margin =
        config_.locp_hard_boundary_critical_clearance_m();
    const double max_left_allowed =
        boundary_valid
        ? std::max(0.0, lane_bounds.max_left_allowed_m - hard_boundary_margin)
        : fallback_offset;
    const double max_right_allowed =
        boundary_valid
        ? std::max(0.0, lane_bounds.max_right_allowed_m - hard_boundary_margin)
        : fallback_offset;
    if (lane_bounds.disable_limit) {
      AINFO << "locp trajectory bounds disabled: "
               "no valid lane/boundary constraints available";
    }
    AINFO << "locp planner bounds: boundary_valid=" << boundary_valid
        << " max_left_allowed=" << max_left_allowed
        << " max_right_allowed=" << max_right_allowed;

    // ---- Frenet-based trajectory planning (re-planned every frame) ----
    const bool intervention_direction_changed =
        frenet_trajectory_generated_ && active_steering_control &&
        std::fabs(output_.intervention_direction -
                  last_intervention_direction_for_traj_) > 1e-6;
    if (output_.state == LocpState::ACTIVE) {
      last_intervention_direction_for_traj_ = output_.intervention_direction;
    }

    if (intervention_direction_changed) {
      frenet_planner_.Reset();
      frenet_trajectory_generated_ = false;
      frenet_trajectory_start_time_ms_ = 0.0;
      frenet_evasion_completed_ = false;
      frenet_recovery_completed_ = false;
      avoid_start_ego_l_ = 0.0;
      avoid_start_ego_l_initialized_ = false;
      prev_traj_mode_ = -1;  // force start_time reset on next trajectory
      AINFO << "locp frenet: intervention direction changed, "
               "resetting planner for new evasion side";
    }

    // Determine trajectory mode.
    // If the side we are avoiding away from still has risk, stay in AVOID
    // mode even if evasion was previously marked as completed.  This prevents
    // the vehicle from steering back toward an obstacle that is still present.
    const bool risk_on_origin_side =
        (output_.intervention_direction > 0 &&
         (right_risk >= RiskLevel::ATTENTION ||
          risk.input >= RiskLevel::ATTENTION)) ||
        (output_.intervention_direction < 0 &&
         (left_risk >= RiskLevel::ATTENTION ||
          risk.input >= RiskLevel::ATTENTION));
    bool effective_evasion_completed =
        frenet_evasion_completed_ && !risk_on_origin_side;

    // Force-complete evasion when all risk is gone.  Without this the
    // system can stay stuck in AVOID mode forever: the frozen sticky_target
    // keeps the evasion ratio below 0.8, the grid blocks further steering
    // in the avoidance direction, and nothing ever transitions to RECOVERY.
    // The only exit would be the active_time_limit_ timeout.
    if (!effective_evasion_completed &&
        input_.risk <= RiskLevel::CAUTION &&
        !risk_on_origin_side) {
      AWARN << "locp evasion force-completed: risk="
            << RiskLevelName(input_.risk)
            << " risk_on_origin_side=" << risk_on_origin_side;
      frenet_evasion_completed_ = true;
      effective_evasion_completed = true;
    }

    const bool should_avoid =
        active_steering_control && !effective_evasion_completed;
    const bool should_recover =
        active_steering_control && effective_evasion_completed;

    FrenetTrajectoryPlanner::TrajectoryMode traj_mode;
    double raw_target_l = 0.0;
    if (should_avoid) {
      traj_mode = FrenetTrajectoryPlanner::TrajectoryMode::AVOID;
      raw_target_l = desired_d;  // signed offset (+left/-right), not Frenet-absolute
    } else if (should_recover) {
      traj_mode = FrenetTrajectoryPlanner::TrajectoryMode::RECOVERY;
      raw_target_l = 0.0;
    } else {
      traj_mode = FrenetTrajectoryPlanner::TrajectoryMode::AVOID;
      raw_target_l = 0.0;
    }
    frenet_planner_.SetMode(traj_mode);

    // ---- Sticky target: smoothly ramp toward the raw target. ----
    // During AVOID, can_decrease=false so the target never snaps back
    // toward center (freeze when cleared).  During RECOVERY, allow
    // decreasing to return to 0.
    const bool can_decrease = (traj_mode ==
        FrenetTrajectoryPlanner::TrajectoryMode::RECOVERY);
    frenet_planner_.UpdateStickyTarget(raw_target_l, can_decrease);
    double sticky_target_l = frenet_planner_.GetStickyTarget();

    double steer_cmd_deg = 0.0;
    bool steer_cmd_degraded = false;

    // Get the reference path.
    std::vector<pnc::PathPoint> reference_path;
    bool path_in_vehicle_frame = false;
    const bool has_reference_path = GetReferencePath(
        reference_path, &path_in_vehicle_frame) &&
        reference_path.size() > 5;

    // Compute ego Frenet state.
    double ego_s = 0.0;
    double ego_l = 0.0;
    double ego_l_dot = 0.0;
    double ego_heading_error = 0.0;
    bool frenet_state_valid = false;
    auto localize_pose = pnc::TruckStateProvider::localize_pose();
    // Get ego velocity from localization (linear_velocity is a Point3D).
    double ego_vx = 0.0;
    double ego_vy = 0.0;
    if (local_view_.localization &&
        local_view_.localization->has_linear_velocity()) {
      ego_vx = local_view_.localization->linear_velocity().x();
      ego_vy = local_view_.localization->linear_velocity().y();
    }
    if (has_reference_path) {
      // reference_lines are in the ego FLU frame (ego at origin, heading 0),
      // while adc_trajectory is in the global frame.  Match the ego pose to
      // whichever frame the path uses; velocity stays in the body frame.
      const double frenet_ego_x = path_in_vehicle_frame ? 0.0 : localize_pose.x;
      const double frenet_ego_y = path_in_vehicle_frame ? 0.0 : localize_pose.y;
      const double frenet_ego_heading =
          path_in_vehicle_frame ? 0.0 : localize_pose.heading;
      frenet_state_valid = FrenetTrajectoryPlanner::ComputeEgoFrenetState(
          reference_path,
          frenet_ego_x, frenet_ego_y, frenet_ego_heading,
          ego_vx, ego_vy,
          ego_s, ego_l, ego_l_dot, ego_heading_error);
    }

    if (frenet_state_valid && has_reference_path && active_steering_control) {
      frenet_current_l_ = ego_l;
      frenet_current_l_dot_ = ego_l_dot;
      // ---- Convert desired_d (signed offset) to Frenet absolute target ----
      // desired_d is the signed lateral offset (+left/-right) from the
      // vehicle's current position.  Convert to Frenet-absolute:
      //   absolute_target = ego_l + desired_d
      // This ensures the trajectory moves the vehicle sideways by the intended
      // amount regardless of where the reference path sits relative to the
      // vehicle (e.g. LEADVEHICLE path may be 1-2m offset).  The old code set
      // raw_target_l = desired_d (treating it as an absolute Frenet l), which
      // failed when ego_l != 0 because desired_d ~ 0.38m was interpreted as
      // "move toward center" instead of "move rightward from current position".
      if (traj_mode == FrenetTrajectoryPlanner::TrajectoryMode::AVOID &&
          std::fabs(desired_d) > 1e-6) {
        // Record the start position for correct evasion ratio calculation.
        // The ratio later uses |ego_l - avoid_start_ego_l_| / |desired_d|
        // instead of the buggy 1 - |ego_l - sticky_target| / |sticky_target|
        // which was inflated when sticky_target was overwritten from ~-0.273
        // to ~-0.527 (ego_l + desired_d).
        if (!avoid_start_ego_l_initialized_) {
          avoid_start_ego_l_ = ego_l;
          avoid_start_ego_l_initialized_ = true;
        }
        const double absolute_target = ego_l + desired_d;
        if (std::fabs(absolute_target - sticky_target_l) > 1e-4) {
          AINFO << "LOCP frenet absolute target: ego_l=" << ego_l
                << " offset=" << desired_d
                << " absolute_target=" << absolute_target
                << " prev_sticky=" << sticky_target_l;
          frenet_planner_.set_sticky_target_l(absolute_target);
          sticky_target_l = absolute_target;
        }
      }

      frenet_desired_l_ = sticky_target_l;
      frenet_heading_error_ = ego_heading_error;

      frenet_planner_.SetReferencePath(reference_path);

      // ---- GenerateTrajectory internally handles stitching using the
      //      vehicle's actual lateral offset for continuity check.
      constexpr double kStitchMaxLatErrM = 0.3;
      double stitch_err_threshold =
          (frenet_trajectory_failure_count_ > 0) ? 0.08
                                                 : kStitchMaxLatErrM;
      if (traj_mode == FrenetTrajectoryPlanner::TrajectoryMode::RECOVERY) {
        stitch_err_threshold = std::min(stitch_err_threshold, 0.05);
      }
      
      const bool trajectory_ok = frenet_planner_.GenerateTrajectory(
          ego_l, ego_l_dot, sticky_target_l, v_kph, boundary_valid,
          max_left_allowed, max_right_allowed,
          ego_l,           // vehicle_l: used for internal stitching
          stitch_err_threshold);

      if (trajectory_ok) {
        // Trajectory succeeded: reset consecutive failure counter.
        frenet_trajectory_failure_count_ = 0;

        frenet_trajectory_generated_ = true;

        // Only reset trajectory start time when the mode changes
        // (AVOID→RECOVERY or vice versa).  
        const int traj_mode_int = static_cast<int>(traj_mode);
        if (traj_mode_int != prev_traj_mode_) {
          frenet_trajectory_start_time_ms_ = pnc::Time::NowInMilliSeconds();
          AINFO << "locp traj mode transition: " << prev_traj_mode_
                << " -> " << traj_mode_int;
          prev_traj_mode_ = traj_mode_int;
        }

        const double preview_s = std::min(
            ego_speed * 0.5,
            std::max(1.0, frenet_planner_.GetTotalArcLength() * 0.3));
        const double delta_s = preview_s;

        double l_ref = 0.0;
        double dl_ds_ref = 0.0;
        double d2l_ds2_ref = 0.0;
        double kappa_ref = 0.0;
        const bool ref_ok = frenet_planner_.GetReference(
            delta_s, l_ref, dl_ds_ref, d2l_ds2_ref, &kappa_ref);

        if (ref_ok) {
          debug_y_ref = l_ref;
          debug_ay_ref = ego_speed * ego_speed * d2l_ds2_ref;
          debug_y_local = ego_l;
          debug_heading_local = ego_heading_error;

          AINFO << "locp frenet tracking: l_ref=" << l_ref
                << " ego_l=" << ego_l << " l_dot=" << ego_l_dot
                << " heading_error=" << ego_heading_error * 57.3
                << "deg delta_s=" << delta_s
                << " mode=" << static_cast<int>(traj_mode);

          // d²l/ds² [1/m] must be converted to a lateral acceleration [m/s²]
          // before it can serve as the feedforward term: ay = v² · d²l/ds².
          const double ay_ref = ego_speed * ego_speed * d2l_ds2_ref;
          const double steer_cmd = cascade_pid_.Compute(
              l_ref, ay_ref, ego_l, ego_heading_error, ego_speed);

          // front-wheel angle [rad] → steering-wheel angle [deg]:
          // multiply by the configured steering ratio and rad→deg.
          constexpr double kRadToDeg = 180.0 / M_PI;
          steer_cmd_deg =
              steer_cmd * config_.locp_steering_ratio() * kRadToDeg;
          debug_pre_clamp_deg = steer_cmd_deg;

          bool steering_return_saturated = false;
          const double delta_timer =
              frenet_trajectory_start_time_ms_ > 0.0
                  ? (pnc::Time::NowInMilliSeconds() -
                     frenet_trajectory_start_time_ms_) /
                        1000.0
                  : 0.0;
          // GetTotalArcLength() returns total_s_length_ [m];
          const double trajectory_duration_sec =
              frenet_planner_.GetTotalArcLength() / std::max(0.1, ego_speed);
          
          // Use rear-axle lateral offset (ego_l) for steering return
          // saturation.  
          steer_cmd_deg = ApplySteeringReturnSaturation(
              steer_cmd_deg, active_steering_control,
              delta_timer,
              trajectory_duration_sec,
              output_.intervention_direction, left_risk, right_risk,
              &steering_return_saturated, ego_l, desired_d, traj_mode);

          const double max_steer_deg = config_.has_locp_max_steering_angle_deg()
              ? config_.locp_max_steering_angle_deg()
              : config_.steering_rate() * 0.5;
          steer_cmd_deg = pnc::Clamp(steer_cmd_deg,
                                     -max_steer_deg,
                                     max_steer_deg);

          last_steering_cmd_deg_ = steer_cmd_deg;
          has_last_steering_cmd_ = true;
          last_valid_locp_steer_cmd_deg_ = steer_cmd_deg;
          debug_post_clamp_deg = steer_cmd_deg;

          if (std::fabs(steer_cmd_deg) > 1e-6) {
            zero_reason_code = 0;
          } else if (steering_return_saturated) {
            zero_reason_code = 6;
          } else if (std::fabs(debug_pre_clamp_deg) > 1e-6) {
            zero_reason_code = 5;
          }

          // ---- Evasion / recovery completion detection ----
          if (traj_mode == FrenetTrajectoryPlanner::TrajectoryMode::AVOID) {
            // Evasion ratio based on actual lateral movement from the start
            // of AVOID mode, NOT from sticky_target_l.  Using sticky_target_l
            // is broken because the target is overwritten from desired_d
            // (~-0.273) to absolute_target = ego_l + desired_d (~-0.527) in
            // the same frame, so l_error = |ego_l - (-0.527)| gives a ratio
            // of ~48% when the vehicle hasn't moved at all.
            const double lateral_moved =
                std::fabs(ego_l - avoid_start_ego_l_);
            const double desired_offset = std::fabs(desired_d);
            const double evasion_ratio =
                desired_offset > 1e-6
                    ? std::min(lateral_moved / desired_offset, 1.5)
                    : 0.0;
            AINFO << "locp evasion progress: ego_l=" << ego_l
                  << " start_l=" << avoid_start_ego_l_
                  << " moved=" << lateral_moved
                  << " desired_offset=" << desired_offset
                  << " ratio=" << evasion_ratio
                  << " risk_on_origin_side=" << risk_on_origin_side;

            const bool exceeded_target =
                std::fabs(ego_l - avoid_start_ego_l_) > desired_offset * 1.05;
            if ((evasion_ratio > 0.80 || exceeded_target) &&
                !risk_on_origin_side) {
              AWARN << "locp evasion target reached (ego_l=" << ego_l
                    << " start_l=" << avoid_start_ego_l_
                    << " moved=" << lateral_moved
                    << " ratio=" << evasion_ratio
                    << "), switching to RECOVERY mode";
              frenet_evasion_completed_ = true;
              frenet_recovery_start_time_ = pnc::Time::NowInMilliSeconds();
            }
          } else if (traj_mode ==
                     FrenetTrajectoryPlanner::TrajectoryMode::RECOVERY) {
            // Risk re-evaluation: if risk reappears on the origin side during
            // recovery, cancel recovery and re-enter AVOID mode so that the
            // vehicle continues to steer away from the obstacle instead of
            // returning toward it.
            if (risk_on_origin_side) {
              AWARN << "locp recovery: risk reappeared on origin side, "
                    << "reverting to AVOID mode";
              frenet_evasion_completed_ = false;
              frenet_recovery_completed_ = false;
              // Reset the state machine timer so the vehicle gets a full
              // active_time_limit_ (5.0s) for the new avoidance maneuver.
              state_machine_.ResetActiveTimer();
            }
            const double recovery_time_sec =
                (pnc::Time::NowInMilliSeconds() -
                 frenet_recovery_start_time_) / 1000.0;
            const bool near_centerline =
                std::fabs(ego_l) < frenet_recovery_completion_l_threshold_;
            const bool recovery_timed_out =
                recovery_time_sec > frenet_recovery_timeout_sec_;
            // When timed out but still far from centerline, extend the
            // recovery window rather than marking completion prematurely.
            // Without this, the state machine exits ACTIVE while the
            // vehicle is still 0.3~0.4m off-center, causing an abrupt
            // steering release and potential lane departure.
            const bool far_from_centerline =
                std::fabs(ego_l) > 0.15;  // [m]
            if (near_centerline) {
              AWARN << "locp recovery complete (near centerline): l="
                    << ego_l << " time=" << recovery_time_sec << "s";
              frenet_recovery_completed_ = true;
            } else if (recovery_timed_out && !far_from_centerline) {
              AWARN << "locp recovery complete (timed out, close enough): l="
                    << ego_l << " time=" << recovery_time_sec << "s";
              frenet_recovery_completed_ = true;
            } else if (recovery_timed_out && far_from_centerline) {
              AWARN << "locp recovery: timed out but still far from "
                    << "centerline (l=" << ego_l
                    << "), extending recovery window";
              frenet_recovery_start_time_ = pnc::Time::NowInMilliSeconds();
            }
          }
        } else {
          AWARN << "locp frenet: failed to get reference at delta_s="
                << delta_s;
          steer_cmd_degraded = true;
          zero_reason_code = 4;
          // Track consecutive trajectory failures.
          ++frenet_trajectory_failure_count_;
          // Hold over last valid steering to avoid abrupt drop to 0
          // while the planner recovers next frame.
          steer_cmd_deg = last_valid_locp_steer_cmd_deg_ * 0.85;
          last_steering_cmd_deg_ = steer_cmd_deg;
          has_last_steering_cmd_ = true;
        }
      } else {
        AWARN << "locp frenet: trajectory generation failed, "
              << "l=" << ego_l << " sticky_target_l=" << sticky_target_l;
        steer_cmd_degraded = true;
        zero_reason_code = 2;
        // Track consecutive trajectory failures.
        ++frenet_trajectory_failure_count_;
        // Hold over last valid steering to avoid abrupt drop to 0
        // while the planner recovers next frame.
        steer_cmd_deg = last_valid_locp_steer_cmd_deg_ * 0.85;
        last_steering_cmd_deg_ = steer_cmd_deg;
        has_last_steering_cmd_ = true;
      }

      // When the Frenet trajectory fails for 3 consecutive frames (0.3s),
      // force-exit ACTIVE state.  
      if (frenet_trajectory_failure_count_ >= 3 &&
          output_.state == LocpState::ACTIVE) {
        AWARN << "locp frenet: trajectory failed for "
              << frenet_trajectory_failure_count_
              << " consecutive frames, forcing ACTIVE exit";
        // Genuinely transition the state machine to MONITORING (not just
        // overwrite the output_ copy).  
        state_machine_.ForceExitActive();
        output_.state = LocpState::MONITORING;
        output_.intervention_direction = 0.0;
        output_.allow_steering = false;
        output_.allow_braking = false;
        steer_cmd_degraded = true;
        zero_reason_code = 8;
        frenet_trajectory_failure_count_ = 0;
      }
    } else if (active_steering_control) {
      constexpr double kHoldoverDecayPerFrame = 0.85;
      steer_cmd_deg = last_valid_locp_steer_cmd_deg_ * kHoldoverDecayPerFrame;
      last_valid_locp_steer_cmd_deg_ = steer_cmd_deg;
      last_steering_cmd_deg_ = steer_cmd_deg;
      has_last_steering_cmd_ = true;
      AINFO << "locp ACTIVE without Frenet state: holding over last "
               "valid steering with decay, steer_cmd_deg=" << steer_cmd_deg;
      zero_reason_code = 2;
      steer_cmd_degraded = true;
    } else if (active_locp_control && !active_steering_control) {
      AINFO << "locp ACTIVE steering inhibited by speed window: "
               "publishing invalid zero steering";
      zero_reason_code = 7;
      steer_cmd_degraded = true;
    } else if (turn_light && FLAGS_locp_test) {
      AINFO << "locp test mode: publishing zero steering";
      zero_reason_code = 2;
      steer_cmd_degraded = true;
    }

    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    locp_safety_level = pnc::SafetyOutput::IMMINENT_BRAKE;

    // ---- Phase 1+3: Occupancy grid evasion check (double condition) ----
    // Before allowing steering, verify the target evasion direction's
    // rear + forward cells are not occupied now AND not predicted to be occupied.
    bool grid_blocks_evasion = false;
    if (occupancy_grid_enabled_ && active_steering_control &&
        output_.intervention_direction > 0.0) {
      // Evading left: check REAR_LEFT + FWD_LEFT cells (Phase 3 double condition)
      if (!CanEvadeLeft()) {
        AWARN << "locp occupancy grid: REAR_LEFT or FWD_LEFT occupied, "
              << "blocking left evasion";
        grid_blocks_evasion = true;
      }
    } else if (occupancy_grid_enabled_ && active_steering_control &&
               output_.intervention_direction < 0.0) {
      // Evading right: check REAR_RIGHT + FWD_RIGHT cells (Phase 3 double condition)
      if (!CanEvadeRight()) {
        AWARN << "locp occupancy grid: REAR_RIGHT or FWD_RIGHT occupied, "
              << "blocking right evasion";
        grid_blocks_evasion = true;
      }
    }

    // ---- Rapid pull-back from main function steering on ACTIVE entry ----
    // When LOCP first enters ACTIVE, if the computed steering
    // angle differs from the actual chassis steering by more than 100° (e.g.
    // main function at -120° right, LOCP wants +30° left), first rapidly pull
    // back 100°/frame toward the desired direction, then continue with the
    // normal LOCP rate limit (25°/frame) in PostProcessOutput.
    if (entering_active) {
      const double chassis_steer_deg =
          sensor.steer_angle_rad * (180.0 / M_PI);
      const double diff = std::fabs(steer_cmd_deg - chassis_steer_deg);
      if (diff > 100.0) {
        const double direction =
            (steer_cmd_deg > chassis_steer_deg) ? 1.0 : -1.0;
        steer_cmd_deg = chassis_steer_deg + direction * 100.0;
        // Initialize rate tracker from pull-back output so the 25°/frame
        // limit in PostProcessOutput clamps from this position, not from 0.0.
        last_output_steer_cmd_deg_ = steer_cmd_deg;
        AINFO << "locp entering_active rapid pull-back: "
              << "chassis=" << chassis_steer_deg << "deg"
              << " diff=" << diff << "deg > 100deg"
              << " output=" << steer_cmd_deg << "deg";
      }
      // For diff <= 100°, do NOT overwrite last_output_steer_cmd_deg_,
      // so the 25°/frame software rate limit in PostProcessOutput applies
      // naturally to the entering_active frame.
      last_emergency_steering_valid_ = true;
    }

    if (FLAGS_locp_test == false) {
      if (output_.state == LocpState::ACTIVE && active_steering_control && !grid_blocks_evasion) {
        safety->set_emergency_steering_required(true);
        safety->set_steering(steer_cmd_deg);
        safety->set_steering_rate(config_.steering_rate());
        safety->set_steering_isvalid(true);
      } else {
        safety->set_emergency_steering_required(false);
        safety->set_steering(0.0);
        safety->set_steering_rate(0.0);
        safety->set_steering_isvalid(false);
      }
    } else {
      safety->set_emergency_steering_required(true);
      safety->set_steering(config_.steering());
      safety->set_steering_rate(config_.steering_rate());
      safety->set_steering_isvalid(true);
    }

    if (output_.allow_braking) {
      locp_safety_level = pnc::SafetyOutput::CRITICAL;
      safety->set_risk_level(pnc::SafetyOutput::CRITICAL);
      safety->set_emergency_brake_required(config_.emergency_brake_required());
      safety->set_decelerate(config_.imminent_brake_cmd());
      safety->set_decelerate_isvalid(config_.decelerate_isvalid());
      AINFO << "locp combined command: steering plus braking enabled";
    }

  } else if (output_.warning_active) {
    AWARN << "locp lateral warning: steering inhibited, holding warning output";
    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    locp_safety_level = pnc::SafetyOutput::WARNING;
    ResetTrajectoryState();
    zero_reason_code = 1;
  } else {
    AINFO << "locp no lateral risk";
    locp_safety_level = pnc::SafetyOutput::NO_RISK;
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
    ResetTrajectoryState();
    zero_reason_code = 1;
  }

  steering.active_locp_control = (output_.state == LocpState::ACTIVE);
  steering.active_steering_control = active_steering_control;
}

// =============================================================================
// Anonymous-namespace helpers: pure functions with no member access.
// Each has a single, testable responsibility.
// =============================================================================
namespace {

constexpr double kSatEpsilon = 1e-6;

bool HasEvadedEnough(double y_local, double desired_d,
                     double threshold_ratio) {
  const double abs_desired = std::max(1e-3, std::fabs(desired_d));
  return std::fabs(y_local) > abs_desired * threshold_ratio;
}

bool IsMovingTowardZeroInAvoidDirection(
    double steer_cmd_deg, double intervention_direction) {
  return (intervention_direction > kSatEpsilon &&
          steer_cmd_deg > kSatEpsilon) ||
         (intervention_direction < -kSatEpsilon &&
          steer_cmd_deg < -kSatEpsilon);
}

bool IsReversingTowardBlockedSide(
    double steer_cmd_deg, double intervention_direction) {
  return (intervention_direction > kSatEpsilon &&
          steer_cmd_deg < -kSatEpsilon) ||
         (intervention_direction < -kSatEpsilon &&
          steer_cmd_deg > kSatEpsilon);
}

bool IsRecoveryNearCenterline(
    FrenetTrajectoryPlanner::TrajectoryMode traj_mode,
    double y_local) {
  return traj_mode ==
             FrenetTrajectoryPlanner::TrajectoryMode::RECOVERY &&
         std::fabs(y_local) < 0.15;
}

bool HasSteeringCmdReversed(
    double steer_cmd_deg, double last_steering_cmd_deg,
    bool has_last_cmd) {
  return has_last_cmd &&
         steer_cmd_deg * last_steering_cmd_deg < -kSatEpsilon;
}

}  // namespace

// =============================================================================
// Orchestrator: 6-layer pipeline.
// =============================================================================

double LocpController::ApplySteeringReturnSaturation(
    double steer_cmd_deg, bool active_steering_control,
    double delta_timer, double trajectory_duration,
    double intervention_direction, RiskLevel left_risk, RiskLevel right_risk,
    bool* saturated, double y_local, double desired_d,
    FrenetTrajectoryPlanner::TrajectoryMode traj_mode) const {
  if (saturated != nullptr) {
    *saturated = false;
  }

  // ──── Layer 1: Gate — should return saturation activate? ────
  const ReturnSaturationDecision decision = EvaluateReturnActivation(
      steer_cmd_deg, active_steering_control,
      delta_timer, trajectory_duration,
      intervention_direction, y_local, desired_d, traj_mode);
  if (!decision) {
    ResetReturnFilter();
    return steer_cmd_deg;
  }

  // ──── Layer 2: Near-centerline bypass ────
  if (IsRecoveryNearCenterline(traj_mode, y_local)) {
    AINFO << "locp steering return: near centerline in RECOVERY, "
          << "bypassing saturation, steer_cmd=" << steer_cmd_deg;
    return steer_cmd_deg;
  }

  if (saturated != nullptr) {
    *saturated = true;
  }

  // ──── Layer 3: Compute max delta (cosine eased) ────
  const double max_delta_deg = ComputeReturnMaxDeltaDeg(
      delta_timer, trajectory_duration, traj_mode,
      steer_cmd_deg, decision);

  // ──── Layer 4: Select clamp reference ────
  const double clamp_ref = SelectClampReference(decision, steer_cmd_deg);

  // ──── Layer 5: Direction-aware clamp ────
  const double clamped_deg = ApplyDirectionalClamp(
      steer_cmd_deg, clamp_ref, max_delta_deg, y_local, desired_d);

  // ──── Layer 6: One-pole filter (with exit-overshoot reset) ────
  const double filtered_deg = UpdateReturnFilter(
      clamped_deg, clamp_ref, y_local, desired_d);

  // Logging at the single exit point.
  const bool avoid_left = intervention_direction > kSatEpsilon;
  const bool blocked_on_left = !avoid_left &&
      intervention_direction < -kSatEpsilon;
  const RiskLevel blocked_side_risk =
      blocked_on_left ? left_risk : right_risk;
  const double return_max_delta_deg =
      config_.has_locp_steering_return_max_delta_deg()
          ? config_.locp_steering_return_max_delta_deg()
          : 20.0;
  AINFO << "locp steering return saturation: raw_steer_cmd_deg="
        << steer_cmd_deg
        << " saturated_steer_cmd_deg=" << filtered_deg
        << " rate_limited_steer_cmd_deg=" << clamped_deg
        << " filtered_steer_cmd_deg=" << filtered_deg
        << " clamp_reference=" << clamp_ref
        << " delta_timer=" << delta_timer
        << " traj_duration=" << trajectory_duration
        << " max_delta_deg=" << max_delta_deg
        << " return_max_delta_deg=" << return_max_delta_deg
        << " mode="
        << (decision.mode == ReturnSaturationMode::kNormalReturn
                ? "normal_return"
                : "emergency_reverse")
        << " intervention_direction="
        << (avoid_left ? "left" : "right")
        << " blocked_side="
        << (blocked_on_left ? "left" : "right")
        << " blocked_side_risk="
        << RiskLevelName(blocked_side_risk);
  return filtered_deg;
}

// =============================================================================
// Helper implementations.
// =============================================================================

LocpController::ReturnSaturationDecision
LocpController::EvaluateReturnActivation(
    double steer_cmd_deg, bool active_steering_control,
    double delta_timer, double trajectory_duration,
    double intervention_direction,
    double y_local, double desired_d,
    FrenetTrajectoryPlanner::TrajectoryMode traj_mode) const {
  ReturnSaturationDecision decision;
  if (!active_steering_control) {
    return decision;
  }

  const bool is_recovery =
      traj_mode == FrenetTrajectoryPlanner::TrajectoryMode::RECOVERY;
  const double evasion_threshold_ratio =
      config_.has_locp_evasion_threshold_ratio()
          ? config_.locp_evasion_threshold_ratio()
          : 0.5;
  const bool has_evaded =
      HasEvadedEnough(y_local, desired_d, evasion_threshold_ratio);

  // ── Path A: Normal return in RECOVERY mode ──
  if (is_recovery) {
    const double gate_sec = 0.25 * trajectory_duration;
    const bool gate_passed = delta_timer >= gate_sec;
    if (gate_passed) {
      // Check that raw PID magnitude is decreasing toward zero
      // while still in the avoidance direction.
      const bool same_sign = has_last_steering_cmd_ &&
          steer_cmd_deg * last_steering_cmd_deg_ > kSatEpsilon;
      const bool moving_toward_zero = same_sign &&
          std::fabs(steer_cmd_deg) + kSatEpsilon <
              std::fabs(last_steering_cmd_deg_);
      const bool in_avoid_dir = IsMovingTowardZeroInAvoidDirection(
          steer_cmd_deg, intervention_direction);
      if (moving_toward_zero && in_avoid_dir && has_evaded) {
        decision.mode = ReturnSaturationMode::kNormalReturn;
        decision.has_evaded_enough = has_evaded;
        return decision;
      }
    }
  }

  // ── Path B: Emergency reverse (any mode, no time gate) ──
  {
    constexpr double kGeneralRateDeg = 25.0;
    const bool prev_near_zero = !has_last_steering_cmd_ ||
        std::fabs(last_output_steer_cmd_deg_) < kGeneralRateDeg;
    if (prev_near_zero &&
        IsReversingTowardBlockedSide(
            steer_cmd_deg, intervention_direction)) {
      decision.mode = ReturnSaturationMode::kEmergencyReverse;
      decision.has_evaded_enough = has_evaded;
      return decision;
    }
  }

  return decision;
}

double LocpController::SelectClampReference(
    const ReturnSaturationDecision& decision,
    double steer_cmd_deg) const {
  if (!has_last_steering_cmd_) {
    return steer_cmd_deg;
  }
  // Emergency reverse uses the actual output (rate-limited),
  // so the clamp doesn't jump relative to what was sent to hardware.
  if (decision.mode == ReturnSaturationMode::kEmergencyReverse) {
    return last_output_steer_cmd_deg_;
  }
  return last_steering_cmd_deg_;
}

double LocpController::ComputeReturnMaxDeltaDeg(
    double delta_timer, double trajectory_duration,
    FrenetTrajectoryPlanner::TrajectoryMode traj_mode,
    double steer_cmd_deg,
    const ReturnSaturationDecision& decision) const {
  const double base =
      config_.has_locp_steering_return_max_delta_deg()
          ? config_.locp_steering_return_max_delta_deg()
          : 20.0;

  // Non-RECOVERY modes: fixed rate (emergency reverse while still in AVOID).
  if (traj_mode !=
      FrenetTrajectoryPlanner::TrajectoryMode::RECOVERY) {
    return base;
  }

  // Cosine easing for RECOVERY mode.
  const double progress = trajectory_duration > 0.0
      ? std::clamp(delta_timer / trajectory_duration, 0.0, 1.0)
      : 1.0;
  const double factor = (1.0 + cos(M_PI * progress)) / 2.0;
  constexpr double kMinRecoveryRateDeg = 8.0;
  double rate = std::max(kMinRecoveryRateDeg, base * factor + 1.0);

  // PID reversal in overshoot: boost to full rate to avoid
  // "painting the dragon" at 1-2°/frame.
  if (decision.mode == ReturnSaturationMode::kEmergencyReverse &&
      HasSteeringCmdReversed(steer_cmd_deg, last_steering_cmd_deg_,
                             has_last_steering_cmd_)) {
    AINFO << "locp steering return: PID reversed in overshoot, "
          << "boosting max_delta from " << rate
          << " to " << (base + 1.0);
    rate = base + 1.0;
  }

  return rate;
}

double LocpController::ApplyDirectionalClamp(
    double steer_cmd_deg, double clamp_reference,
    double max_delta_deg, double y_local, double desired_d) const {
  const double abs_desired = std::max(1e-3, std::fabs(desired_d));
  const double overshoot_start =
      std::clamp(config_.locp_overshoot_start_ratio(), 0.0, 1.0);
  const bool in_overshoot =
      std::fabs(y_local) > abs_desired * overshoot_start;

  if (in_overshoot) {
    AINFO << "locp steering return: overshoot protection active, "
          << "y_local=" << y_local << " desired_d=" << desired_d;
    // Symmetric clamp — allow return in either direction.
    return pnc::Clamp(steer_cmd_deg,
                      clamp_reference - max_delta_deg,
                      clamp_reference + max_delta_deg);
  }

  // Normal region: sign-constrained toward zero,
  // BUT allow crossing zero when PID reverses.
  constexpr double kEps = 1e-6;
  const bool pid_crossing_zero =
      (clamp_reference > kEps && steer_cmd_deg < -kEps) ||
      (clamp_reference < -kEps && steer_cmd_deg > kEps);
  if (pid_crossing_zero) {
    // Symmetric clamp — let the PID cross zero toward the return side.
    return pnc::Clamp(steer_cmd_deg,
                      clamp_reference - max_delta_deg,
                      clamp_reference + max_delta_deg);
  }
  if (clamp_reference > kEps) {
    return std::max(0.0, clamp_reference - max_delta_deg);
  }
  if (clamp_reference < -kEps) {
    return std::min(0.0, clamp_reference + max_delta_deg);
  }
  // Previous was near zero — pass through.
  return steer_cmd_deg;
}

double LocpController::UpdateReturnFilter(
    double clamped_deg, double clamp_reference,
    double y_local, double desired_d) const {
  constexpr double kAlpha = 0.50;
  const double abs_desired = std::max(1e-3, std::fabs(desired_d));
  const double overshoot_start =
      std::clamp(config_.locp_overshoot_start_ratio(), 0.0, 1.0);

  // Reset filter when exiting overshoot with historical lag.
  if (steering_return_filter_initialized_ &&
      std::fabs(y_local) < abs_desired * overshoot_start * 0.8 &&
      std::fabs(steering_return_filter_output_deg_) > 15.0) {
    AINFO << "locp steering return: reset filter from "
          << steering_return_filter_output_deg_
          << " to " << clamped_deg;
    steering_return_filter_output_deg_ = clamped_deg;
  }

  if (!steering_return_filter_initialized_) {
    steering_return_filter_output_deg_ = clamp_reference;
    steering_return_filter_initialized_ = true;
  }

  steering_return_filter_output_deg_ +=
      kAlpha * (clamped_deg - steering_return_filter_output_deg_);

  return steering_return_filter_output_deg_;
}

void LocpController::ResetReturnFilter() const {
  steering_return_filter_output_deg_ = 0.0;
  steering_return_filter_initialized_ = false;
}

bool LocpController::UpdateSteeringSpeedAvailability(
    double vehicle_speed_kph) {
  const bool previous_available = steering_speed_available_;
  if (!steering_speed_config_valid_ || !std::isfinite(vehicle_speed_kph)) {
    steering_speed_available_ = false;
  } else {
    const double min_kph = config_.locp_steering_min_vehicle_speed();
    const double max_kph = config_.locp_steering_max_vehicle_speed();
    if (steering_speed_available_) {
      const double disable_min = min_kph - steering_speed_hysteresis_kph_;
      const double disable_max = max_kph + steering_speed_hysteresis_kph_;
      if (vehicle_speed_kph < disable_min || vehicle_speed_kph > disable_max) {
        steering_speed_available_ = false;
      }
    } else {
      const double enable_min = min_kph + steering_speed_hysteresis_kph_;
      const double enable_max = max_kph - steering_speed_hysteresis_kph_;
      if (vehicle_speed_kph >= enable_min && vehicle_speed_kph <= enable_max) {
        steering_speed_available_ = true;
      }
    }
  }

  if (steering_speed_available_ != previous_available) {
    AINFO << "locp steering speed availability changed: available="
          << steering_speed_available_ << " vehicle_speed_kph="
          << vehicle_speed_kph << " min_kph="
          << config_.locp_steering_min_vehicle_speed() << " max_kph="
          << config_.locp_steering_max_vehicle_speed() << " hysteresis_kph="
          << steering_speed_hysteresis_kph_;
  }
  return steering_speed_available_;
}

void LocpController::ResetSteeringReturnState() {
  last_steering_cmd_deg_ = 0.0;
  has_last_steering_cmd_ = false;
  steering_return_filter_output_deg_ = 0.0;
  steering_return_filter_initialized_ = false;
  steering_return_initial_abs_deg_ = 0.0;
}

void LocpController::ResetTrajectoryState() {
  timer_ = 0.0;
  exe_start_time_ = 0.0;
  trajectory_generated_ = false;
  last_valid_locp_steer_cmd_deg_ = 0.0;
  origin_localization_x_ = 0.0;
  origin_localization_y_ = 0.0;
  origin_localization_heading_ = 0.0;
  trajectory_tracking_x_local_ = 0.0;
  trajectory_tracking_y_local_ = 0.0;
  trajectory_tracking_heading_local_ = 0.0;
  trajectory_tracking_last_time_ms_ = 0.0;
  ResetSteeringReturnState();
  cascade_pid_.Reset();
  last_intervention_direction_for_traj_ = 0.0;
  // Reset Frenet planner state.
  frenet_trajectory_generated_ = false;
  frenet_trajectory_start_time_ms_ = 0.0;
  frenet_current_l_ = 0.0;
  frenet_current_l_dot_ = 0.0;
  frenet_desired_l_ = 0.0;
  frenet_heading_error_ = 0.0;
  frenet_evasion_completed_ = false;
  frenet_recovery_completed_ = false;
  avoid_start_ego_l_ = 0.0;
  avoid_start_ego_l_initialized_ = false;
  frenet_recovery_start_time_ = 0.0;
  frenet_planner_.Reset();
  frenet_trajectory_failure_count_ = 0;
  // Reset LTCP debounce states so a new ACTIVE episode starts fresh.
  envelope_collision_debounce_.Reset();
  ltcp_brake_distance_debounce_.Reset();
  ltcp_warn_distance_debounce_.Reset();
}

// =============================================================================
// GetReferencePath — helper for GenerateSteeringCommand (Stage 6)
// =============================================================================

bool LocpController::GetReferencePath(
    std::vector<pnc::PathPoint>& path_points,
    bool* path_in_vehicle_frame) const {
  path_points.clear();
  if (path_in_vehicle_frame != nullptr) {
    *path_in_vehicle_frame = false;
  }

  // Get the target lane id selected by the planning module (lane_decider).
  // Planning decides which reference line to follow and populates:
  //   - target_lane_id = 9999  → LEADVEHICLE (following a lead vehicle)
  //   - target_lane_id = real lane_id (e.g. 102) → LANE (lane centerline)
  const int target_lane_id =
      local_view_.adc_trajectory && local_view_.adc_trajectory->has_target_lane_id()
          ? local_view_.adc_trajectory->target_lane_id()
          : -1;
  const int ego_lane_id =
      local_view_.adc_trajectory && local_view_.adc_trajectory->has_lane_id()
          ? local_view_.adc_trajectory->lane_id()
          : -1;

  // Priority 1: Use the reference line matching planning's target lane id.
  // Works for both LEADVEHICLE (id=9999) and LANE (id=real_lane_id) cases.
  // reference_lines points are in the ego vehicle FLU frame.
  if (target_lane_id > 0 && local_view_.reference_lines) {
    for (const auto& ref_line : local_view_.reference_lines->reference_lines) {
      if (ref_line.id == target_lane_id) {
        FrenetTrajectoryPlanner::ConvertReferenceLineToPathPoints(
            ref_line.reference_points, path_points);
        if (!path_points.empty()) {
          if (path_in_vehicle_frame != nullptr) {
            *path_in_vehicle_frame = true;
          }
          return true;
        }
      }
    }
  }

  // Priority 2: Fallback to the reference line matching ego's current lane
  // (lane_id) when target_lane_id is unavailable (-1) or no matching id was
  // found.  This selects the ego vehicle's own lane centerline rather than
  // an arbitrary kLANE from an adjacent lane.
  if (ego_lane_id > 0 && local_view_.reference_lines) {
    for (const auto& ref_line : local_view_.reference_lines->reference_lines) {
      if (ref_line.type == safety::ReferenceLine::kLANE &&
          ref_line.id == ego_lane_id) {
        FrenetTrajectoryPlanner::ConvertReferenceLineToPathPoints(
            ref_line.reference_points, path_points);
        if (!path_points.empty()) {
          if (path_in_vehicle_frame != nullptr) {
            *path_in_vehicle_frame = true;
          }
          return true;
        }
      }
    }
  }

  // Priority 3: Use the planning trajectory path points as fallback.
  // adc_trajectory is in the global (map) frame.
  if (local_view_.adc_trajectory &&
      local_view_.adc_trajectory->path_point_size() > 1) {
    const auto& adc_path = local_view_.adc_trajectory->path_point();
    // Keep at most kMaxPoints and subsample if the path is too long.
    constexpr int kMaxPoints = 120;
    const int step = std::max(1, adc_path.size() / kMaxPoints);
    path_points.reserve(std::min(adc_path.size(), kMaxPoints));
    for (int i = 0; i < adc_path.size(); i += step) {
      path_points.push_back(adc_path.Get(i));
    }
    // Validate that all path points have finite coordinates to prevent
    // NaN propagation from degenerate planning trajectories.
    for (const auto& pt : path_points) {
      if (!std::isfinite(pt.x()) || !std::isfinite(pt.y()) ||
          !std::isfinite(pt.s()) || !std::isfinite(pt.theta()) ||
          !std::isfinite(pt.kappa())) {
        AWARN << "GetReferencePath: non-finite path point from "
              << "adc_trajectory, rejecting plan trajectory as reference";
        path_points.clear();
        return false;
      }
    }
    return true;
  }

  return false;
}

}  // namespace safety
}  // namespace deepway
