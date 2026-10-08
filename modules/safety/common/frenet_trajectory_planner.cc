/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/frenet_trajectory_planner.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/logger.h"
#include "common/math/path_matcher.h"

namespace deepway {
namespace safety {

namespace {

// Minimum arc-length of a planned trajectory segment [m].
constexpr double kMinTrajectoryS = 1.0;

// Maximum arc-length of a planned trajectory segment [m].
constexpr double kMaxTrajectoryS = 80.0;

// Speed-to-arc-length conversion factor for the planning horizon.
// The horizon is used only as a cap on the trajectory length, so a generous
// factor ensures the pure lateral-offset formula dominates.
constexpr double kSpeedToHorizonFactor = 3.0;

// Minimum look-ahead distance (even at low speed) [m].
constexpr double kMinHorizonM = 8.0;

// Maximum look-ahead distance [m].
constexpr double kMaxHorizonM = 50.0;

// Safety margin for the computed quintic duration.
// Set to 1.0 so the trajectory length is not artificially shortened.
// The polynomial naturally reaches the target at the end of the segment.
constexpr double kDurationSafetyMargin = 1.0;

// Small epsilon to avoid division by zero.
constexpr double kEpsilon = 1.0e-9;

// Maximum allowed lateral acceleration in the time domain [m/s²].
// The Frenet-frame limit d²l/ds² is then speed-dependent:
//   |d²l/ds²| ≤ kMaxLateralAccelMps2 / (v_mps² + ε)
// This ensures the actual lateral acceleration |ay| = v²·|d²l/ds²| stays
// bounded regardless of speed, providing a consistent ride quality.
// Increased from 1.0 to 2.0 to reduce trajectory rejection rate in emergency
// avoidance scenarios.  At ~22 kph, ay=1.0 m/s² was too conservative for
// LOCP emergency steering (logs show 1.01-1.43 m/s² at ~6 m/s).
constexpr double kMaxLateralAccelMps2 = 2.0;  // m/s²

}  // namespace

void FrenetTrajectoryPlanner::Reset() {
  reference_path_.clear();
  coeffs_.fill(0.0);
  start_l_ = 0.0;
  start_l_dot_ = 0.0;
  target_l_ = 0.0;
  total_s_length_ = 0.0;
  mode_ = TrajectoryMode::AVOID;
  trajectory_valid_ = false;

  // Reset sticky target.
  sticky_target_l_ = 0.0;
  sticky_initialized_ = false;

  // Reset error code and reference path tracking.
  last_error_ = ErrorCode::kSuccess;
  start_s_ = 0.0;

  // Reset stitching state.
  prev_coeffs_.fill(0.0);
  prev_total_s_length_ = 0.0;
  has_previous_trajectory_ = false;
}

void FrenetTrajectoryPlanner::SetReferencePath(
    const std::vector<pnc::PathPoint>& path_points) {
  reference_path_ = path_points;
  // Store the s of the first reference path point for curvature lookup.
  if (!path_points.empty()) {
    start_s_ = path_points.front().s();
  }
}

void FrenetTrajectoryPlanner::UpdateStickyTarget(double raw_target,
                                                   bool can_decrease) {
  if (!sticky_initialized_) {
    sticky_target_l_ = raw_target;
    sticky_initialized_ = true;
    return;
  }

  const double diff = raw_target - sticky_target_l_;
  // Assume ~10 Hz planning cycle → per-frame rate = max_rate / 10.
  const double max_delta = max_target_rate_mps_ * 0.1;

  if (!can_decrease && std::fabs(raw_target) < std::fabs(sticky_target_l_)) {
    // Freeze: never let the sticky target fall back toward center during
    // active avoidance.  This prevents oscillation.
    // Use magnitude comparison (not signed diff) so that negative desired_d
    // values (avoiding right, steering left) are handled correctly: when
    // raw_target is more negative (farther from center), the sticky target
    // should continue ramping toward it, not freeze.
    return;
  }

  // Rate-limited ramping toward raw_target.
  if (std::fabs(diff) < max_delta) {
    sticky_target_l_ = raw_target;
  } else {
    sticky_target_l_ += std::copysign(max_delta, diff);
  }

  AINFO << "FrenetTrajectoryPlanner::UpdateStickyTarget"
        << " raw_target=" << raw_target
        << " sticky=" << sticky_target_l_
        << " can_decrease=" << can_decrease;
}



bool FrenetTrajectoryPlanner::GenerateTrajectory(
    double current_l, double current_l_dot, double target_l, double v_kph,
    bool boundary_valid, double max_left, double max_right,
    double vehicle_l, double max_stitch_err,
    bool save_trajectory) {
  // Reset before generation.
  last_error_ = ErrorCode::kSuccess;
  trajectory_valid_ = false;
  total_s_length_ = 0.0;

  const double speed_mps = v_kph / 3.6;

  // Clamp the target lateral offset to lane boundaries.
  double clamped_target_l = target_l;
  if (boundary_valid) {
    clamped_target_l = std::clamp(target_l, -max_right, max_left);
  }

  // If the current lateral offset is already past the boundary, we cannot
  // steer further in that direction — set the target to the current offset
  // to hold position.
  if (boundary_valid) {
    if (current_l > max_left && clamped_target_l > current_l) {
      clamped_target_l = current_l;
    } else if (current_l < -max_right && clamped_target_l < current_l) {
      clamped_target_l = current_l;
    }
  }

  // === Stitching: try to start from the previous frame's trajectory ===
  // This ensures frame-to-frame continuity by looking ahead ~0.1s along
  // the previous trajectory and checking if the predicted state is close
  // to the vehicle's actual lateral offset.
  double start_l = current_l;
  double start_l_dot = current_l_dot;
  double start_l_ddot = 0.0;  // Will be estimated from stitch or kept as 0.

  if (std::isfinite(vehicle_l) && has_previous_trajectory_ &&
      prev_total_s_length_ > kEpsilon) {
    const double delta_s = std::max(speed_mps * 0.1, 0.5);
    const double clamped_s = std::clamp(delta_s, 0.0, prev_total_s_length_);
    const double s = clamped_s;

    // Evaluate previous trajectory at the stitch point.
    const double pc0 = prev_coeffs_[0];
    const double pc1 = prev_coeffs_[1];
    const double pc2 = prev_coeffs_[2];
    const double pc3 = prev_coeffs_[3];
    const double pc4 = prev_coeffs_[4];
    const double pc5 = prev_coeffs_[5];

    const double stitch_l =
        pc0 + s * (pc1 + s * (pc2 + s * (pc3 + s * (pc4 + s * pc5))));
    const double stitch_dl =
        pc1 + s * (2.0 * pc2 + s * (3.0 * pc3 + s * (4.0 * pc4 + s * 5.0 * pc5)));
    const double stitch_ddl =
        2.0 * pc2 + s * (6.0 * pc3 + s * (12.0 * pc4 + s * 20.0 * pc5));

    // Check lateral error: if the stitched state is too far from the actual
    // vehicle position, fall back to a hard replan (reject stitching).
    if (std::fabs(stitch_l - vehicle_l) <= max_stitch_err) {
      start_l = stitch_l;
      start_l_dot = stitch_dl;
      start_l_ddot = stitch_ddl;

      // ---- Clamp stitched ddl0 to avoid trajectory "dip" ----
      // The stitching inherits ddl0 (d²l/ds²) from the previous trajectory
      // at ~0.1s ahead.  When this ddl0 points opposite to the target
      // direction (i.e. ddl0 * Δl < 0), the quintic polynomial must
      // initially curve in the wrong direction before reversing toward
      // the target.  This creates a "dip-and-return" shape where the
      // preview point falls in the negative-curvature region, producing
      // a negative ay_ref that causes the CascadePID feedforward to
      // steer opposite to the intended avoidance direction.
      const double delta_l = clamped_target_l - start_l;
      if (std::fabs(delta_l) > 1e-6 &&
          start_l_ddot * delta_l < 0.0) {
        AINFO << "FrenetTrajectoryPlanner: clamping stitch ddl0 from "
              << start_l_ddot << " to 0 (points away from target,"
              << " delta_l=" << delta_l << ")";
        start_l_ddot = 0.0;
      }

      AINFO << "FrenetTrajectoryPlanner::GenerateTrajectory: stitch success"
            << " start_l=" << start_l << " start_l_dot=" << start_l_dot
            << " stick_l_ddl=" << start_l_ddot;
    } else {
      AINFO << "FrenetTrajectoryPlanner::GenerateTrajectory: stitch rejected, "
            << "err=" << std::fabs(stitch_l - vehicle_l)
            << " max_err=" << max_stitch_err;
      last_error_ = ErrorCode::kStitchRejected;
    }
  }

  // === Clamp initial lateral velocity away from target ===
  // If the vehicle's current lateral velocity (dl/ds) points away from the
  // target lateral offset, set it to zero.  Otherwise the quintic polynomial
  // trajectory would initially deviate in the wrong direction (e.g. steering
  // toward an obstacle) before turning toward the target.
  //
  // Also handle the "hold position" case: when start_l ≈ target_l (within
  // epsilon) but start_l_dot is non-zero, zero out the velocity as well.
  // Otherwise the polynomial must stop at the same position while
  // decelerating from non-zero dl0→0, producing a "dip-and-return" shape
  // with excessive lateral acceleration at the mid-point which fails the
  // acceleration validation check.  This commonly happens in RECOVERY mode
  // when the sticky target has been frozen at ego_l due to drift-away
  // detection — the trajectory target equals the current position, but
  // the vehicle is still moving laterally.
  const bool start_near_target =
      std::fabs(clamped_target_l - start_l) < 1e-6;
  if (start_near_target && std::fabs(start_l_dot) > 1e-6) {
    AINFO << "FrenetTrajectoryPlanner: clamping start_l_dot from "
          << start_l_dot << " to 0 (start near target, hold position)";
    start_l_dot = 0.0;
    start_l_ddot = 0.0;
  } else if (!start_near_target &&
             (clamped_target_l - start_l) * start_l_dot < 0.0) {
    AINFO << "FrenetTrajectoryPlanner: clamping start_l_dot from "
          << start_l_dot << " to 0 (points away from target_l="
          << clamped_target_l << ")";
    start_l_dot = 0.0;
    start_l_ddot = 0.0;
  }

  // ──── Clamp excessive initial Frenet lateral velocity ────
  constexpr double kMaxStartLDot = 0.02;
  if (std::fabs(start_l_dot) > kMaxStartLDot) {
    AINFO << "FrenetTrajectoryPlanner: clamping excessive start_l_dot from "
          << start_l_dot << " to "
          << std::copysign(kMaxStartLDot, start_l_dot);
    start_l_dot = std::copysign(kMaxStartLDot, start_l_dot);
    start_l_ddot = 0.0;
  }

  // === Compute the planning horizon in arc-length from vehicle speed ===
  const double horizon_s = std::clamp(
      speed_mps * kSpeedToHorizonFactor, kMinHorizonM, kMaxHorizonM);

  // === Compute total arc-length (hybrid: speed + lateral offset) ===
  // Speed-based component: vehicle covers this distance in ~2 seconds.
  // Ensures the trajectory is long enough for the vehicle's speed so that
  // high-speed lateral maneuvers are smooth and gradual.
  const double speed_based_s = speed_mps * 2.0;
  // Lateral-offset-based component: enough distance to change lanes smoothly.
  // |Δl| * 10, clamped to [20, 45]m.
  const double lat_offset_abs = std::fabs(clamped_target_l - start_l);
  const double lat_based_s = std::clamp(
      lat_offset_abs * 10.0, 20.0, 45.0);
  // Take the larger of the two: at low speed, lateral offset dominates;
  // at high speed, speed dominates, giving a longer, smoother trajectory.
  // This balances both lateral precision and longitudinal smoothness.
  const double total_s = std::clamp(
      std::max(lat_based_s, speed_based_s) * kDurationSafetyMargin,
      kMinTrajectoryS, std::min(horizon_s, kMaxTrajectoryS));

  // === Boundary conditions at s=0 (current / stitched state) ===
  const double l0 = start_l;
  const double dl0 = start_l_dot;
  const double ddl0 = start_l_ddot;  // From stitching, or 0.0 if no stitch.

  // Boundary conditions at s=total_s (target state).
  const double l1 = clamped_target_l;
  const double dl1 = 0.0;   // Zero lateral velocity at target.
  const double ddl1 = 0.0;  // Zero lateral acceleration at target.

  // === Compute quintic polynomial coefficients ===
  std::array<double, 6> coeffs;
  if (!ComputeQuinticCoefficients(l0, dl0, ddl0, l1, dl1, ddl1, total_s,
                                  coeffs)) {
    AWARN << "FrenetTrajectoryPlanner: failed to compute coefficients";
    last_error_ = ErrorCode::kCoefficientFailure;
    return false;
  }

  // Temporarily store coefficients for validation helpers.
  coeffs_ = coeffs;

  // === Validation: analytical extremum-based check ===
  // Instead of a fixed 1m step, we find the critical points analytically:
  //
  // 1. For l''(s) [lateral acceleration in Frenet frame], the extremum
  //    occurs at roots of l'''(s) = 0, which is a quadratic:
  //      10*c5*s² + 4*c4*s + c3 = 0
  //
  // 2. For lane boundary compliance, we evaluate at the endpoints plus
  //    a few evenly-spaced interior points, since the polynomial is smooth
  //    and the maximum within [0, total_s] is at endpoints or critical pts.
  //
  // 3. The lateral acceleration limit is speed-dependent in the time domain:
  //      |ay| = v² * |d²l/ds²| ≤ kMaxLateralAccelMps2
  //    => |d²l/ds²| ≤ kMaxLateralAccelMps2 / (v_mps² + ε)

  const double c3 = coeffs[3];
  const double c4 = coeffs[4];
  const double c5 = coeffs[5];

  // Collect candidate s values for evaluation.
  constexpr int kMaxCandidates = 20;
  double candidates[kMaxCandidates];
  int num_candidates = 0;
  candidates[num_candidates++] = 0.0;
  candidates[num_candidates++] = total_s;

  // Solve l'''(s) = 0 → 10*c5*s² + 4*c4*s + c3 = 0
  if (std::fabs(c5) > kEpsilon) {
    const double a = 10.0 * c5;
    const double b = 4.0 * c4;
    const double c = c3;
    const double disc = b * b - 4.0 * a * c;
    if (disc >= 0.0) {
      const double sqrt_disc = std::sqrt(disc);
      const double r1 = (-b - sqrt_disc) / (2.0 * a);
      const double r2 = (-b + sqrt_disc) / (2.0 * a);
      if (r1 > 0.0 && r1 < total_s && num_candidates < kMaxCandidates)
        candidates[num_candidates++] = r1;
      if (r2 > 0.0 && r2 < total_s && num_candidates < kMaxCandidates)
        candidates[num_candidates++] = r2;
    }
  }

  // Also add evenly-spaced interior points for boundary checking.
  // Use adaptive spacing: at most 15 additional points.
  const double adaptive_step = std::max(1.0, total_s / 15.0);
  for (double s = adaptive_step; s < total_s; s += adaptive_step) {
    if (num_candidates < kMaxCandidates) {
      candidates[num_candidates++] = s;
    }
  }

  // Speed-dependent Frenet acceleration limit in the time domain.
  const double max_ddl_limit =
      kMaxLateralAccelMps2 / (speed_mps * speed_mps + kEpsilon);

  // Evaluate all candidate points.
  for (int i = 0; i < num_candidates; ++i) {
    const double s = candidates[i];
    const double l = EvaluatePolynomial(s);
    const double ddl = EvaluateSecondDerivative(s);

    // Check lane boundaries (with 0.5m hysteresis).
    if (boundary_valid) {
      // If the trajectory's start position is already outside the lane
      // boundary (e.g. the vehicle overshot during recovery), we are in a
      // recovery situation.  In that case, only check the endpoint — the
      // intermediate points will naturally violate the boundary while the
      // trajectory returns to the lane, and rejecting them would create a
      // deadlock where the planner cannot generate any recovery trajectory.
      const bool start_outside =
          (start_l > max_left + 0.5 || start_l < -max_right - 0.5);
      const bool check_this_s =
          start_outside ? (s >= total_s - kEpsilon) : true;

      if (check_this_s && (l > max_left + 0.5 || l < -max_right - 0.5)) {
        AWARN << "FrenetTrajectoryPlanner: trajectory exceeds lane boundary "
              << "at s=" << s << " l=" << l << " bounds=[" << -max_right
              << ", " << max_left << "]"
              << " start_outside=" << start_outside;
        coeffs_.fill(0.0);
        last_error_ = ErrorCode::kBoundaryViolation;
        return false;
      }
    }

    // Check time-domain lateral acceleration: |ay| = v² * |ddl| < max_ay.
    if (std::fabs(ddl) > max_ddl_limit) {
      const double actual_ay = speed_mps * speed_mps * std::fabs(ddl);
      AWARN << "FrenetTrajectoryPlanner: excessive lateral acceleration "
            << "at s=" << s << " d²l/ds²=" << ddl
            << " ay=" << actual_ay << " m/s²"
            << " limit=" << kMaxLateralAccelMps2 << " m/s²";

      coeffs_.fill(0.0);
      last_error_ = ErrorCode::kExcessiveAcceleration;
      return false;
    }
  }

  // === Store the results ===
  coeffs_ = coeffs;
  start_l_ = start_l;
  start_l_dot_ = start_l_dot;
  target_l_ = clamped_target_l;
  total_s_length_ = total_s;
  trajectory_valid_ = true;
  last_error_ = ErrorCode::kSuccess;

  // Save the current trajectory as the "previous" trajectory for
  // next-frame stitching.
  if (save_trajectory) {
    prev_coeffs_ = coeffs_;
    prev_total_s_length_ = total_s_length_;
    has_previous_trajectory_ = true;
  }

  AINFO << "FrenetTrajectoryPlanner: trajectory generated"
        << " mode=" << static_cast<int>(mode_)
        << " current_l=" << current_l
        << " target_l=" << clamped_target_l
        << " total_s=" << total_s
        << " v_kph=" << v_kph
        << " speed_based_s=" << speed_based_s
        << " lat_based_s=" << lat_based_s
        << " boundaries=[" << -max_right << ", " << max_left << "]";

  if (enable_debug_log_) {
    // Debug: print the planned trajectory points at 1m intervals.
    constexpr double kDebugStep = 1.0;
    constexpr int kMaxDebugPoints = 30;
    std::string traj_str = "FrenetTrajectoryPlanner: trajectory points (s, l, dl/ds, d2l/ds2):";
    int point_count = 0;
    for (double s = 0.0; s <= total_s + 1e-6 && point_count < kMaxDebugPoints;
         s += kDebugStep, ++point_count) {
      const double l = EvaluatePolynomial(s);
      const double dl = EvaluateDerivative(s);
      const double ddl = EvaluateSecondDerivative(s);
      traj_str += "\n  s=" + std::to_string(s) + " l=" + std::to_string(l)
                  + " dl/ds=" + std::to_string(dl)
                  + " d2l/ds2=" + std::to_string(ddl);
    }
    AINFO << traj_str;
  }

  return true;
}

// static
bool FrenetTrajectoryPlanner::ComputeEgoFrenetState(
    const std::vector<pnc::PathPoint>& reference_path,
    double ego_x, double ego_y, double ego_heading,
    double ego_vx, double ego_vy,
    double& s, double& l, double& l_dot, double& heading_error) {
  if (reference_path.empty()) {
    s = 0.0;
    l = 0.0;
    l_dot = 0.0;
    heading_error = 0.0;
    return false;
  }

  // Project ego position onto the reference path to get the matched
  // path point at the current arc-length s.
  const pnc::PathPoint matched_point =
      pnc::PathMatcher::MatchToPath(reference_path, ego_x, ego_y);

  // Validate that the matched path point has finite coordinates to prevent
  // NaN propagation from degenerate reference path segments.
  if (!std::isfinite(matched_point.x()) ||
      !std::isfinite(matched_point.y()) ||
      !std::isfinite(matched_point.s()) ||
      !std::isfinite(matched_point.theta()) ||
      !std::isfinite(matched_point.kappa())) {
    s = 0.0;
    l = 0.0;
    l_dot = 0.0;
    heading_error = 0.0;
    return false;
  }

  // Compute the Frenet lateral offset: l = signed distance from ego to
  // the matched path point.
  const double dx = ego_x - matched_point.x();
  const double dy = ego_y - matched_point.y();
  const double cross_rd_nd = std::cos(matched_point.theta()) * dy -
                             std::sin(matched_point.theta()) * dx;
  l = cross_rd_nd;

  // The arc-length s is the matched point's s-coordinate.
  s = matched_point.s();

  // Compute the heading error between ego heading and the reference path.
  heading_error = ego_heading - matched_point.theta();
  // Normalize to [-pi, pi].
  heading_error = std::atan2(std::sin(heading_error), std::cos(heading_error));

  // Compute l_dot (dl/ds) from the vehicle's lateral velocity.
  // l_dot = (vx * sin(theta_diff) + vy * cos(theta_diff)) / (1 - kappa * l)
  // where theta_diff = heading_error (ego_heading - path_theta)
  const double sin_theta_diff = std::sin(heading_error);
  const double cos_theta_diff = std::cos(heading_error);
  const double kappa = matched_point.kappa();
  const double denominator = 1.0 - kappa * l;
  if (std::fabs(denominator) < 1.0e-6) {
    l_dot = 0.0;
    return false;
  }
  l_dot = (ego_vx * sin_theta_diff + ego_vy * cos_theta_diff) / denominator;

  return true;
}

// static
void FrenetTrajectoryPlanner::ConvertReferenceLineToPathPoints(
    const std::vector<pnc::Point2D>& ref_points,
    std::vector<pnc::PathPoint>& path_points) {
  if (ref_points.empty()) {
    return;
  }

  path_points.clear();

  // Find the first reference line point ahead of the vehicle (x > 0 in the
  // vehicle FLU frame). Reference line points behind the vehicle (x < 0)
  // are excluded to ensure the Frenet computation only considers the
  // forward path and avoids matching to a path segment behind the vehicle.
  size_t start_index = 0;
  for (size_t i = 0; i < ref_points.size(); ++i) {
    if (ref_points[i].x() > 0.0) {
      start_index = i;
      break;
    }
  }

  constexpr double kMaxForwardLookaheadM = 60.0;  // max distance ahead [m]
  constexpr double kDenseRangeM = 25.0;            // dense sampling range [m]
  constexpr double kSparseStepM = 1.0;             // sparse step beyond dense [m]

  // Pre-count max points for reserve.
  const size_t remaining = ref_points.size() - start_index;
  path_points.reserve(std::min(remaining, size_t{150}));

  double accumulated_s = 0.0;
  double last_added_s = 0.0;
  bool max_distance_reached = false;
  for (size_t i = start_index; i < ref_points.size(); ++i) {
    // Stop when the reference point exceeds the forward lookahead distance.
    if (ref_points[i].x() > kMaxForwardLookaheadM) {
      max_distance_reached = true;
      break;
    }

    pnc::PathPoint pt;
    pt.set_x(ref_points[i].x());
    pt.set_y(ref_points[i].y());
    pt.set_z(0.0);

    // Compute theta (heading) from the segment direction.
    if (i > 0) {
      const double dx = ref_points[i].x() - ref_points[i - 1].x();
      const double dy = ref_points[i].y() - ref_points[i - 1].y();
      const double segment_length = std::hypot(dx, dy);
      // Skip duplicate reference points (segment_length ≈ 0) to prevent
      // degenerate path segments where adjacent s values are identical.
      // Such segments would cause NaN in downstream Frenet computation
      // (MatchToPath -> FindProjectionPoint -> Interpolate).
      if (segment_length < 1e-8 && i > start_index) {
        continue;
      }
      if (i > start_index) {
        accumulated_s += segment_length;
      }
      pt.set_theta(std::atan2(dy, dx));
      pt.set_s(i > start_index ? accumulated_s : 0.0);

      // Downsample beyond kDenseRangeM: skip points that are closer than
      // kSparseStepM from the last added point.  Close-range points are
      // kept at full resolution for accurate Frenet matching; far points
      // only provide curvature reference and can be sparser.
      const double step_threshold =
          (accumulated_s < kDenseRangeM) ? 0.0 : kSparseStepM;
      if (accumulated_s - last_added_s < step_threshold) {
        continue;
      }
      last_added_s = accumulated_s;

      // Compute curvature (kappa) from the change in theta.
      if (i > 1) {
        const double prev_dx = ref_points[i - 1].x() - ref_points[i - 2].x();
        const double prev_dy = ref_points[i - 1].y() - ref_points[i - 2].y();
        const double prev_theta = std::atan2(prev_dy, prev_dx);
        const double dtheta = pt.theta() - prev_theta;
        const double normalized_dtheta =
            std::atan2(std::sin(dtheta), std::cos(dtheta));
        if (segment_length > 1.0e-6) {
            pt.set_kappa(normalized_dtheta / segment_length);
        }
      }
    } else {
      pt.set_theta(0.0);
      pt.set_s(0.0);
      pt.set_kappa(0.0);
    }

    path_points.push_back(pt);
  }

  // Ensure at least 6 points remain so that downstream checks
  // (reference_path.size() > 5) still pass.
  if (path_points.size() <= 5 && !max_distance_reached) {
    // If downsampling removed too many from a short reference line,
    // retry without downsampling but still respect the distance limit.
    path_points.clear();
    accumulated_s = 0.0;
    last_added_s = 0.0;
    for (size_t i = start_index; i < ref_points.size(); ++i) {
      if (ref_points[i].x() > kMaxForwardLookaheadM) break;
      pnc::PathPoint pt;
      pt.set_x(ref_points[i].x());
      pt.set_y(ref_points[i].y());
      pt.set_z(0.0);
      if (i > 0) {
        const double dx = ref_points[i].x() - ref_points[i - 1].x();
        const double dy = ref_points[i].y() - ref_points[i - 1].y();
        const double segment_length = std::hypot(dx, dy);
        if (segment_length < 1e-8 && i > start_index) continue;
        if (i > start_index) accumulated_s += segment_length;
        pt.set_theta(std::atan2(dy, dx));
        pt.set_s(i > start_index ? accumulated_s : 0.0);
        if (i > 1) {
          const double prev_dx = ref_points[i - 1].x() - ref_points[i - 2].x();
          const double prev_dy = ref_points[i - 1].y() - ref_points[i - 2].y();
          const double prev_theta = std::atan2(prev_dy, prev_dx);
          const double dtheta = pt.theta() - prev_theta;
          const double normalized_dtheta =
              std::atan2(std::sin(dtheta), std::cos(dtheta));
          if (segment_length > 1.0e-6)
            pt.set_kappa(normalized_dtheta / segment_length);
        }
      } else {
        pt.set_theta(0.0);
        pt.set_s(0.0);
        pt.set_kappa(0.0);
      }
      path_points.push_back(pt);
    }
  }
}

bool FrenetTrajectoryPlanner::GetReference(double delta_s, double& l_ref,
                                           double& dl_ds_ref,
                                           double& d2l_ds2_ref,
                                           double* kappa_ref) const {
  if (!trajectory_valid_ || reference_path_.empty()) {
    l_ref = 0.0;
    dl_ds_ref = 0.0;
    d2l_ds2_ref = 0.0;
    if (kappa_ref) *kappa_ref = 0.0;
    return false;
  }

  // Clamp delta_s to the valid range.
  const double clamped_s = std::clamp(delta_s, 0.0, total_s_length_);

  l_ref = EvaluatePolynomial(clamped_s);
  dl_ds_ref = EvaluateDerivative(clamped_s);
  d2l_ds2_ref = EvaluateSecondDerivative(clamped_s);

  // Look up reference path curvature at the corresponding s-position.
  // Use binary search (s is monotonic) instead of O(n) linear scan.
  // The reference path s at the trajectory start is stored in start_s_.
  if (kappa_ref) {
    const double ref_s = start_s_ + clamped_s;
    double best_kappa = 0.0;
    if (!reference_path_.empty()) {
      auto comp = [](const pnc::PathPoint& pt, double s) {
        return pt.s() < s;
      };
      auto it = std::lower_bound(reference_path_.begin(),
                                 reference_path_.end(), ref_s, comp);
      if (it == reference_path_.begin()) {
        best_kappa = it->kappa();
      } else if (it == reference_path_.end()) {
        best_kappa = reference_path_.back().kappa();
      } else {
        const double diff_prev = std::fabs((it - 1)->s() - ref_s);
        const double diff_curr = std::fabs(it->s() - ref_s);
        best_kappa = (diff_prev < diff_curr) ? (it - 1)->kappa()
                                             : it->kappa();
      }
    }
    *kappa_ref = best_kappa;
  }

  return true;
}

// static
bool FrenetTrajectoryPlanner::ComputeQuinticCoefficients(
    double l0, double dl0, double ddl0, double l1, double dl1, double ddl1,
    double ds, std::array<double, 6>& coeffs) {
  if (ds < kEpsilon) {
    return false;
  }
  if (!std::isfinite(l0) || !std::isfinite(dl0) || !std::isfinite(ddl0) ||
      !std::isfinite(l1) || !std::isfinite(dl1) || !std::isfinite(ddl1)) {
    return false;
  }

  const double ds2 = ds * ds;
  const double ds3 = ds2 * ds;
  const double ds4 = ds3 * ds;
  const double ds5 = ds4 * ds;

  // Quintic polynomial: l(s) = c0 + c1*s + c2*s^2 + c3*s^3 + c4*s^4 + c5*s^5
  //
  // Boundary conditions:
  //   l(0)  = l0,   l'(0)  = dl0,   l''(0)  = ddl0
  //   l(ds) = l1,   l'(ds) = dl1,   l''(ds) = ddl1
  //
  // Solution:
  //   c0 = l0
  //   c1 = dl0
  //   c2 = ddl0 / 2
  //   c3 = (20*l1 - 20*l0 - 12*dl0*ds - 8*dl1*ds - 3*ddl0*ds2 + ddl1*ds2) / (2*ds3)
  //   c4 = (30*l0 - 30*l1 + 16*dl0*ds + 14*dl1*ds + 3*ddl0*ds2 - 2*ddl1*ds2) / (2*ds4)
  //   c5 = (12*l1 - 12*l0 - 6*dl0*ds - 6*dl1*ds - ddl0*ds2 + ddl1*ds2) / (2*ds5)

  coeffs[0] = l0;
  coeffs[1] = dl0;
  coeffs[2] = ddl0 / 2.0;

  const double tmp = l1 - l0;
  coeffs[3] = (20.0 * tmp - (12.0 * dl0 + 8.0 * dl1) * ds -
               (3.0 * ddl0 - ddl1) * ds2) /
              (2.0 * ds3);
  coeffs[4] = (30.0 * (-tmp) + (16.0 * dl0 + 14.0 * dl1) * ds +
               (3.0 * ddl0 - 2.0 * ddl1) * ds2) /
              (2.0 * ds4);
  coeffs[5] = (12.0 * tmp - (6.0 * dl0 + 6.0 * dl1) * ds -
               (ddl0 - ddl1) * ds2) /
              (2.0 * ds5);

  return true;
}

double FrenetTrajectoryPlanner::EvaluatePolynomial(double s) const {
  // Horner's method: l(s) = c0 + s*(c1 + s*(c2 + s*(c3 + s*(c4 + s*c5))))
  return coeffs_[0] +
         s * (coeffs_[1] +
              s * (coeffs_[2] +
                   s * (coeffs_[3] + s * (coeffs_[4] + s * coeffs_[5]))));
}

double FrenetTrajectoryPlanner::EvaluateDerivative(double s) const {
  // l'(s) = c1 + 2*c2*s + 3*c3*s^2 + 4*c4*s^3 + 5*c5*s^4
  return coeffs_[1] + s * (2.0 * coeffs_[2] +
                           s * (3.0 * coeffs_[3] +
                                s * (4.0 * coeffs_[4] + s * 5.0 * coeffs_[5])));
}

double FrenetTrajectoryPlanner::EvaluateSecondDerivative(double s) const {
  // l''(s) = 2*c2 + 6*c3*s + 12*c4*s^2 + 20*c5*s^3
  return 2.0 * coeffs_[2] +
         s * (6.0 * coeffs_[3] +
              s * (12.0 * coeffs_[4] + s * 20.0 * coeffs_[5]));
}



}  // namespace safety
}  // namespace deepway