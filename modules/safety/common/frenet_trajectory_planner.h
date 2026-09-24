/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_FRENET_TRAJECTORY_PLANNER_H_
#define SAFETY_COMMON_FRENET_TRAJECTORY_PLANNER_H_

#include <array>
#include <limits>
#include <vector>

#include "pnc_point.pb.h"

namespace deepway {
namespace safety {

// ---------------------------------------------------------------------------
// FrenetTrajectoryPlanner
//
// Generates a smooth lateral-offset trajectory in the Frenet (s,l) domain
// using a quintic polynomial l(s).  The reference path provides the road
// centerline; the planner computes a trajectory from the current Frenet
// state (l, dl/ds) to a target lateral offset.
//
// Two modes:
//   AVOID   — steer away from obstacle (l → desired_d)
//   RECOVERY — return to reference path   (l → 0)
//
// Sticky target: the target lateral offset ramps smoothly at a limited rate
// instead of jumping.  During AVOID, the target never decreases (freeze),
// preventing oscillation.  During RECOVERY, it ramps back to 0.
//
// Stitching: each frame tries to start the new trajectory from the state
// expected by the previous frame's trajectory at t+dt (0.1s ahead), ensuring
// frame-to-frame continuity.  Falls back to the vehicle's actual state when
// stitching is unavailable or the lateral error is too large.
//
// Usage:
//   1. SetReferencePath(path_points)      — one-time or per re-plan
//   2. UpdateStickyTarget(raw_target,      — every frame, smooths the goal
//                           can_decrease)
//   3. GenerateTrajectory(...)             — every frame, uses stitched
//                                            start if available
//   4. GetReference(delta_s, ...)          — every frame, fetches the
//                                            planned Frenet state at a
//                                            given arc-length offset
// ---------------------------------------------------------------------------
class FrenetTrajectoryPlanner {
 public:
  enum class TrajectoryMode {
    AVOID = 0,     // Steer away from obstacle
    RECOVERY = 1,  // Return to reference path
  };

  // Error codes for trajectory generation diagnostics.
  enum class ErrorCode {
    kSuccess = 0,
    kCoefficientFailure = 1,   // Quintic coefficient computation failed
    kBoundaryViolation = 2,     // Trajectory exceeds lane boundaries
    kExcessiveAcceleration = 3, // Lateral acceleration exceeds limit
    kStitchRejected = 4,        // Stitching rejected (large lateral error)
  };

  // A single point on the planned trajectory.
  struct TrajectoryPoint {
    double s = 0.0;        // arc-length from start [m]
    double l = 0.0;        // lateral offset [m]
    double dl_ds = 0.0;    // first derivative [dimensionless]
    double ddl_ds2 = 0.0;  // second derivative [1/m]
  };

  FrenetTrajectoryPlanner() = default;
  ~FrenetTrajectoryPlanner() = default;

  // Reset all internal state (including sticky target and stitching).
  void Reset();

  // Set the reference (centerline) path.  The path_points must have valid
  // x, y, s, theta, kappa fields.
  void SetReferencePath(const std::vector<pnc::PathPoint>& path_points);

  // -----------------------------------------------------------------------
  // UpdateStickyTarget
  //
  // Smoothly ramps the internal sticky target toward raw_target at a limited
  // rate, preventing abrupt jumps in the goal offset.
  //
  // @param raw_target   Desired lateral offset [m] (e.g. desired_d or 0.0).
  // @param can_decrease If false, the sticky target will never decrease
  //                     (i.e. it freezes in place).  Set to false during
  //                     AVOID to prevent snapping back toward center.
  //                     Set to true during RECOVERY to allow return to 0.
  // -----------------------------------------------------------------------
  void UpdateStickyTarget(double raw_target, bool can_decrease);

  // Current sticky target value [m].  Used as the goal for the trajectory.
  double GetStickyTarget() const { return sticky_target_l_; }

  // Override the sticky target directly (used for overshoot correction when
  // the vehicle's actual lateral offset exceeds the ramping target, to
  // prevent the planner from steering back toward the obstacle).
  void set_sticky_target_l(double val) { sticky_target_l_ = val; }

  // Set the maximum rate of change of the sticky target [m/s of time].
  // Default is 0.50 m/s.  Lower values produce smoother transitions.
  void set_max_target_rate_mps(double rate) { max_target_rate_mps_ = rate; }

  // Get the last error code from trajectory generation.
  ErrorCode last_error() const { return last_error_; }

  // -----------------------------------------------------------------------
  // GenerateTrajectory
  //
  // Generates a quintic polynomial lateral-offset trajectory l(s) from the
  // current Frenet state to a target lateral offset.  Internally handles
  // stitching (frame-to-frame continuity) when vehicle_l is provided.
  //
  // @param current_l        Current lateral offset (Frenet l, [m]).
  //                         When stitching is active, this is the stitched
  //                         starting l.  Otherwise the vehicle's actual l.
  // @param current_l_dot    Current dl/ds [dimensionless].
  // @param target_l         Desired lateral offset at the end of the
  //                         trajectory [m].  Use GetStickyTarget().
  // @param v_kph            Vehicle speed [km/h]; used to compute the
  //                         planning horizon in s (arc-length).
  // @param boundary_valid   True if lane-boundary constraints are available.
  // @param max_left         Maximum allowed leftward offset [m].
  // @param max_right        Maximum allowed rightward offset [m].
  // @param vehicle_l        Vehicle's actual lateral offset [m].  When set
  //                         to a finite value, stitching is attempted
  //                         internally.  Pass NaN to skip stitching.
  // @param max_stitch_err   Maximum allowed lateral error between the
  //                         stitched state and the actual vehicle position
  //                         [m].  Default: 1.2 (matches HARD_REPLAN_LAT_ERR).
  // @param save_trajectory  If true, saves the generated trajectory for
  //                         next-frame stitching.
  //
  // @return true if the trajectory was successfully generated.
  // -----------------------------------------------------------------------
  bool GenerateTrajectory(double current_l, double current_l_dot,
                          double target_l, double v_kph,
                          bool boundary_valid, double max_left,
                          double max_right,
                          double vehicle_l = std::numeric_limits<double>::quiet_NaN(),
                          double max_stitch_err = 1.2,
                          bool save_trajectory = true);

  // -----------------------------------------------------------------------
  // GetReference
  //
  // Returns the planned Frenet state at arc-length offset delta_s from the
  // start of the trajectory, plus the reference path curvature at that
  // point (interpolated from the stored reference path).
  //
  // @param delta_s   Arc-length offset from the start of the trajectory [m].
  // @param l_ref     [out] Planned lateral offset [m].
  // @param dl_ds_ref [out] First derivative dl/ds [dimensionless].
  // @param d2l_ds2_ref [out] Second derivative d²l/ds² [1/m].
  // @param kappa_ref [out] Reference path curvature at the corresponding
  //                    s [1/m].  Pass nullptr to skip curvature lookup.
  //
  // @return true if delta_s is within the valid trajectory range.
  // -----------------------------------------------------------------------
  bool GetReference(double delta_s, double& l_ref, double& dl_ds_ref,
                    double& d2l_ds2_ref,
                    double* kappa_ref = nullptr) const;

  // Total arc-length of the planned trajectory [m].
  double GetTotalArcLength() const { return total_s_length_; }

  // Target lateral offset of the planned trajectory [m].
  double GetTargetOffset() const { return target_l_; }

  // Current trajectory mode.
  TrajectoryMode GetMode() const { return mode_; }
  void SetMode(TrajectoryMode mode) { mode_ = mode; }

  // Whether a valid trajectory has been generated.
  bool HasTrajectory() const { return trajectory_valid_; }

  // Access the reference path (const).
  const std::vector<pnc::PathPoint>& GetReferencePath() const {
    return reference_path_;
  }

  // ---------------------------------------------------------------------
  // ComputeEgoFrenetState (static)
  //
  // Computes the ego vehicle's Frenet frame state (s, l, l_dot,
  // heading_error) by projecting the ego pose onto the reference path.
  // This is a pure mathematical helper that does not depend on any
  // planner or controller state.
  //
  // @param reference_path  The reference (centerline) path with valid
  //                         x, y, s, theta, kappa fields.
  // @param ego_x, ego_y, ego_heading
  //                         Ego pose in the same coordinate frame as the
  //                         reference path.
  // @param ego_vx, ego_vy  Ego velocity in the vehicle body frame [m/s].
  // @param s               [out] Arc-length coordinate [m].
  // @param l               [out] Lateral offset (signed) [m].
  // @param l_dot           [out] dl/ds [dimensionless].
  // @param heading_error   [out] Ego heading minus path heading [rad].
  // @return true on success, false if the path is empty or the
  //         denominator (1 - kappa*l) is near zero.
  // ---------------------------------------------------------------------
  static bool ComputeEgoFrenetState(
      const std::vector<pnc::PathPoint>& reference_path,
      double ego_x, double ego_y, double ego_heading,
      double ego_vx, double ego_vy,
      double& s, double& l, double& l_dot, double& heading_error);

  // ---------------------------------------------------------------------
  // ConvertReferenceLineToPathPoints (static)
  //
  // Converts a list of raw reference line points (Point2D in the vehicle
  // FLU frame) into a PathPoint vector with computed s, theta, and kappa
  // fields.  Points behind the vehicle (x < 0) are excluded.
  //
  // @param ref_points   Input raw reference line points (FLU frame).
  // @param path_points  [out] Output PathPoint vector.
  // ---------------------------------------------------------------------
  static void ConvertReferenceLineToPathPoints(
      const std::vector<pnc::Point2D>& ref_points,
      std::vector<pnc::PathPoint>& path_points);

  // Enable/disable verbose debug log for generated trajectory points.
  // Default: false.  Set from SafetyConfig::enable_frenet_debug_log.
  void set_enable_debug_log(bool enable) { enable_debug_log_ = enable; }

 private:
  // Reference path (centerline).
  std::vector<pnc::PathPoint> reference_path_;

  // Quintic polynomial coefficients for l(s).
  std::array<double, 6> coeffs_;

  // Boundary conditions and state.
  double start_l_ = 0.0;
  double start_l_dot_ = 0.0;
  double target_l_ = 0.0;
  double total_s_length_ = 0.0;  // Total arc-length of the planned segment.

  TrajectoryMode mode_ = TrajectoryMode::AVOID;
  bool trajectory_valid_ = false;

  // ---- Sticky target ----
  // Smoothly ramped target offset that prevents abrupt jumps.
  double sticky_target_l_ = 0.0;
  bool sticky_initialized_ = false;

  // Maximum rate of change of the sticky target [m/s of time].
  // At 10 Hz planning, this gives ~0.05 m per frame.
  double max_target_rate_mps_ = 0.50;

  // Last error code from trajectory generation.
  ErrorCode last_error_ = ErrorCode::kSuccess;

  // Enable verbose debug logs for generated trajectory points.
  bool enable_debug_log_ = false;

  // Reference path arc-length s at the start of the current trajectory [m].
  // Used by GetReference to interpolate reference path curvature.
  double start_s_ = 0.0;

  // ---- Stitching ----
  // Saved previous trajectory for frame-to-frame continuity.
  std::array<double, 6> prev_coeffs_;
  double prev_total_s_length_ = 0.0;
  bool has_previous_trajectory_ = false;

  // -----------------------------------------------------------------------
  // Compute quintic polynomial coefficients from Frenet boundary conditions.
  //
  //   l(s) = c0 + c1*s + c2*s^2 + c3*s^3 + c4*s^4 + c5*s^5
  //
  // Boundary conditions at s=0 and s=ds:
  //   l(0)  = l0,  l'(0)  = dl0,  l''(0)  = ddl0
  //   l(ds) = l1,  l'(ds) = dl1,  l''(ds) = ddl1
  // -----------------------------------------------------------------------
  static bool ComputeQuinticCoefficients(double l0, double dl0, double ddl0,
                                         double l1, double dl1, double ddl1,
                                         double ds,
                                         std::array<double, 6>& coeffs);

  // Evaluate the polynomial at a given s.
  double EvaluatePolynomial(double s) const;

  // Evaluate the first derivative at a given s.
  double EvaluateDerivative(double s) const;

  // Evaluate the second derivative at a given s.
  double EvaluateSecondDerivative(double s) const;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_FRENET_TRAJECTORY_PLANNER_H_