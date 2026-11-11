/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_path.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "common/geometry/geometry2d.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kMinIntervalM = 1.0e-3;
constexpr double kMinTrajectoryS = 1.0;
constexpr double kMaxTrajectoryS = 80.0;
constexpr double kSpeedToHorizonFactor = 3.0;
constexpr double kMinHorizonM = 8.0;
constexpr double kMaxHorizonM = 50.0;
constexpr double kSampleStepM = 1.0;
constexpr double kMaxAbsStartLDot = 2.0;
// Upper bound for the adaptive ELKA pursuit lookahead when unset by config.
constexpr double kDefaultMaxLookaheadM = 20.0;

struct RefSample {
  double x = 0.0;
  double y = 0.0;
  double s = 0.0;
  double theta = 0.0;
  double kappa = 0.0;
};

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.s);
}

void AppendRefPoint(double x, double y, std::vector<RefSample>* reference) {
  if (reference == nullptr || !std::isfinite(x) || !std::isfinite(y)) {
    return;
  }
  if (reference->empty()) {
    RefSample sample;
    sample.x = x;
    sample.y = y;
    sample.s = 0.0;
    reference->push_back(sample);
    return;
  }
  RefSample& previous = reference->back();
  const double dx = x - previous.x;
  const double dy = y - previous.y;
  const double ds = std::hypot(dx, dy);
  if (ds < kMinIntervalM) {
    return;
  }
  RefSample sample;
  sample.x = x;
  sample.y = y;
  sample.s = previous.s + ds;
  sample.theta = std::atan2(dy, dx);
  if (reference->size() == 1 && std::fabs(previous.theta) <= geom::kEpsilon) {
    previous.theta = sample.theta;
  }
  if (reference->size() >= 2) {
    const double dtheta = geom::NormalizeAngle(sample.theta - previous.theta);
    sample.kappa = dtheta / ds;
  }
  reference->push_back(sample);
}

std::vector<RefSample> BuildReferenceFromLead(const WorldModel& world_model) {
  std::vector<RefSample> reference;
  if (!world_model.HasLeadReferenceLine()) {
    return reference;
  }
  const auto& line = world_model.QueryLeadReferenceLine();
  reference.reserve(line.points.size());
  for (const auto& point : line.points) {
    AppendRefPoint(point.x, point.y, &reference);
  }
  return reference;
}

std::vector<RefSample> BuildReferenceFromTrajectory(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points) {
  std::vector<RefSample> reference;
  reference.reserve(trajectory_points.size());
  for (const auto& point : trajectory_points) {
    if (!IsUsableTrajectoryPoint(point)) {
      continue;
    }
    AppendRefPoint(point.x, point.y, &reference);
  }
  return reference;
}

bool ProjectToReference(const std::vector<RefSample>& reference, double x,
                        double y, double* s, double* l, double* theta,
                        double* kappa,
                        std::size_t* forward_segment = nullptr) {
  if (s == nullptr || l == nullptr || theta == nullptr || kappa == nullptr ||
      reference.size() < 2) {
    return false;
  }
  double best_distance_sq = std::numeric_limits<double>::infinity();
  bool found = false;
  const std::size_t first = forward_segment == nullptr
      ? 1U : std::max<std::size_t>(1U, *forward_segment);
  for (std::size_t i = first; i < reference.size(); ++i) {
    const RefSample& a = reference[i - 1];
    const RefSample& b = reference[i];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_sq = dx * dx + dy * dy;
    if (length_sq < kMinIntervalM * kMinIntervalM) {
      continue;
    }
    double ratio = ((x - a.x) * dx + (y - a.y) * dy) / length_sq;
    ratio = geom::Clamp(ratio, 0.0, 1.0);
    const double px = a.x + ratio * dx;
    const double py = a.y + ratio * dy;
    const double offset_x = x - px;
    const double offset_y = y - py;
    const double distance_sq = offset_x * offset_x + offset_y * offset_y;
    if (forward_segment != nullptr && found &&
        distance_sq > best_distance_sq + geom::kEpsilon) {
      break;
    }
    if (distance_sq >= best_distance_sq) {
      continue;
    }
    const double length = std::sqrt(length_sq);
    best_distance_sq = distance_sq;
    *s = a.s + ratio * length;
    *l = (dx * offset_y - dy * offset_x) / length;
    *theta = std::atan2(dy, dx);
    *kappa = a.kappa + ratio * (b.kappa - a.kappa);
    found = std::isfinite(*s) && std::isfinite(*l);
    if (forward_segment != nullptr && found) {
      *forward_segment = i;
    }
  }
  return found;
}

bool InterpolateReference(const std::vector<RefSample>& reference, double s,
                          RefSample* sample) {
  if (sample == nullptr || reference.size() < 2) {
    return false;
  }
  if (s <= reference.front().s) {
    *sample = reference.front();
    return true;
  }
  if (s >= reference.back().s) {
    *sample = reference.back();
    return true;
  }
  auto it = std::upper_bound(
      reference.begin(), reference.end(), s,
      [](double value, const RefSample& point) { return value < point.s; });
  if (it == reference.begin()) {
    *sample = reference.front();
    return true;
  }
  const RefSample& b = *it;
  const RefSample& a = *std::prev(it);
  const double ds = b.s - a.s;
  const double ratio = ds > geom::kEpsilon ? (s - a.s) / ds : 0.0;
  sample->x = a.x + ratio * (b.x - a.x);
  sample->y = a.y + ratio * (b.y - a.y);
  sample->s = s;
  sample->theta = a.theta + ratio * geom::NormalizeAngle(b.theta - a.theta);
  sample->kappa = a.kappa + ratio * (b.kappa - a.kappa);
  return true;
}

bool ComputeQuinticCoefficients(double l0, double dl0, double ddl0, double l1,
                                double dl1, double ddl1, double ds,
                                std::array<double, 6>* coeffs) {
  if (coeffs == nullptr || ds < geom::kEpsilon) {
    return false;
  }
  const double ds2 = ds * ds;
  const double ds3 = ds2 * ds;
  const double ds4 = ds3 * ds;
  const double ds5 = ds4 * ds;
  (*coeffs)[0] = l0;
  (*coeffs)[1] = dl0;
  (*coeffs)[2] = ddl0 / 2.0;
  const double tmp = l1 - l0;
  (*coeffs)[3] = (20.0 * tmp - (12.0 * dl0 + 8.0 * dl1) * ds -
                  (3.0 * ddl0 - ddl1) * ds2) /
                 (2.0 * ds3);
  (*coeffs)[4] = (30.0 * (-tmp) + (16.0 * dl0 + 14.0 * dl1) * ds +
                  (3.0 * ddl0 - 2.0 * ddl1) * ds2) /
                 (2.0 * ds4);
  (*coeffs)[5] = (12.0 * tmp - (6.0 * dl0 + 6.0 * dl1) * ds -
                  (ddl0 - ddl1) * ds2) /
                 (2.0 * ds5);
  return true;
}

double EvaluateQuintic(const std::array<double, 6>& coeffs, double s) {
  return coeffs[0] +
         s * (coeffs[1] +
              s * (coeffs[2] +
                   s * (coeffs[3] + s * (coeffs[4] + s * coeffs[5]))));
}

double EvaluateQuinticDerivative(const std::array<double, 6>& coeffs,
                                 double s) {
  return coeffs[1] +
         s * (2.0 * coeffs[2] +
              s * (3.0 * coeffs[3] + s * (4.0 * coeffs[4] + s * 5.0 * coeffs[5])));
}

double EvaluateQuinticSecondDerivative(const std::array<double, 6>& coeffs,
                                       double s) {
  return 2.0 * coeffs[2] +
         s * (6.0 * coeffs[3] + s * (12.0 * coeffs[4] + s * 20.0 * coeffs[5]));
}

// dl/ds that makes the first path heading match the ego heading in vehicle
// frame (ego heading is 0). vy=0 reduces to (1-kappa*l)*tan(heading_error).
double StartLDotFromEgoHeading(double speed_mps, double vy,
                               double heading_error, double denom) {
  const double s_dot_num = speed_mps * std::cos(heading_error) -
                           vy * std::sin(heading_error);
  if (std::fabs(denom) <= 1.0e-6 || std::fabs(s_dot_num) <= 1.0e-6) {
    return 0.0;
  }
  const double l_dot =
      (speed_mps * std::sin(heading_error) + vy * std::cos(heading_error)) *
      denom / s_dot_num;
  if (!std::isfinite(l_dot)) {
    return 0.0;
  }
  return geom::Clamp(l_dot, -kMaxAbsStartLDot, kMaxAbsStartLDot);
}

bool TryApplyStitch(const LateralEscapeQuinticStitch& prev_stitch,
                    double speed_mps, double vehicle_l, double max_stitch_err_m,
                    double* start_l, double* start_l_dot,
                    double* start_l_ddot) {
  if (start_l == nullptr || start_l_dot == nullptr || start_l_ddot == nullptr ||
      !prev_stitch.valid || prev_stitch.total_s_m <= geom::kEpsilon ||
      !std::isfinite(vehicle_l)) {
    return false;
  }
  const double stitch_s = geom::Clamp(std::max(speed_mps * 0.1, 0.5), 0.0,
                                      prev_stitch.total_s_m);
  double stitch_l = 0.0;
  double stitch_dl = 0.0;
  double stitch_ddl = 0.0;
  if (!prev_stitch.samples.empty()) {
    const auto& samples = prev_stitch.samples;
    auto upper = std::upper_bound(
        samples.begin(), samples.end(), stitch_s,
        [](double s, const LateralEscapeStitchSample& sample) {
          return s < sample.s;
        });
    const auto& b = upper == samples.end() ? samples.back() : *upper;
    const auto& a = upper == samples.begin() ? b : *std::prev(upper);
    const double ratio = b.s > a.s
        ? geom::Clamp((stitch_s - a.s) / (b.s - a.s), 0.0, 1.0) : 0.0;
    stitch_l = a.l + ratio * (b.l - a.l);
    stitch_dl = a.dl + ratio * (b.dl - a.dl);
    stitch_ddl = a.ddl + ratio * (b.ddl - a.ddl);
  } else {
    stitch_l = EvaluateQuintic(prev_stitch.coeffs, stitch_s);
    stitch_dl = EvaluateQuinticDerivative(prev_stitch.coeffs, stitch_s);
    stitch_ddl = EvaluateQuinticSecondDerivative(prev_stitch.coeffs, stitch_s);
  }
  if (!std::isfinite(stitch_l) || !std::isfinite(stitch_dl) ||
      !std::isfinite(stitch_ddl)) {
    return false;
  }
  if (std::fabs(stitch_l - vehicle_l) > std::max(0.0, max_stitch_err_m)) {
    return false;
  }
  *start_l = stitch_l;
  *start_l_dot = stitch_dl;
  *start_l_ddot = stitch_ddl;
  return true;
}

double QuinticMaxFrenetAy(const std::array<double, 6>& coeffs, double ds,
                          double speed_mps, double* at_s) {
  constexpr int kMaxCandidates = 20;
  double candidates[kMaxCandidates];
  int num_candidates = 0;
  candidates[num_candidates++] = 0.0;
  candidates[num_candidates++] = ds;
  const double c3 = coeffs[3];
  const double c4 = coeffs[4];
  const double c5 = coeffs[5];
  if (std::fabs(c5) > geom::kEpsilon) {
    const double a = 10.0 * c5;
    const double b = 4.0 * c4;
    const double c = c3;
    const double disc = b * b - 4.0 * a * c;
    if (disc >= 0.0) {
      const double sqrt_disc = std::sqrt(disc);
      const double r1 = (-b - sqrt_disc) / (2.0 * a);
      const double r2 = (-b + sqrt_disc) / (2.0 * a);
      if (r1 > 0.0 && r1 < ds && num_candidates < kMaxCandidates) {
        candidates[num_candidates++] = r1;
      }
      if (r2 > 0.0 && r2 < ds && num_candidates < kMaxCandidates) {
        candidates[num_candidates++] = r2;
      }
    }
  }
  const double adaptive_step = std::max(1.0, ds / 15.0);
  for (double s = adaptive_step; s < ds && num_candidates < kMaxCandidates;
       s += adaptive_step) {
    candidates[num_candidates++] = s;
  }

  double max_ay = 0.0;
  double max_s = 0.0;
  const double v2 = speed_mps * speed_mps;
  for (int i = 0; i < num_candidates; ++i) {
    const double ay =
        v2 * std::fabs(EvaluateQuinticSecondDerivative(coeffs, candidates[i]));
    if (ay >= max_ay) {
      max_ay = ay;
      max_s = candidates[i];
    }
  }
  if (at_s != nullptr) {
    *at_s = max_s;
  }
  return max_ay;
}

double ComputeLtcpDs(double speed_mps, double abs_delta_l,
                     double max_consider_path_s_m, double remaining_s) {
  const double horizon_s = geom::Clamp(speed_mps * kSpeedToHorizonFactor,
                                       kMinHorizonM, kMaxHorizonM);
  const double speed_based_s = speed_mps * 2.0;
  const double lat_based_s = geom::Clamp(abs_delta_l * 10.0, 20.0, 45.0);
  const double cap_s =
      std::min({horizon_s, kMaxTrajectoryS, max_consider_path_s_m, remaining_s});
  return geom::Clamp(std::max(lat_based_s, speed_based_s), kMinTrajectoryS,
                     std::max(kMinTrajectoryS, cap_s));
}

LateralEscapePathPoint FrenetToPathPoint(const RefSample& ref, double path_s,
                                         double l, double dl, double speed_mps) {
  LateralEscapePathPoint point;
  point.x = ref.x - l * std::sin(ref.theta);
  point.y = ref.y + l * std::cos(ref.theta);
  const double denom = 1.0 - ref.kappa * l;
  if (std::fabs(denom) > 1.0e-6) {
    point.theta = ref.theta + std::atan2(dl, denom);
  } else {
    point.theta = ref.theta;
  }
  point.s = path_s;
  point.v = std::max(0.0, speed_mps);
  point.relative_time =
      path_s / std::max(std::max(0.0, speed_mps), 1.0e-3);
  return point;
}

void FillPathCurvature(std::vector<LateralEscapePathPoint>* points) {
  if (points == nullptr || points->size() < 2U) {
    return;
  }
  for (std::size_t i = 1; i < points->size(); ++i) {
    auto& current = (*points)[i];
    const auto& previous = (*points)[i - 1];
    const double ds =
        std::hypot(current.x - previous.x, current.y - previous.y);
    if (ds <= geom::kEpsilon) {
      current.curvature = previous.curvature;
      continue;
    }
    current.curvature =
        geom::NormalizeAngle(current.theta - previous.theta) / ds;
  }
  (*points)[0].curvature = (*points)[1].curvature;
}

}  // namespace

LateralEscapePathPlan PlanElkaPursuitPath(
    const WorldModel& world_model, const EgoModel& ego_model, double target_l,
    const LateralEscapeConfig& escape_config, const ElkaConfig& elka_config,
    const LateralEscapeQuinticStitch& prev_stitch) {
  constexpr double kControllerDtSec = 0.2;
  constexpr int kControllerSteps = 15;
  constexpr double kDefaultLookaheadTimeSec = 1.0;
  constexpr double kMinLookaheadM = 5.0;
  constexpr double kLateralAccelerationLimitRatio = 0.95;
  constexpr double kDegToRad = 0.017453292519943295;
  LateralEscapePathPlan plan;
  plan.target_l_m = target_l;
  const auto fail = [&plan](const char* reason) {
    plan.reject_reason = reason;
    plan.stitch = {};
    return plan;
  };
  const auto reference = BuildReferenceFromLead(world_model);
  const double speed = ego_model.SpeedMpsOr(0.0);
  if (reference.size() < 2 || !std::isfinite(target_l) ||
      !std::isfinite(speed) || speed <= geom::kEpsilon) {
    return fail("elka pursuit: missing lead reference or forward motion");
  }
  double ego_s = 0.0;
  double ego_l = 0.0;
  double ref_theta = 0.0;
  double ref_kappa = 0.0;
  if (!ProjectToReference(reference, 0.0, 0.0, &ego_s, &ego_l,
                          &ref_theta, &ref_kappa)) {
    return fail("elka pursuit: invalid start projection");
  }
  double start_l = ego_l;
  double start_dl = 0.0;
  double start_ddl = 0.0;
  plan.stitch_used = TryApplyStitch(
      prev_stitch, speed, ego_l, escape_config.max_stitch_err_m,
      &start_l, &start_dl, &start_ddl);
  // The stitch re-seeds the start from the previous path one frame of travel
  // ahead.  When the ego lags, that point walks past the offset target and
  // keeps walking every frame, so the tracker measures a lateral error larger
  // than the correction actually owed and keeps commanding until the delayed
  // steering response overshoots.  Keep the start between the ego and the
  // target: it may lead the ego toward the correction, never past it.
  if (plan.stitch_used && elka_config.clamp_start_to_target) {
    const double lower_l = std::min(ego_l, target_l);
    const double upper_l = std::max(ego_l, target_l);
    const double clamped_start_l = geom::Clamp(start_l, lower_l, upper_l);
    if (std::fabs(clamped_start_l - start_l) > kMinIntervalM) {
      start_l = clamped_start_l;
      // The stitched slope and curvature describe a path that continued past
      // the target; keeping them would push the start back out again.
      start_dl = 0.0;
      start_ddl = 0.0;
    }
  }
  RefSample start_ref;
  InterpolateReference(reference, ego_s, &start_ref);
  LateralEscapePathPoint state;
  state.v = speed;
  if (plan.stitch_used) {
    state = FrenetToPathPoint(start_ref, 0.0, start_l, start_dl, speed);
    const double a = 1.0 - start_ref.kappa * start_l;
    const double norm_sq = a * a + start_dl * start_dl;
    if (a <= geom::kEpsilon || norm_sq <= geom::kEpsilon) {
      return fail("elka pursuit: singular stitched state");
    }
    state.curvature =
        (a * (start_ref.kappa * a + start_ddl) +
         2.0 * start_ref.kappa * start_dl * start_dl) /
        std::pow(norm_sq, 1.5);
  } else if (ego_model.HasState() &&
             std::isfinite(ego_model.State().yaw_rate)) {
    state.curvature = ego_model.State().yaw_rate / speed;
  }

  // Shift the LEAD once. Both matching and preview cursors only advance
  // during this rollout; a new frame seeds them from its own stitched pose.
  std::vector<RefSample> target;
  target.reserve(reference.size());
  for (const auto& ref : reference) {
    if (1.0 - ref.kappa * target_l <= geom::kEpsilon) {
      return fail("elka pursuit: singular offset reference");
    }
    AppendRefPoint(ref.x - target_l * std::sin(ref.theta),
                   ref.y + target_l * std::cos(ref.theta), &target);
  }
  double matched_s = 0.0;
  double unused_l = 0.0;
  double unused_theta = 0.0;
  double unused_kappa = 0.0;
  if (!ProjectToReference(target, state.x, state.y, &matched_s, &unused_l,
                          &unused_theta, &unused_kappa)) {
    return fail("elka pursuit: invalid target reference");
  }
  std::size_t match_segment = 1;
  while (match_segment + 1 < target.size() &&
         target[match_segment].s < matched_s) {
    ++match_segment;
  }
  std::size_t preview_segment = match_segment;
  std::size_t stitch_segment = 1;
  while (stitch_segment + 1 < reference.size() &&
         reference[stitch_segment].s < ego_s) {
    ++stitch_segment;
  }
  const double wheelbase = escape_config.tractor_wheel_base_m;
  const double ratio =
      pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
  const auto& limits = ego_model.CapabilityLimits();
  // Leave margin for the shared dynamics check's chord-based curvature.
  const double ay_limit = limits.max_lateral_acceleration_mps2 *
                          kLateralAccelerationLimitRatio;
  if (!std::isfinite(wheelbase) || wheelbase <= geom::kEpsilon ||
      !std::isfinite(ratio) || ratio <= geom::kEpsilon ||
      !std::isfinite(ay_limit) || ay_limit <= geom::kEpsilon ||
      !std::isfinite(limits.max_abs_steering_deg) ||
      limits.max_abs_steering_deg <= 0.0 ||
      !std::isfinite(limits.max_abs_steering_rate_degps) ||
      limits.max_abs_steering_rate_degps <= 0.0) {
    return fail("elka pursuit: invalid vehicle limits");
  }
  const double max_steer = std::min(
      std::atan(wheelbase * ay_limit / (speed * speed)),
      limits.max_abs_steering_deg * kDegToRad / ratio);
  const double max_steer_step =
      limits.max_abs_steering_rate_degps * kDegToRad / ratio * kControllerDtSec;
  double steering = std::atan(wheelbase * state.curvature);
  if (!plan.stitch_used && ego_model.HasChassis() &&
      ego_model.Chassis().steer_angle_valid &&
      std::isfinite(ego_model.Chassis().steer_angle_rad)) {
    steering = ego_model.Chassis().steer_angle_rad / ratio;
    state.curvature = std::tan(steering) / wheelbase;
  }
  const double lookahead_time_sec =
      std::isfinite(elka_config.pursuit_lookahead_sec) &&
              elka_config.pursuit_lookahead_sec > geom::kEpsilon
          ? elka_config.pursuit_lookahead_sec
          : kDefaultLookaheadTimeSec;
  // Pure pursuit demands kappa = 2*dl/d^2, so with a fixed lookahead the
  // demand exceeds the limit as soon as |dl| > kappa_max*d^2/2 -- a 1.2 m
  // offset at the 5 m floor already saturates, and 1.96 m wants 1.55x the
  // limit. The demand is then clamped, so the rollout would integrate at the
  // limit without ever closing the error: the frame reports a saturated wheel
  // angle and every following frame repeats it. Lengthen the lookahead to the
  // distance that keeps the demand inside the limit instead.
  const double kappa_max =
      std::tan(max_steer) / std::max(wheelbase, geom::kEpsilon);
  double lookahead = std::max(kMinLookaheadM, speed * lookahead_time_sec);
  const double initial_dl = std::fabs(target_l - start_l);
  if (kappa_max > geom::kEpsilon && std::isfinite(initial_dl) &&
      initial_dl > geom::kEpsilon) {
    lookahead = std::max(lookahead, std::sqrt(2.0 * initial_dl / kappa_max));
  }
  const double max_lookahead_m =
      std::isfinite(elka_config.max_pursuit_lookahead_m) &&
              elka_config.max_pursuit_lookahead_m > kMinLookaheadM
          ? elka_config.max_pursuit_lookahead_m
          : kDefaultMaxLookaheadM;
  lookahead = std::min(lookahead, max_lookahead_m);
  const auto append_state = [&]() {
    plan.points.push_back(state);
    double s = 0.0;
    double l = 0.0;
    double theta = 0.0;
    double kappa = 0.0;
    if (!ProjectToReference(reference, state.x, state.y, &s, &l, &theta,
                            &kappa, &stitch_segment)) {
      return false;
    }
    const double angle = geom::NormalizeAngle(state.theta - theta);
    const double a = 1.0 - kappa * l;
    if (a <= geom::kEpsilon || std::cos(angle) <= geom::kEpsilon) {
      return false;
    }
    LateralEscapeStitchSample sample;
    sample.s = s - ego_s;
    sample.l = l;
    sample.dl = a * std::tan(angle);
    sample.ddl = (state.curvature *
                      std::pow(a * a + sample.dl * sample.dl, 1.5) -
                  kappa * a * a - 2.0 * kappa * sample.dl * sample.dl) / a;
    if (!std::isfinite(sample.ddl) ||
        (!plan.stitch.samples.empty() &&
         sample.s <= plan.stitch.samples.back().s + geom::kEpsilon)) {
      return false;
    }
    plan.stitch.samples.push_back(sample);
    return true;
  };
  if (!append_state()) {
    return fail("elka pursuit: non-forward start state");
  }
  for (int step = 0; step < kControllerSteps; ++step) {
    if (!ProjectToReference(target, state.x, state.y, &matched_s, &unused_l,
                            &unused_theta, &unused_kappa, &match_segment)) {
      return fail("elka pursuit: target match failed");
    }
    // The adaptive lookahead can reach past the end of the LEAD reference. Cap
    // it to the remaining reference instead of rejecting the whole plan; the
    // shorter step only raises the demand, which is clamped by max_steer.
    const double remaining_s = target.back().s - matched_s;
    if (!(remaining_s > kMinLookaheadM)) {
      return fail("elka pursuit: insufficient forward reference");
    }
    const double effective_lookahead = std::min(lookahead, remaining_s);
    const double effective_preview_s = matched_s + effective_lookahead;
    preview_segment = std::max(preview_segment, match_segment);
    while (preview_segment + 1 < target.size() &&
           target[preview_segment].s < effective_preview_s) {
      ++preview_segment;
    }
    const auto& b = target[preview_segment];
    const auto& a = target[preview_segment - 1];
    const double t = geom::Clamp(
        (effective_preview_s - a.s) / (b.s - a.s), 0.0, 1.0);
    const double dx = a.x + t * (b.x - a.x) - state.x;
    const double dy = a.y + t * (b.y - a.y) - state.y;
    const double forward = std::cos(state.theta) * dx + std::sin(state.theta) * dy;
    const double lateral = -std::sin(state.theta) * dx + std::cos(state.theta) * dy;
    if (forward <= geom::kEpsilon) {
      return fail("elka pursuit: preview is not ahead");
    }
    const double desired = geom::Clamp(
        std::atan(wheelbase * 2.0 * lateral / (dx * dx + dy * dy)),
        -max_steer, max_steer);
    steering += geom::Clamp(desired - steering, -max_steer_step, max_steer_step);
    const double curvature = std::tan(steering) / wheelbase;
    // Keep search-path spatial sampling (<=1m). Only the controller updates
    // every 0.2s; the held command is integrated exactly along each arc.
    const int substeps = std::max(1, static_cast<int>(std::ceil(
        speed * kControllerDtSec / kSampleStepM)));
    const double dt = kControllerDtSec / substeps;
    const double ds = speed * dt;
    for (int substep = 0; substep < substeps; ++substep) {
      const double next_theta = state.theta + ds * curvature;
      if (std::fabs(curvature) > geom::kEpsilon) {
        state.x += (std::sin(next_theta) - std::sin(state.theta)) / curvature;
        state.y += (std::cos(state.theta) - std::cos(next_theta)) / curvature;
      } else {
        state.x += ds * std::cos(state.theta);
        state.y += ds * std::sin(state.theta);
      }
      state.theta = geom::NormalizeAngle(next_theta);
      state.curvature = curvature;
      state.s += ds;
      state.relative_time = step * kControllerDtSec + (substep + 1) * dt;
      if (!append_state()) {
        return fail("elka pursuit: reference exhausted or path is not forward");
      }
    }
  }
  plan.stitch.valid = true;
  plan.stitch.total_s_m = plan.stitch.samples.back().s;
  return plan;
}

namespace {

LateralEscapePathPlan PlanPathToTargetL(
    const WorldModel& world_model, const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    double target_l, const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch,
    double max_lateral_acceleration_mps2, bool fit_acceleration_limit) {
  LateralEscapePathPlan plan;
  if (!std::isfinite(target_l)) {
    plan.reject_reason = "ltcp avoidance path empty";
    return plan;
  }

  std::vector<RefSample> reference = BuildReferenceFromLead(world_model);
  if (reference.size() < 2) {
    reference = BuildReferenceFromTrajectory(fallback_trajectory);
  }
  if (reference.size() < 2) {
    plan.reject_reason = "ltcp avoidance path empty";
    return plan;
  }

  double ego_s = 0.0;
  double ego_l = 0.0;
  double ego_theta = 0.0;
  double ego_kappa = 0.0;
  if (!ProjectToReference(reference, 0.0, 0.0, &ego_s, &ego_l, &ego_theta,
                          &ego_kappa)) {
    plan.reject_reason = "ltcp avoidance path empty";
    return plan;
  }

  const double remaining_s = reference.back().s - ego_s;
  if (remaining_s < kMinTrajectoryS) {
    plan.reject_reason = "ltcp avoidance path empty";
    return plan;
  }

  double clamped_target_l = target_l;

  const double speed_mps = std::max(0.0, ego_model.SpeedMpsOr(0.0));
  const double vy =
      ego_model.HasState() && std::isfinite(ego_model.State().lateral_speed_mps)
          ? ego_model.State().lateral_speed_mps
          : 0.0;
  const double heading_error = geom::NormalizeAngle(0.0 - ego_theta);
  const double denom = 1.0 - ego_kappa * ego_l;
  double start_l = ego_l;
  double start_l_dot =
      StartLDotFromEgoHeading(speed_mps, vy, heading_error, denom);
  double start_l_ddot = 0.0;
  plan.stitch_used =
      TryApplyStitch(prev_stitch, speed_mps, ego_l,
                     escape_config.max_stitch_err_m, &start_l, &start_l_dot,
                     &start_l_ddot);

  // Stitch/HOLD may still zero a slope that cannot stop at the same l.
  // Fresh SEARCH keeps the current-heading l' so s=0 matches ego yaw.
  if (plan.stitch_used) {
    if (std::fabs(clamped_target_l - start_l) < 1.0e-6) {
      start_l_dot = 0.0;
      start_l_ddot = 0.0;
    } else if ((clamped_target_l - start_l) * start_l_dot < 0.0) {
      start_l_dot = 0.0;
      start_l_ddot = 0.0;
    }
  }

  double ds = ComputeLtcpDs(speed_mps, std::fabs(clamped_target_l - start_l),
                            escape_config.max_consider_path_s_m, remaining_s);
  const double ay_limit = max_lateral_acceleration_mps2 > geom::kEpsilon
                              ? max_lateral_acceleration_mps2
                              : 3.0;
  const double path_end =
      std::min(escape_config.max_consider_path_s_m, remaining_s);
  // A nonzero initial slope/stitch changes the simple ay ~ 1/ds^2 scaling.
  // Recompute coefficients and the analytic peak after each bounded adjustment.
  const double fit_limit = fit_acceleration_limit ? 0.98 * ay_limit : ay_limit;
  std::array<double, 6> coeffs{};
  for (int attempt = 0; attempt < 4; ++attempt) {
    if (!ComputeQuinticCoefficients(start_l, start_l_dot, start_l_ddot,
                                    clamped_target_l, 0.0, 0.0, ds, &coeffs)) {
      plan.reject_reason = "ltcp avoidance path empty";
      return plan;
    }
    plan.max_frenet_ay_mps2 =
        QuinticMaxFrenetAy(coeffs, ds, speed_mps, nullptr);
    if (!fit_acceleration_limit || plan.max_frenet_ay_mps2 <= fit_limit ||
        ds >= path_end - geom::kEpsilon || attempt == 3) {
      break;
    }
    ds = std::min(
        path_end,
        ds * std::max(1.05, std::sqrt(plan.max_frenet_ay_mps2 / fit_limit)));
  }

  plan.stitch.valid = true;
  plan.stitch.acceleration_limited = fit_acceleration_limit;
  plan.stitch.coeffs = coeffs;
  plan.stitch.total_s_m = ds;
  plan.target_l_m = clamped_target_l;
  if (!std::isfinite(plan.max_frenet_ay_mps2) ||
      plan.max_frenet_ay_mps2 > ay_limit) {
    plan.reject_reason = "ltcp excessive lateral acceleration";
  }

  std::vector<double> sample_s;
  sample_s.reserve(static_cast<std::size_t>(path_end / kSampleStepM) + 3);
  for (double s = 0.0; s < path_end - 0.5 * kSampleStepM; s += kSampleStepM) {
    sample_s.push_back(s);
  }
  if (sample_s.empty() || sample_s.back() + geom::kEpsilon < ds) {
    sample_s.push_back(ds);
  }
  if (sample_s.back() + geom::kEpsilon < path_end) {
    sample_s.push_back(path_end);
  }

  plan.points.reserve(sample_s.size());
  for (double path_s : sample_s) {
    RefSample ref;
    if (!InterpolateReference(reference, ego_s + path_s, &ref)) {
      continue;
    }
    const double eval_s = std::min(path_s, ds);
    const double l = path_s <= ds + geom::kEpsilon
                         ? EvaluateQuintic(coeffs, eval_s)
                         : clamped_target_l;
    const double dl = path_s <= ds + geom::kEpsilon
                          ? EvaluateQuinticDerivative(coeffs, eval_s)
                          : 0.0;
    plan.points.emplace_back(
        FrenetToPathPoint(ref, path_s, l, dl, speed_mps));
  }
  FillPathCurvature(&plan.points);
  if (plan.points.size() < 2 && plan.reject_reason.empty()) {
    plan.reject_reason = "ltcp avoidance path empty";
  }
  return plan;
}

}  // namespace

LateralEscapePathPlan PlanLateralEscapePathToTargetL(
    const WorldModel& world_model, const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    double target_l, const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch,
    double max_lateral_acceleration_mps2) {
  return PlanPathToTargetL(world_model, ego_model, fallback_trajectory,
                           target_l, escape_config, prev_stitch,
                           max_lateral_acceleration_mps2, false);
}

LateralEscapePathPlan PlanAccelerationLimitedEscapePathToTargetL(
    const WorldModel& world_model, const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    double target_l, const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch,
    double max_lateral_acceleration_mps2) {
  if (!std::isfinite(max_lateral_acceleration_mps2) ||
      max_lateral_acceleration_mps2 <= geom::kEpsilon) {
    LateralEscapePathPlan plan;
    plan.reject_reason =
        "acceleration-limited fallback requires valid ay limit";
    return plan;
  }
  return PlanPathToTargetL(world_model, ego_model, fallback_trajectory,
                           target_l, escape_config, prev_stitch,
                           max_lateral_acceleration_mps2, true);
}

LateralEscapePathPlan PlanLateralEscapeAvoidancePath(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch,
    double max_lateral_acceleration_mps2) {
  LateralEscapePathPlan plan;
  if (direction_sign == 0 || lateral_shift_m <= geom::kEpsilon) {
    plan.reject_reason = "ltcp avoidance path empty";
    return plan;
  }
  std::vector<RefSample> reference = BuildReferenceFromLead(world_model);
  if (reference.size() < 2) {
    reference = BuildReferenceFromTrajectory(fallback_trajectory);
  }
  double ego_s = 0.0;
  double ego_l = 0.0;
  double ego_theta = 0.0;
  double ego_kappa = 0.0;
  if (reference.size() >= 2 &&
      ProjectToReference(reference, 0.0, 0.0, &ego_s, &ego_l, &ego_theta,
                         &ego_kappa)) {
    const double target_l =
        ego_l + static_cast<double>(direction_sign) * lateral_shift_m;
    return PlanLateralEscapePathToTargetL(
        world_model, ego_model, fallback_trajectory, target_l, escape_config,
        prev_stitch, max_lateral_acceleration_mps2);
  }
  plan.reject_reason = "ltcp avoidance path empty";
  return plan;
}

std::vector<LateralEscapePathPoint> BuildLateralEscapeAvoidancePath(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config) {
  return PlanLateralEscapeAvoidancePath(world_model, ego_model,
                                        fallback_trajectory, direction_sign,
                                        lateral_shift_m, escape_config)
      .points;
}

std::vector<LateralEscapePathPoint> BuildLateralEscapeAvoidancePath(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config) {
  return BuildLateralEscapeAvoidancePath(WorldModel{}, EgoModel{},
                                         trajectory_points, direction_sign,
                                         lateral_shift_m, escape_config);
}

}  // namespace safety_guardian
}  // namespace deepway
