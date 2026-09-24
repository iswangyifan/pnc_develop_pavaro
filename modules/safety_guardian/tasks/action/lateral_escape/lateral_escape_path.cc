/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_path.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "common/geometry/geometry2d.h"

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
                        double* kappa) {
  if (s == nullptr || l == nullptr || theta == nullptr || kappa == nullptr ||
      reference.size() < 2) {
    return false;
  }
  double best_distance_sq = std::numeric_limits<double>::infinity();
  bool found = false;
  for (std::size_t i = 1; i < reference.size(); ++i) {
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
  const double stitch_l = EvaluateQuintic(prev_stitch.coeffs, stitch_s);
  if (std::fabs(stitch_l - vehicle_l) > std::max(0.0, max_stitch_err_m)) {
    return false;
  }
  *start_l = stitch_l;
  *start_l_dot = EvaluateQuinticDerivative(prev_stitch.coeffs, stitch_s);
  *start_l_ddot =
      EvaluateQuinticSecondDerivative(prev_stitch.coeffs, stitch_s);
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

LateralEscapePathPlan PlanLateralEscapePathToTargetL(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    double target_l,
    const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch,
    double max_lateral_acceleration_mps2) {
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

  const double ds =
      ComputeLtcpDs(speed_mps, std::fabs(clamped_target_l - start_l),
                    escape_config.max_consider_path_s_m, remaining_s);
  std::array<double, 6> coeffs{};
  if (!ComputeQuinticCoefficients(start_l, start_l_dot, start_l_ddot,
                                  clamped_target_l, 0.0, 0.0, ds, &coeffs)) {
    plan.reject_reason = "ltcp avoidance path empty";
    return plan;
  }

  plan.stitch.valid = true;
  plan.stitch.coeffs = coeffs;
  plan.stitch.total_s_m = ds;
  plan.target_l_m = clamped_target_l;
  double ay_at_s = 0.0;
  plan.max_frenet_ay_mps2 =
      QuinticMaxFrenetAy(coeffs, ds, speed_mps, &ay_at_s);
  const double ay_limit = max_lateral_acceleration_mps2 > geom::kEpsilon
                              ? max_lateral_acceleration_mps2
                              : 3.0;
  if (plan.max_frenet_ay_mps2 > ay_limit) {
    plan.reject_reason = "ltcp excessive lateral acceleration";
  }

  const double path_end =
      std::min(escape_config.max_consider_path_s_m, remaining_s);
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
