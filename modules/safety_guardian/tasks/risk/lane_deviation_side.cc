/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/lane_deviation_side.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/logger.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace safety_guardian {
namespace lane_intent {
namespace {

constexpr double kKappaNearZero = 1.0e-6;
constexpr double kLanePressMaxAbsXM = 5.0;
constexpr double kLanePressMaxAbsLM = 5.0;

double NormalizeAngleRad(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

// Expected lateral under constant-kappa arc from path start (+y = left).
double ExpectedCurveLateralM(double kappa, double arc_s_m) {
  if (!std::isfinite(kappa) || !std::isfinite(arc_s_m)) {
    return 0.0;
  }
  if (std::fabs(kappa) < kKappaNearZero) {
    return 0.5 * kappa * arc_s_m * arc_s_m;
  }
  return (1.0 - std::cos(kappa * arc_s_m)) / kappa;
}

bool ParseLeadId(const std::string& text, int32_t* id) {
  if (id == nullptr || text.empty() || text == "-1") {
    return false;
  }
  char* end = nullptr;
  const long parsed = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || end == nullptr || *end != '\0') {
    return false;
  }
  *id = static_cast<int32_t>(parsed);
  return true;
}

bool Contains(const std::string& value, const std::string& pattern) {
  return value.find(pattern) != std::string::npos;
}

bool InterpolateLaneYAtX(const WorldModelLaneLine& line, double target_x,
                         double max_abs_x_m, double* y_at_x) {
  if (y_at_x == nullptr || line.points.size() < 2U) {
    return false;
  }
  double best_abs_x = std::numeric_limits<double>::infinity();
  double best_y = 0.0;
  bool found = false;
  for (std::size_t i = 1; i < line.points.size(); ++i) {
    const auto& previous = line.points[i - 1];
    const auto& current = line.points[i];
    if (!std::isfinite(previous.x) || !std::isfinite(previous.y) ||
        !std::isfinite(current.x) || !std::isfinite(current.y)) {
      continue;
    }
    const double min_x = std::min(previous.x, current.x);
    const double max_x = std::max(previous.x, current.x);
    if (target_x >= min_x && target_x <= max_x &&
        std::fabs(current.x - previous.x) > 1.0e-6) {
      const double ratio = (target_x - previous.x) / (current.x - previous.x);
      *y_at_x = previous.y + ratio * (current.y - previous.y);
      return true;
    }
    const double previous_abs_x = std::fabs(previous.x - target_x);
    if (previous_abs_x < best_abs_x) {
      best_abs_x = previous_abs_x;
      best_y = previous.y;
      found = true;
    }
    const double current_abs_x = std::fabs(current.x - target_x);
    if (current_abs_x < best_abs_x) {
      best_abs_x = current_abs_x;
      best_y = current.y;
      found = true;
    }
  }
  if (found && best_abs_x <= max_abs_x_m) {
    *y_at_x = best_y;
    return true;
  }
  return false;
}

}  // namespace

LaneChangeSide SideFromExclusiveTurnLights(bool left_on, bool right_on) {
  if (left_on && !right_on) {
    return LaneChangeSide::kLeft;
  }
  if (right_on && !left_on) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

LaneChangeSide InferTurnSignalSide(const Frame& frame) {
  const auto& chassis = frame.input_snapshot().chassis_snapshot;
  if (chassis.has_vehicle_body_info()) {
    const auto& body = chassis.vehicle_body_info();
    const LaneChangeSide chassis_side = SideFromExclusiveTurnLights(
        body.left_turn_signal(), body.right_turn_signal());
    if (chassis_side != LaneChangeSide::kNone) {
      return chassis_side;
    }
  }
  const uint32_t signal = frame.primary_driver_model().Planning().turn_signal;
  if (signal == kTurnSignalLeft) {
    return LaneChangeSide::kLeft;
  }
  if (signal == kTurnSignalRight) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

const pnc::LeadVehicle* SelectLeadVehicle(const Frame& frame) {
  const auto& input = frame.input_snapshot();
  if (!input.lead_vehicles.received ||
      frame.lead_vehicles_snapshot().lead_vehicles_size() == 0) {
    return nullptr;
  }
  const auto& leads = frame.lead_vehicles_snapshot().lead_vehicles();
  const std::string& follow_id =
      frame.primary_driver_model().Planning().follow_vehicle_id;
  if (!follow_id.empty() && follow_id != "-1") {
    for (const auto& vehicle : leads) {
      if (std::to_string(vehicle.id()) == follow_id) {
        return &vehicle;
      }
    }
    int32_t parsed_id = 0;
    if (ParseLeadId(follow_id, &parsed_id)) {
      for (const auto& vehicle : leads) {
        if (vehicle.id() == parsed_id) {
          return &vehicle;
        }
      }
    }
  }
  if (leads.size() == 1) {
    return &leads.Get(0);
  }
  return nullptr;
}

LaneChangeSide InferLeadTurnSignalSide(const Frame& frame) {
  const pnc::LeadVehicle* lead = SelectLeadVehicle(frame);
  if (lead == nullptr || !lead->has_vehicle_body_info()) {
    return LaneChangeSide::kNone;
  }
  const auto& body = lead->vehicle_body_info();
  return SideFromExclusiveTurnLights(body.left_turn_signal(),
                                     body.right_turn_signal());
}

LaneChangeSide InferLeadLaneChangeManeuverSide(const Frame& frame) {
  const pnc::LeadVehicle* lead = SelectLeadVehicle(frame);
  if (lead == nullptr) {
    return LaneChangeSide::kNone;
  }
  if (lead->maneuver_type() == kManeuverLeftChange) {
    return LaneChangeSide::kLeft;
  }
  if (lead->maneuver_type() == kManeuverRightChange) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

LaneChangeSide InferLeadLaneChangeSide(const Frame& frame) {
  const LaneChangeSide signal_side = InferLeadTurnSignalSide(frame);
  if (signal_side != LaneChangeSide::kNone) {
    return signal_side;
  }
  return InferLeadLaneChangeManeuverSide(frame);
}

LaneChangeSide ResolveSignalOrLeadSide(const Frame& frame) {
  const LaneChangeSide ego = InferTurnSignalSide(frame);
  if (ego != LaneChangeSide::kNone) {
    return ego;
  }
  return InferLeadLaneChangeSide(frame);
}

// Infer LC side from path kappa residual in the sample window (+y = left
// in the frame of the path start). residual = mean(y_rel - y_exp(kappa,s)):
// pure curve follow ~0; net lane shift keeps a large residual. Do NOT use
// ego world pose or lead reference (silent lead LC would be masked).
LaneChangeSide SideFromPathRelativeLateral(
    const std::vector<WorldModelTrajectoryPoint>& traj,
    double path_lateral_eps_m, double path_sample_s_min_m,
    double path_sample_s_max_m) {
  constexpr double kPathLateralMaxAbsM = 8.0;
  const double eps = std::max(0.0, path_lateral_eps_m);
  if (traj.size() < 2U || !std::isfinite(path_sample_s_min_m) ||
      !std::isfinite(path_sample_s_max_m) ||
      path_sample_s_max_m < path_sample_s_min_m) {
    return LaneChangeSide::kNone;
  }

  const WorldModelTrajectoryPoint* ref = nullptr;
  for (const auto& point : traj) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      continue;
    }
    ref = &point;
    break;
  }
  if (ref == nullptr) {
    return LaneChangeSide::kNone;
  }
  double ref_heading = ref->theta;
  if (!std::isfinite(ref_heading)) {
    // Fall back to chord heading from the first two finite points.
    const WorldModelTrajectoryPoint* second = nullptr;
    for (const auto& point : traj) {
      if (&point == ref || !std::isfinite(point.x) || !std::isfinite(point.y)) {
        continue;
      }
      second = &point;
      break;
    }
    if (second == nullptr) {
      return LaneChangeSide::kNone;
    }
    ref_heading = std::atan2(second->y - ref->y, second->x - ref->x);
  }
  const double ref_s = std::isfinite(ref->s) ? ref->s : 0.0;

  struct Sample {
    double y_rel = 0.0;
    double arc_s = 0.0;
    double kappa = 0.0;
    bool has_kappa = false;
    double theta = 0.0;
    bool has_theta = false;
  };
  std::vector<Sample> samples;
  samples.reserve(traj.size());
  for (const auto& point : traj) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.s) || point.s < path_sample_s_min_m ||
        point.s > path_sample_s_max_m) {
      continue;
    }
    double x = point.x;
    double y = point.y;
    pnc::TransformLocalToVehicleCoord(ref->x, ref->y, ref_heading, &x, &y);
    if (!std::isfinite(y)) {
      continue;
    }
    Sample sample;
    sample.y_rel = y;
    sample.arc_s = point.s - ref_s;
    if (!std::isfinite(sample.arc_s) || sample.arc_s < 0.0) {
      sample.arc_s = std::hypot(point.x - ref->x, point.y - ref->y);
    }
    if (std::isfinite(point.kappa)) {
      sample.kappa = point.kappa;
      sample.has_kappa = true;
    }
    if (std::isfinite(point.theta)) {
      sample.theta = point.theta;
      sample.has_theta = true;
    }
    samples.push_back(sample);
  }
  if (samples.empty()) {
    return LaneChangeSide::kNone;
  }

  double kappa = 0.0;
  bool kappa_valid = false;
  {
    double sum_kappa = 0.0;
    std::size_t kappa_n = 0;
    for (const auto& sample : samples) {
      // Default-constructed points leave kappa=0; treat near-zero as unset so
      // heading-derived curvature can still cancel pure curve follow.
      if (!sample.has_kappa || std::fabs(sample.kappa) < kKappaNearZero) {
        continue;
      }
      sum_kappa += sample.kappa;
      ++kappa_n;
    }
    if (kappa_n > 0) {
      kappa = sum_kappa / static_cast<double>(kappa_n);
      kappa_valid = std::isfinite(kappa);
    }
  }
  if (!kappa_valid) {
    const Sample* first = nullptr;
    const Sample* last = nullptr;
    for (const auto& sample : samples) {
      if (!sample.has_theta || !std::isfinite(sample.arc_s)) {
        continue;
      }
      if (first == nullptr) {
        first = &sample;
      }
      last = &sample;
    }
    if (first != nullptr && last != nullptr && last != first) {
      const double ds = last->arc_s - first->arc_s;
      if (std::isfinite(ds) && std::fabs(ds) > 1.0e-3) {
        kappa = NormalizeAngleRad(last->theta - first->theta) / ds;
        kappa_valid = std::isfinite(kappa);
      }
    }
  }
  if (!kappa_valid) {
    kappa = 0.0;
  }

  double sum_y = 0.0;
  double sum_residual = 0.0;
  for (const auto& sample : samples) {
    sum_y += sample.y_rel;
    sum_residual +=
        sample.y_rel - ExpectedCurveLateralM(kappa, sample.arc_s);
  }
  const double mean_y =
      sum_y / static_cast<double>(samples.size());
  const double residual_m =
      sum_residual / static_cast<double>(samples.size());
  ADEBUG << "path_lateral path_mode=kappa_residual kappa=" << kappa
         << " mean_y_rel=" << mean_y << " mean_residual=" << residual_m
         << " eps=" << eps << " n=" << samples.size();
  if (!std::isfinite(residual_m) ||
      std::fabs(residual_m) > kPathLateralMaxAbsM) {
    return LaneChangeSide::kNone;
  }
  if (residual_m > eps) {
    return LaneChangeSide::kLeft;
  }
  if (residual_m < -eps) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

LaneChangeSide InferPathLaneChangeSide(const Frame& frame,
                                       double path_lateral_eps_m,
                                       double path_sample_s_min_m,
                                       double path_sample_s_max_m) {
  // Single-vehicle / non-HNP: active ego predicted path is already in the
  // ego vehicle frame (motion/yaw-rate). Prefer it so lateral comes from
  // actual vehicle motion rather than a stale map-frame planning path.
  const auto& predicted = frame.ego_model().PredictedTrajectory();
  if (predicted.HasPathGeometry()) {
    const auto predicted_traj = predicted.PathPointsAsTrajectory();
    const LaneChangeSide predicted_side = SideFromPathRelativeLateral(
        predicted_traj, path_lateral_eps_m, path_sample_s_min_m,
        path_sample_s_max_m);
    if (predicted_side != LaneChangeSide::kNone) {
      return predicted_side;
    }
    // Motion path with no LC offset: do not fall through to a mismatched
    // planning polyline that would invent a fake side.
    if (predicted.source == EgoPredictedTrajectorySource::SAFETY_GUARDIAN) {
      return LaneChangeSide::kNone;
    }
  }

  return SideFromPathRelativeLateral(
      frame.primary_driver_model().QueryPlanningTrajectory(),
      path_lateral_eps_m, path_sample_s_min_m, path_sample_s_max_m);
}

LaneChangeSide InferLanePressSide(const WorldModel& world_model,
                                  double ego_half_width_m) {
  if (!world_model.has_lane_lines) {
    return LaneChangeSide::kNone;
  }
  double left_y = 0.0;
  double right_y = 0.0;
  bool has_left = false;
  bool has_right = false;
  for (const auto& line : world_model.lane_lines) {
    if (!Contains(line.type, "LANE_MARK") || Contains(line.type, "VIRTUAL") ||
        Contains(line.type, "UNKNOWN")) {
      continue;
    }
    double y_at_ego = 0.0;
    if (!InterpolateLaneYAtX(line, 0.0, kLanePressMaxAbsXM, &y_at_ego)) {
      continue;
    }
    if (std::fabs(y_at_ego) > kLanePressMaxAbsLM) {
      continue;
    }
    if (y_at_ego > 0.0 && (!has_left || y_at_ego < left_y)) {
      has_left = true;
      left_y = y_at_ego;
    } else if (y_at_ego < 0.0 && (!has_right || y_at_ego > right_y)) {
      has_right = true;
      right_y = y_at_ego;
    }
  }
  const double half_w = std::max(0.0, ego_half_width_m);
  const bool press_left = has_left && left_y <= half_w;
  const bool press_right = has_right && right_y >= -half_w;
  if (press_left && !press_right) {
    return LaneChangeSide::kLeft;
  }
  if (press_right && !press_left) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

LaneChangeSide ResolveDeviationSide(const Frame& frame, double ego_half_width_m,
                                    double path_lateral_eps_m,
                                    double path_sample_s_min_m,
                                    double path_sample_s_max_m,
                                    uint32_t source_mask,
                                    const char** source_out) {
  const struct Cue {
    uint32_t bit;
    LaneChangeSide side;
    const char* name;
  } cues[] = {
      {kDeviationSourceSignal, InferTurnSignalSide(frame), "signal"},
      {kDeviationSourceLead, InferLeadLaneChangeSide(frame), "lead"},
      {kDeviationSourcePath,
       InferPathLaneChangeSide(frame, path_lateral_eps_m, path_sample_s_min_m,
                               path_sample_s_max_m),
       "path"},
      {kDeviationSourceLane,
       InferLanePressSide(frame.world_model(), ego_half_width_m), "lane"},
  };
  LaneChangeSide side = LaneChangeSide::kNone;
  const char* source = "none";
  for (const auto& cue : cues) {
    if ((source_mask & cue.bit) == 0 || cue.side == LaneChangeSide::kNone) {
      continue;
    }
    if (side == LaneChangeSide::kNone) {
      side = cue.side;
      source = cue.name;
    }
  }
  if (source_out != nullptr) {
    *source_out = source;
  }
  return side;
}

bool IsPlanningLaneChangeIntent(const PrimaryPlanningBehavior& planning) {
  // LaneChangeStatus.status
  constexpr uint32_t kLaneChangePrepare = 2;
  constexpr uint32_t kLaneChangeActive = 3;
  // StageType::EMERGENCY_PULL_OVER_LANE_CHANGE
  constexpr uint32_t kEmergencyPullOverLaneChangeStage = 20;
  if (planning.lane_change_status == kLaneChangePrepare ||
      planning.lane_change_status == kLaneChangeActive) {
    return true;
  }
  return planning.stage_type == kEmergencyPullOverLaneChangeStage;
}

bool ResolveLaneChangeIntentActive(const Frame& frame,
                                   double path_lateral_eps_m,
                                   double path_sample_s_min_m,
                                   double path_sample_s_max_m) {
  if (frame.primary_driver_model().HasPlanningBehavior() &&
      IsPlanningLaneChangeIntent(frame.primary_driver_model().Planning())) {
    return true;
  }
  if (InferTurnSignalSide(frame) != LaneChangeSide::kNone) {
    return true;
  }
  return InferPathLaneChangeSide(frame, path_lateral_eps_m, path_sample_s_min_m,
                                 path_sample_s_max_m) != LaneChangeSide::kNone;
}

}  // namespace lane_intent
}  // namespace safety_guardian
}  // namespace deepway
