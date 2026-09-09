/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/platoon/platoon_safety_task.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>

#include "common/logger.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_ordering.h"
#include "lead_vehicle.pb.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr uint32_t kIptsPlatoonFollowMode = 2;
constexpr uint32_t kIptsVehicleFollowMode = 3;
constexpr double kDefaultLeadLengthM = 12.0;
constexpr double kLongitudinalLatGateM = 4.0;
constexpr double kMinLeadLengthM = 0.1;

bool IsFresh(const TopicState& topic_state, double now_sec,
             double timeout_sec) {
  return topic_state.received &&
         now_sec - topic_state.last_receive_time_sec <= timeout_sec;
}

bool IsFinite(double value) { return std::isfinite(value); }

bool HasFollowVehicleId(const std::string& follow_vehicle_id) {
  return !follow_vehicle_id.empty() && follow_vehicle_id != "-1";
}

bool ParseLeadId(const std::string& text, int32_t* id) {
  if (id == nullptr || !HasFollowVehicleId(text)) {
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

bool InFollowContext(uint32_t ipts_function_mode) {
  return ipts_function_mode == kIptsPlatoonFollowMode ||
         ipts_function_mode == kIptsVehicleFollowMode;
}

const pnc::LeadVehicle* SelectDesignatedLead(
    const pnc::LeadVehicles& lead_vehicles,
    const std::string& follow_vehicle_id) {
  if (lead_vehicles.lead_vehicles_size() == 0 ||
      !HasFollowVehicleId(follow_vehicle_id)) {
    return nullptr;
  }
  for (const auto& vehicle : lead_vehicles.lead_vehicles()) {
    if (std::to_string(vehicle.id()) == follow_vehicle_id) {
      return &vehicle;
    }
  }
  int32_t follow_id = 0;
  if (!ParseLeadId(follow_vehicle_id, &follow_id)) {
    return nullptr;
  }
  for (const auto& vehicle : lead_vehicles.lead_vehicles()) {
    if (vehicle.id() == follow_id) {
      return &vehicle;
    }
  }
  return nullptr;
}

double SanitizeLeadAccelerate(double accelerate) {
  if (!IsFinite(accelerate) || accelerate < -10.0 || accelerate > 5.0 ||
      accelerate == -99.0) {
    return 0.0;
  }
  return accelerate;
}

double LeadLengthM(const pnc::LeadVehicle& lead) {
  if (lead.has_length() && lead.length() > kMinLeadLengthM) {
    return lead.length();
  }
  return kDefaultLeadLengthM;
}

RiskSeverity MaxSeverity(RiskSeverity lhs, RiskSeverity rhs) {
  return RiskSeverityPriority(lhs) >= RiskSeverityPriority(rhs) ? lhs : rhs;
}

RiskSeverity ClassifyLowerIsWorse(double value, double warning, double imminent,
                                  double critical) {
  if (!IsFinite(value)) {
    return RiskSeverity::NONE;
  }
  if (value <= critical) {
    return RiskSeverity::CRITICAL;
  }
  if (value <= imminent) {
    return RiskSeverity::IMMINENT;
  }
  if (value <= warning) {
    return RiskSeverity::WARNING;
  }
  return RiskSeverity::NONE;
}

const char* SeverityName(RiskSeverity severity) {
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

double LeadConfidence(const pnc::LeadVehicle& lead) {
  const uint32_t source =
      lead.has_message_source() ? lead.message_source() : 0U;
  return (source == 1U || source == 2U) ? 1.0 : 0.8;
}

}  // namespace

PlatoonSafetyTask::PlatoonSafetyTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PlatoonSafetyTask";
}

bool PlatoonSafetyTask::Init() { return true; }

void PlatoonSafetyTask::Reset() {}

bool PlatoonSafetyTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  const auto& config = injector_->internal()->config();
  const auto& platoon_config = config.platoon_safety;
  if (!platoon_config.enabled) {
    return true;
  }

  const auto& input = frame->input_snapshot();
  const auto& planning = input.planning_snapshot;
  const auto& primary = frame->primary_driver_model();
  const bool use_platoon = primary.HasPlatoonBehavior();
  const std::string& follow_vehicle_id = use_platoon
      ? primary.Platoon().follow_vehicle_id
      : planning.follow_vehicle_id;
  const uint32_t ipts_function_mode = use_platoon
      ? primary.Platoon().ipts_function_mode
      : planning.ipts_function_mode;
  const bool is_in_same_lane = use_platoon ? primary.Platoon().is_in_same_lane
                                           : planning.is_in_same_lane;

  if (!HasFollowVehicleId(follow_vehicle_id) ||
      !InFollowContext(ipts_function_mode)) {
    return true;
  }

  const double timeout_sec = config.world_model.topic_timeout_sec;
  if (!IsFresh(input.lead_vehicles, frame->timestamp_sec(), timeout_sec)) {
    return true;
  }

  const pnc::LeadVehicle* lead = SelectDesignatedLead(
      input.lead_vehicles_snapshot, follow_vehicle_id);
  if (lead == nullptr) {
    return true;
  }

  const double ego_front_offset_m =
      std::max(0.0, config.prediction_obstacle_collision.ego_front_offset_m);
  double gap_m = std::numeric_limits<double>::quiet_NaN();
  bool lead_ahead = false;
  if (lead->has_position() && IsFinite(lead->position().x()) &&
      IsFinite(lead->position().y())) {
    const double lead_x = lead->position().x();
    const double lead_y = lead->position().y();
    lead_ahead = lead_x > 0.0;
    if (lead_ahead && std::fabs(lead_y) <= kLongitudinalLatGateM) {
      gap_m = lead_x - ego_front_offset_m - 0.5 * LeadLengthM(*lead);
    }
  } else if (planning.front_bumper_distance_m > 0.0 &&
             IsFinite(planning.front_bumper_distance_m)) {
    gap_m = planning.front_bumper_distance_m;
    lead_ahead = true;
  }
  if (!lead_ahead || !IsFinite(gap_m)) {
    return true;
  }
  if (!is_in_same_lane && gap_m > 0.0) {
    return true;
  }

  const double ego_speed_mps = std::max(0.0, frame->ego_model().SpeedMpsOr(0.0));
  const double lead_speed_mps =
      lead->has_speed() && IsFinite(lead->speed()) ? std::max(0.0, lead->speed())
                                                   : 0.0;
  const double closing_speed_mps = ego_speed_mps - lead_speed_mps;
  const double lead_accel_mps2 = SanitizeLeadAccelerate(
      lead->has_accelerate() ? lead->accelerate() : 0.0);

  double thw_sec = std::numeric_limits<double>::infinity();
  if (gap_m > 0.0 && ego_speed_mps > 1.0e-3) {
    thw_sec = gap_m / ego_speed_mps;
  }
  double ttc_sec = std::numeric_limits<double>::infinity();
  if (gap_m > 0.0 &&
      closing_speed_mps >= platoon_config.min_closing_speed_mps) {
    ttc_sec = gap_m / closing_speed_mps;
  }

  RiskSeverity severity = RiskSeverity::NONE;
  const char* trigger = "none";
  if (gap_m <= 0.0) {
    severity = RiskSeverity::CRITICAL;
    trigger = "overlap";
    gap_m = 0.0;
    ttc_sec = 0.0;
  } else {
    const RiskSeverity distance_severity = ClassifyLowerIsWorse(
        gap_m, platoon_config.warning_distance_m,
        platoon_config.imminent_distance_m, platoon_config.critical_distance_m);
    const RiskSeverity thw_severity = ClassifyLowerIsWorse(
        thw_sec, platoon_config.warning_thw_sec, platoon_config.imminent_thw_sec,
        platoon_config.critical_thw_sec);
    const RiskSeverity ttc_severity = ClassifyLowerIsWorse(
        ttc_sec, platoon_config.warning_ttc_sec, platoon_config.imminent_ttc_sec,
        platoon_config.critical_ttc_sec);
    severity = MaxSeverity(distance_severity,
                           MaxSeverity(thw_severity, ttc_severity));
    if (distance_severity == severity &&
        severity != RiskSeverity::NONE) {
      trigger = "distance";
    } else if (thw_severity == severity &&
               severity != RiskSeverity::NONE) {
      trigger = "thw";
    } else if (ttc_severity == severity &&
               severity != RiskSeverity::NONE) {
      trigger = "ttc";
    }

    const bool near_enough =
        gap_m <= platoon_config.warning_distance_m ||
        (IsFinite(thw_sec) && thw_sec <= platoon_config.warning_thw_sec);
    if (near_enough) {
      RiskSeverity brake_severity = RiskSeverity::NONE;
      if (lead_accel_mps2 <= platoon_config.critical_decelerate_mps2) {
        brake_severity = RiskSeverity::CRITICAL;
      } else if (lead_accel_mps2 <= platoon_config.imminent_decelerate_mps2) {
        brake_severity = RiskSeverity::IMMINENT;
      }
      if (RiskSeverityPriority(brake_severity) >
          RiskSeverityPriority(severity)) {
        severity = brake_severity;
        trigger = "lead_hard_brake";
      }
    }
  }

  if (severity == RiskSeverity::NONE) {
    return true;
  }

  RiskEvidence evidence;
  evidence.source = RiskSource::PLATOON;
  evidence.severity = severity;
  evidence.direction = RiskDirection::FRONT;
  evidence.target_id = follow_vehicle_id;
  evidence.longitudinal_distance_m = gap_m;
  evidence.center_distance_m =
      lead->has_position() ? std::hypot(lead->position().x(), lead->position().y())
                           : std::fabs(gap_m);
  evidence.ttc_sec = ttc_sec;
  evidence.confidence = LeadConfidence(*lead);
  std::ostringstream reason;
  reason.setf(std::ios::fixed);
  reason.precision(2);
  reason << "platoon lead " << trigger << " gap=" << gap_m
         << "m thw=" << thw_sec << "s ttc=" << ttc_sec
         << "s closing=" << closing_speed_mps
         << "mps lead_a=" << lead_accel_mps2 << "mps2";
  evidence.reason = reason.str();
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);

  AINFO << "platoon lead collision: id=" << follow_vehicle_id
        << " severity=" << SeverityName(severity)
        << " " << evidence.reason;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
