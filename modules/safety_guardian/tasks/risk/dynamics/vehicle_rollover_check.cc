/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/vehicle_rollover_check.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

struct MassSample {
  bool valid = false;
  double mass_kg = 0.0;
  const char* source = "fallback_empty_h";
};

MassSample ResolveMass(bool control_valid, double control_mass_kg,
                       double ebs_mass_kg,
                       const DynamicsMonitorConfig& config) {
  MassSample sample;
  if (control_valid && IsPositiveFinite(control_mass_kg)) {
    sample.valid = true;
    sample.mass_kg =
        std::clamp(control_mass_kg, config.control_mass_min_kg,
                   config.control_mass_max_kg);
    sample.source = "control";
    return sample;
  }
  if (IsPositiveFinite(ebs_mass_kg)) {
    sample.valid = true;
    sample.mass_kg = ebs_mass_kg;
    sample.source = "ebs";
  }
  return sample;
}

double InterpolateComHeightM(const MassSample& mass,
                             const DynamicsMonitorConfig& config) {
  const double h_empty = config.rollover_center_of_mass_height_m;
  if (!mass.valid) {
    return h_empty;
  }
  const double h_full = config.rollover_com_height_full_m;
  const double m_empty = config.rollover_mass_empty_kg;
  const double m_full = config.rollover_mass_full_kg;
  if (!(m_full > m_empty) || !std::isfinite(h_empty) ||
      !std::isfinite(h_full)) {
    return h_empty;
  }
  const double m_clamped = std::clamp(mass.mass_kg, m_empty, m_full);
  const double alpha = (m_clamped - m_empty) / (m_full - m_empty);
  return h_empty + alpha * (h_full - h_empty);
}

double LoadTransferRatio(double ay_mps2, double com_height_m,
                         const DynamicsMonitorConfig& config) {
  if (config.rollover_track_width_m <= 0.0 || config.gravity_mps2 <= 0.0 ||
      !(com_height_m > 0.0)) {
    return 0.0;
  }
  return 2.0 * ay_mps2 * com_height_m /
         (config.rollover_track_width_m * config.gravity_mps2);
}

bool PassesKinematicGates(const EgoState& ego,
                          const DynamicsMonitorConfig& config) {
  return std::isfinite(ego.speed_mps) && std::isfinite(ego.yaw_rate) &&
         std::isfinite(ego.lateral_acceleration_mps2) &&
         std::fabs(ego.speed_mps) > config.rollover_min_speed_mps &&
         std::fabs(ego.yaw_rate) >= config.rollover_min_yaw_rate_radps;
}

void ClearHold(double* continuous_sec, std::size_t* frames) {
  *continuous_sec = 0.0;
  *frames = 0;
}

void FillRolloverExtras(DynamicsRolloverExtrasDebug* extras, double ltr,
                        double com_height_m, const MassSample& mass,
                        std::size_t hit_frames, std::size_t required_frames,
                        const EgoState& ego,
                        const DynamicsMonitorConfig& config) {
  if (extras == nullptr) {
    return;
  }
  extras->ltr = ltr;
  extras->com_height_m = com_height_m;
  extras->mass_kg = mass.valid ? mass.mass_kg : 0.0;
  extras->mass_src = mass.source;
  extras->hit_frames = hit_frames;
  extras->required_frames = required_frames;
  extras->speed_ok = std::isfinite(ego.speed_mps) &&
                     std::fabs(ego.speed_mps) > config.rollover_min_speed_mps;
  extras->yaw_ok = std::isfinite(ego.yaw_rate) &&
                   std::fabs(ego.yaw_rate) >= config.rollover_min_yaw_rate_radps;
}

}  // namespace

void VehicleRolloverCheck::Reset() {
  ClearHold(&continuous_risk_sec_, &consecutive_hit_frames_);
  clock_.Reset();
}

DynamicsMonitorCheckResult VehicleRolloverCheck::Check(
    double timestamp_sec, const EgoState& ego_state, bool control_valid,
    double control_mass_kg, double ebs_mass_kg,
    const DynamicsMonitorConfig& config,
    DynamicsRolloverExtrasDebug* extras) {
  DynamicsMonitorCheckResult result;
  result.target_id = "vehicle_rollover";

  if (!ego_state.valid ||
      !std::isfinite(ego_state.lateral_acceleration_mps2)) {
    result.info = "skip=invalid_ego";
    ClearHold(&continuous_risk_sec_, &consecutive_hit_frames_);
    FillRolloverExtras(extras, 0.0, config.rollover_center_of_mass_height_m,
                       MassSample{}, 0, 0, ego_state, config);
    return result;
  }

  const MassSample mass =
      ResolveMass(control_valid, control_mass_kg, ebs_mass_kg, config);
  const double com_height_m = InterpolateComHeightM(mass, config);
  const double ltr = LoadTransferRatio(ego_state.lateral_acceleration_mps2,
                                       com_height_m, config);
  const std::size_t required_frames =
      std::max<std::size_t>(1, config.rollover_consecutive_frames);

  if (!config.vehicle_rollover_enabled) {
    std::ostringstream info;
    info << "skip=ltr_disabled ay=" << ego_state.lateral_acceleration_mps2
         << " ltr=" << ltr << " h=" << com_height_m
         << " mass_kg=" << (mass.valid ? mass.mass_kg : 0.0);
    result.info = info.str();
    ClearHold(&continuous_risk_sec_, &consecutive_hit_frames_);
    FillRolloverExtras(extras, ltr, com_height_m, mass, 0, required_frames,
                       ego_state, config);
    return result;
  }

  const bool raw_hit =
      PassesKinematicGates(ego_state, config) &&
      std::fabs(ltr) > config.vehicle_ltr_threshold;
  const double dt = clock_.Advance(timestamp_sec, config);
  if (raw_hit) {
    ++consecutive_hit_frames_;
    continuous_risk_sec_ += dt;
  } else {
    ClearHold(&continuous_risk_sec_, &consecutive_hit_frames_);
  }

  std::ostringstream info;
  info << "ltr=" << ltr << " ay=" << ego_state.lateral_acceleration_mps2
       << " h=" << com_height_m
       << " mass_kg=" << (mass.valid ? mass.mass_kg : 0.0)
       << " mass_src=" << mass.source << " yaw=" << ego_state.yaw_rate
       << " spd=" << ego_state.speed_mps
       << " hit_frames=" << consecutive_hit_frames_ << "/" << required_frames
       << " continuous_sec=" << continuous_risk_sec_;
  result.info = info.str();
  FillRolloverExtras(extras, ltr, com_height_m, mass, consecutive_hit_frames_,
                     required_frames, ego_state, config);

  if (consecutive_hit_frames_ >= required_frames) {
    FillTriggeredResult(&result, "VEHICLE_ROLLOVER", "load_transfer_ratio",
                        std::fabs(ltr), "ratio", continuous_risk_sec_);
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
