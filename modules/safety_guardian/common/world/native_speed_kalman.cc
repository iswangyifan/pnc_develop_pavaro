/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "common/world/native_speed_kalman.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety_guardian {
bool ValidateNativeSpeedKalmanOptions(const NativeSpeedKalmanOptions& o) {
  const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
  return positive(o.jerk_std_mps3) && positive(o.measurement_std_mps) &&
      positive(o.initial_accel_std_mps2) && positive(o.accel_limit_mps2) &&
      positive(o.min_dt_sec) && positive(o.max_gap_sec) &&
      o.min_dt_sec < o.max_gap_sec && positive(o.innovation_gate_sigma) &&
      positive(o.innovation_gate_mps) && positive(o.innovation_soft_gate_sigma);
}

NativeSpeedKalmanResult UpdateNativeSpeedKalman(
    double vx, double vy, double t, const NativeSpeedKalmanOptions& o,
    NativeSpeedKalmanState* state) {
  NativeSpeedKalmanResult result;
  if (state == nullptr) return result;
  if (!ValidateNativeSpeedKalmanOptions(o) || !std::isfinite(t) || t < 0.0 ||
      !std::isfinite(vx) || !std::isfinite(vy)) {
    *state = NativeSpeedKalmanState{};
    result.status = "invalid_input";
    return result;
  }
  const double speed = std::hypot(vx, vy);
  if (!std::isfinite(speed)) {
    *state = NativeSpeedKalmanState{};
    result.status = "invalid_input";
    return result;
  }
  const double dt = state->initialized ? t - state->timestamp_sec : 0.0;
  if (state->initialized && dt >= 0.0 && dt < o.min_dt_sec) {
    result = state->last_result;
    result.new_sample = false;
    result.status = "duplicate";
    return result;
  }
  result.new_sample = true;
  if (!state->initialized || dt < 0.0 || dt > o.max_gap_sec ||
      t - state->last_accepted_sec > o.max_gap_sec) {
    result.status = !state->initialized ? "initialized" :
        dt < 0.0 ? "time_rollback" : "sample_gap";
    *state = NativeSpeedKalmanState{};
    state->initialized = true;
    state->timestamp_sec = state->last_accepted_sec = t;
    state->speed = speed;
    state->p_vv = o.measurement_std_mps * o.measurement_std_mps;
    state->p_aa = o.initial_accel_std_mps2 * o.initial_accel_std_mps2;
    state->last_result = result;
    return result;
  }
  // F=[[1,dt],[0,1]], H=[1,0]. Integrated white jerk process noise.
  const double q = o.jerk_std_mps3 * o.jerk_std_mps3;
  const double predicted_speed = state->speed + state->accel * dt;
  const double vv = state->p_vv + 2 * dt * state->p_va + dt * dt * state->p_aa +
      q * dt * dt * dt / 3;
  const double va = state->p_va + dt * state->p_aa + q * dt * dt / 2;
  const double aa = state->p_aa + q * dt;
  double r = o.measurement_std_mps * o.measurement_std_mps;
  const double nominal_innovation_variance = vv + r;
  const double innovation = speed - predicted_speed;
  state->timestamp_sec = t;
  if (std::abs(innovation) > std::max(o.innovation_gate_mps,
      o.innovation_gate_sigma * std::sqrt(nominal_innovation_variance))) {
    state->speed = std::max(0.0, predicted_speed);
    state->p_vv = vv;
    state->p_va = va;
    state->p_aa = aa;
    state->innovation_streak = 0;
    result.status = "innovation_rejected";
    result.accel_mps2 = state->accel;
    state->last_result = result;
    return result;
  }
  const double soft_limit =
      o.innovation_soft_gate_sigma * o.measurement_std_mps;
  constexpr int kConsistentInnovationSamples = 3;
  if (std::abs(innovation) > soft_limit) {
    const int direction = innovation > 0.0 ? 1 : -1;
    state->innovation_streak = state->innovation_streak * direction > 0
        ? direction * std::min(kConsistentInnovationSamples,
                               std::abs(state->innovation_streak) + 1)
        : direction;
    if (std::abs(state->innovation_streak) < kConsistentInnovationSamples) {
      const double scale = std::abs(innovation) / soft_limit;
      r *= scale * scale;
    }
  } else {
    state->innovation_streak = 0;
  }
  // Reweight the observation, not the acceleration output. Use the same
  // effective variance in both state and Joseph covariance updates.
  const double innovation_variance = vv + r;
  const double kv = vv / innovation_variance;
  const double ka = va / innovation_variance;
  state->speed = std::max(0.0, predicted_speed + kv * innovation);
  state->accel = std::clamp(state->accel + ka * innovation,
                          -o.accel_limit_mps2, o.accel_limit_mps2);
  // Joseph covariance update, P=(I-KH)P(I-KH)^T + K R K^T.
  const double b = 1.0 - kv;
  state->p_vv = std::max(0.0, b * b * vv + kv * kv * r);
  state->p_va = b * (va - ka * vv) + kv * ka * r;
  state->p_aa = std::max(0.0, aa - 2 * ka * va + ka * ka * vv + ka * ka * r);
  state->last_accepted_sec = t;
  result.valid = true;
  result.status = "updated";
  result.accel_mps2 = state->accel;
  state->last_result = result;
  return result;
}
}  // namespace safety_guardian
}  // namespace deepway
