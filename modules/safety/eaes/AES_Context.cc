/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// AES_Context.cc
#include "AES_Context.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety {
namespace {

float LeastSquaresSlope(const AESStateMemory::PredObjAccelHist& hist,
                        bool use_vx) {
  const int n = hist.count;
  if (n < 2) {
    return 0.0f;
  }
  double sum_t = 0.0;
  double sum_v = 0.0;
  for (int i = 0; i < n; ++i) {
    const int idx = hist.SampleIndex(i);
    sum_t += hist.t[idx];
    sum_v += use_vx ? hist.vx[idx] : hist.vy[idx];
  }
  const double inv_n = 1.0 / static_cast<double>(n);
  const double t_mean = sum_t * inv_n;
  const double v_mean = sum_v * inv_n;
  double num = 0.0;
  double den = 0.0;
  for (int i = 0; i < n; ++i) {
    const int idx = hist.SampleIndex(i);
    const double dt = hist.t[idx] - t_mean;
    const double dv = (use_vx ? hist.vx[idx] : hist.vy[idx]) - v_mean;
    num += dt * dv;
    den += dt * dt;
  }
  if (den < 1.0e-6) {
    return 0.0f;
  }
  return static_cast<float>(num / den);
}

}  // namespace

void AESStateMemory::PredObjAccelHist::Reset() {
  last_timestamp_sec = 0.0;
  count = 0;
  head = 0;
  filtered_ax = 0.0f;
  filtered_ay = 0.0f;
  valid = false;
}

int AESStateMemory::PredObjAccelHist::SampleIndex(int oldest_offset) const {
  if (count < kWindow) {
    return oldest_offset;
  }
  return (head + oldest_offset) % kWindow;
}

void AESStateMemory::PredObjAccelHist::UpdateFromVelocity(
    uint32_t id, float vx_abs, float vy_abs, double timestamp_sec,
    float fallback_dt, float* ax, float* ay) {
  if (ax == nullptr || ay == nullptr) {
    return;
  }
  if (last_id != id) {
    Reset();
    last_id = id;
  }

  constexpr float kMinDt = 0.04f;
  constexpr float kMaxDt = 0.35f;
  float dt = fallback_dt;
  const bool use_stamp =
      std::isfinite(timestamp_sec) && timestamp_sec > 1.0;
  if (use_stamp && count > 0 && last_timestamp_sec > 1.0) {
    dt = static_cast<float>(timestamp_sec - last_timestamp_sec);
  }
  if (count > 0) {
    if (dt < kMinDt) {
      *ax = filtered_ax;
      *ay = filtered_ay;
      return;
    }
    if (dt > kMaxDt || dt < 0.0f) {
      Reset();
      last_id = id;
    }
  }

  float sample_t = 0.0f;
  if (count > 0) {
    sample_t = t[SampleIndex(count - 1)] + dt;
  }

  t[head] = sample_t;
  vx[head] = vx_abs;
  vy[head] = vy_abs;
  head = (head + 1) % kWindow;
  if (count < kWindow) {
    ++count;
  }
  if (use_stamp) {
    last_timestamp_sec = timestamp_sec;
  }

  float raw_ax = 0.0f;
  float raw_ay = 0.0f;
  if (count >= 3) {
    raw_ax = LeastSquaresSlope(*this, true);
    raw_ay = LeastSquaresSlope(*this, false);
  } else if (count == 2) {
    const float span = t[SampleIndex(1)] - t[SampleIndex(0)];
    if (span >= kMinDt) {
      raw_ax = (vx[SampleIndex(1)] - vx[SampleIndex(0)]) / span;
      raw_ay = (vy[SampleIndex(1)] - vy[SampleIndex(0)]) / span;
    }
  } else {
    *ax = 0.0f;
    *ay = 0.0f;
    return;
  }

  constexpr float kMinLonAccel = -8.0f;
  constexpr float kMaxLonAccel = 4.0f;
  constexpr float kMaxLatAccel = 4.0f;
  raw_ax = std::max(kMinLonAccel, std::min(kMaxLonAccel, raw_ax));
  raw_ay = std::max(-kMaxLatAccel, std::min(kMaxLatAccel, raw_ay));

  constexpr float kAccelTau = 0.4f;
  const float dt_filter = (fallback_dt > 1.0e-3f) ? fallback_dt : 0.1f;
  if (!valid) {
    filtered_ax = raw_ax;
    filtered_ay = raw_ay;
    valid = true;
  } else {
    MathUtils::LowPassFilter(raw_ax, filtered_ax, kAccelTau, dt_filter);
    MathUtils::LowPassFilter(raw_ay, filtered_ay, kAccelTau, dt_filter);
  }
  *ax = filtered_ax;
  *ay = filtered_ay;
}

void AESStateMemory::InitKalman() {
  yaw_kf.Init(0.0f, 1.0f, 0.005f, 0.03f);
  lon_acc_kf.Init(0.0f, 1.0f, 0.05f, 0.3f);
  lat_acc_kf.Init(0.0f, 1.0f, 0.1f, 0.6f);
}

void AESOutput::Reset() {
  emergency_steering_required = false;
  steering_angle_deg = 0.0f;
  steering_rate_dps = 0.0f;
  steering_valid = false;
  aeb_intervention = false;
  aes_intervention = false;
  emergency_brake_required = false;
  brake_deceleration_mps2 = 0.0f;
  decelerate_isvalid = false;
}

}  // namespace safety
}  // namespace deepway