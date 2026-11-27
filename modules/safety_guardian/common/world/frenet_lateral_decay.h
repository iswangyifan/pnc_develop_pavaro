/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_GUARDIAN_COMMON_WORLD_FRENET_LATERAL_DECAY_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_FRENET_LATERAL_DECAY_H_

#include <cmath>

namespace deepway {
namespace safety_guardian {

struct FrenetLateralDecayOptions {
  bool enabled = false;
  double hold_sec = 1.0;
  double tau_sec = 1.0;
  double full_angle_deg = 5.0;
  double zero_angle_deg = 10.0;
};

inline bool ValidateFrenetLateralDecayOptions(
    const FrenetLateralDecayOptions& o) {
  return std::isfinite(o.hold_sec) && o.hold_sec >= 0.0 &&
         std::isfinite(o.tau_sec) && o.tau_sec > 0.0 &&
         std::isfinite(o.full_angle_deg) && o.full_angle_deg >= 0.0 &&
         std::isfinite(o.zero_angle_deg) &&
         o.zero_angle_deg > o.full_angle_deg && o.zero_angle_deg <= 90.0;
}

}  // namespace safety_guardian
}  // namespace deepway
#endif
