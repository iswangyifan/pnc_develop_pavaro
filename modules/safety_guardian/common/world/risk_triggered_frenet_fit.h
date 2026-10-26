/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_RISK_TRIGGERED_FRENET_FIT_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_RISK_TRIGGERED_FRENET_FIT_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Context reads requests from earlier collision passes; the current collision
// pass may only arm a later sequence. Shared by those two pipeline stages.
class RiskTriggeredFrenetFit {
 public:
  void Reset() {
    targets_.clear();
    has_frame_ = false;
  }

  void BeginFrame(uint64_t sequence, double now,
                  const std::vector<WorldModelObstacle>& present,
                  double hold_sec) {
    if (!std::isfinite(now) ||
        (has_frame_ && (now < last_time_ || sequence < last_sequence_))) {
      Reset();
    }
    if (!std::isfinite(now)) return;
    has_frame_ = true;
    last_time_ = now;
    last_sequence_ = sequence;
    for (auto it = targets_.begin(); it != targets_.end();) {
      const auto target = std::find_if(
          present.begin(), present.end(),
          [&it](const WorldModelObstacle& o) { return o.id == it->first; });
      if (target == present.end() ||
          now - it->second.last_collision_sec > hold_sec ||
          TrackRestarted(*target, it->second)) {
        it = targets_.erase(it);
      } else {
        RememberTrack(*target, &it->second);
        ++it;
      }
    }
  }

  bool ShouldForce(uint32_t id, uint64_t sequence, double now,
                   double hold_sec) const {
    const auto it = targets_.find(id);
    return it != targets_.end() && std::isfinite(now) &&
           sequence > it->second.last_collision_sequence &&
           now >= it->second.last_collision_sec &&
           now - it->second.last_collision_sec <= hold_sec;
  }

  void Observe(const WorldModelObstacle& obstacle, uint64_t sequence,
               double now) {
    if (!std::isfinite(now) || !obstacle.collision_info.evaluated ||
        !obstacle.collision_info.has_collision || obstacle.is_platoon_lead) {
      return;
    }
    const bool xy = obstacle.collision_prediction_source == "history_xy" ||
                    obstacle.collision_prediction_source == "history_xy_ca";
    if (!xy && targets_.find(obstacle.id) == targets_.end()) return;
    auto& target = targets_[obstacle.id];
    target.last_collision_sec = now;
    target.last_collision_sequence = sequence;
    RememberTrack(obstacle, &target);
  }

 private:
  struct Target {
    double last_collision_sec = 0.0;
    uint64_t last_collision_sequence = 0;
    double tracking_time = 0.0;
    bool has_measurement_time = false;
    double measurement_time = 0.0;
  };

  static bool TrackRestarted(const WorldModelObstacle& obstacle,
                             const Target& target) {
    return (std::isfinite(obstacle.tracking_time) &&
            obstacle.tracking_time + 1e-6 < target.tracking_time) ||
           (target.has_measurement_time && obstacle.has_measurement_timestamp &&
            std::isfinite(obstacle.measurement_timestamp_sec) &&
            obstacle.measurement_timestamp_sec + 1e-6 < target.measurement_time);
  }

  static void RememberTrack(const WorldModelObstacle& obstacle, Target* target) {
    target->tracking_time = std::isfinite(obstacle.tracking_time)
                                ? obstacle.tracking_time : 0.0;
    target->has_measurement_time = obstacle.has_measurement_timestamp &&
                                  std::isfinite(obstacle.measurement_timestamp_sec);
    target->measurement_time = obstacle.measurement_timestamp_sec;
  }

  std::unordered_map<uint32_t, Target> targets_;
  bool has_frame_ = false;
  double last_time_ = 0.0;
  uint64_t last_sequence_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_RISK_TRIGGERED_FRENET_FIT_H_
