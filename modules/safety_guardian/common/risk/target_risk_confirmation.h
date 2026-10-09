/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_TARGET_RISK_CONFIRMATION_H_
#define SAFETY_GUARDIAN_COMMON_RISK_TARGET_RISK_CONFIRMATION_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>

namespace deepway {
namespace safety_guardian {

// Each target must hit on consecutive task executions. Missing targets are
// removed at EndFrame; time discontinuities invalidate all prior hits.
class TargetRiskConfirmation {
 public:
  void Reset() {
    targets_.clear();
    has_timestamp_ = false;
  }

  void BeginFrame(double timestamp_sec, double max_gap_sec) {
    if (!std::isfinite(timestamp_sec) ||
        (has_timestamp_ &&
         (timestamp_sec < timestamp_sec_ ||
          timestamp_sec - timestamp_sec_ > std::max(0.0, max_gap_sec)))) {
      Reset();
    }
    timestamp_sec_ = timestamp_sec;
    has_timestamp_ = std::isfinite(timestamp_sec);
    for (auto& target : targets_) {
      target.second.seen = false;
      target.second.critical_seen = false;
    }
  }

  bool Observe(uint32_t id, std::size_t required_frames,
               bool critical_collision = false,
               std::size_t critical_required_frames = 1) {
    auto& target = targets_[id];
    if (!target.seen) {
      target.count =
          std::min(target.count + 1, std::max<std::size_t>(1, required_frames));
      target.seen = true;
    }
    if (critical_collision && !target.critical_seen) {
      target.critical_count =
          std::min(target.critical_count + 1,
                   std::max<std::size_t>(1, critical_required_frames));
      target.critical_seen = true;
    }
    const std::size_t count =
        critical_collision ? target.critical_count : target.count;
    const std::size_t threshold =
        critical_collision ? critical_required_frames : required_frames;
    return count >= std::max<std::size_t>(1, threshold);
  }

  std::size_t Count(uint32_t id) const {
    const auto found = targets_.find(id);
    return found == targets_.end() ? 0 : found->second.count;
  }

  void EndFrame() {
    for (auto it = targets_.begin(); it != targets_.end();) {
      if (!it->second.seen) {
        it = targets_.erase(it);
      } else {
        if (!it->second.critical_seen) {
          it->second.critical_count = 0;
        }
        ++it;
      }
    }
  }

 private:
  struct Target {
    std::size_t count = 0;
    std::size_t critical_count = 0;
    bool seen = false;
    bool critical_seen = false;
  };
  std::unordered_map<uint32_t, Target> targets_;
  double timestamp_sec_ = 0.0;
  bool has_timestamp_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_TARGET_RISK_CONFIRMATION_H_
