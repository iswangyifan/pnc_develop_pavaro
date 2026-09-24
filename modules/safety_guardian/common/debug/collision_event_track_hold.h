/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_COLLISION_EVENT_TRACK_HOLD_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_COLLISION_EVENT_TRACK_HOLD_H_

#include <cmath>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "common/debug/collision_event_debug.h"

namespace deepway {
namespace safety_guardian {

// Per-target consecutive hold for collision_events. A miss on the current
// frame drops the track. Duration is wall time from first consecutive hit.
class CollisionEventTrackHold {
 public:
  void Reset() {
    tracks_.clear();
    last_timestamp_sec_ = 0.0;
    initialized_ = false;
  }

  void Update(double timestamp_sec, std::vector<CollisionEventDebug>* events) {
    if (events == nullptr) {
      return;
    }
    const double now_sec = std::isfinite(timestamp_sec) ? timestamp_sec : 0.0;
    if (initialized_ && now_sec + 1.0e-6 < last_timestamp_sec_) {
      tracks_.clear();
    }

    std::unordered_set<std::string> seen;
    seen.reserve(events->size());
    for (const auto& event : *events) {
      if (!event.valid) {
        continue;
      }
      seen.insert(MakeKey(event));
    }

    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if (seen.count(it->first) == 0) {
        it = tracks_.erase(it);
      } else {
        ++it;
      }
    }

    for (const auto& key : seen) {
      const bool is_new = tracks_.find(key) == tracks_.end();
      Track& track = tracks_[key];
      if (is_new) {
        track.first_seen_sec = now_sec;
      }
      track.last_seen_sec = now_sec;
    }

    for (auto& event : *events) {
      if (!event.valid) {
        continue;
      }
      const auto found = tracks_.find(MakeKey(event));
      if (found == tracks_.end()) {
        continue;
      }
      event.track_duration_sec =
          std::fmax(0.0, now_sec - found->second.first_seen_sec);
    }

    last_timestamp_sec_ = now_sec;
    initialized_ = true;
  }

 private:
  struct Track {
    double first_seen_sec = 0.0;
    double last_seen_sec = 0.0;
  };

  static std::string MakeKey(const CollisionEventDebug& event) {
    return std::to_string(static_cast<int>(event.source)) + ":" +
           event.target_id;
  }

  std::unordered_map<std::string, Track> tracks_;
  double last_timestamp_sec_ = 0.0;
  bool initialized_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_COLLISION_EVENT_TRACK_HOLD_H_
