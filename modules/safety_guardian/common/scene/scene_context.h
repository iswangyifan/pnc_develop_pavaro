/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_SCENE_SCENE_CONTEXT_H_
#define SAFETY_GUARDIAN_COMMON_SCENE_SCENE_CONTEXT_H_

#include <cstdint>
#include <string>

namespace deepway {
namespace safety_guardian {

// Scene recognition state for each individual scene type.
enum class SceneState : int {
  UNKNOWN = 0,
  APPROACH = 1,
  ON = 2,
  EXIT = 3,
};

// The four scene types recognised from /map_mark_info.
enum class SceneType : int {
  TOLL_STATION = 0,
  INTERSECTION = 1,
  RAMP = 2,
  TUNNEL = 3,
};

// Source of the scene recognition input.
enum class SceneSource : int {
  MAP_MARK_INFO = 0,
};

// Per-scene recognition result (toll, intersection, ramp, tunnel).
struct SceneMarkInfo {
  SceneState state = SceneState::UNKNOWN;
  double distance_m = 0.0;
  bool distance_valid = false;
  double data_time_sec = 0.0;
  double age_sec = 0.0;
  SceneSource source = SceneSource::MAP_MARK_INFO;
};

// Aggregated scene recognition context owned by WorldModel.
// Contains four independent scene results plus a derived primary scene.
struct SceneContext {
  bool valid = false;

  SceneMarkInfo toll_station;
  SceneMarkInfo intersection;
  SceneMarkInfo ramp;
  SceneMarkInfo tunnel;

  // Derived primary scene (the "most relevant" scene).
  SceneType primary_scene = SceneType::TOLL_STATION;
  SceneState primary_state = SceneState::UNKNOWN;
  double primary_distance_m = 0.0;
  bool primary_distance_valid = false;
  SceneSource primary_source = SceneSource::MAP_MARK_INFO;

  // Overall data freshness info.
  double data_time_sec = 0.0;
  double age_sec = 0.0;
};

// Utility helpers -----------------------------------------------------------

inline const char* SceneStateToString(SceneState state) {
  switch (state) {
    case SceneState::UNKNOWN:  return "UNKNOWN";
    case SceneState::APPROACH: return "APPROACH";
    case SceneState::ON:       return "ON";
    case SceneState::EXIT:     return "EXIT";
    default:                    return "UNKNOWN";
  }
}

inline const char* SceneTypeToString(SceneType type) {
  switch (type) {
    case SceneType::TOLL_STATION: return "TOLL_STATION";
    case SceneType::INTERSECTION: return "INTERSECTION";
    case SceneType::RAMP:          return "RAMP";
    case SceneType::TUNNEL:        return "TUNNEL";
    default:                       return "TOLL_STATION";
  }
}

inline const char* SceneSourceToString(SceneSource source) {
  switch (source) {
    case SceneSource::MAP_MARK_INFO: return "MAP_MARK_INFO";
    default:                          return "MAP_MARK_INFO";
  }
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_SCENE_SCENE_CONTEXT_H_
