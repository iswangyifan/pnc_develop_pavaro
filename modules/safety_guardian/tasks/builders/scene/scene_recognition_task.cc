/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/scene/scene_recognition_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace deepway {
namespace safety_guardian {
namespace {

// Proto enum values from MapMarkInfo::WarnType.
constexpr uint32_t kWarnInvalid   = 0;
constexpr uint32_t kWarnApproach  = 1;
constexpr uint32_t kWarnOn        = 2;
constexpr uint32_t kWarnExit      = 3;

// State priority for primary-scene selection: ON > APPROACH > EXIT > UNKNOWN.
int StatePriority(SceneState state) {
  switch (state) {
    case SceneState::ON:       return 3;
    case SceneState::APPROACH: return 2;
    case SceneState::EXIT:     return 1;
    case SceneState::UNKNOWN:
    default:                   return 0;
  }
}

// Stable tie-break order: toll, intersection, ramp, tunnel.
int TypeOrder(SceneType type) {
  return static_cast<int>(type);
}

bool IsFresh(const TopicState& topic, double now_sec, double timeout_sec) {
  return topic.received &&
         now_sec - topic.last_receive_time_sec <= timeout_sec;
}

bool IsFiniteDistance(int32_t raw_distance) {
  return std::isfinite(static_cast<double>(raw_distance));
}

bool IsNonNegativeDistance(int32_t raw_distance) {
  return raw_distance >= 0;
}

// Convert the raw proto enum to SceneState.  INVALID(0) and any
// out-of-range value map to UNKNOWN.
SceneState ToSceneState(uint32_t raw_state) {
  switch (raw_state) {
    case kWarnApproach: return SceneState::APPROACH;
    case kWarnOn:       return SceneState::ON;
    case kWarnExit:     return SceneState::EXIT;
    case kWarnInvalid:
    default:            return SceneState::UNKNOWN;
  }
}

// Build a single SceneMarkInfo from a raw MapMarkSceneField.
// Distance is valid only when it is finite (always true for int32) and
// non-negative.  Negative or non-finite distances invalidate the field.
SceneMarkInfo BuildSceneMark(const MapMarkSceneField& field,
                              double data_time_sec, double age_sec) {
  SceneMarkInfo info;
  info.state = ToSceneState(field.warning_state);
  info.distance_m = static_cast<double>(field.distance);
  info.distance_valid = IsFiniteDistance(field.distance) &&
                        IsNonNegativeDistance(field.distance);
  info.data_time_sec = data_time_sec;
  info.age_sec = age_sec;
  info.source = SceneSource::MAP_MARK_INFO;
  return info;
}

// Candidate for primary-scene selection.
struct PrimaryCandidate {
  SceneType type;
  SceneState state;
  double distance_m;
  bool distance_valid;
};

// Select the primary scene from four candidates.
// 1. Higher state priority wins (ON > APPROACH > EXIT > UNKNOWN).
// 2. Same priority: valid-distance scene closer to ego wins.
//    If both distances invalid, fall through to tie-break.
// 3. Tie-break: stable order TOLL > INTERSECTION > RAMP > TUNNEL.
PrimaryCandidate SelectPrimary(const PrimaryCandidate candidates[4]) {
  int best = 0;
  for (int i = 1; i < 4; ++i) {
    const auto& cur = candidates[i];
    const auto& b = candidates[best];
    int cur_pri = StatePriority(cur.state);
    int b_pri = StatePriority(b.state);
    if (cur_pri != b_pri) {
      if (cur_pri > b_pri) best = i;
      continue;
    }
    // Same state priority.
    if (cur.distance_valid != b.distance_valid) {
      // Prefer the one with a valid distance.
      if (cur.distance_valid) best = i;
      continue;
    }
    if (cur.distance_valid && b.distance_valid) {
      // Both valid: nearer wins.
      if (cur.distance_m < b.distance_m) {
        best = i;
      }
      continue;
    }
    // Both invalid: stable tie-break.
    if (TypeOrder(cur.type) < TypeOrder(b.type)) {
      best = i;
    }
  }
  return candidates[best];
}

}  // namespace

SceneRecognitionTask::SceneRecognitionTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SceneRecognitionTask";
}

bool SceneRecognitionTask::Init() { return true; }

void SceneRecognitionTask::Reset() {}

bool SceneRecognitionTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr ||
      injector_->internal() == nullptr) {
    return false;
  }

  const auto& config = injector_->internal()->config().scene_recognition;
  const auto& input = frame->input_snapshot();
  const double now_sec = frame->timestamp_sec();

  SceneContext ctx;
  ctx.valid = false;
  ctx.primary_scene = SceneType::TOLL_STATION;
  ctx.primary_state = SceneState::UNKNOWN;
  ctx.primary_source = SceneSource::MAP_MARK_INFO;

  // If task is disabled, leave invalid context (all UNKNOWN).
  if (!config.enabled) {
    frame->mutable_world_model()->scene_context = ctx;
    return true;
  }

  // If no message received or stale, context is invalid.
  if (!input.map_mark_info.received ||
      !input.map_mark_snapshot.has_message) {
    frame->mutable_world_model()->scene_context = ctx;
    return true;
  }

  if (!IsFresh(input.map_mark_info, now_sec, config.topic_timeout_sec)) {
    frame->mutable_world_model()->scene_context = ctx;
    return true;
  }

  const double data_time_sec = input.map_mark_snapshot.timestamp_sec;
  const double age_sec = now_sec - data_time_sec;

  // Build four scene marks.
  ctx.toll_station =
      BuildSceneMark(input.map_mark_snapshot.toll, data_time_sec, age_sec);
  ctx.intersection =
      BuildSceneMark(input.map_mark_snapshot.intersection, data_time_sec, age_sec);
  ctx.ramp =
      BuildSceneMark(input.map_mark_snapshot.ramp, data_time_sec, age_sec);
  ctx.tunnel =
      BuildSceneMark(input.map_mark_snapshot.tunnel, data_time_sec, age_sec);

  ctx.data_time_sec = data_time_sec;
  ctx.age_sec = age_sec;

  // Validate: if any raw state is out of range, the whole context is invalid.
  // (BuildSceneMark already clamps out-of-range to UNKNOWN, so this check
  //  catches the case where the proto delivered a value > EXIT(3).)
  const uint32_t raw_states[4] = {
      input.map_mark_snapshot.toll.warning_state,
      input.map_mark_snapshot.intersection.warning_state,
      input.map_mark_snapshot.ramp.warning_state,
      input.map_mark_snapshot.tunnel.warning_state,
  };
  for (const uint32_t rs : raw_states) {
    if (rs > kWarnExit) {
      frame->mutable_world_model()->scene_context = ctx;
      return true;  // invalid context, but task succeeds
    }
  }

  // Validate distances: if any distance is negative, the context is invalid.
  const int32_t raw_distances[4] = {
      input.map_mark_snapshot.toll.distance,
      input.map_mark_snapshot.intersection.distance,
      input.map_mark_snapshot.ramp.distance,
      input.map_mark_snapshot.tunnel.distance,
  };
  for (const int32_t rd : raw_distances) {
    if (rd < 0) {
      frame->mutable_world_model()->scene_context = ctx;
      return true;  // invalid context, but task succeeds
    }
  }

  // If we got here, the map input is valid enough.
  ctx.valid = true;

  // Select primary scene.
  const PrimaryCandidate candidates[4] = {
      {SceneType::TOLL_STATION, ctx.toll_station.state,
       ctx.toll_station.distance_m, ctx.toll_station.distance_valid},
      {SceneType::INTERSECTION, ctx.intersection.state,
       ctx.intersection.distance_m, ctx.intersection.distance_valid},
      {SceneType::RAMP, ctx.ramp.state,
       ctx.ramp.distance_m, ctx.ramp.distance_valid},
      {SceneType::TUNNEL, ctx.tunnel.state,
       ctx.tunnel.distance_m, ctx.tunnel.distance_valid},
  };
  const auto primary = SelectPrimary(candidates);
  ctx.primary_scene = primary.type;
  ctx.primary_state = primary.state;
  ctx.primary_distance_m = primary.distance_m;
  ctx.primary_distance_valid = primary.distance_valid;
  ctx.primary_source = SceneSource::MAP_MARK_INFO;

  frame->mutable_world_model()->scene_context = ctx;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
