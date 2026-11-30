/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/history_trajectory_tracker.h"

#include <cmath>
#include <limits>

#include "common/geometry/geometry2d.h"
#include "common/math/vec2d.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr int kMaxConsecutiveJumps = 5;
constexpr int kMaxConsecutiveMoveBackRejects = 5;
constexpr int kMaxConsecutiveTimeRollbacks = 5;
constexpr double kMaxTimeRollbackSec = 1.0;
constexpr double kMaxLatStepM = 1.5;
constexpr double kStepFactor = 3.0;
constexpr double kStepMarginM = 5.0;

}  // namespace

void HistoryTrajectoryTracker::Clear() {
  points_.clear();
  jump_count_ = 0;
  move_back_reject_count_ = 0;
  time_rollback_count_ = 0;
  last_history_s_ = 0.0;
}

void HistoryTrajectoryTracker::RecoveryReset() {
  if (!points_.empty()) {
    ++recovery_reset_count_;
  }
  Clear();
}

void HistoryTrajectoryTracker::FillTrajectory(
    WorldModelHistoryTrajectory* trajectory) const {
  if (trajectory == nullptr) {
    return;
  }
  trajectory->id = id_;
  trajectory->points = points_;
  trajectory->valid = !points_.empty();
  trajectory->recovery_reset_count = recovery_reset_count_;
}

bool HistoryTrajectoryTracker::IsMoveBack(
    double x, double y, double ref_x, double ref_y, double ref_theta,
    bool judge_first_segment_in_ref_frame) const {
  if (points_.empty()) {
    return false;
  }

  // Match planning LeadVehicle::IsMoveBack for lead history: the first segment
  // is judged in the ego frame. Ego self-history always uses the previous
  // point heading instead.
  double origin_x = points_.back().x;
  double origin_y = points_.back().y;
  double origin_theta = points_.back().theta;
  if (judge_first_segment_in_ref_frame && points_.size() == 1U) {
    origin_x = ref_x;
    origin_y = ref_y;
    origin_theta = ref_theta;
  }

  double x0 = points_.back().x;
  double y0 = points_.back().y;
  pnc::TransformLocalToVehicleCoord(origin_x, origin_y, origin_theta, &x0,
                                    &y0);

  double x1 = x;
  double y1 = y;
  pnc::TransformLocalToVehicleCoord(origin_x, origin_y, origin_theta, &x1,
                                    &y1);
  return (x1 - x0) <= pnc::kMathEpsilon;
}

bool HistoryTrajectoryTracker::HandlePositionJump(
    double timestamp_sec, double x, double y, double theta, double speed_mps,
    double accel_mps2, double expected_speed_mps) {
  if (points_.empty()) {
    return false;
  }

  const auto& back = points_.back();
  const double dt = std::fmax(timestamp_sec - back.timestamp, 0.0);
  const double dx = x - back.x;
  const double dy = y - back.y;
  const double step = std::hypot(dx, dy);
  const double lon = dx * std::cos(back.theta) + dy * std::sin(back.theta);
  const double lat = -dx * std::sin(back.theta) + dy * std::cos(back.theta);
  const double expected_step =
      std::fmax(speed_mps, expected_speed_mps) * dt;
  const bool is_jump =
      step > expected_step * kStepFactor + kStepMarginM ||
      std::fabs(lat) > kMaxLatStepM + 0.3 * std::fabs(lon);

  if (!is_jump) {
    jump_count_ = 0;
    return false;
  }

  if (++jump_count_ >= kMaxConsecutiveJumps) {
    points_.clear();
    last_history_s_ = 0.0;
    jump_count_ = 0;
    WorldModelHistoryPoint point;
    point.timestamp = timestamp_sec;
    point.x = x;
    point.y = y;
    point.theta = theta;
    point.s = 0.0;
    point.v = speed_mps;
    point.a = accel_mps2;
    points_.push_back(point);
  }
  return true;
}

void HistoryTrajectoryTracker::TrimByRetainLength(double ref_x, double ref_y,
                                                  double retain_length_m) {
  if (points_.empty() || retain_length_m <= 0.0) {
    return;
  }

  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  for (int i = 0; i < static_cast<int>(points_.size()); ++i) {
    const double dis =
        std::hypot(ref_x - points_[i].x, ref_y - points_[i].y);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  const double nearest_s = points_[nearest_index].s;
  last_history_s_ = nearest_s;
  if (nearest_s <= retain_length_m) {
    return;
  }

  const double deleted_length = nearest_s - retain_length_m;
  auto it = points_.begin();
  while (it != points_.end()) {
    if (it->s < deleted_length) {
      it = points_.erase(it);
    } else {
      break;
    }
  }
}

void HistoryTrajectoryTracker::DedupNearZeroDs() {
  if (points_.size() <= 2U) {
    return;
  }
  auto it = points_.begin();
  while (it != points_.end() && std::next(it) != points_.end()) {
    if (std::fabs(std::next(it)->s - it->s) < pnc::kMathEpsilon) {
      it = points_.erase(it);
    } else {
      ++it;
    }
  }
}

void HistoryTrajectoryTracker::RenormalizeS() {
  if (points_.empty()) {
    last_history_s_ = 0.0;
    return;
  }
  const double start_s = points_.front().s;
  for (auto& point : points_) {
    point.s -= start_s;
  }
  last_history_s_ -= start_s;
}

void HistoryTrajectoryTracker::Update(
    double timestamp_sec, double x, double y, double theta, double speed_mps,
    double accel_mps2, double ref_x, double ref_y, double ref_theta,
    double retain_length_m, double expected_speed_mps,
    bool judge_first_segment_in_ref_frame, double min_point_spacing_m,
    const HistoryRecoveryOptions& recovery) {
  if (!geometry::IsFinite(timestamp_sec) || !geometry::IsFinite(x) ||
      !geometry::IsFinite(y) || !geometry::IsFinite(theta) ||
      !geometry::IsFinite(speed_mps) || !geometry::IsFinite(accel_mps2) ||
      !geometry::IsFinite(ref_x) || !geometry::IsFinite(ref_y) ||
      !geometry::IsFinite(ref_theta)) {
    return;
  }

  if (recovery.enabled && recovery.ego_reversing) {
    RecoveryReset();
    return;
  }

  WorldModelHistoryPoint current;
  if (!points_.empty() && timestamp_sec <= points_.back().timestamp) {
    // Equal or slightly older samples are ignored. Sustained clock rollback
    // beyond kMaxTimeRollbackSec resets the buffer after consecutive frames
    // so a single out-of-order sample does not wipe healthy history.
    if (recovery.enabled &&
        points_.back().timestamp - timestamp_sec > kMaxTimeRollbackSec) {
      if (++time_rollback_count_ >= kMaxConsecutiveTimeRollbacks) {
        RecoveryReset();
      } else {
        TrimByRetainLength(ref_x, ref_y, retain_length_m);
        return;
      }
    } else {
      time_rollback_count_ = 0;
      TrimByRetainLength(ref_x, ref_y, retain_length_m);
      return;
    }
  } else {
    time_rollback_count_ = 0;
  }
  current.timestamp = timestamp_sec;
  current.x = x;
  current.y = y;
  current.theta = theta;
  current.v = speed_mps;
  current.a = accel_mps2;
  if (points_.empty()) {
    current.s = 0.0;
  } else {
    const double ds =
        std::hypot(x - points_.back().x, y - points_.back().y);
    if (min_point_spacing_m > 0.0 && ds < min_point_spacing_m) {
      return;
    }
    current.s = points_.back().s + ds;
  }

  if (IsMoveBack(x, y, ref_x, ref_y, ref_theta,
                 judge_first_segment_in_ref_frame)) {
    // Standing still legitimately rejects move-back samples. Only forward
    // motion that keeps being rejected means the buffer end has detached.
    if (!recovery.enabled || speed_mps <= recovery.moving_speed_mps) {
      return;
    }
    if (++move_back_reject_count_ < kMaxConsecutiveMoveBackRejects) {
      return;
    }
    RecoveryReset();
  } else {
    move_back_reject_count_ = 0;
  }
  if (HandlePositionJump(timestamp_sec, x, y, theta, speed_mps, accel_mps2,
                         expected_speed_mps)) {
    return;
  }

  points_.push_back(current);
  TrimByRetainLength(ref_x, ref_y, retain_length_m);
  DedupNearZeroDs();
  RenormalizeS();
}

}  // namespace safety_guardian
}  // namespace deepway
