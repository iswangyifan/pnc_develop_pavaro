/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "tasks/builders/processing/frenet_fit_shadow.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace deepway {
namespace safety_guardian {
namespace {
constexpr double kEps = 1.0e-6;
struct Projection {
  bool valid = false;
  double s = 0.0;
  double l = 0.0;
  double distance = std::numeric_limits<double>::infinity();
  double tx = 1.0;
  double ty = 0.0;
};

bool Prepare(FrenetFitReference* reference) {
  std::vector<FrenetFitPoint> points;
  double s = reference->s_offset;
  for (auto p : reference->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    if (!points.empty()) {
      const double d = std::hypot(p.x - points.back().x, p.y - points.back().y);
      if (d < 0.05) continue;
      if (d > 10.0 || p.x < points.back().x - 2.0) return false;
      s += d;
    }
    p.s = s;
    points.push_back(p);
  }
  reference->points = std::move(points);
  if (reference->points.size() >= 2 &&
      std::isfinite(reference->crop_rear_m) && std::isfinite(reference->crop_front_m)) {
    // Locate the origin approximately for clipping only; exact projection is
    // still used below. A 10m margin covers the adjacent segment (max 10m).
    const auto origin = std::min_element(reference->points.begin(), reference->points.end(),
        [](const auto& a, const auto& b) {
          return a.x * a.x + a.y * a.y < b.x * b.x + b.y * b.y;
        });
    auto first = std::lower_bound(reference->points.begin(), reference->points.end(),
        origin->s - reference->crop_rear_m - 10.0,
        [](const auto& p, double value) { return p.s < value; });
    if (first != reference->points.begin()) --first;
    auto last = std::upper_bound(reference->points.begin(), reference->points.end(),
        origin->s + reference->crop_front_m + 10.0,
        [](double value, const auto& p) { return value < p.s; });
    if (last != reference->points.end()) ++last;
    if (last - first >= 2 &&
        (first != reference->points.begin() || last != reference->points.end())) {
      std::vector<FrenetFitPoint> clipped(first, last);
      reference->full_points = std::move(reference->points);
      reference->points = std::move(clipped);
    }
  }
  reference->segments.clear();
  reference->blocks.clear();
  reference->segments.reserve(reference->points.size());
  for (std::size_t i = 1; i < reference->points.size(); ++i) {
    const auto& a = reference->points[i - 1];
    const auto& b = reference->points[i];
    FrenetFitReference::Segment segment;
    segment.length = b.s - a.s;
    segment.tx = (b.x - a.x) / segment.length;
    segment.ty = (b.y - a.y) / segment.length;
    segment.min_x = std::min(a.x, b.x);
    segment.max_x = std::max(a.x, b.x);
    segment.min_y = std::min(a.y, b.y);
    segment.max_y = std::max(a.y, b.y);
    reference->segments.push_back(segment);
    const std::size_t index = i - 1;
    if (index % 16 == 0) {
      reference->blocks.push_back({index, index + 1, segment.min_x,
          segment.max_x, segment.min_y, segment.max_y});
    } else {
      auto& block = reference->blocks.back();
      block.end = index + 1;
      block.min_x = std::min(block.min_x, segment.min_x);
      block.max_x = std::max(block.max_x, segment.max_x);
      block.min_y = std::min(block.min_y, segment.min_y);
      block.max_y = std::max(block.max_y, segment.max_y);
    }
  }
  return reference->points.size() >= 2;
}

Projection Project(const FrenetFitReference& reference, double x, double y,
                   double hint_s = std::numeric_limits<double>::quiet_NaN()) {
  Projection best;
  double best_distance_squared = std::numeric_limits<double>::infinity();
  std::size_t best_index = reference.segments.size();
  const auto& points = reference.points;
  auto box_distance = [&](const auto& box) {
    const double dx = std::max({box.min_x - x, 0.0, x - box.max_x});
    const double dy = std::max({box.min_y - y, 0.0, y - box.max_y});
    return dx * dx + dy * dy;
  };
  auto scan = [&](std::size_t begin, std::size_t end) {
    for (std::size_t i = begin; i < end; ++i) {
      const auto& segment = reference.segments[i];
      if (box_distance(segment) > best_distance_squared + kEps) continue;
      const auto& a = points[i];
      const double along = (x - a.x) * segment.tx + (y - a.y) * segment.ty;
      const double u = std::clamp(along, 0.0, segment.length);
      const double dx = x - a.x - u * segment.tx;
      const double dy = y - a.y - u * segment.ty;
      const double distance_squared = dx * dx + dy * dy;
      if (distance_squared > best_distance_squared ||
          (distance_squared == best_distance_squared && i >= best_index)) continue;
      best_index = i;
      best_distance_squared = distance_squared;
      best.s = a.s + u;
      best.l = -dx * segment.ty + dy * segment.tx;
      best.tx = segment.tx;
      best.ty = segment.ty;
      best.valid = !((i == 0 && along < -0.05) ||
          (i + 1 == reference.segments.size() && along > segment.length + 0.05));
    }
  };
  // Seed the nearest distance using a same-frame hint and a +/-10m window.
  if (std::isfinite(hint_s)) {
    auto begin = std::lower_bound(points.begin() + 1, points.end(), hint_s - 10.0,
        [](const FrenetFitPoint& p, double value) { return p.s < value; });
    auto end = std::upper_bound(points.begin(), points.end(), hint_s + 10.0,
        [](double value, const FrenetFitPoint& p) { return value < p.s; });
    const std::size_t first = begin == points.end() ? reference.segments.size() :
        static_cast<std::size_t>(begin - points.begin() - 1);
    const std::size_t last = std::min(reference.segments.size(),
        static_cast<std::size_t>(end - points.begin()));
    if (first < last) scan(first, last);
  }
  // Check remaining blocks by distance lower bound. This guarantees the global
  // nearest result even on close parallel branches or when the hint is wrong.
  for (const auto& block : reference.blocks) {
    if (box_distance(block) <= best_distance_squared + kEps) scan(block.begin, block.end);
  }
  best.distance = std::sqrt(best_distance_squared);
  return best;
}

bool Cartesian(const FrenetFitReference& reference, double s, double l,
               FrenetFitPoint* point) {
  if (s < reference.points.front().s || s > reference.points.back().s) return false;
  const auto end = std::lower_bound(
      reference.points.begin() + 1, reference.points.end(), s - kEps,
      [](const FrenetFitPoint& p, double value) { return p.s < value; });
  if (end != reference.points.end()) {
    const auto& a = *(end - 1);
    const auto& segment = reference.segments[end - reference.points.begin() - 1];
    const double tx = segment.tx;
    const double ty = segment.ty;
    point->s = s;
    point->l = l;
    point->x = a.x + (s - a.s) * tx - l * ty;
    point->y = a.y + (s - a.s) * ty + l * tx;
    return true;
  }
  return false;
}

bool LinearFit(const std::vector<FrenetFitPoint>& points, bool lateral,
               double* slope, double* residual) {
  double mean_t = 0.0, mean_v = 0.0;
  for (const auto& p : points) {
    mean_t += p.t;
    mean_v += lateral ? p.l : p.s;
  }
  mean_t /= points.size();
  mean_v /= points.size();
  double variance = 0.0, covariance = 0.0;
  for (const auto& p : points) {
    variance += (p.t - mean_t) * (p.t - mean_t);
    covariance += (p.t - mean_t) * ((lateral ? p.l : p.s) - mean_v);
  }
  if (variance <= kEps) return false;
  *slope = covariance / variance;
  double error = 0.0;
  for (const auto& p : points) {
    const double e = (lateral ? p.l : p.s) - mean_v - *slope * (p.t - mean_t);
    error += e * e;
  }
  *residual = std::sqrt(error / points.size());
  return std::isfinite(*slope) && std::isfinite(*residual);
}
}  // namespace

void FrenetFitShadow::Reset() { *this = FrenetFitShadow{}; }

void FrenetFitShadow::SelectReference(
    const std::vector<FrenetFitReference>& candidates, const EgoState&,
    double now, double timeout, double lane_width) {
  if (now < last_time_) Reset();
  last_time_ = now;
  std::vector<FrenetFitReference> usable;
  for (auto candidate : candidates) {
    if (candidate.type != "REFERENCE_LINE_LANE" &&
        candidate.type != "REFERENCE_LINE_LEAD_VEHICLE") continue;
    if (!std::isfinite(candidate.timestamp_sec) ||
        now - candidate.timestamp_sec > timeout ||
        candidate.timestamp_sec > now + 0.1 || !Prepare(&candidate)) continue;
    const auto origin = Project(candidate, 0.0, 0.0);
    if (origin.distance > lane_width * 0.5 || origin.tx < 0.5) continue;
    usable.push_back(std::move(candidate));
  }
  auto rank = [](const FrenetFitReference& r) {
    return r.type == "REFERENCE_LINE_LANE" ? 0 : 1;
  };
  std::sort(usable.begin(), usable.end(), [&](const auto& a, const auto& b) {
    if (rank(a) != rank(b)) return rank(a) < rank(b);
    return Project(a, 0, 0).distance < Project(b, 0, 0).distance;
  });
  const FrenetFitReference* chosen = usable.empty() ? nullptr : &usable.front();
  const FrenetFitReference* current = nullptr;
  for (const auto& r : usable) {
    if (has_reference_ && r.id == selected_.id && r.type == selected_.type) {
      current = &r;
      break;
    }
  }
  if (current != nullptr && chosen != nullptr &&
      (chosen->id != current->id || chosen->type != current->type)) {
    if (rank(*chosen) >= rank(*current)) {
      chosen = current;
      pending_id_.clear();
    } else {
      const std::string key = chosen->type + ":" + chosen->id;
      if (pending_id_ != key) {
        pending_id_ = key;
        pending_since_ = now;
      }
      if (now - pending_since_ < 0.5) chosen = current;
    }
  } else {
    pending_id_.clear();
  }
  has_reference_ = chosen != nullptr;
  reason_ = has_reference_ ? "ready" : "no_reliable_reference";
  if (chosen != nullptr) {
    selected_ = *chosen;
    origin_s_ = Project(selected_, 0.0, 0.0).s;
  }
  for (auto it = roi_.begin(); it != roi_.end();) {
    if (now - it->second.last_seen > 2.0) it = roi_.erase(it);
    else ++it;
  }
}

FrenetFitDebug FrenetFitShadow::Calculate(
    unsigned id, double x, double y, double heading, double length, double width,
    const std::vector<FrenetFitPoint>& history, double rear, double front,
    double lane_width, double horizon, unsigned min_points, double min_span,
    double residual_gate, double max_sample_gap, double now,
    double native_speed_mps, bool bypass_roi, double max_heading_diff_rad,
    double heading_resume_rad, double heading_resume_hold_sec,
    double max_history_age_sec,
    const FrenetLateralDecayOptions& lateral_decay,
    double ego_rear_x, double ego_front_x) {
  FrenetFitDebug result;
  auto expand_and_retry = [&]() {
    selected_.points = std::move(selected_.full_points);
    selected_.full_points.clear();
    selected_.s_offset = selected_.points.front().s;
    selected_.crop_rear_m = std::numeric_limits<double>::infinity();
    selected_.crop_front_m = std::numeric_limits<double>::infinity();
    Prepare(&selected_);
    origin_s_ = Project(selected_, 0.0, 0.0).s;
    return Calculate(id, x, y, heading, length, width, history, rear, front,
                     lane_width, horizon, min_points, min_span, residual_gate,
                     max_sample_gap, now, native_speed_mps, bypass_roi,
                     max_heading_diff_rad, heading_resume_rad,
                     heading_resume_hold_sec, max_history_age_sec, lateral_decay,
                     ego_rear_x, ego_front_x);
  };
  result.reason = reason_;
  if (!has_reference_) return result;
  result.reference_id = selected_.id;
  result.reference_type = selected_.type;
  result.reference_timestamp_sec = selected_.timestamp_sec;
  result.roi_rear_s = origin_s_ - rear;
  result.roi_front_s = origin_s_ + front;
  result.roi_half_width_m = lane_width * 1.5;
  const auto current = Project(selected_, x, y);
  if (!current.valid) {
    if (bypass_roi && !selected_.full_points.empty()) return expand_and_retry();
    result.reason = "current_outside_reference";
    return result;
  }
  // ROI uses only the center; body geometry remains part of collision checks.
  (void)length;
  (void)width;
  auto& state = roi_[id];
  const double margin = state.inside ? 0.5 : 0.0;
  result.in_roi = current.s >= result.roi_rear_s - margin &&
      current.s <= result.roi_front_s + margin &&
      std::abs(current.l) <= result.roi_half_width_m + margin;
  state.inside = result.in_roi; state.last_seen = now;
  // Constant (s_dot, l_dot) assumes travel along the reference. A target
  // crossing it at a large angle (merging, turning) would be extrapolated
  // across lanes, so it stays on XY until it realigns. Folding to [0, 90] deg
  // keeps reverse travel along the reference eligible. Risk-triggered fits do
  // not bypass this: the model, not the ROI, is what fails here. The state
  // also updates outside the ROI, so a steep target is held on XY until it
  // has stayed realigned for the hold time.
  constexpr double kHeadingHysteresisRad = 2.0 * M_PI / 180.0;
  const double heading_diff = std::abs(
      std::remainder(heading - std::atan2(current.ty, current.tx), M_PI));
  result.heading_diff_deg = heading_diff * 180.0 / M_PI;
  if (max_heading_diff_rad >= 0.0 && std::isfinite(heading_diff)) {
    const double resume = heading_resume_rad >= 0.0
        ? std::min(heading_resume_rad, max_heading_diff_rad)
        : std::max(0.0, max_heading_diff_rad - kHeadingHysteresisRad);
    if (!state.heading_misaligned) {
      state.heading_misaligned = heading_diff > max_heading_diff_rad;
      state.heading_resuming = false;
    } else if (heading_diff > resume) {
      state.heading_resuming = false;
    } else {
      if (!state.heading_resuming) {
        state.heading_resuming = true;
        state.heading_resume_since = now;
      }
      state.heading_misaligned =
          now - state.heading_resume_since < heading_resume_hold_sec;
      if (!state.heading_misaligned) state.heading_resuming = false;
    }
  } else {
    state.heading_misaligned = false;
    state.heading_resuming = false;
  }
  if (!result.in_roi && !bypass_roi) {
    result.reason = "outside_roi";
    return result;
  }
  if (state.heading_misaligned) {
    result.reason = "heading_misaligned";
    return result;
  }
  // Reference geometry is already supplied by the frame's reference-line
  // layers. Keep its identity here instead of copying it into every target.
  double hint_s = current.s;
  result.history.reserve(history.size());
  for (auto p : history) {
    if (!std::isfinite(p.t) || !std::isfinite(p.x) || !std::isfinite(p.y)) continue;
    if (!result.history.empty() && p.t <= result.history.back().t + kEps) continue;
    const auto projection = Project(selected_, p.x, p.y, hint_s);
    if (!projection.valid) {
      if (!selected_.full_points.empty()) return expand_and_retry();
      continue;
    }
    p.s = projection.s; p.l = projection.l;
    hint_s = projection.s;
    result.history.push_back(p);
  }
  result.reason = "insufficient_history";
  if (result.history.size() < std::max(2U, min_points)) return result;
  result.span_sec = result.history.back().t - result.history.front().t;
  if (result.span_sec < min_span) return result;
  // Sensor observations precede publication and can be reused by a later
  // cycle. Age is not the gap between consecutive measurements. Future samples
  // keep the existing bound; only past observation age uses the separate limit.
  const double max_age = std::isfinite(max_history_age_sec) &&
                                 max_history_age_sec >= 0.0
                             ? max_history_age_sec : max_sample_gap;
  if (-result.history.back().t > max_age ||
      result.history.back().t > max_sample_gap) {
    result.reason = "stale_history";
    return result;
  }
  for (std::size_t i = 1; i < result.history.size(); ++i) {
    const double dt = result.history[i].t - result.history[i - 1].t;
    if (dt > max_sample_gap ||
        std::abs(result.history[i].s - result.history[i - 1].s) > 80.0 * dt + 1.0) {
      result.reason = "history_gap_or_projection_jump"; return result;
    }
  }
  // Keep the legacy residual_gate argument for caller compatibility only.
  // Both longitudinal and lateral residuals remain diagnostic values.
  if (!LinearFit(result.history, false, &result.s_dot, &result.s_residual_m) ||
      !LinearFit(result.history, true, &result.l_dot, &result.l_residual_m)) {
    result.reason = "invalid_fit"; return result;
  }
  if (std::abs(result.s_dot) > 80 || std::abs(result.l_dot) > 15) {
    result.reason = "implausible_rate"; return result;
  }
  if (!std::isfinite(native_speed_mps) || native_speed_mps < 0.0 ||
      !std::isfinite(horizon) || horizon < 0.0) {
    result.reason = "invalid_native_speed_or_horizon";
    return result;
  }
  const double fitted_rate = std::hypot(result.s_dot, result.l_dot);
  if (native_speed_mps > 0.0 && fitted_rate <= kEps) {
    result.reason = "no_fitted_direction";
    return result;
  }
  if (lateral_decay.enabled) {
    result.lateral_decay_reason = "invalid_options";
    if (ValidateFrenetLateralDecayOptions(lateral_decay)) {
      const double angle_deg = std::atan2(std::abs(result.l_dot), result.s_dot)
                               * 180.0 / M_PI;
      const auto weight = [](double value, double full, double zero) {
        const double x = std::clamp((zero - value) / (zero - full), 0.0, 1.0);
        return x * x * (3.0 - 2.0 * x);
      };
      const double w = weight(angle_deg, lateral_decay.full_angle_deg,
                              lateral_decay.zero_angle_deg);
      // The forward-most endpoint of the oriented front bumper, not the
      // obstacle center or an arbitrary overlap of the two full body boxes.
      const double obstacle_front_x = x + 0.5 * length * std::cos(heading) +
                                      0.5 * width * std::abs(std::sin(heading));
      const bool valid_bounds = std::isfinite(ego_rear_x) &&
          std::isfinite(ego_front_x) && ego_rear_x <= ego_front_x &&
          std::isfinite(obstacle_front_x);
      result.lateral_decay_reason = !valid_bounds
          ? "invalid_longitudinal_bounds"
          : "outside_longitudinal_overlap";
      if (valid_bounds && obstacle_front_x >= ego_rear_x &&
          obstacle_front_x <= ego_front_x) {
        result.lateral_decay_reason = "outside_angle_gate";
        if (w > 0.0) {
          result.lateral_decay_weight = w;
          result.lateral_decay_applied = true;
          result.lateral_decay_reason = "angle_gate";
        }
      }
    }
  }
  // Retain the fitted SL path, but discard its historical time scale. Sample
  // XY geometry densely and advance along its actual arc at native speed.
  // Normalizing (s_dot, l_dot) alone would use reference-line distance instead
  // of obstacle-path distance on a curve with a lateral offset.
  std::vector<FrenetFitPoint> geometry;
  std::vector<double> arc;
  FrenetFitPoint start;
  start.x = x;
  start.y = y;
  start.s = current.s;
  start.l = current.l;
  geometry.push_back(start);
  arc.push_back(0.0);
  const double distance = native_speed_mps * horizon;
  constexpr double kGeometryStepM = 0.25;
  constexpr int kMaxGeometrySamples = 20000;
  for (int i = 1; arc.back() + kEps < distance; ++i) {
    if (i > kMaxGeometrySamples) {
      result.reason = "prediction_geometry_limit";
      return result;
    }
    const double u = i * kGeometryStepM;
    FrenetFitPoint p;
    double lateral = current.l + result.l_dot / fitted_rate * u;
    if (result.lateral_decay_applied && native_speed_mps > 0.0) {
      // Use elapsed native-speed arc time, not the historical SL time scale.
      // Midpoint integration on the 0.25 m geometry grid keeps the lateral
      // tangent continuous; final samples still advance at native XY speed.
      const double time = (arc.back() + 0.5 * kGeometryStepM) / native_speed_mps;
      const double fade = std::exp(-std::max(0.0, time - lateral_decay.hold_sec)
                                   / lateral_decay.tau_sec);
      const double factor = 1.0 - result.lateral_decay_weight * (1.0 - fade);
      lateral = geometry.back().l +
          result.l_dot / fitted_rate * kGeometryStepM * factor;
    }
    if (!Cartesian(selected_, current.s + result.s_dot / fitted_rate * u,
                   lateral, &p)) {
      if (!selected_.full_points.empty()) return expand_and_retry();
      result.truncated = true;
      break;
    }
    arc.push_back(arc.back() +
        std::hypot(p.x - geometry.back().x, p.y - geometry.back().y));
    geometry.push_back(p);
  }
  std::size_t next = 1;
  for (int step = 0; step <= static_cast<int>(std::ceil(horizon / 0.2)); ++step) {
    const double t = std::min(horizon, step * 0.2);
    const double target_arc = native_speed_mps * t;
    if (target_arc > arc.back() + kEps) break;
    FrenetFitPoint p = start;
    if (target_arc > kEps) {
      while (next + 1 < arc.size() && arc[next] < target_arc) ++next;
      const auto& a = geometry[next - 1];
      const auto& b = geometry[next];
      const double ratio = std::clamp(
          (target_arc - arc[next - 1]) / (arc[next] - arc[next - 1]),
          0.0, 1.0);
      p.x = a.x + ratio * (b.x - a.x);
      p.y = a.y + ratio * (b.y - a.y);
      p.s = a.s + ratio * (b.s - a.s);
      p.l = a.l + ratio * (b.l - a.l);
    }
    p.t = t;
    result.prediction.push_back(p);
  }
  result.valid = result.prediction.size() >= 2;
  result.mode = result.valid ? "FRENET" : "XY";
  result.reason = result.truncated ? "reference_end"
                  : !result.in_roi && bypass_roi ? "risk_triggered" : "ok";
  return result;
}
}  // namespace safety_guardian
}  // namespace deepway
