/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "locp/locp_lane_manager.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/math/line_segments.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace safety {

bool LocpLaneManager::Init(const SafetyConfig& config, double vehicle_width) {
  config_ = config;
  vehicle_width_ = vehicle_width;
  mode_ = LaneInputMode::kEmOnly;  // default
  lane_context_ = LocpLaneContext();
  AINFO << "LocpLaneManager initialized: vehicle_width=" << vehicle_width_
        << " mode=" << static_cast<int>(mode_);
  return true;
}

void LocpLaneManager::SetLaneInputMode(LaneInputMode mode) {
  mode_ = mode;
  AINFO << "LocpLaneManager lane input mode set to " << static_cast<int>(mode_);
}

LaneInputMode LocpLaneManager::GetLaneInputMode() const {
  return mode_;
}

void LocpLaneManager::Reset() {
  all_em_markings_.clear();
  all_nn_markings_.clear();
  em_ego_lane_id_ = -1;
  lane_context_ = LocpLaneContext();
  trajectory_bounds_ = LaneTrajectoryBounds();
  AINFO << "LocpLaneManager: reset all lane state";
}

void LocpLaneManager::UpdateRoadBoundaryOnly(const LocalView& local_view) {
  Reset();

  // Extract EM markings only (NN is not reliable for curb/guardrail)
  if (local_view.em_lanes) {
    ExtractEmLaneMarkings(*local_view.em_lanes);
  }

  if (all_em_markings_.empty()) {
    AINFO << "LocpLaneManager::UpdateRoadBoundaryOnly: no EM markings, "
             "bounds remain invalid";
    trajectory_bounds_.disable_limit = true;
    return;
  }

  // Keep only hard boundary types according to config bitmask.
  // Bit 0 (1): CURB, Bit 1 (2): GUARD_RAIL, Bit 2 (4): SOLID, Bit 3 (8): DOUBLE_SOLID.
  const uint32_t mask = config_.locp_platoon_hard_boundary_mask();
  std::vector<LaneMarkingInfo> hard_boundaries;
  for (const auto& marking : all_em_markings_) {
    if ((marking.type == LaneBoundaryType::CURB && (mask & 1)) ||
        (marking.type == LaneBoundaryType::GUARD_RAIL && (mask & 2)) ||
        (marking.type == LaneBoundaryType::SOLID && (mask & 4)) ||
        (marking.type == LaneBoundaryType::DOUBLE_SOLID && (mask & 8))) {
      hard_boundaries.push_back(marking);
    }
  }

  if (hard_boundaries.empty()) {
    AINFO << "LocpLaneManager::UpdateRoadBoundaryOnly: no hard boundaries "
             "(curb/guardrail/solid) found";
    trajectory_bounds_.disable_limit = true;
    return;
  }

  // Sample longitudinal positions to find the most restrictive boundary
  // along the forward path, not just at x=0.
  const double kSampleStartM = config_.has_locp_boundary_sample_start_m()
      ? config_.locp_boundary_sample_start_m() : 0.0;
  const double kSampleEndM = config_.has_locp_boundary_sample_end_m()
      ? config_.locp_boundary_sample_end_m() : 20.0;
  const double kSampleStepM = config_.has_locp_boundary_sample_step_m()
      ? config_.locp_boundary_sample_step_m() : 5.0;

  const double ego_half_width = vehicle_width_ * 0.5;
  double min_left_clearance = kRoiLatHalf;
  double min_right_clearance = kRoiLatHalf;
  bool has_left = false;
  bool has_right = false;

  for (double x = kSampleStartM; x <= kSampleEndM + 0.5 * kSampleStepM;
       x += kSampleStepM) {
    double closest_left_y = kRoiLatHalf;
    double closest_right_y = -kRoiLatHalf;
    bool found_left_at_x = false;
    bool found_right_at_x = false;

    for (const auto& marking : hard_boundaries) {
      double lateral_y = 0.0;
      if (!GetMarkingLateralAtX(marking, x, &lateral_y)) {
        continue;
      }

      if (lateral_y > 0.0 && lateral_y < closest_left_y) {
        closest_left_y = lateral_y;
        found_left_at_x = true;
      } else if (lateral_y < 0.0 && lateral_y > closest_right_y) {
        closest_right_y = lateral_y;
        found_right_at_x = true;
      }
    }

    if (found_left_at_x) {
      const double clearance =
          std::max(0.0, closest_left_y - ego_half_width);
      min_left_clearance = std::min(min_left_clearance, clearance);
      has_left = true;
    }
    if (found_right_at_x) {
      const double clearance =
          std::max(0.0, -closest_right_y - ego_half_width);
      min_right_clearance = std::min(min_right_clearance, clearance);
      has_right = true;
    }
  }

  // Dynamic boundary: use physical clearance minus safety margin (0.15m here).
  // Combined with the 0.15m margin in state_steering (locp_hard_boundary_critical_clearance_m),
  // the total safety buffer from hard boundary is 0.3m.
  // This allows the vehicle to use more lateral space when the road is wide,
  // while keeping a safe distance from curbs/guardrails.
  const double kLaneSafetyMargin = 0.15;

  trajectory_bounds_.max_left_allowed_m =
      has_left ? std::max(0.0, min_left_clearance - kLaneSafetyMargin) : 0.0;
  trajectory_bounds_.max_right_allowed_m =
      has_right ? std::max(0.0, min_right_clearance - kLaneSafetyMargin) : 0.0;
  trajectory_bounds_.valid = has_left || has_right;
  trajectory_bounds_.disable_limit = false;
  trajectory_bounds_.center_offset_m = 0.0;
  trajectory_bounds_.lane_width_m =
      trajectory_bounds_.max_left_allowed_m +
      trajectory_bounds_.max_right_allowed_m + vehicle_width_;
  trajectory_bounds_.lane_leaving = false;

  lane_context_.valid = trajectory_bounds_.valid;

  AINFO << "LocpLaneManager::UpdateRoadBoundaryOnly: hard_boundaries="
        << hard_boundaries.size()
        << " has_left=" << has_left << " has_right=" << has_right
        << " min_left_clearance=" << min_left_clearance
        << " min_right_clearance=" << min_right_clearance
        << " lane_margin=" << kLaneSafetyMargin
        << " max_left=" << trajectory_bounds_.max_left_allowed_m
        << " max_right=" << trajectory_bounds_.max_right_allowed_m
        << " valid=" << trajectory_bounds_.valid
        << " sample_start=" << kSampleStartM
        << " sample_end=" << kSampleEndM
        << " sample_step=" << kSampleStepM;
}

void LocpLaneManager::UpdateLaneLines(const LocalView& local_view) {
  lane_lines_ = LocpLaneLines();

  if (!local_view.em_lanes) {
    AWARN << "LocpLaneManager::UpdateLaneLines: no em_lanes available";
    return;
  }
  const auto& em = *local_view.em_lanes;

  if (em.lane_info_size() == 0) {
    AWARN << "LocpLaneManager::UpdateLaneLines: no lane_info";
    return;
  }

  // ---------- 1. Find current lane ----------
  // Match ego vehicle against lane centerlines: ego is in the lane whose
  // centerline c0 falls within ±(half_lane + half_ego_width).
  const double ego_half_width = vehicle_width_ * 0.5;
  int current_lane_idx = -1;
  for (int i = 0; i < em.lane_info_size(); ++i) {
    const auto& li = em.lane_info(i);
    if (li.has_curve_center()) {
      double c0 = li.curve_center().c0();
      double half_lane = li.width() * 0.5;
      if (std::fabs(c0) <= (half_lane + ego_half_width)) {
        current_lane_idx = i;
        break;
      }
    }
  }
  if (current_lane_idx < 0) {
    AWARN << "LocpLaneManager::UpdateLaneLines: cannot find current lane";
    return;
  }
  const auto& lane = em.lane_info(current_lane_idx);

  // Fill lane metadata
  if (lane.has_curve_center()) {
    lane_lines_.center_offset_m = lane.curve_center().c0();
  }
  lane_lines_.lane_width_m =
      (lane.has_width() && lane.width() > 1.0) ? lane.width() : kDefaultLaneWidth;

  auto fill_line_from_mark = [&](int32_t target_id, LaneMarkingInfo* out, bool set_valid) {
    for (const auto& mark : em.lane_mark()) {
      if (mark.id() == target_id) {
        out->id = mark.id();
        out->type = MapEmMarkingType(mark.type());
        out->valid = set_valid && mark.has_curve_vehicle_coord();
        out->from_curve = mark.has_curve_vehicle_coord();
        if (mark.has_curve_vehicle_coord()) {
          const auto& curve = mark.curve_vehicle_coord();
          out->c0 = curve.c0();
          out->c1 = curve.c1();
          out->c2 = curve.c2();
          out->c3 = curve.c3();
          out->range_start = curve.start();
          out->range_end = curve.end();
          out->points = SampleCubicCurve(
              curve.c0(), curve.c1(), curve.c2(), curve.c3(),
              curve.start(), curve.end(), kCurveSampleStep);
          out->points = FilterToRoi(out->points);
        }
        // Sanity: reject all-zero or absurdly large A0
        if (mark.has_curve_vehicle_coord()) {
          const auto& c = mark.curve_vehicle_coord();
          if (c.c0() == 0.0f && c.c1() == 0.0f && c.c2() == 0.0f && c.c3() == 0.0f) {
            out->valid = false;
          }
          if (std::fabs(c.c0()) > 5.0f) {
            out->valid = false;
          }
        }
        return;
      }
    }
    out->valid = false;
  };

  // ---------- 2. Fill left and right ----------
  if (lane.has_leftline_id()) {
    fill_line_from_mark(lane.leftline_id(), &lane_lines_.left, true);
  }
  if (lane.has_rightline_id()) {
    fill_line_from_mark(lane.rightline_id(), &lane_lines_.right, true);
  }

  // ---------- 3. Find adjacent lanes and fill left_left / right_right ----------
  double current_c0 = lane_lines_.center_offset_m;
  bool have_current_c0 = lane.has_curve_center();

  int left_adj_idx = -1;
  int right_adj_idx = -1;

  if (have_current_c0) {
    // Left adjacent lane: smallest c0 greater than current_c0
    double min_left_diff = std::numeric_limits<double>::max();
    for (int i = 0; i < em.lane_info_size(); ++i) {
      if (i == current_lane_idx) continue;
      const auto& li = em.lane_info(i);
      if (li.has_curve_center()) {
        double c0 = li.curve_center().c0();
        double diff = c0 - current_c0;
        if (diff > 0.0 && diff < min_left_diff) {
          min_left_diff = diff;
          left_adj_idx = i;
        }
      }
    }

    // Right adjacent lane: largest c0 less than current_c0
    double min_right_diff = std::numeric_limits<double>::max();
    for (int i = 0; i < em.lane_info_size(); ++i) {
      if (i == current_lane_idx) continue;
      const auto& li = em.lane_info(i);
      if (li.has_curve_center()) {
        double c0 = li.curve_center().c0();
        double diff = current_c0 - c0;
        if (diff > 0.0 && diff < min_right_diff) {
          min_right_diff = diff;
          right_adj_idx = i;
        }
      }
    }
  }

  // Fallback: use lane_order
  if (left_adj_idx < 0) {
    for (int i = 0; i < em.lane_info_size(); ++i) {
      if (em.lane_info(i).lane_order() == lane.lane_order() + 1) {
        left_adj_idx = i;
        break;
      }
    }
  }
  if (right_adj_idx < 0) {
    for (int i = 0; i < em.lane_info_size(); ++i) {
      if (em.lane_info(i).lane_order() == lane.lane_order() - 1) {
        right_adj_idx = i;
        break;
      }
    }
  }

  // Fill left_left (left adjacent lane's left boundary)
  if (left_adj_idx >= 0) {
    const auto& left_adj = em.lane_info(left_adj_idx);
    if (left_adj.has_leftline_id()) {
      fill_line_from_mark(left_adj.leftline_id(), &lane_lines_.left_left, true);
      // Sanity for left_left
      if (std::fabs(lane_lines_.left_left.points.empty() ? 0.0
          : lane_lines_.left_left.points[0].y()) > 10.0) {
        lane_lines_.left_left.valid = false;
      }
    }
  }

  // Fill right_right (right adjacent lane's right boundary)
  if (right_adj_idx >= 0) {
    const auto& right_adj = em.lane_info(right_adj_idx);
    if (right_adj.has_rightline_id()) {
      fill_line_from_mark(right_adj.rightline_id(), &lane_lines_.right_right, true);
      // Sanity for right_right
      if (lane_lines_.right_right.points.empty()) {
        lane_lines_.right_right.valid = false;
      }
    }
  }

  // ---------- 4. Fill left_edge / right_edge from road boundary points ----------
  auto fill_edge_from_points = [&](const auto& boundary_points,
                                    LaneMarkingInfo* edge) {
    if (boundary_points.size() < 4) return;
    std::vector<pnc::Vec2d> pts;
    for (const auto& p : boundary_points) {
      pts.emplace_back(p.x(), p.y());
    }
    // Filter to ROI
    pts.erase(std::remove_if(pts.begin(), pts.end(),
        [](const pnc::Vec2d& p) {
          return p.x() < kRoiLonBwd || p.x() > kRoiLonFwd ||
                 std::fabs(p.y()) > kRoiLatHalf;
        }), pts.end());
    if (pts.size() < 4) return;

    // Sort by longitudinal coordinate for interpolation
    std::sort(pts.begin(), pts.end(),
              [](const pnc::Vec2d& a, const pnc::Vec2d& b) {
                return a.x() < b.x();
              });

    edge->type = LaneBoundaryType::CURB;
    edge->source = LaneSource::EM_PERCEPTION;
    edge->valid = true;
    edge->points = pts;
    edge->from_curve = false;

    // Compute c0 = lateral position at ego (x=0) from discrete points.
    // This is required by occ road filter.
    double c0 = 0.0;
    GetMarkingLateralAtX(*edge, 0.0, &c0);
    edge->c0 = c0;
  };

  fill_edge_from_points(em.left_road_boudary(), &lane_lines_.left_edge);
  fill_edge_from_points(em.right_road_boudary(), &lane_lines_.right_edge);

  lane_lines_.valid = true;

  AINFO << "LocpLaneManager::UpdateLaneLines: "
        << "left=" << lane_lines_.left.valid
        << " right=" << lane_lines_.right.valid
        << " left_left=" << lane_lines_.left_left.valid
        << " right_right=" << lane_lines_.right_right.valid
        << " left_edge=" << lane_lines_.left_edge.valid
        << " right_edge=" << lane_lines_.right_edge.valid
        << " lane_width=" << lane_lines_.lane_width_m
        << " center_offset=" << lane_lines_.center_offset_m;
}

bool LocpLaneManager::Update(const LocalView& local_view) {
  // Reset state
  Reset();

  // Extract markings from active sources
  if (mode_ != LaneInputMode::kNnOnly && local_view.em_lanes) {
    ExtractEmLaneMarkings(*local_view.em_lanes);
  }

  if (mode_ != LaneInputMode::kEmOnly && local_view.nn_lanes) {
    ExtractNnLaneMarkings(*local_view.nn_lanes);
  }

  // Identify ego lane
  if (!IdentifyEgoLane(local_view)) {
    AWARN << "LocpLaneManager: failed to identify ego lane";
    lane_context_.valid = false;
    lane_context_.confidence = 0.0;
    return true;  // not a hard error
  }
  if (mode_ != LaneInputMode::kEmOnly) {
    // Assign and fuse lane boundaries
    AssignAndFuseBoundaries();

    // Compute deviations
    ComputeLateralOffsetAndYaw();

    // Compute feasible evasion corridor
    ComputeFeasibleCorridor();

    // Compute confidence score
    ComputeConfidence();
  }

  AINFO << "LocpLaneManager: ego_lane=" << lane_context_.ego_lane_id
        << " lat_offset=" << lane_context_.lateral_offset_m
        << " yaw_dev=" << lane_context_.yaw_deviation_rad
        << " max_left=" << lane_context_.max_left_evasion_m
        << " max_right=" << lane_context_.max_right_evasion_m
        << " confidence=" << lane_context_.confidence
        << " valid=" << lane_context_.valid;

  return true;
}

const LocpLaneContext& LocpLaneManager::lane_context() const {
  return lane_context_;
}

const LaneTrajectoryBounds& LocpLaneManager::trajectory_bounds() const {
  return trajectory_bounds_;
}

void LocpLaneManager::ExtractEmLaneMarkings(const pnc::EmLanes& em_lanes) {
  for (const auto& lane_mark : em_lanes.lane_mark()) {
    // Skip invalid markings
    if (lane_mark.quality() == pnc::LaneMarkingQuality::MARKING_INVALID) {
      continue;
    }

    bool used_curve = false;
    auto points =
        ExtractMarkingPoints(lane_mark.curve_vehicle_coord(),
                             lane_mark.pts_vehicle_coord(), &used_curve);

    if (points.empty()) {
      continue;
    }

    LaneMarkingInfo marking;
    marking.id = lane_mark.id();
    marking.type = MapEmMarkingType(lane_mark.type());
    marking.points = points;
    marking.valid = true;
    marking.from_curve = used_curve;

    // Map source type
    switch (lane_mark.source_type()) {
      case pnc::LaneMarkingSourceType::PERCEPTION:
        marking.source = LaneSource::EM_PERCEPTION;
        break;
      case pnc::LaneMarkingSourceType::HDMAP:
        marking.source = LaneSource::EM_HDMAP;
        break;
      case pnc::LaneMarkingSourceType::FUSION:
        marking.source = LaneSource::EM_FUSION;
        break;
      default:
        marking.source = LaneSource::EM_PERCEPTION;
    }

    all_em_markings_.push_back(marking);
  }

  AINFO << "ExtractEmLaneMarkings: extracted " << all_em_markings_.size()
        << " EM markings";
}

void LocpLaneManager::ExtractNnLaneMarkings(const NnLanes& nn_lanes) {
  for (const auto& lane : nn_lanes.lanelines) {
    if (!lane.valid || lane.points.size() < 2) {
      continue;
    }

    LaneMarkingInfo marking;
    marking.id = lane.id;
    marking.type = MapNnMarkingType(lane.laneline_type);
    marking.source = LaneSource::NN_DETECTION;
    marking.valid = true;
    marking.from_curve = false;

    for (const auto& pt : lane.points) {
      marking.points.emplace_back(pt.x, pt.y);
    }
    marking.points = FilterToRoi(marking.points);

    if (!marking.points.empty()) {
      all_nn_markings_.push_back(marking);
    }
  }

  AINFO << "ExtractNnLaneMarkings: extracted " << all_nn_markings_.size()
        << " NN markings";
}

bool LocpLaneManager::IdentifyEgoLane(const LocalView& local_view) {
  if (mode_ != LaneInputMode::kNnOnly && local_view.em_lanes) {
    if (IdentifyEgoLaneFromEmLaneInfo(*local_view.em_lanes)) {
      return true;
    }
  }

  if (all_em_markings_.empty() && all_nn_markings_.empty()) {
    AWARN << "IdentifyEgoLane: no markings available";
    return false;
  }

  // For EM source: use LaneInfo centerlines from em_lanes (if available)
  // For now, we'll use a simple heuristic: project ego origin (0,0) onto centerline
  // and find the lane where lateral distance is smallest

  // If EM markings exist, we assume one of the boundary pairs forms an ego lane
  // Simple heuristic: find the left and right boundaries closest to x=0
  if (!all_em_markings_.empty()) {
    // Find left and right boundaries that straddle x=0
    std::vector<pnc::Vec2d> left_pts, right_pts;
    for (const auto& marking : all_em_markings_) {
      // Heuristic: left boundaries have positive average y; right have negative
      double avg_y = 0.0;
      for (const auto& pt : marking.points) {
        avg_y += pt.y();
      }
      avg_y /= static_cast<double>(marking.points.size());

      if (avg_y > 0.0) {
        left_pts = marking.points;
      } else if (avg_y < 0.0) {
        right_pts = marking.points;
      }
    }

    // Use left boundary as centerline (simple assumption)
    if (!left_pts.empty()) {
      // Build centerline from midpoint between boundaries or use a single boundary
      lane_context_.ego_centerline = left_pts;
      em_ego_lane_id_ = 0;  // placeholder ID
      return true;
    }
  }

  if (!all_nn_markings_.empty()) {
    // Fallback to NN markings
    lane_context_.ego_centerline = all_nn_markings_[0].points;
    return true;
  }

  return false;
}

bool LocpLaneManager::IdentifyEgoLaneFromEmLaneInfo(const pnc::EmLanes& em_lanes) {
  if (em_lanes.lane_info().empty()) {
    return false;
  }

  bool has_valid_center = false;
  bool all_centerlines_far = true;
  double min_abs_offset = std::numeric_limits<double>::max();
  int best_lane_idx = -1;
  double best_center_offset = 0.0;

  for (size_t i = 0; i < em_lanes.lane_info().size(); ++i) {
    const auto& lane_info = em_lanes.lane_info(static_cast<int>(i));
    double center_offset = 0.0;
    if (!GetLaneCenterOffsetAtEgo(lane_info, &center_offset)) {
      continue;
    }

    has_valid_center = true;
    const double abs_offset = std::fabs(center_offset);
    if (abs_offset <= kAllC0FarThreshold) {
      all_centerlines_far = false;
    }

    if (abs_offset < min_abs_offset) {
      min_abs_offset = abs_offset;
      best_lane_idx = static_cast<int>(i);
      best_center_offset = center_offset;
    }
  }

  if (!has_valid_center || best_lane_idx < 0) {
    return false;
  }

  const auto& best_lane = em_lanes.lane_info(best_lane_idx);
  const double lane_width_m =
      (best_lane.has_width() && best_lane.width() > 1.0f)
          ? static_cast<double>(best_lane.width())
          : kDefaultLaneWidth;

  em_ego_lane_id_ = best_lane.lane_id();
  lane_context_.ego_lane_id = em_ego_lane_id_;
  lane_context_.primary_source = LaneSource::EM_HDMAP;
  lane_context_.ego_centerline = BuildCenterlineFromLaneInfo(best_lane);

  // If centerline points are unavailable, synthesize a straight centerline at c0.
  if (lane_context_.ego_centerline.empty()) {
    lane_context_.ego_centerline =
        SampleCubicCurve(static_cast<float>(best_center_offset), 0.0f, 0.0f,
                         0.0f, static_cast<float>(kRoiLonBwd),
                         static_cast<float>(kRoiLonFwd),
                         static_cast<float>(kCurveSampleStep));
    lane_context_.ego_centerline = FilterToRoi(lane_context_.ego_centerline);
  }

  ComputeTrajectoryBoundsFromEgoLane(best_center_offset, lane_width_m,
                                     all_centerlines_far);

  AINFO << "IdentifyEgoLaneFromEmLaneInfo: selected_lane_id="
        << lane_context_.ego_lane_id << " center_offset=" << best_center_offset
        << " lane_width=" << lane_width_m
        << " all_centerlines_far=" << all_centerlines_far;

  return !lane_context_.ego_centerline.empty();
}

void LocpLaneManager::AssignAndFuseBoundaries() {
  if (lane_context_.ego_centerline.empty()) {
    return;
  }

  // Simplified: assign nearest EM markings as left/right boundaries
  // In a full implementation, would use leftline_id/rightline_id from LaneInfo
  if (all_em_markings_.size() >= 2) {
    // Find the marking with highest average y (left) and lowest (right)
    size_t left_idx = 0U;
    size_t right_idx = 0U;
    bool has_left = false;
    bool has_right = false;
    double max_avg_y = -std::numeric_limits<double>::max();
    double min_avg_y = std::numeric_limits<double>::max();

    for (size_t i = 0; i < all_em_markings_.size(); ++i) {
      double avg_y = 0.0;
      for (const auto& pt : all_em_markings_[i].points) {
        avg_y += pt.y();
      }
      avg_y /= static_cast<double>(all_em_markings_[i].points.size());

      if (avg_y > max_avg_y) {
        max_avg_y = avg_y;
        left_idx = i;
        has_left = true;
      }
      if (avg_y < min_avg_y) {
        min_avg_y = avg_y;
        right_idx = i;
        has_right = true;
      }
    }

    if (has_left) {
      lane_context_.left_boundary = all_em_markings_[left_idx];
    }
    if (has_right) {
      lane_context_.right_boundary = all_em_markings_[right_idx];
    }
  } else if (!all_em_markings_.empty()) {
    // Single EM marking: use as left boundary
    lane_context_.left_boundary = all_em_markings_[0];
  }

  // Fallback to NN if needed
  if (!lane_context_.left_boundary.valid && all_nn_markings_.size() >= 2) {
    lane_context_.left_boundary = all_nn_markings_[0];
  }
  if (!lane_context_.right_boundary.valid && all_nn_markings_.size() >= 2) {
    lane_context_.right_boundary = all_nn_markings_[1];
  }
}

void LocpLaneManager::ComputeLateralOffsetAndYaw() {
  if (lane_context_.ego_centerline.empty()) {
    return;
  }

  // Build LineSegments from centerline
  pnc::LineSegments line_seg(lane_context_.ego_centerline);

  // Get projection of ego origin (0, 0) onto centerline
  double s, lateral;
  if (!line_seg.GetProjection(pnc::Vec2d(0.0, 0.0), &s, &lateral)) {
    AWARN << "ComputeLateralOffsetAndYaw: projection failed";
    return;
  }

  lane_context_.lateral_offset_m = lateral;

  // Compute yaw deviation: get tangent at s
  double x_s, y_s, x_s_plus, y_s_plus;
  if (!line_seg.GetXY(s, &x_s, &y_s) ||
      !line_seg.GetXY(s + 0.1, &x_s_plus, &y_s_plus)) {
    AWARN << "ComputeLateralOffsetAndYaw: GetXY failed";
    return;
  }

  double dx = x_s_plus - x_s;
  double dy = y_s_plus - y_s;
  double centerline_heading = std::atan2(dy, dx);

  // Ego heading in vehicle frame is 0
  lane_context_.yaw_deviation_rad = pnc::NormalizeAngle(0.0 - centerline_heading);

  AINFO << "ComputeLateralOffsetAndYaw: lateral=" << lateral
        << " yaw_dev=" << lane_context_.yaw_deviation_rad;
}

void LocpLaneManager::ComputeFeasibleCorridor() {
  // Prefer bounds derived from selected ego lane geometry.
  if (trajectory_bounds_.disable_limit) {
    lane_context_.max_left_evasion_m = 0.0;
    lane_context_.max_right_evasion_m = 0.0;
    AINFO << "ComputeFeasibleCorridor: disable lane limiting because all c0 are far";
    return;
  }

  if (trajectory_bounds_.valid) {
    lane_context_.max_left_evasion_m = trajectory_bounds_.max_left_allowed_m;
    lane_context_.max_right_evasion_m = trajectory_bounds_.max_right_allowed_m;
    AINFO << "ComputeFeasibleCorridor: using ego-lane bounds left="
          << lane_context_.max_left_evasion_m
          << " right=" << lane_context_.max_right_evasion_m;
    return;
  }

  if (!lane_context_.left_boundary.valid && !lane_context_.right_boundary.valid) {
    return;
  }

  double left_y = kRoiLatHalf;
  double right_y = -kRoiLatHalf;

  // Get lateral position of boundaries at x=0
  if (lane_context_.left_boundary.valid) {
    GetMarkingLateralAtX(lane_context_.left_boundary, 0.0, &left_y);
  }
  if (lane_context_.right_boundary.valid) {
    GetMarkingLateralAtX(lane_context_.right_boundary, 0.0, &right_y);
  }

  // Compute max evasion distances (clamped to vehicle and ROI)
  lane_context_.max_left_evasion_m =
      std::max(0.0, std::min(left_y - vehicle_width_ / 2.0, kRoiLatHalf));
  lane_context_.max_right_evasion_m =
      std::max(0.0, std::min(-right_y - vehicle_width_ / 2.0, kRoiLatHalf));

  AINFO << "ComputeFeasibleCorridor: left_y=" << left_y << " right_y=" << right_y
        << " max_left=" << lane_context_.max_left_evasion_m
        << " max_right=" << lane_context_.max_right_evasion_m;
}

void LocpLaneManager::ComputeConfidence() {
  double confidence = 1.0;
  lane_context_.valid = true;

  // Penalize if ego lane not found
  if (lane_context_.ego_centerline.empty()) {
    confidence = 0.0;
    lane_context_.valid = false;
  }

  // Penalize if boundaries came from pts fallback (not curve)
  if (lane_context_.left_boundary.valid && !lane_context_.left_boundary.from_curve) {
    confidence *= 0.9;
  }
  if (lane_context_.right_boundary.valid && !lane_context_.right_boundary.from_curve) {
    confidence *= 0.9;
  }

  // Penalize if using NN fallback
  if ((mode_ == LaneInputMode::kEmPrimary ||
       mode_ == LaneInputMode::kEmOnly) &&
      (lane_context_.left_boundary.source == LaneSource::NN_DETECTION ||
       lane_context_.right_boundary.source == LaneSource::NN_DETECTION)) {
    confidence *= 0.5;
  }

  lane_context_.confidence = std::max(0.0, std::min(confidence, 1.0));

  // Set primary source
  if (lane_context_.left_boundary.valid) {
    lane_context_.primary_source = lane_context_.left_boundary.source;
  } else if (lane_context_.right_boundary.valid) {
    lane_context_.primary_source = lane_context_.right_boundary.source;
  }
}

std::vector<pnc::Vec2d> LocpLaneManager::ExtractMarkingPoints(
    const pnc::CubicCurve& curve,
    const google::protobuf::RepeatedPtrField<pnc::Point3D>& pts,
    bool* used_curve) const {
  std::vector<pnc::Vec2d> result;

  // Check if curve is valid (end > start)
  if (curve.has_end() && curve.has_start() &&
      curve.end() > curve.start() && curve.end() > curve.start() + 0.1) {
    // Curve is valid: sample it
    result = SampleCubicCurve(curve.c0(), curve.c1(), curve.c2(), curve.c3(),
                               curve.start(), curve.end(), kCurveSampleStep);
    *used_curve = true;
  } else {
    // Curve is degenerate: use pts
    *used_curve = false;
    double last_dist = -std::numeric_limits<double>::max();
    for (const auto& pt : pts) {
      double dist = std::sqrt(pt.x() * pt.x() + pt.y() * pt.y());
      // Downsample at kCurveSampleStep intervals
      if (dist - last_dist > kCurveSampleStep - 1e-3) {
        result.emplace_back(pt.x(), pt.y());
        last_dist = dist;
      }
    }
  }

  // Filter to ROI
  result = FilterToRoi(result);
  return result;
}

std::vector<pnc::Vec2d> LocpLaneManager::SampleCubicCurve(
    float c0, float c1, float c2, float c3, float s_start, float s_end,
    float step) const {
  std::vector<pnc::Vec2d> points;

  for (float s = s_start; s <= s_end; s += step) {
    float y = c0 + c1 * s + c2 * s * s + c3 * s * s * s;
    points.emplace_back(s, y);
  }

  return points;
}

std::vector<pnc::Vec2d> LocpLaneManager::FilterToRoi(
    const std::vector<pnc::Vec2d>& pts) const {
  std::vector<pnc::Vec2d> result;

  for (const auto& pt : pts) {
    // Check longitudinal range
    if (pt.x() < kRoiLonBwd || pt.x() > kRoiLonFwd) {
      continue;
    }
    // Check lateral range
    if (std::fabs(pt.y()) > kRoiLatHalf) {
      continue;
    }
    result.push_back(pt);
  }

  return result;
}

bool LocpLaneManager::GetMarkingLateralAtX(
    const LaneMarkingInfo& marking, double x, double* lateral_y) const {
  if (marking.points.empty() || lateral_y == nullptr) {
    return false;
  }

  if (marking.points.size() == 1) {
    *lateral_y = marking.points[0].y();
    return true;
  }

  const auto& pts = marking.points;

  // If x is before the first point, clamp to the first point's y.
  if (x <= pts.front().x()) {
    *lateral_y = pts.front().y();
    return true;
  }

  // If x is after the last point, clamp to the last point's y.
  if (x >= pts.back().x()) {
    *lateral_y = pts.back().y();
    return true;
  }

  // Find the two points that bracket x and linearly interpolate y.
  for (size_t i = 0; i < pts.size() - 1; ++i) {
    const double x1 = pts[i].x();
    const double x2 = pts[i + 1].x();
    if ((x1 <= x && x <= x2) || (x2 <= x && x <= x1)) {
      if (std::fabs(x2 - x1) < 1e-6) {
        *lateral_y = 0.5 * (pts[i].y() + pts[i + 1].y());
      } else {
        const double ratio = (x - x1) / (x2 - x1);
        *lateral_y = pts[i].y() + ratio * (pts[i + 1].y() - pts[i].y());
      }
      return true;
    }
  }

  // Fallback: find the closest point by x-coordinate.
  double min_dist = std::numeric_limits<double>::max();
  size_t closest_idx = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    const double dist = std::fabs(pts[i].x() - x);
    if (dist < min_dist) {
      min_dist = dist;
      closest_idx = i;
  }
  }
  *lateral_y = pts[closest_idx].y();
  return true;
}

LaneBoundaryType LocpLaneManager::MapEmMarkingType(int em_type) const {
  // Map pnc::LaneMarkingType enum values (from em_lane.proto):
  switch (em_type) {
    case 1:   // LBR_MARKING_SINGLE_DASHED_LINE
      return LaneBoundaryType::DASHED;
    case 2:   // LBR_MARKING_DOUBLE_SOLID_LINE
    case 6:   // LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_SOLID_LINE
      return LaneBoundaryType::DOUBLE_SOLID;
    case 3:   // LBR_MARKING_SINGLE_SOLID_LINE
      return LaneBoundaryType::SOLID;
    case 4:   // LBR_MARKING_RIGHT_SOLID_LEFT_DASHED_LINE
    case 5:   // LBR_MARKING_LEFT_SOLID_RIGHT_DASHED_LINE
      return LaneBoundaryType::SOLID;  // mixed line: treat solid side as hard
    case 7:   // LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE
    case 9:   // LBR_MARKING_DOUBLE_DASHED_LINE
      return LaneBoundaryType::DASHED;
    case 10:  // LBR_MARKING_CURB
      return LaneBoundaryType::CURB;
    case 11:  // LBR_MARKING_GUARDRAIL
      return LaneBoundaryType::GUARD_RAIL;
    case 12:  // LBR_MARKING_VIRTUAL
      return LaneBoundaryType::VIRTUAL;
    default:
      return LaneBoundaryType::UNKNOWN;
  }
}

LaneBoundaryType LocpLaneManager::MapNnMarkingType(int nn_type) const {
  // Map NN perception laneline_type values
  // Typically: SOLID_WHITE=1, SOLID_YELLOW=2, DASHED_WHITE=3, DASHED_YELLOW=4, etc.
  switch (nn_type) {
    case 1:
    case 2:
      return LaneBoundaryType::SOLID;
    case 3:
    case 4:
      return LaneBoundaryType::DASHED;
    case 9:  // CURB
      return LaneBoundaryType::CURB;
    default:
      return LaneBoundaryType::UNKNOWN;
  }
}

bool LocpLaneManager::GetLaneCenterOffsetAtEgo(
    const pnc::LaneInfo& lane_info, double* center_offset_m) const {
  if (center_offset_m == nullptr) {
    return false;
  }

  if (lane_info.has_curve_center()) {
    const auto& curve = lane_info.curve_center();
    if (curve.has_c0()) {
      *center_offset_m = static_cast<double>(curve.c0());
      return true;
    }
  }

  if (!lane_info.pts_center().empty()) {
    *center_offset_m = static_cast<double>(lane_info.pts_center(0).y());
    return true;
  }

  return false;
}

std::vector<pnc::Vec2d> LocpLaneManager::BuildCenterlineFromLaneInfo(
    const pnc::LaneInfo& lane_info) const {
  std::vector<pnc::Vec2d> centerline;

  if (lane_info.has_curve_center()) {
    const auto& curve = lane_info.curve_center();
    if (curve.has_start() && curve.has_end() && curve.end() > curve.start() + 0.1f &&
        curve.has_c0() && curve.has_c1() && curve.has_c2() && curve.has_c3()) {
      centerline = SampleCubicCurve(
          curve.c0(), curve.c1(), curve.c2(), curve.c3(),
          curve.start(), curve.end(), static_cast<float>(kCurveSampleStep));
      centerline = FilterToRoi(centerline);
      if (!centerline.empty()) {
        return centerline;
      }
    }
  }

  for (const auto& pt : lane_info.pts_center()) {
    centerline.emplace_back(pt.x(), pt.y());
  }
  centerline = FilterToRoi(centerline);
  return centerline;
}

void LocpLaneManager::ComputeTrajectoryBoundsFromEgoLane(
    double center_offset_m, double lane_width_m, bool all_centerlines_far) {
  trajectory_bounds_ = LaneTrajectoryBounds();
  trajectory_bounds_.center_offset_m = center_offset_m;
  trajectory_bounds_.lane_width_m = lane_width_m;
  trajectory_bounds_.disable_limit = all_centerlines_far;

  const double lane_half_width = lane_width_m * 0.5;
  const double ego_half_width = vehicle_width_ * 0.5;
  trajectory_bounds_.lane_leaving =
      (std::fabs(center_offset_m) + ego_half_width) > lane_half_width;

  if (all_centerlines_far) {
    trajectory_bounds_.valid = false;
    trajectory_bounds_.max_left_allowed_m = 0.0;
    trajectory_bounds_.max_right_allowed_m = 0.0;
    return;
  }

  const double left_boundary_y = center_offset_m + lane_half_width;
  const double right_boundary_y = center_offset_m - lane_half_width;

  trajectory_bounds_.max_left_allowed_m =
      std::max(0.0, std::min(left_boundary_y - ego_half_width, kRoiLatHalf));
  trajectory_bounds_.max_right_allowed_m =
      std::max(0.0, std::min(-right_boundary_y - ego_half_width, kRoiLatHalf));

  // Use configurable max offset instead of hardcoded 0.5m.
  const double max_offset = std::isfinite(config_.max_offset_with_boundary())
      ? config_.max_offset_with_boundary() : 0.5;

  trajectory_bounds_.max_left_allowed_m = std::min(trajectory_bounds_.max_left_allowed_m,
                                              max_offset);
  trajectory_bounds_.max_right_allowed_m = std::min(trajectory_bounds_.max_right_allowed_m,
                                               max_offset);
  trajectory_bounds_.valid = true;
}

// =============================================================================
// Phase 1: Occupancy Grid — 可行驶边界 + 6 窗格构建
// =============================================================================


void LocpLaneManager::ComputeDrivableCorridor() {
  const auto& ll = lane_lines_;
  constexpr double kDefaultLaneWidth = 3.5;

  // ---- Step 0: Shift lane c0 values to center on ego ----
  // Lane line c0 values are in ego frame.  When ego has drifted from
  // lane center (e.g. platoon following), shift c0 by -center_offset so
  // the lane center aligns with ego center.  This must happen BEFORE
  // the sign checks (c0 > 0.0 / c0 < 0.0) so they work correctly.
  const double shift = std::isfinite(ll.center_offset_m) ? -ll.center_offset_m : 0.0;
  const double left_c0 = ll.left.valid ? ll.left.c0 + shift : 0.0;
  const double right_c0 = ll.right.valid ? ll.right.c0 + shift : 0.0;
  const double left_left_c0 = ll.left_left.valid ? ll.left_left.c0 + shift : 0.0;
  const double right_right_c0 = ll.right_right.valid ? ll.right_right.c0 + shift : 0.0;

  double best_left = kRoiLatHalf;
  double best_right = -kRoiLatHalf;
  bool has_virtual_left = false;
  bool has_virtual_right = false;

  // ---- Step 1: Determine effective ego lane boundaries ----
  // Virtualize missing lane lines from the available side so the grid
  // always has a full lane's width to work with.
  double ego_left = kRoiLatHalf;
  double ego_right = -kRoiLatHalf;

  if (ll.left.valid && left_c0 > 0.0) {
    ego_left = left_c0;
  }
  if (ll.right.valid && right_c0 < 0.0) {
    ego_right = right_c0;
  }

  const bool left_lane_exists = (ego_left < kRoiLatHalf);
  const bool right_lane_exists = (ego_right > -kRoiLatHalf);

  if (left_lane_exists && !right_lane_exists) {
    // Only left lane exists → virtualize right lane
    ego_right = ego_left - kDefaultLaneWidth;
    has_virtual_right = true;
  } else if (!left_lane_exists && right_lane_exists) {
    // Only right lane exists → virtualize left lane
    ego_left = ego_right + kDefaultLaneWidth;
    has_virtual_left = true;
  }
  // If neither exists, both stay at ROI defaults → grid will be invalid,
  // and ComputeFunnelCorridor will be used as fallback.

  // ---- Step 2: Determine grid boundaries (outermost lane lines) ----
  // Grid boundaries now use adjacent lane lines (or virtualized ones)
  // instead of physical CURB/edge, so external targets like oncoming
  // vehicles can be seen in the occupancy grid.
  //
  // Left grid boundary: prefer left_left, else virtualize from ego_left.
  if (ll.left_left.valid && left_left_c0 > 0.0 && left_left_c0 > ego_left) {
    best_left = left_left_c0;
  } else if (ego_left < kRoiLatHalf) {
    best_left = ego_left + kDefaultLaneWidth;
    has_virtual_left = true;
  }

  // Right grid boundary: prefer right_right, else virtualize from ego_right.
  if (ll.right_right.valid && right_right_c0 < 0.0 && right_right_c0 < ego_right) {
    best_right = right_right_c0;
  } else if (ego_right > -kRoiLatHalf) {
    best_right = ego_right - kDefaultLaneWidth;
    has_virtual_right = true;
  }

  // ---- Step 3: Validate grid ----
  // CURB/edge is intentionally NOT used as grid boundary here.
  // When no lane info exists at all, grid stays invalid and the
  // caller (locp_controller) falls back to ComputeFunnelCorridor.
  // CURB suppression is handled independently by CheckLocpEnable
  // via trajectory_bounds() (calculated in UpdateRoadBoundaryOnly).

  // Sanity: ensure left > right
  if (ego_left <= ego_right) {
    AWARN << "LocpLaneManager::ComputeDrivableCorridor: "
          << "ego_left=" << ego_left << " <= ego_right=" << ego_right
          << ", using ROI defaults";
    ego_left = kRoiLatHalf;
    ego_right = -kRoiLatHalf;
  }
  if (best_left <= best_right) {
    AWARN << "LocpLaneManager::ComputeDrivableCorridor: "
          << "best_left=" << best_left << " <= best_right=" << best_right
          << ", using ROI defaults";
    best_left = kRoiLatHalf;
    best_right = -kRoiLatHalf;
  }

  grid_.left_boundary_m = best_left;
  grid_.right_boundary_m = best_right;
  grid_.left_lane_boundary_m = ego_left;
  grid_.right_lane_boundary_m = ego_right;
  grid_.valid = (best_left < kRoiLatHalf) || (best_right > -kRoiLatHalf);
  grid_.has_virtual_lane = has_virtual_left || has_virtual_right;

  AINFO << "LocpLaneManager::ComputeDrivableCorridor: "
        << "left_boundary=" << grid_.left_boundary_m
        << " left_lane=" << grid_.left_lane_boundary_m
        << " right_lane=" << grid_.right_lane_boundary_m
        << " right_boundary=" << grid_.right_boundary_m
        << " virtual_left=" << has_virtual_left
        << " virtual_right=" << has_virtual_right
        << " valid=" << grid_.valid;
}

void LocpLaneManager::ComputeFunnelCorridor(const FunnelBoundary& funnel) {
  if (!funnel.valid) {
    grid_.valid = false;
    AINFO << "LocpLaneManager::ComputeFunnelCorridor: funnel invalid, "
          << "marking corridor as invalid";
    return;
  }

  // Use left_left / right_right for grid outer boundaries (same as ComputeDrivableCorridor)
  grid_.left_boundary_m = funnel.left_left_m;
  grid_.right_boundary_m = funnel.right_right_m;
  grid_.left_lane_boundary_m = funnel.left_lane_boundary_m;
  grid_.right_lane_boundary_m = funnel.right_lane_boundary_m;
  grid_.valid = true;
  grid_.from_lane_lines = false;
  grid_.from_funnel = true;

  AINFO << "LocpLaneManager::ComputeFunnelCorridor: "
        << "left_boundary=" << grid_.left_boundary_m
        << " left_lane=" << grid_.left_lane_boundary_m
        << " right_lane=" << grid_.right_lane_boundary_m
        << " right_boundary=" << grid_.right_boundary_m
        << " confidence=" << funnel.confidence
        << " trail_count=" << funnel.trail_count;
}

void LocpLaneManager::BuildOccupancyGrid(double ego_speed_mps,
                                           double ego_accel_mpss,
                                           double lead_vehicle_distance_m,
                                           double rear_range_m,
                                           double forward_speed_factor,
                                           double forward_min_m,
                                           double mid_point_factor) {
  if (!grid_.valid) {
    AINFO << "LocpLaneManager::BuildOccupancyGrid: corridor invalid, skipping";
    return;
  }

  grid_.rear_range_m = rear_range_m;
  // Forward range in TTC: x = v0*t + 0.5*a*t²
  // mid_point_factor (default 0.5) = look-ahead time for mid point
  // forward_speed_factor (default 1.5) = look-ahead time for forward range
  const double t_mid = mid_point_factor;
  const double t_fwd = forward_speed_factor;
  grid_.mid_point_m = ego_speed_mps * t_mid + 0.5 * ego_accel_mpss * t_mid * t_mid;
  grid_.forward_range_m = std::max(
      std::max(ego_speed_mps * t_fwd + 0.5 * ego_accel_mpss * t_fwd * t_fwd,
               forward_min_m),
      lead_vehicle_distance_m);

  grid_.cells.clear();

  const double x_rear = grid_.rear_range_m;
  const double x_mid = grid_.mid_point_m;
  const double x_fwd = grid_.forward_range_m;

  const double y_left = grid_.left_lane_boundary_m;
  const double y_right = grid_.right_lane_boundary_m;
  const double y_left_bd = grid_.left_boundary_m;
  const double y_right_bd = grid_.right_boundary_m;

  // Cell 1: EGO — rear zone, current lane strip
  //   x: [rear, mid], y: [right_lane, left_lane]
  grid_.cells.push_back({
      OccupancyGridCell::Type::EGO,       // type
      x_rear, x_mid,                       // x_min, x_max
      y_right, y_left,                     // y_min, y_max
      false,                               // occupied
      false, 999.0                         // predicted_occupied, time
  });

  // Cell 2: REAR_LEFT — rear zone, left strip
  //   x: [rear, mid], y: [left_lane, left_boundary]
  grid_.cells.push_back({
      OccupancyGridCell::Type::REAR_LEFT,
      x_rear, x_mid,
      y_left, y_left_bd,
      false,
      false, 999.0
  });

  // Cell 3: REAR_RIGHT — rear zone, right strip
  //   x: [rear, mid], y: [right_boundary, right_lane]
  grid_.cells.push_back({
      OccupancyGridCell::Type::REAR_RIGHT,
      x_rear, x_mid,
      y_right_bd, y_right,
      false,
      false, 999.0
  });

  // Cell 4: FWD_LEFT — forward zone, left strip
  //   x: [mid, fwd], y: [left_lane, left_boundary]
  grid_.cells.push_back({
      OccupancyGridCell::Type::FWD_LEFT,
      x_mid, x_fwd,
      y_left, y_left_bd,
      false,
      false, 999.0
  });

  // Cell 5: FWD_EGO — forward zone, current lane strip
  //   x: [mid, fwd], y: [right_lane, left_lane]
  grid_.cells.push_back({
      OccupancyGridCell::Type::FWD_EGO,
      x_mid, x_fwd,
      y_right, y_left,
      false,
      false, 999.0
  });

  // Cell 6: FWD_RIGHT — forward zone, right strip
  //   x: [mid, fwd], y: [right_boundary, right_lane]
  grid_.cells.push_back({
      OccupancyGridCell::Type::FWD_RIGHT,
      x_mid, x_fwd,
      y_right_bd, y_right,
      false,
      false, 999.0
  });

  AINFO << "LocpLaneManager::BuildOccupancyGrid: "
        << "rear=" << x_rear << " mid=" << x_mid << " fwd=" << x_fwd
        << " y_left=" << y_left << " y_right=" << y_right
        << " y_left_bd=" << y_left_bd << " y_right_bd=" << y_right_bd
        << " cells=" << grid_.cells.size();
}

}  // namespace safety
}  // namespace deepway
