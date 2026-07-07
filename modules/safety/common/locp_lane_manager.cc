/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/locp_lane_manager.h"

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

bool LocpLaneManager::Update(const LocalView& local_view) {
  // Reset state
  all_em_markings_.clear();
  all_nn_markings_.clear();
  em_ego_lane_id_ = -1;
  lane_context_ = LocpLaneContext();
  trajectory_bounds_ = LaneTrajectoryBounds();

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
  if (marking.points.empty()) {
    return false;
  }

  if (marking.points.size() == 1) {
    *lateral_y = marking.points[0].y();
    return true;
  }

  // Build LineSegments and project
  pnc::LineSegments line_seg(marking.points);
  double s, lateral;
  if (!line_seg.GetProjection(pnc::Vec2d(x, 0.0), &s, &lateral)) {
    return false;
  }

  *lateral_y = lateral;
  return true;
}

LaneBoundaryType LocpLaneManager::MapEmMarkingType(int em_type) const {
  // Map pnc::LaneMarkingType enum values
  // Assuming: SOLID=1, DASHED=2, DOUBLE_SOLID=3, etc.
  switch (em_type) {
    case 1:
      return LaneBoundaryType::SOLID;
    case 2:
      return LaneBoundaryType::DASHED;
    case 3:
      return LaneBoundaryType::DOUBLE_SOLID;
    case 4:
      return LaneBoundaryType::CURB;
    case 5:
      return LaneBoundaryType::GUARD_RAIL;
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

  trajectory_bounds_.max_left_allowed_m = std::min(trajectory_bounds_.max_left_allowed_m,
                                              0.5);
  trajectory_bounds_.max_right_allowed_m = std::min(trajectory_bounds_.max_right_allowed_m,
                                               0.5);
  trajectory_bounds_.valid = true;
}

}  // namespace safety
}  // namespace deepway
