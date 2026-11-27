/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/path_bound_decider/path_bound_decider.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <math.h>
#include <deque>
#include <utility>
#include <functional>

#ifndef ENABLE_PATH_BOUND_SWEEP_OBSTACLE_DEBUG
#define ENABLE_PATH_BOUND_SWEEP_OBSTACLE_DEBUG 1
#endif

#ifndef ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
#define ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG 0
#endif

#include "common/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/reference_line_info/reference_line_info.h"

#include "common/math/box2d.h"
#include "common/math/line_segment2d.h"
#include "common/math/lookup_table_1d.h"
#include "common/util/coordinate.h"
#include "common/util/truck_helper.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/path_matcher.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "common/time/time.h"

namespace deepway {
namespace planning {
namespace {
// // PathBoundPoint contains: (s, l_min, l_max).
// using PathBoundPoint = std::tuple<double, double, double>;
// // PathBound contains a vector of PathBoundPoint.
// using PathBound = std::vector<PathBoundPoint>;
// // ObstacleEdge contains: (is_start_s, s, l_min, l_max, obstacle_id).
// using ObstacleEdge = std::tuple<int, double, double, double, std::string>;

using PathBoundPoint = PathBoundDecider::PathBoundPoint;
using PathBound = PathBoundDecider::PathBound;
using ObstacleEdge = PathBoundDecider::ObstacleEdge;
using ObstacleBoundSection = PathBoundDecider::ObstacleBoundSection;

constexpr int kUnknownLanesToRoadEdge = -1;
constexpr char kDefaultBlockingObstacleId[] = "NONE";
// Minimum obstacle-bound width after existing buffers; do not subtract again.
constexpr double kTollGateMinObstacleBoundWidth = 2.70;
// ceil((5.9m wheelbase + 1.296m front overhang) / 0.5m) + 1.
constexpr int kTollGateMinRetainedBoundPoints = 16;
constexpr double kOccPathPlanningLowSpeedThreshold = 10.0 / 3.6;
constexpr double kOccPathPlanningMidSpeedThreshold = 20.0 / 3.6;
constexpr bool kEnableNonTollOccVirtualHoldEdges = true;
constexpr int kNonTollOccConfirmFramesUnder10Kmh = 7;
constexpr int kNonTollOccConfirmFramesUnder20Kmh = 10;
constexpr int kNonTollOccReleaseHoldFramesUnder10Kmh = 5;
constexpr int kNonTollOccReleaseHoldFramesUnder20Kmh = 3;
constexpr double kNonTollOccSpatialMatchMinSOverlap = 0.5;
constexpr double kNonTollOccSpatialMatchMaxLCenterDiff = 0.8;
constexpr double kNonTollOccReferenceSJumpThreshold = 1.0;
constexpr double kNonTollOccLateralRoiUnder10Kmh = 5.0;
constexpr double kNonTollOccLateralRoiUnder20Kmh = 5.5;
constexpr double kNonTollOccMaxReliableKappa = 0.02;
constexpr double kNonTollOccKappaCheckDistance = 20.0;
constexpr double kLeadPassedCurveBlockWidthTolerance = 0.5;
constexpr double kLeadTailPassedBlockMargin = 0.0;
constexpr double kSweepStaticHysteresisEgoSpeedThreshold = 15.0 / 3.6;
constexpr double kSweepStaticHysteresisSpeedGap = 1.0;
constexpr int kSweepStaticHysteresisEnterFrames = 3;
constexpr int kSweepStaticHysteresisExitFrames = 3;
constexpr size_t kMaxSweepStaticHysteresisTrackedObstacles = 32U;
constexpr double kEmergencyPullOverSweepExtraLatBuffer = 0.5;
constexpr double kEmergencyPullOverSweepEndSExtraBuffer = 3.0;
constexpr size_t kMaxEmergencyPullOverSweepTrackedObstacles = 32U;
constexpr double kTollGateInteriorOccBoundaryMinAbsL = 1.3;
constexpr double kTollGateInteriorOccOuterZoneMinAbsL = 1.2;
constexpr double kTollGateInteriorOccMiddleZoneMinAbsL = 1.1;
constexpr double kTollGateInteriorOccInnerZoneMinAbsL = 1.05;
constexpr int kTollGateInteriorOccOuterZoneConfirmFrames = 15;
constexpr int kTollGateInteriorOccMiddleZoneConfirmFrames = 22;
constexpr int kTollGateInteriorOccInnerZoneConfirmFrames = 30;
constexpr double kTollGateInteriorOccSpatialMatchMinSOverlap = 0.5;
constexpr double kTollGateInteriorOccSpatialMatchMaxLCenterDiff = 0.8;
constexpr double kTollGateNearBoundaryOccMaxAbsL = 1.4;
constexpr double kTollGateNearBoundaryOccInwardIntrusionThreshold = 0.2;
constexpr int kTollGateNearBoundaryOccInwardIntrusionConfirmFrames = 5;
constexpr int kTollGateNearBoundaryOccReturnConfirmFrames = 11;
constexpr double kTollGateAvmCoverageStartRelativeS = 0.0;
constexpr double kTollGateAvmCoverageEndRelativeS = 12.0;
// Negative values intentionally discard low-quality AVM points near the
// farthest sensing boundary.
constexpr double kTollGateAvmCoverageEndOffset = -0.5;
constexpr double kTollGateAvmPassThroughForwardTime = 3.0;
constexpr double kTollGateAvmPassThroughMinForwardDistance = 5.0;
// Half width of the typical 3.1 m toll-gate channel for single-side centering.
constexpr double kTollGateAvmCenterEquivalentHalfWidth = 1.55;
// Center eligibility only, not a safety margin. Non-positive restores legacy.
constexpr double kTollGateAvmCenterCandidateTolerance = 0.15;
// Center confidence only: neither parameter changes the hard boundaries.
constexpr double kTollGateAvmSingleSideWideCorridorThreshold = 3.55;
constexpr double kTollGateAvmSingleSideCenterObservationTolerance = 0.20;
constexpr double kTollGateAvmFarSafetyBufferStartRelativeS = 9.5;
constexpr double kTollGateAvmFarSafetyBuffer = 0.1;
constexpr double kTollGateAvmFarSafetyMinCorridorWidth = 2.85;
// Debug calibration: additional right-side tightening, not a validated width.
constexpr double kTollGateAvmFarRightExtraBuffer = 0.1;
constexpr double kTollGateAvmFarRightExtraMinCorridorWidth = 2.78;
constexpr double kTollGateAvmCenterRampDistance = 5.0;
constexpr double kTollGateAvmCenterRampMaxValidStep = 1.0;
constexpr bool kEnableTollGateAvmCenterLEma = true;
constexpr double kTollGateAvmCenterLEmaAlpha = 0.1;

#if ENABLE_PATH_BOUND_SWEEP_OBSTACLE_DEBUG
class SweepObstacleDebugRecorder {
 public:
  explicit SweepObstacleDebugRecorder(const std::size_t candidate_count) {
    constexpr std::size_t kEstimatedBytesPerObstacle = 96;
    const std::size_t reserve_count =
        std::min(candidate_count, kMaxRecordedObstacleCount);
    json_.reserve(2 + reserve_count * kEstimatedBytesPerObstacle);
    json_.push_back('[');
  }

  void Record(const Obstacle& obstacle, const double obstacle_lat_buffer) {
    if (obstacle.is_occ()) {
      return;
    }
    if (recorded_obstacle_count_ >= kMaxRecordedObstacleCount) {
      return;
    }
    if (recorded_obstacle_count_ > 0) {
      json_.push_back(',');
    }
    json_.append("{\"id\":");
    AppendJsonEscapedString(obstacle.id());
    json_.append(",\"x\":");
    AppendFiniteJsonNumber(obstacle.perception_obstacle().position().x());
    json_.append(",\"y\":");
    AppendFiniteJsonNumber(obstacle.perception_obstacle().position().y());
    json_.append(",\"buffer\":");
    AppendFiniteJsonNumber(
        std::isfinite(obstacle_lat_buffer) ? obstacle_lat_buffer
                                           : FLAGS_obstacle_lat_buffer);
    json_.push_back('}');
    ++recorded_obstacle_count_;
  }

  void Flush(pnc::Debug* const debug_info) {
    if (debug_info == nullptr) {
      return;
    }
    json_.push_back(']');
    (*debug_info->mutable_name_value2())
        ["path_bound.dynamic_buffer.sweep_obstacles"] = std::move(json_);
  }

 private:
  static constexpr std::size_t kMaxRecordedObstacleCount = 128;

  void AppendJsonEscapedString(const std::string& value) {
    static constexpr char kHexDigits[] = "0123456789abcdef";
    json_.push_back('"');
    for (const unsigned char character : value) {
      switch (character) {
        case '"':
          json_.append("\\\"");
          break;
        case '\\':
          json_.append("\\\\");
          break;
        case '\b':
          json_.append("\\b");
          break;
        case '\f':
          json_.append("\\f");
          break;
        case '\n':
          json_.append("\\n");
          break;
        case '\r':
          json_.append("\\r");
          break;
        case '\t':
          json_.append("\\t");
          break;
        default:
          if (character < 0x20) {
            json_.append("\\u00");
            json_.push_back(kHexDigits[(character >> 4) & 0x0f]);
            json_.push_back(kHexDigits[character & 0x0f]);
          } else {
            json_.push_back(static_cast<char>(character));
          }
          break;
      }
    }
    json_.push_back('"');
  }

  void AppendFiniteJsonNumber(const double value) {
    if (!std::isfinite(value)) {
      json_.append("null");
      return;
    }
    char number_buffer[384];
    const auto result = std::to_chars(
        number_buffer, number_buffer + sizeof(number_buffer), value,
        std::chars_format::fixed, 3);
    if (result.ec == std::errc()) {
      json_.append(number_buffer, result.ptr);
    } else {
      json_.append("null");
    }
  }

  std::string json_;
  std::size_t recorded_obstacle_count_ = 0;
};
#else
class SweepObstacleDebugRecorder {
 public:
  explicit SweepObstacleDebugRecorder(const std::size_t) {}
  void Record(const Obstacle&, const double) {}
  void Flush(pnc::Debug*) {}
};
#endif

struct EpoRoadWidthSanityResult {
  double left_width = 0.0;
  double right_width = 0.0;
  double left_threshold = 0.0;
  double right_threshold = 0.0;
  int left_lanes_to_edge = kUnknownLanesToRoadEdge;
  int right_lanes_to_edge = kUnknownLanesToRoadEdge;
  bool left_abnormal = false;
  bool right_abnormal = false;
};

enum class BorrowSideObstacleZone {
  kRear = 0,
  kMiddle,
  kFront,
};

constexpr double kBorrowSideProtectionMaxSpeed = 25.0 / 3.6;
constexpr double kBorrowSideLatMargin = 0.8;
constexpr double kBorrowSideRearBuffer = 1.0;
constexpr double kBorrowSideMinThwSpeed = 0.1;
constexpr double kBorrowSideRearThwDiffThreshold = 2.0;
constexpr double kBorrowSideMiddleAbsSpeedDiff = 2.0;
constexpr double kBorrowSideMiddleClosingSpeedDiff = 1.0;
constexpr double kBorrowSideFrontClosingSpeedDiff = 1.5;
constexpr double kBorrowSideFrontIntrusionRatioThreshold = 0.5;

constexpr double kTollGateOccMaxSpeed = 10.0 / 3.6;
constexpr double kTollGateOccReleaseAlpha = 0.07;
constexpr double kTollGateOccMaxReleaseStep = 0.05;
constexpr double kTollGateOccReleaseFinishEpsilon = 0.02;
constexpr double kTollGateOccPassabilityMargin = 0.1;
constexpr double kTollGateOccStartSJumpThreshold = 1.0;
constexpr double kTollGateMaxLaneBoundExpansion = 1.0;
constexpr int kTollGateOccDisappearanceHoldFrames = 10;
constexpr int kTollGateOccObservedWidenHoldFrames = 5;
constexpr std::uint8_t kTollGateOccSource = 1U;
constexpr std::uint8_t kTollGateNonOccSource = 2U;
constexpr double kTollGateOccPassThroughMinForwardDistance = 5.0;
constexpr double kTollGateOccPassThroughForwardTime = 3.0;
constexpr bool kEnableTollGateOccTargetLEma = true;
constexpr double kTollGateOccTargetLEmaAlpha = 0.2;  

enum class TollGateOccPassThroughCenterLMode {
  kSelectedCenterLPosition = 0,
  kNearestBilateralOccWithDynamicForwardDistance,
};

constexpr TollGateOccPassThroughCenterLMode
    kDefaultTollGateOccPassThroughCenterLMode =
        TollGateOccPassThroughCenterLMode::
            kNearestBilateralOccWithDynamicForwardDistance;

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
const char* BorrowSideObstacleZoneName(const BorrowSideObstacleZone zone) {
  switch (zone) {
    case BorrowSideObstacleZone::kRear:
      return "rear";
    case BorrowSideObstacleZone::kMiddle:
      return "middle";
    case BorrowSideObstacleZone::kFront:
      return "front";
  }
  return "unknown";
}
#endif

double BorrowSideObstacleSpeed(const Obstacle& obstacle) {
  return std::fmax(
      std::fabs(obstacle.speed()),
      std::hypot(obstacle.perception_obstacle().velocity().x(),
                 obstacle.perception_obstacle().velocity().y()));
}

bool IsVehicleLikeBorrowSideObstacle(const Obstacle& obstacle) {
  const auto& perception_obstacle = obstacle.perception_obstacle();
  if (perception_obstacle.type() == pnc::PerceptionObstacle::VEHICLE) {
    return true;
  }

  switch (perception_obstacle.sub_type()) {
    case pnc::PerceptionObstacle::ST_CAR:
    case pnc::PerceptionObstacle::ST_LIGHT_TRUCK:
    case pnc::PerceptionObstacle::ST_TOW_TRUCK:
    case pnc::PerceptionObstacle::ST_TRAILER:
    case pnc::PerceptionObstacle::ST_FREIGHT_HAULER:
    case pnc::PerceptionObstacle::ST_ENGINEERING_TRUCK:
    case pnc::PerceptionObstacle::ST_BUS:
    case pnc::PerceptionObstacle::ST_FIRE_ENGINE:
    case pnc::PerceptionObstacle::ST_NONSTANDARD_VEHICLE:
      return true;
    default:
      return false;
  }
}

size_t FindNearestPathBoundIndexByS(
    const PathBound& path_bound, const double s) {
  if (path_bound.size() <= 1) {
    return 0;
  }
  size_t nearest_idx = 0;
  double min_s_diff = std::fabs(std::get<0>(path_bound.front()) - s);
  for (size_t i = 1; i < path_bound.size(); ++i) {
    const double s_diff = std::fabs(std::get<0>(path_bound[i]) - s);
    if (s_diff < min_s_diff) {
      nearest_idx = i;
      min_s_diff = s_diff;
    }
  }
  return nearest_idx;
}

bool IsBorrowSideObstacle(
    const LaneBorrowStatus::LaneBorrowDirection direction,
    const Obstacle& obstacle, const BorrowSideObstacleZone zone,
    const PathBound& origin_lane_bound, const char** const trigger_reason,
    double* const intrusion_ratio) {
  if (origin_lane_bound.empty()) {
    return false;
  }
  if (trigger_reason != nullptr) {
    *trigger_reason = "none";
  }
  if (intrusion_ratio != nullptr) {
    *intrusion_ratio = 0.0;
  }
  const auto& obstacle_sl = obstacle.sl_boundary();
  const double obstacle_mid_s =
      (obstacle_sl.start_s() + obstacle_sl.end_s()) / 2.0;
  const size_t idx = FindNearestPathBoundIndexByS(
      origin_lane_bound, obstacle_mid_s);
  const double lane_right_l = std::get<1>(origin_lane_bound[idx]);
  const double lane_left_l = std::get<2>(origin_lane_bound[idx]);
  const double obstacle_width_l = obstacle_sl.end_l() - obstacle_sl.start_l();
  if (obstacle_width_l <= pnc::kMathEpsilon) {
    return false;
  }
  if (direction == LaneBorrowStatus::RIGHT_BORROW) {
    if (obstacle_sl.end_l() < lane_right_l + kBorrowSideLatMargin) {
      if (trigger_reason != nullptr) {
        *trigger_reason = "side_edge";
      }
      return true;
    }
    if (zone == BorrowSideObstacleZone::kFront &&
        obstacle_sl.start_l() < lane_right_l - pnc::kMathEpsilon &&
        obstacle_sl.end_l() > lane_right_l + pnc::kMathEpsilon) {
      const double origin_overlap_l = std::fmax(
          0.0, std::fmin(obstacle_sl.end_l(), lane_left_l) - lane_right_l);
      const double ratio = origin_overlap_l / obstacle_width_l;
      if (intrusion_ratio != nullptr) {
        *intrusion_ratio = ratio;
      }
      if (ratio > pnc::kMathEpsilon &&
          ratio <= kBorrowSideFrontIntrusionRatioThreshold + pnc::kMathEpsilon) {
        if (trigger_reason != nullptr) {
          *trigger_reason = "front_intrusion";
        }
        return true;
      }
    }
  }
  if (direction == LaneBorrowStatus::LEFT_BORROW) {
    if (obstacle_sl.start_l() > lane_left_l - kBorrowSideLatMargin) {
      if (trigger_reason != nullptr) {
        *trigger_reason = "side_edge";
      }
      return true;
    }
    if (zone == BorrowSideObstacleZone::kFront &&
        obstacle_sl.start_l() < lane_left_l - pnc::kMathEpsilon &&
        obstacle_sl.end_l() > lane_left_l + pnc::kMathEpsilon) {
      const double origin_overlap_l = std::fmax(
          0.0, lane_left_l - std::fmax(obstacle_sl.start_l(), lane_right_l));
      const double ratio = origin_overlap_l / obstacle_width_l;
      if (intrusion_ratio != nullptr) {
        *intrusion_ratio = ratio;
      }
      if (ratio > pnc::kMathEpsilon &&
          ratio <= kBorrowSideFrontIntrusionRatioThreshold + pnc::kMathEpsilon) {
        if (trigger_reason != nullptr) {
          *trigger_reason = "front_intrusion";
        }
        return true;
      }
    }
  }
  return false;
}

BorrowSideObstacleZone ClassifyBorrowSideObstacleZone(
    const Obstacle& obstacle, const double ego_back_s,
    const double ego_front_s) {
  const auto& obstacle_sl = obstacle.sl_boundary();
  const double obstacle_mid_s =
      (obstacle_sl.start_s() + obstacle_sl.end_s()) / 2.0;
  const double ego_mid_s = (ego_back_s + ego_front_s) / 2.0;
  if (obstacle_mid_s < ego_mid_s) {
    return BorrowSideObstacleZone::kRear;
  }
  if (obstacle_sl.start_s() <= ego_front_s) {
    return BorrowSideObstacleZone::kMiddle;
  }
  return BorrowSideObstacleZone::kFront;
}

bool IsBorrowSideObstacleClosing(
    const Obstacle& obstacle, const BorrowSideObstacleZone zone,
    const double ego_speed, const double borrow_start_s,
    const double ego_front_s, const double obstacle_speed) {
  if (zone == BorrowSideObstacleZone::kMiddle) {
    return std::fabs(obstacle_speed - ego_speed) <=
               kBorrowSideMiddleAbsSpeedDiff ||
           obstacle_speed <= ego_speed + kBorrowSideMiddleClosingSpeedDiff;
  }
  if (zone == BorrowSideObstacleZone::kFront) {
    return obstacle_speed <= ego_speed + kBorrowSideFrontClosingSpeedDiff;
  }

  const double effective_borrow_start_s = std::fmax(borrow_start_s, ego_front_s);
  const double ego_thw = std::fmax(0.0, effective_borrow_start_s - ego_front_s) /
                         std::fmax(ego_speed, kBorrowSideMinThwSpeed);
  const double obstacle_thw =
      std::fmax(0.0, effective_borrow_start_s -
                         obstacle.sl_boundary().end_s()) /
      std::fmax(obstacle_speed, kBorrowSideMinThwSpeed);
  return obstacle_thw - ego_thw < kBorrowSideRearThwDiffThreshold;
}

double BorrowSideProtectionStartS(
    const Obstacle& obstacle, const BorrowSideObstacleZone zone,
    const double borrow_start_s, const double path_start_s) {
  if (zone == BorrowSideObstacleZone::kRear) {
    return std::fmax(path_start_s, borrow_start_s);
  }
  return std::fmax(
      path_start_s,
      obstacle.sl_boundary().start_s() - FLAGS_obstacle_lon_start_buffer);
}

int GetEpoRightLanesToRoadEdge(const ReferenceLine& reference_line) {
  if (reference_line.right_lane_id().empty()) {
    return 0;
  }
  const int lane_order = static_cast<int>(reference_line.lane_order());
  const int first_lane = static_cast<int>(pnc::LaneOrder::FIRST_LANE);
  if (lane_order <= first_lane) {
    return 0;
  }
  return lane_order - first_lane;
}

int GetEpoLeftLanesToRoadEdge(const ReferenceLine& reference_line) {
  if (reference_line.left_lane_id().empty()) {
    return 0;
  }
  return kUnknownLanesToRoadEdge;
}

double GetEpoRoadWidthThreshold(
    const double lane_side_width, const int lanes_to_edge) {
  const double safe_lane_side_width = std::fmax(lane_side_width, 0.0);
  if (lanes_to_edge <= 0 && lanes_to_edge != kUnknownLanesToRoadEdge) {
    return std::fmax(3.0 * safe_lane_side_width, 8.8);
  }
  if (lanes_to_edge == 1) {
    return std::fmax(5.0 * safe_lane_side_width, 12.6);
  }
  if (lanes_to_edge == 2) {
    return std::fmax(7.0 * safe_lane_side_width, 16.4);
  }
  return std::fmax(9.0 * safe_lane_side_width, 20.2);
}

bool IsEpoRoadWidthSideAbnormal(
    const double road_side_width, const double threshold) {
  return !std::isfinite(road_side_width) ||
         road_side_width <= pnc::kMathEpsilon ||
         road_side_width > threshold;
}

EpoRoadWidthSanityResult SanitizeEpoRoadWidth(
    const ReferenceLine& reference_line,
    const double road_left_width, const double road_right_width,
    const double lane_left_width, const double lane_right_width) {
  EpoRoadWidthSanityResult result;
  result.left_lanes_to_edge = GetEpoLeftLanesToRoadEdge(reference_line);
  result.right_lanes_to_edge = GetEpoRightLanesToRoadEdge(reference_line);
  result.left_threshold = GetEpoRoadWidthThreshold(
      lane_left_width, result.left_lanes_to_edge);
  result.right_threshold = GetEpoRoadWidthThreshold(
      lane_right_width, result.right_lanes_to_edge);
  result.left_abnormal = IsEpoRoadWidthSideAbnormal(
      road_left_width, result.left_threshold);
  result.right_abnormal = IsEpoRoadWidthSideAbnormal(
      road_right_width, result.right_threshold);
  result.left_width = result.left_abnormal ? lane_left_width : road_left_width;
  result.right_width = result.right_abnormal ? lane_right_width : road_right_width;
  return result;
}
}  // namespace

bool is_overlap(const ObstacleBoundSection& section_1,
                const ObstacleBoundSection& section_2) {
  if (section_1.start_idx > section_2.end_idx ||
      section_1.end_idx < section_2.start_idx) {
    return false;
  } else {
    return true;
  }
}

ObstacleBoundSection 
overlap_section(const ObstacleBoundSection& section_1,
                const ObstacleBoundSection& section_2) {
  ObstacleBoundSection section(section_1.end_idx, section_1.start_idx, "", 0.0, 0.0);
  
  if (is_overlap(section_1, section_2)) {
    section.start_idx = std::max(section_1.start_idx, section_2.start_idx);
    section.end_idx = std::min(section_1.end_idx, section_2.end_idx);
    section.obstacle_id = section_1.start_idx <= section_2.start_idx
                              ? section_1.obstacle_id
                              : section_2.obstacle_id;
    section.start_l = std::fmax(section_1.start_l, section_2.start_l);
    section.end_l = std::fmin(section_1.end_l, section_2.end_l);
  }

  return section;
}

double PathBoundDecider::GetObstaclePerceptionSpeed(
    const Obstacle& obstacle) const {
  return std::hypot(obstacle.perception_obstacle().velocity().x(),
                    obstacle.perception_obstacle().velocity().y());
}

bool PathBoundDecider::IsSweepStaticHysteresisEnabledForObstacle(
    const Obstacle& obstacle) const {
  if (obstacle.is_occ()) {
    return false;
  }
  return enable_sweep_static_hysteresis_this_frame_;
}

double PathBoundDecider::GetStaticObstacleSpeedThresholdWithSweepHysteresis(
    const Obstacle& obstacle, const double obstacle_speed) const {
  const double base_threshold = FLAGS_static_obstacle_speed_threshold;
  if (!IsSweepStaticHysteresisEnabledForObstacle(obstacle)) {
    return base_threshold;
  }
  if (!has_active_sweep_static_hysteresis_state_) {
    return base_threshold;
  }

  const auto state_iter = std::find_if(
      sweep_static_hysteresis_states_.begin(),
      sweep_static_hysteresis_states_.end(),
      [&obstacle](const SweepStaticHysteresisState& state) {
        return state.id == obstacle.id();
      });
  if (state_iter == sweep_static_hysteresis_states_.end() ||
      !state_iter->active) {
    return base_threshold;
  }

  const double release_threshold =
      base_threshold + kSweepStaticHysteresisSpeedGap;
  if (obstacle_speed <= release_threshold + pnc::kMathEpsilon) {
    return release_threshold;
  }

  if (state_iter->exit_frames + 1 < kSweepStaticHysteresisExitFrames) {
    return std::numeric_limits<double>::infinity();
  }
  return release_threshold;
}

void PathBoundDecider::PrepareSweepStaticHysteresisFrame() {
  sweep_static_hysteresis_next_states_.clear();
  if (sweep_static_hysteresis_next_states_.capacity() <
      kMaxSweepStaticHysteresisTrackedObstacles) {
    sweep_static_hysteresis_next_states_.reserve(
        kMaxSweepStaticHysteresisTrackedObstacles);
  }
  const double ego_speed = pnc::TruckStateProvider::speed();
  enable_sweep_static_hysteresis_this_frame_ =
      std::isfinite(ego_speed) &&
      ego_speed < kSweepStaticHysteresisEgoSpeedThreshold &&
      internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE;
  if (!enable_sweep_static_hysteresis_this_frame_) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    if (!sweep_static_hysteresis_states_.empty()) {
      ADEBUG << "Sweep static hysteresis disabled, clear tracked states. "
             << "ego_speed=" << ego_speed << ", tracked_count="
             << sweep_static_hysteresis_states_.size();
    }
#endif
    sweep_static_hysteresis_states_.clear();
    has_active_sweep_static_hysteresis_state_ = false;
    return;
  }
  has_active_sweep_static_hysteresis_state_ = std::any_of(
      sweep_static_hysteresis_states_.begin(),
      sweep_static_hysteresis_states_.end(),
      [](const SweepStaticHysteresisState& state) {
        return state.active;
      });
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Sweep static hysteresis prepared, enabled="
         << enable_sweep_static_hysteresis_this_frame_ << ", tracked_count="
         << sweep_static_hysteresis_states_.size() << ", has_active="
         << has_active_sweep_static_hysteresis_state_;
#endif
}

void PathBoundDecider::RecordSweptObstacleForStaticHysteresis(
    const Obstacle& obstacle, const double obstacle_speed) {
  if (!IsSweepStaticHysteresisEnabledForObstacle(obstacle)) {
    return;
  }
  if (sweep_static_hysteresis_next_states_.size() >=
      kMaxSweepStaticHysteresisTrackedObstacles) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Sweep static hysteresis tracking limit reached, skip obstacle "
           << obstacle.id() << ", limit="
           << kMaxSweepStaticHysteresisTrackedObstacles;
#endif
    return;
  }
  const bool already_recorded = std::any_of(
      sweep_static_hysteresis_next_states_.begin(),
      sweep_static_hysteresis_next_states_.end(),
      [&obstacle](const SweepStaticHysteresisState& state) {
        return state.id == obstacle.id();
      });
  if (already_recorded) {
    return;
  }

  SweepStaticHysteresisState next_state;
  next_state.id = obstacle.id();
  next_state.swept_frames = 1;

  const auto previous_iter = std::find_if(
      sweep_static_hysteresis_states_.begin(),
      sweep_static_hysteresis_states_.end(),
      [&obstacle](const SweepStaticHysteresisState& state) {
        return state.id == obstacle.id();
      });
  if (previous_iter != sweep_static_hysteresis_states_.end()) {
    next_state.swept_frames = std::min(
        previous_iter->swept_frames + 1, kSweepStaticHysteresisEnterFrames);
    next_state.active = previous_iter->active ||
                        next_state.swept_frames >=
                            kSweepStaticHysteresisEnterFrames;
  } else {
    next_state.active =
        next_state.swept_frames >= kSweepStaticHysteresisEnterFrames;
  }

  if (next_state.active) {
    const double release_threshold =
        FLAGS_static_obstacle_speed_threshold +
        kSweepStaticHysteresisSpeedGap;
    if (obstacle_speed > release_threshold + pnc::kMathEpsilon &&
        previous_iter != sweep_static_hysteresis_states_.end() &&
        previous_iter->active) {
      next_state.exit_frames = previous_iter->exit_frames + 1;
    } else {
      next_state.exit_frames = 0;
    }
  }

  const bool was_active = previous_iter != sweep_static_hysteresis_states_.end()
                              ? previous_iter->active
                              : false;
  const int previous_swept_frames =
      previous_iter != sweep_static_hysteresis_states_.end()
          ? previous_iter->swept_frames
          : 0;
  const int previous_exit_frames =
      previous_iter != sweep_static_hysteresis_states_.end()
          ? previous_iter->exit_frames
          : 0;
  if (next_state.active != was_active ||
      next_state.exit_frames != previous_exit_frames ||
      next_state.swept_frames != previous_swept_frames) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Sweep static hysteresis state, obstacle_id=" << obstacle.id()
           << ", obstacle_speed=" << obstacle_speed
           << ", swept_frames=" << next_state.swept_frames
           << ", exit_frames=" << next_state.exit_frames
           << ", active=" << next_state.active
           << ", previous_active=" << was_active;
#endif
  }
  sweep_static_hysteresis_next_states_.push_back(next_state);
}

void PathBoundDecider::FinishSweepStaticHysteresisFrame() {
  sweep_static_hysteresis_states_.swap(sweep_static_hysteresis_next_states_);
  sweep_static_hysteresis_next_states_.clear();
  enable_sweep_static_hysteresis_this_frame_ = false;
  has_active_sweep_static_hysteresis_state_ = false;
}

bool PathBoundDecider::IsWithinPathDeciderScopeObstacle(
    const Obstacle& obstacle) {
  if (obstacle.is_virtual()) {
    ADEBUG << "obstacle(" << obstacle.id() << ") is virtual.";
    return false;
  }
  if (obstacle.IsIgnore()) {
    ADEBUG << "obstacle(" << obstacle.id() << ") is ignore.";
    return false;
  }
  const double perception_speed = GetObstaclePerceptionSpeed(obstacle);
  const double max_obstacle_speed =
      std::max(obstacle.speed(), perception_speed);
  const double static_obstacle_speed_threshold =
      GetStaticObstacleSpeedThresholdWithSweepHysteresis(
          obstacle, max_obstacle_speed);
  // Obstacle should not be moving obstacle.
  if (obstacle.speed() > static_obstacle_speed_threshold) {
    ADEBUG << "obstacle(" << obstacle.id() << ") is not static, and speed is "
           << obstacle.speed();
    return false;
  }

  if (perception_speed > static_obstacle_speed_threshold) {
    ADEBUG << "obstacle(" << obstacle.id() << ") is not static, and speed is "
           << perception_speed;
    return false;
  }

  if (obstacle.is_occ() && obstacle.is_lead_vehicle()) {
    ADEBUG << "obstacle(" << obstacle.id() << ") Occ Obstacle of Lead Vehicle. ";
    return false;
  }
  
  if (IsADCInRightTurn() &&
      internal_->planning_status().lane_change_status().status() != 
          LaneChangeStatus::LANE_CHANGE &&
      internal_->planning_status().scenario_status().stage_type() == pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE) {
    double lane_left_width = task_config_.default_lane_width() / 2.0;
    double lane_right_width = task_config_.default_lane_width() / 2.0;
    double obstacle_s = (obstacle.sl_boundary().start_s() + obstacle.sl_boundary().end_s()) / 2.0;
    if (!reference_line_info_->reference_line().GetLaneWidth(
            obstacle_s, &lane_left_width, &lane_right_width)) {
      AWARN << "Failed to get ego lane width at s (" 
            << obstacle_s << "). Use default lane width.";
      lane_left_width = task_config_.default_lane_width() / 2.0;
      lane_right_width = task_config_.default_lane_width() / 2.0;
    }
    if ((obstacle.sl_boundary().start_l() > lane_left_width || 
         obstacle.sl_boundary().end_l() < -lane_right_width) &&
         obstacle_s < adc_frenet_s_ + 30.0) {
      AINFO << "obstacle " << obstacle.id() << " is filterd when ego right turn.";
      return false;
    }
  }

  return true;
}

bool PathBoundDecider::IsInLeadVehicleFrontOverlapRange(
    const Obstacle& obstacle) const {
  if (internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON_TOLL_GATE) {
    return false;
  }
  if (reference_line_info_ == nullptr ||
      !LeadVehicle::Instance()->is_valided()) {
    return false;
  }

  SLBoundary lead_sl_boundary;
  if (!reference_line_info_->reference_line().GetSLBoundary(
          LeadVehicle::Instance()->tractor_box(), &lead_sl_boundary)) {
    return false;
  }

  constexpr double kLeadVehicleFrontOverlapRange = 3.0;
  const double lead_front_s = lead_sl_boundary.end_s();
  const double overlap_start_s = lead_front_s - kLeadVehicleFrontOverlapRange;
  const double overlap_end_s = lead_front_s;
  const auto& obstacle_sl = obstacle.sl_boundary();
  return obstacle_sl.start_s() <= overlap_end_s + pnc::kMathEpsilon &&
         obstacle_sl.end_s() >= overlap_start_s - pnc::kMathEpsilon;
}

double PathBoundDecider::LookupLeadOverlapStaticObstacleBuffer(
    const Obstacle& obstacle, const double default_buffer) const {
  // Reserved for future LUT by obstacle risk and geometry.
  (void)obstacle;
  constexpr double kLeadOverlapStaticObstacleBuffer = 0.2;
  return std::min(default_buffer, kLeadOverlapStaticObstacleBuffer);
}

double PathBoundDecider::NarrowCorridorStaticObstacleBuffer(
    const Obstacle& obstacle, const double default_buffer) const {
  if (std::fabs(default_buffer - FLAGS_obstacle_lat_buffer) >
      pnc::kMathEpsilon) {
    return default_buffer;
  }
  if (!IsInLeadVehicleFrontOverlapRange(obstacle)) {
    return default_buffer;
  }

  constexpr double kNarrowCorridorBoundThreshold = 1.2;
  const auto& obstacle_sl = obstacle.sl_boundary();
  const bool left_bound_too_narrow =
      obstacle_sl.start_l() > 0.0 &&
      obstacle_sl.start_l() - default_buffer <
          kNarrowCorridorBoundThreshold - pnc::kMathEpsilon;
  const bool right_bound_too_narrow =
      obstacle_sl.end_l() < 0.0 &&
      obstacle_sl.end_l() + default_buffer >
          -kNarrowCorridorBoundThreshold + pnc::kMathEpsilon;
  if (!left_bound_too_narrow && !right_bound_too_narrow) {
    return default_buffer;
  }

  const double narrowed_buffer =
      LookupLeadOverlapStaticObstacleBuffer(obstacle, default_buffer);
  ADEBUG << "Narrow corridor static obstacle buffer, obstacle_id="
         << obstacle.id() << ", sl_s=[" << obstacle_sl.start_s() << ", "
         << obstacle_sl.end_s() << "], sl_l=[" << obstacle_sl.start_l()
         << ", " << obstacle_sl.end_l() << "], default_buffer="
         << default_buffer << ", narrowed_buffer=" << narrowed_buffer
         << ", left_bound_too_narrow=" << left_bound_too_narrow
         << ", right_bound_too_narrow=" << right_bound_too_narrow;
  return narrowed_buffer;
}

double PathBoundDecider::CalculateStaticObstacleLatBufferByDynamicLUT(
    const Obstacle& obstacle, const double default_buffer) const {
  if (obstacle.is_occ() ||
      obstacle.perception_obstacle().sub_type() ==
          pnc::PerceptionObstacle::ST_TRAFFIC_CONE ||
      obstacle.id() == lane_change_target_obstacle_id_ ||
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE ||
      IsInLeadVehicleFrontOverlapRange(obstacle)) {
    return default_buffer;
  }

  const double ego_speed = pnc::TruckStateProvider::speed();
  if (!std::isfinite(ego_speed) || ego_speed <= pnc::kMathEpsilon) {
    return default_buffer;
  }

  constexpr double kKilometersPerHourPerMeterPerSecond = 3.6;
  constexpr double kTtcFullLut = 3.0;
  constexpr double kTtcKeepDefault = 5.0;
  static const pnc::LookupTable1D kStaticObstacleLatBufferLut({
      {0.0, 0.5},
      {20.0, 0.5},
      {30.0, 0.25},
      {50.0, 0.2},
  });

  const double obstacle_gap_s =
      obstacle.sl_boundary().start_s() - adc_s_occ_.first;
  const double ttc = std::fmax(0.0, obstacle_gap_s) / ego_speed;
  if (ttc >= kTtcKeepDefault) {
    return default_buffer;
  }

  const double speed_kph =
      ego_speed * kKilometersPerHourPerMeterPerSecond;
  const double speed_lut_buffer =
      std::fmin(default_buffer,
                kStaticObstacleLatBufferLut.Lookup(speed_kph));
  const double blend_ratio = std::fmin(
      1.0, std::fmax(0.0, (kTtcKeepDefault - ttc) /
                              (kTtcKeepDefault - kTtcFullLut)));
  const double final_buffer =
      default_buffer + blend_ratio * (speed_lut_buffer - default_buffer);

  // if (final_buffer < default_buffer - pnc::kMathEpsilon) {
  //   ADEBUG << "Static obstacle lateral buffer adjusted, obstacle_id="
  //          << obstacle.id() << ", speed_kph=" << speed_kph
  //          << ", gap_s=" << obstacle_gap_s << ", ttc=" << ttc
  //          << ", speed_lut_buffer=" << speed_lut_buffer
  //          << ", blend_ratio=" << blend_ratio
  //          << ", default_buffer=" << default_buffer
  //          << ", final_buffer=" << final_buffer;
  // }
  return final_buffer;
}

void PathBoundDecider::PrepareEmergencyPullOverSweepBufferTracking() {
  const bool is_emergency_pull_over =
      internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::EMERGENCY_PULL_OVER;
  if (!is_emergency_pull_over) {
    emergency_pull_over_sweep_buffer_states_.clear();
    emergency_pull_over_sweep_buffer_active_ = false;
    return;
  }
  if (!emergency_pull_over_sweep_buffer_active_) {
    emergency_pull_over_sweep_buffer_states_.clear();
    if (emergency_pull_over_sweep_buffer_states_.capacity() <
        kMaxEmergencyPullOverSweepTrackedObstacles) {
      emergency_pull_over_sweep_buffer_states_.reserve(
          kMaxEmergencyPullOverSweepTrackedObstacles);
    }
    emergency_pull_over_sweep_buffer_active_ = true;
  }
}

double PathBoundDecider::ApplyEmergencyPullOverSweepSafetyBuffer(
    const Obstacle& obstacle, const double base_buffer) {
  if (internal_->planning_status().scenario_status().scenario_type() !=
      pnc::ScenarioType::EMERGENCY_PULL_OVER) {
    emergency_pull_over_sweep_buffer_states_.clear();
    emergency_pull_over_sweep_buffer_active_ = false;
    return base_buffer;
  }

  if (!emergency_pull_over_sweep_buffer_active_) {
    PrepareEmergencyPullOverSweepBufferTracking();
  }

  double tracked_buffer = base_buffer;
  auto state_iter = std::find_if(
      emergency_pull_over_sweep_buffer_states_.begin(),
      emergency_pull_over_sweep_buffer_states_.end(),
      [&obstacle](const EmergencyPullOverSweepBufferState& state) {
        return state.id == obstacle.id();
      });
  if (state_iter != emergency_pull_over_sweep_buffer_states_.end()) {
    tracked_buffer = std::max(base_buffer, state_iter->initial_buffer);
  } else if (emergency_pull_over_sweep_buffer_states_.size() <
             kMaxEmergencyPullOverSweepTrackedObstacles) {
    emergency_pull_over_sweep_buffer_states_.emplace_back();
    auto& new_state = emergency_pull_over_sweep_buffer_states_.back();
    new_state.id = obstacle.id();
    new_state.initial_buffer = base_buffer;
  }
  return tracked_buffer + kEmergencyPullOverSweepExtraLatBuffer;
}

double PathBoundDecider::GetEmergencyPullOverSweepEndSExtraBuffer() const {
  if (internal_->planning_status().scenario_status().scenario_type() !=
      pnc::ScenarioType::EMERGENCY_PULL_OVER) {
    return 0.0;
  }
  return kEmergencyPullOverSweepEndSExtraBuffer;
}

PathBoundDecider::OccPathPlanningSpeedBand
PathBoundDecider::GetOccPathPlanningSpeedBand(const double speed) const {
  if (speed < kOccPathPlanningLowSpeedThreshold) {
    return OccPathPlanningSpeedBand::kUnder10Kmh;
  }
  if (speed < kOccPathPlanningMidSpeedThreshold) {
    return OccPathPlanningSpeedBand::kUnder20Kmh;
  }
  return OccPathPlanningSpeedBand::kOver20Kmh;
}

bool PathBoundDecider::ShouldUseTollGateOccInPathPlanning() const {
  return internal_->planning_status().scenario_status().scenario_type() ==
         pnc::ScenarioType::PLATOON_TOLL_GATE;
}

bool PathBoundDecider::HasCurrentFrameScopedTollGateOcc(
    const IndexedList<std::string, Obstacle>& indexed_obstacles) {
  if (!ShouldUseTollGateOccInPathPlanning() ||
      std::fabs(pnc::TruckStateProvider::speed()) >= kTollGateOccMaxSpeed) {
    return false;
  }
  for (const auto* obstacle : indexed_obstacles.Items()) {
    if (obstacle == nullptr || !obstacle->is_occ()) {
      continue;
    }
    if (!IsWithinPathDeciderScopeObstacle(*obstacle)) {
      continue;
    }
    if (obstacle->sl_boundary().end_s() < adc_frenet_s_) {
      continue;
    }
    return true;
  }
  return false;
}

void PathBoundDecider::UpdateTollGateOccFreespaceContext(
    const bool has_current_frame_scoped_occ) {
  if (!ShouldUseTollGateOccInPathPlanning()) {
    toll_gate_occ_freespace_context_active_ = false;
    toll_gate_occ_freespace_context_lost_start_s_ =
        std::numeric_limits<double>::quiet_NaN();
    return;
  }

  if (toll_gate_occ_state_valid_ || has_current_frame_scoped_occ) {
    toll_gate_occ_freespace_context_active_ = true;
    toll_gate_occ_freespace_context_lost_start_s_ =
        std::numeric_limits<double>::quiet_NaN();
    return;
  }

  if (!toll_gate_occ_freespace_context_active_) {
    return;
  }

  if (!std::isfinite(toll_gate_occ_freespace_context_lost_start_s_)) {
    toll_gate_occ_freespace_context_lost_start_s_ = adc_frenet_s_;
  }

  const double tractor_length =
      pnc::TruckConfigProvider::GetConfig().tractor_config().length();
  const double adc_occupied_length = adc_s_occ_.first - adc_s_occ_.second;
  const double ego_length = std::max(
      tractor_length,
      std::isfinite(adc_occupied_length) ? adc_occupied_length : 0.0);
  if (std::fabs(adc_frenet_s_ -
                toll_gate_occ_freespace_context_lost_start_s_) >
      ego_length) {
    toll_gate_occ_freespace_context_active_ = false;
    toll_gate_occ_freespace_context_lost_start_s_ =
        std::numeric_limits<double>::quiet_NaN();
  }
}

bool PathBoundDecider::ShouldSkipNonOccObstacleSweepInTollGate(
    const Obstacle& obstacle) const {
  return ShouldUseTollGateOccInPathPlanning() &&
         std::fabs(pnc::TruckStateProvider::speed()) < kTollGateOccMaxSpeed &&
         toll_gate_occ_freespace_context_active_ && !obstacle.is_occ();
}

bool PathBoundDecider::IsTollGateInteriorOccConfirmationActive() const {
  return ShouldUseTollGateOccInPathPlanning() &&
         std::fabs(pnc::TruckStateProvider::speed()) < kTollGateOccMaxSpeed &&
         toll_gate_occ_state_valid_;
}

void PathBoundDecider::PrepareTollGateInteriorOccConfirmation(
    const size_t candidate_count) {
  toll_gate_interior_occ_next_states_.clear();
  toll_gate_interior_occ_next_states_.reserve(candidate_count);
  toll_gate_interior_occ_state_matched_.assign(
      toll_gate_interior_occ_states_.size(), false);
  toll_gate_occ_skip_count_ = 0U;
  if (!IsTollGateInteriorOccConfirmationActive()) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    if (!toll_gate_interior_occ_states_.empty()) {
      ADEBUG << "Reset toll-gate interior OCC confirmation: inactive, "
             << "scenario="
             << internal_->planning_status().scenario_status().scenario_type()
             << ", ego_speed=" << pnc::TruckStateProvider::speed()
             << ", toll_gate_occ_state_valid=" << toll_gate_occ_state_valid_
             << ", tracked_count=" << toll_gate_interior_occ_states_.size();
    }
#endif
    ResetTollGateInteriorOccConfirmation();
    return;
  }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Prepare toll-gate interior OCC confirmation: candidate_count="
         << candidate_count << ", tracked_count="
         << toll_gate_interior_occ_states_.size();
#endif
}

void PathBoundDecider::FinalizeTollGateInteriorOccConfirmation() {
  if (!IsTollGateInteriorOccConfirmationActive()) {
    return;
  }
  toll_gate_interior_occ_states_.swap(toll_gate_interior_occ_next_states_);
  toll_gate_interior_occ_next_states_.clear();
  toll_gate_interior_occ_state_matched_.clear();
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Finalize toll-gate interior OCC confirmation: tracked_count="
         << toll_gate_interior_occ_states_.size()
         << ", skip_count=" << toll_gate_occ_skip_count_;
#endif
}

void PathBoundDecider::ResetTollGateInteriorOccConfirmation() {
  toll_gate_interior_occ_states_.clear();
  toll_gate_interior_occ_next_states_.clear();
  toll_gate_interior_occ_state_matched_.clear();
  toll_gate_occ_skip_count_ = 0U;
}

double PathBoundDecider::GetTollGateInteriorOccNearestAbsL(
    const Obstacle& obstacle) const {
  const auto& obstacle_sl = obstacle.sl_boundary();
  if (!std::isfinite(obstacle_sl.start_l()) ||
      !std::isfinite(obstacle_sl.end_l()) ||
      obstacle_sl.end_l() < obstacle_sl.start_l()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (obstacle_sl.start_l() > 0.0) {
    return obstacle_sl.start_l();
  }
  if (obstacle_sl.end_l() < 0.0) {
    return -obstacle_sl.end_l();
  }
  return 0.0;
}

int PathBoundDecider::TollGateInteriorOccConfirmFrames(
    const double nearest_abs_l) const {
  if (nearest_abs_l >= kTollGateInteriorOccBoundaryMinAbsL -
                           pnc::kMathEpsilon) {
    return 0;
  }
  if (nearest_abs_l >= kTollGateInteriorOccOuterZoneMinAbsL) {
    return kTollGateInteriorOccOuterZoneConfirmFrames;
  }
  if (nearest_abs_l >= kTollGateInteriorOccMiddleZoneMinAbsL) {
    return kTollGateInteriorOccMiddleZoneConfirmFrames;
  }
  if (nearest_abs_l >= kTollGateInteriorOccInnerZoneMinAbsL) {
    return kTollGateInteriorOccInnerZoneConfirmFrames;
  }
  return 0;
}

bool PathBoundDecider::MatchTollGateInteriorOccConfirmationState(
    const Obstacle& obstacle, size_t* const matched_index) const {
  if (matched_index == nullptr) {
    return false;
  }
  const auto& obstacle_sl = obstacle.sl_boundary();
  const double current_center_l =
      0.5 * (obstacle_sl.start_l() + obstacle_sl.end_l());
  double best_overlap_s = 0.0;
  size_t best_index = 0U;
  bool has_match = false;
  for (size_t i = 0; i < toll_gate_interior_occ_states_.size(); ++i) {
    if (i < toll_gate_interior_occ_state_matched_.size() &&
        toll_gate_interior_occ_state_matched_[i]) {
      continue;
    }
    const auto& history = toll_gate_interior_occ_states_[i];
    const double overlap_s =
        std::min(obstacle_sl.end_s(), history.end_s) -
        std::max(obstacle_sl.start_s(), history.start_s);
    if (overlap_s < kTollGateInteriorOccSpatialMatchMinSOverlap) {
      continue;
    }
    const double history_center_l =
        0.5 * (history.start_l + history.end_l);
    if (std::fabs(current_center_l - history_center_l) >
        kTollGateInteriorOccSpatialMatchMaxLCenterDiff) {
      continue;
    }
    if (!has_match || overlap_s > best_overlap_s) {
      has_match = true;
      best_overlap_s = overlap_s;
      best_index = i;
    }
  }
  if (!has_match) {
    return false;
  }
  *matched_index = best_index;
  return true;
}

bool PathBoundDecider::IsTollGateNearBoundaryOccInwardIntrusion(
    const Obstacle& obstacle) const {
  if (!toll_gate_occ_state_valid_ || toll_gate_occ_bound_state_.empty()) {
    return false;
  }
  const auto& obstacle_sl = obstacle.sl_boundary();
  const double nearest_abs_l = GetTollGateInteriorOccNearestAbsL(obstacle);
  if (!std::isfinite(nearest_abs_l) ||
      nearest_abs_l < kTollGateInteriorOccBoundaryMinAbsL ||
      nearest_abs_l > kTollGateNearBoundaryOccMaxAbsL ||
      !std::isfinite(obstacle_sl.start_s()) ||
      !std::isfinite(obstacle_sl.end_s()) ||
      obstacle_sl.end_s() <= obstacle_sl.start_s() + pnc::kMathEpsilon) {
    return false;
  }

  const bool is_left_side = obstacle_sl.start_l() > 0.0;
  const bool is_right_side = obstacle_sl.end_l() < 0.0;
  if (!is_left_side && !is_right_side) {
    return false;
  }

  const double obstacle_lat_buffer = GetOccObstacleLatBuffer();
  const double candidate_inner_edge = is_left_side
      ? obstacle_sl.start_l() - obstacle_lat_buffer
      : obstacle_sl.end_l() + obstacle_lat_buffer;
  auto state_iter = std::lower_bound(
      toll_gate_occ_bound_state_.begin(), toll_gate_occ_bound_state_.end(),
      obstacle_sl.start_s(), [](const TollGateOccBoundStatePoint& point,
                                const double s) { return point.s < s; });
  if (state_iter != toll_gate_occ_bound_state_.begin()) {
    --state_iter;
  }

  for (; state_iter != toll_gate_occ_bound_state_.end() &&
         state_iter->s <= obstacle_sl.end_s() + s_resolution_;
       ++state_iter) {
    if (is_left_side && state_iter->left_occ_latched &&
        candidate_inner_edge < state_iter->left_l -
                                   kTollGateNearBoundaryOccInwardIntrusionThreshold) {
      return true;
    }
    if (is_right_side && state_iter->right_occ_latched &&
        candidate_inner_edge > state_iter->right_l +
                                   kTollGateNearBoundaryOccInwardIntrusionThreshold) {
      return true;
    }
  }
  return false;
}

bool PathBoundDecider::ShouldUseTollGateOccAfterInteriorConfirmation(
    const Obstacle& obstacle) {
  if (!IsTollGateInteriorOccConfirmationActive()) {
    return true;
  }
  const double nearest_abs_l = GetTollGateInteriorOccNearestAbsL(obstacle);
  if (!std::isfinite(nearest_abs_l)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate OCC directly enters sweep: obstacle_id="
           << obstacle.id() << ", nearest_abs_l=" << nearest_abs_l
           << ", boundary_min_abs_l="
           << kTollGateInteriorOccBoundaryMinAbsL;
#endif
    return true;
  }
  if (nearest_abs_l < kTollGateInteriorOccInnerZoneMinAbsL) {
    ++toll_gate_occ_skip_count_;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Ignore center-zone toll-gate OCC: obstacle_id="
           << obstacle.id() << ", nearest_abs_l=" << nearest_abs_l
           << ", center_ignore_max_abs_l="
           << kTollGateInteriorOccInnerZoneMinAbsL;
#endif
    return false;
  }
  const auto& obstacle_sl = obstacle.sl_boundary();
  if (!std::isfinite(obstacle_sl.start_s()) ||
      !std::isfinite(obstacle_sl.end_s()) ||
      !std::isfinite(obstacle_sl.start_l()) ||
      !std::isfinite(obstacle_sl.end_l()) ||
      obstacle_sl.end_s() <= obstacle_sl.start_s() + pnc::kMathEpsilon ||
      obstacle_sl.end_l() <= obstacle_sl.start_l() + pnc::kMathEpsilon) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate OCC directly enters sweep: invalid SL geometry, "
           << "obstacle_id=" << obstacle.id() << ", s=["
           << obstacle_sl.start_s() << ", " << obstacle_sl.end_s()
           << "], l=[" << obstacle_sl.start_l() << ", "
           << obstacle_sl.end_l() << "]";
#endif
    return true;
  }

  size_t matched_index = 0U;
  const bool has_spatial_match =
      MatchTollGateInteriorOccConfirmationState(obstacle, &matched_index);
  const auto make_next_state = [&obstacle_sl](
                                   const TollGateInteriorOccConfirmationState::Mode mode,
                                   const int confirmed_frames) {
    TollGateInteriorOccConfirmationState next_state;
    next_state.start_s = obstacle_sl.start_s();
    next_state.end_s = obstacle_sl.end_s();
    next_state.start_l = obstacle_sl.start_l();
    next_state.end_l = obstacle_sl.end_l();
    next_state.confirmed_frames = confirmed_frames;
    next_state.mode = mode;
    return next_state;
  };

  const bool is_near_boundary_occ =
      nearest_abs_l >= kTollGateInteriorOccBoundaryMinAbsL &&
      nearest_abs_l <= kTollGateNearBoundaryOccMaxAbsL;
  const bool is_inward_intrusion =
      is_near_boundary_occ &&
      IsTollGateNearBoundaryOccInwardIntrusion(obstacle);
  const auto has_matching_unconfirmed_intrusion = [&]() {
    return has_spatial_match &&
           toll_gate_interior_occ_states_[matched_index].mode ==
               TollGateInteriorOccConfirmationState::Mode::
                   kNearBoundaryInwardIntrusion;
  };
  const auto has_matching_return = [&]() {
    return has_spatial_match &&
           toll_gate_interior_occ_states_[matched_index].mode ==
               TollGateInteriorOccConfirmationState::Mode::
                   kReturnAfterInwardIntrusion;
  };

  const bool is_outside_interior_zone =
      nearest_abs_l >= kTollGateInteriorOccBoundaryMinAbsL;
  if (is_inward_intrusion ||
      (is_outside_interior_zone &&
       (has_matching_unconfirmed_intrusion() || has_matching_return()))) {
    const bool use_inward_intrusion_mode = is_inward_intrusion;
    const int confirm_frames = use_inward_intrusion_mode
        ? kTollGateNearBoundaryOccInwardIntrusionConfirmFrames
        : kTollGateNearBoundaryOccReturnConfirmFrames;
    const auto mode = use_inward_intrusion_mode
        ? TollGateInteriorOccConfirmationState::Mode::
              kNearBoundaryInwardIntrusion
        : TollGateInteriorOccConfirmationState::Mode::
              kReturnAfterInwardIntrusion;
    const bool matched_same_mode = has_spatial_match &&
        toll_gate_interior_occ_states_[matched_index].mode == mode;
    const int consecutive_frames = matched_same_mode
        ? std::min(confirm_frames,
                   toll_gate_interior_occ_states_[matched_index]
                           .confirmed_frames +
                       1)
        : 1;
    if (has_spatial_match) {
      toll_gate_interior_occ_state_matched_[matched_index] = true;
    }
    if (consecutive_frames >= confirm_frames) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "Toll-gate near-boundary OCC confirmation passed: obstacle_id="
             << obstacle.id() << ", nearest_abs_l=" << nearest_abs_l
             << ", inward_intrusion=" << use_inward_intrusion_mode
             << ", confirm_frames=" << confirm_frames
             << ", consecutive_frames=" << consecutive_frames;
#endif
      return true;
    }
    toll_gate_interior_occ_next_states_.emplace_back(
        make_next_state(mode, consecutive_frames));
    ++toll_gate_occ_skip_count_;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Skip unconfirmed toll-gate near-boundary OCC: obstacle_id="
           << obstacle.id() << ", nearest_abs_l=" << nearest_abs_l
           << ", inward_intrusion=" << use_inward_intrusion_mode
           << ", confirm_frames=" << confirm_frames
           << ", consecutive_frames=" << consecutive_frames
           << ", matched=" << has_spatial_match;
#endif
    return false;
  }

  const int interior_confirm_frames =
      TollGateInteriorOccConfirmFrames(nearest_abs_l);
  if (interior_confirm_frames == 0) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate OCC directly enters sweep: obstacle_id="
           << obstacle.id() << ", nearest_abs_l=" << nearest_abs_l
           << ", boundary_min_abs_l="
           << kTollGateInteriorOccBoundaryMinAbsL;
#endif
    return true;
  }

  const bool matched_interior = has_spatial_match &&
      toll_gate_interior_occ_states_[matched_index].mode ==
          TollGateInteriorOccConfirmationState::Mode::kInterior;
  int interior_consecutive_frames = 1;
  if (matched_interior) {
    interior_consecutive_frames = std::min(
        interior_confirm_frames,
        toll_gate_interior_occ_states_[matched_index].confirmed_frames + 1);
    toll_gate_interior_occ_state_matched_[matched_index] = true;
  }
  toll_gate_interior_occ_next_states_.emplace_back(make_next_state(
      TollGateInteriorOccConfirmationState::Mode::kInterior,
      interior_consecutive_frames));
  if (interior_consecutive_frames >= interior_confirm_frames) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate interior OCC confirmation passed: obstacle_id="
           << obstacle.id() << ", nearest_abs_l=" << nearest_abs_l
           << ", confirm_frames=" << interior_confirm_frames
           << ", consecutive_frames=" << interior_consecutive_frames
           << ", matched=" << matched_interior << ", s=[" << obstacle_sl.start_s()
           << ", " << obstacle_sl.end_s() << "], l=["
           << obstacle_sl.start_l() << ", " << obstacle_sl.end_l() << "]";
#endif
    return true;
  }
  ++toll_gate_occ_skip_count_;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Skip unconfirmed toll-gate interior OCC: obstacle_id="
         << obstacle.id() << ", nearest_abs_l=" << nearest_abs_l
         << ", confirm_frames=" << interior_confirm_frames
         << ", consecutive_frames=" << interior_consecutive_frames
         << ", matched=" << matched_interior << ", s=[" << obstacle_sl.start_s()
         << ", " << obstacle_sl.end_s() << "], l=[" << obstacle_sl.start_l()
         << ", " << obstacle_sl.end_l() << "]";
#endif
  return false;
}

bool PathBoundDecider::ShouldUseNonTollGateOccInPathPlanning(
    const Obstacle& obstacle) {
  if (!non_toll_occ_policy_active_ ||
      !IsNonTollGateOccSpatiallyValid(obstacle)) {
    return false;
  }

  ++non_toll_occ_policy_candidate_count_;
  const auto speed_band =
      GetOccPathPlanningSpeedBand(std::fabs(pnc::TruckStateProvider::speed()));
  const int confirm_frames = NonTollGateOccConfirmFrames(speed_band);
  const int release_hold_frames = NonTollGateOccReleaseHoldFrames(speed_band);

  size_t matched_index = 0U;
  const bool matched =
      MatchNonTollGateOccTemporalState(obstacle, &matched_index);
  NonTollOccObservationState next_state;
  const auto& obstacle_sl = obstacle.sl_boundary();
  next_state.start_s = obstacle_sl.start_s();
  next_state.end_s = obstacle_sl.end_s();
  next_state.start_l = obstacle_sl.start_l();
  next_state.end_l = obstacle_sl.end_l();
  next_state.release_hold_frames = release_hold_frames;
  if (matched) {
    const auto& history = non_toll_occ_states_[matched_index];
    next_state.confirmed_frames = std::min(
        confirm_frames, history.confirmed_frames + 1);
    next_state.confirmed =
        history.confirmed || next_state.confirmed_frames >= confirm_frames;
    non_toll_occ_state_matched_[matched_index] = true;
  } else {
    next_state.confirmed_frames = 1;
    next_state.confirmed = next_state.confirmed_frames >= confirm_frames;
  }
  non_toll_occ_next_states_.emplace_back(next_state);

  if (next_state.confirmed) {
    ++non_toll_occ_policy_confirmed_count_;
    return true;
  }
  ++non_toll_occ_policy_pending_count_;
  return false;
}

bool PathBoundDecider::ShouldUseOccInPathPlanning(
    const Obstacle& obstacle) {
  if (!obstacle.is_occ()) {
    return true;
  }
  if (ShouldUseTollGateOccInPathPlanning()) {
    return ShouldUseTollGateOccAfterInteriorConfirmation(obstacle);
  }
  return ShouldUseNonTollGateOccInPathPlanning(obstacle);
}
double PathBoundDecider::GetOccObstacleLatBuffer(
    const Obstacle& obstacle, const double default_buffer) const {
  if (!obstacle.is_occ()) {
    return default_buffer;
  }
  return GetOccObstacleLatBuffer();
}

double PathBoundDecider::GetOccObstacleLatBuffer() const {
  const auto scenario_type =
      internal_->planning_status().scenario_status().scenario_type();
  if (pnc::TruckStateProvider::speed() < kOccPathPlanningLowSpeedThreshold &&
      (scenario_type == pnc::ScenarioType::PLATOON_TOLL_GATE ||
       scenario_type == pnc::ScenarioType::PLATOON)) {
    return 0.15; // note 0911: reduced buffer from 0.17 to 0.13. original is 0.10 but seems not enough, 0916 change to 0.15
  }
  return 0.2;
}

void PathBoundDecider::ResetNonTollGateOccTemporalPolicy(
    const NonTollOccPolicyResetReason reset_reason) {
  non_toll_occ_states_.clear();
  non_toll_occ_next_states_.clear();
  non_toll_occ_state_matched_.clear();
  non_toll_occ_reference_line_id_.clear();
  non_toll_occ_previous_adc_s_ = 0.0;
  non_toll_occ_state_valid_ = false;
  non_toll_occ_policy_active_ = false;
  non_toll_occ_policy_virtual_hold_edge_count_ = 0U;
  non_toll_occ_policy_reset_reason_debug_ =
      static_cast<double>(reset_reason);
}

int PathBoundDecider::NonTollGateOccConfirmFrames(
    const OccPathPlanningSpeedBand speed_band) const {
  switch (speed_band) {
    case OccPathPlanningSpeedBand::kUnder10Kmh:
      return kNonTollOccConfirmFramesUnder10Kmh;
    case OccPathPlanningSpeedBand::kUnder20Kmh:
      return kNonTollOccConfirmFramesUnder20Kmh;
    case OccPathPlanningSpeedBand::kOver20Kmh:
      return std::numeric_limits<int>::max();
  }
  return std::numeric_limits<int>::max();
}

int PathBoundDecider::NonTollGateOccReleaseHoldFrames(
    const OccPathPlanningSpeedBand speed_band) const {
  switch (speed_band) {
    case OccPathPlanningSpeedBand::kUnder10Kmh:
      return kNonTollOccReleaseHoldFramesUnder10Kmh;
    case OccPathPlanningSpeedBand::kUnder20Kmh:
      return kNonTollOccReleaseHoldFramesUnder20Kmh;
    case OccPathPlanningSpeedBand::kOver20Kmh:
      return 0;
  }
  return 0;
}

void PathBoundDecider::PrepareNonTollGateOccTemporalPolicy(
    const size_t candidate_count) {
  non_toll_occ_next_states_.clear();
  non_toll_occ_next_states_.reserve(candidate_count);
  non_toll_occ_state_matched_.assign(non_toll_occ_states_.size(), false);
  non_toll_occ_policy_candidate_count_ = 0U;
  non_toll_occ_policy_confirmed_count_ = 0U;
  non_toll_occ_policy_pending_count_ = 0U;
  non_toll_occ_policy_hold_count_ = 0U;
  non_toll_occ_policy_virtual_hold_edge_count_ = 0U;
  non_toll_occ_policy_lateral_roi_reject_count_ = 0U;
  non_toll_occ_policy_max_forward_kappa_debug_ = 0.0;
  non_toll_occ_policy_lateral_roi_debug_ = 0.0;
  non_toll_occ_policy_reset_reason_debug_ =
      static_cast<double>(NonTollOccPolicyResetReason::kNone);

  const auto scenario_type =
      internal_->planning_status().scenario_status().scenario_type();
  if (!FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario) {
    ResetNonTollGateOccTemporalPolicy(
        NonTollOccPolicyResetReason::kFlagDisabled);
    return;
  }
  if (scenario_type == pnc::ScenarioType::PLATOON_TOLL_GATE) {
    ResetNonTollGateOccTemporalPolicy(NonTollOccPolicyResetReason::kTollGate);
    return;
  }

  const double ego_speed = std::fabs(pnc::TruckStateProvider::speed());
  const auto speed_band = GetOccPathPlanningSpeedBand(ego_speed);
  non_toll_occ_policy_speed_band_debug_ = static_cast<double>(speed_band);
  if (speed_band == OccPathPlanningSpeedBand::kOver20Kmh) {
    ResetNonTollGateOccTemporalPolicy(NonTollOccPolicyResetReason::kHighSpeed);
    non_toll_occ_policy_speed_band_debug_ = static_cast<double>(speed_band);
    return;
  }

  if (reference_line_info_ == nullptr) {
    ResetNonTollGateOccTemporalPolicy(
        NonTollOccPolicyResetReason::kInvalidReferenceLine);
    return;
  }

  non_toll_occ_policy_max_forward_kappa_debug_ =
      MaxFilteredKappaInForwardRange(kNonTollOccKappaCheckDistance);
  non_toll_occ_policy_lateral_roi_debug_ = GetNonTollGateOccLateralRoi();
  if (non_toll_occ_policy_max_forward_kappa_debug_ >
      kNonTollOccMaxReliableKappa + pnc::kMathEpsilon) {
    ResetNonTollGateOccTemporalPolicy(
        NonTollOccPolicyResetReason::kLargeKappa);
    return;
  }

  const std::string& reference_line_id =
      reference_line_info_->reference_line().id();
  if (non_toll_occ_state_valid_ &&
      reference_line_id != non_toll_occ_reference_line_id_) {
    ResetNonTollGateOccTemporalPolicy(
        NonTollOccPolicyResetReason::kReferenceLineChanged);
  }
  if (non_toll_occ_state_valid_ &&
      std::fabs(adc_frenet_s_ - non_toll_occ_previous_adc_s_) >
          kNonTollOccReferenceSJumpThreshold) {
    ResetNonTollGateOccTemporalPolicy(
        NonTollOccPolicyResetReason::kReferenceSJump);
  }

  non_toll_occ_policy_active_ = true;
  non_toll_occ_reference_line_id_ = reference_line_id;
  non_toll_occ_previous_adc_s_ = adc_frenet_s_;
}

void PathBoundDecider::FinalizeNonTollGateOccTemporalPolicy() {
  if (non_toll_occ_policy_active_) {
    for (size_t i = 0; i < non_toll_occ_states_.size(); ++i) {
      if (i < non_toll_occ_state_matched_.size() &&
          non_toll_occ_state_matched_[i]) {
        continue;
      }
      auto history = non_toll_occ_states_[i];
      if (!history.confirmed || history.release_hold_frames <= 0) {
        continue;
      }
      --history.release_hold_frames;
      non_toll_occ_next_states_.emplace_back(history);
      ++non_toll_occ_policy_hold_count_;
    }
    non_toll_occ_states_.swap(non_toll_occ_next_states_);
    non_toll_occ_next_states_.clear();
    non_toll_occ_state_matched_.clear();
    non_toll_occ_state_valid_ = true;
  }

  auto* name_value1 = internal_->mutable_debug_info()->mutable_name_value1();
  (*name_value1)["path_bound.non_toll_occ_policy.active"] =
      non_toll_occ_policy_active_ ? 1.0 : 0.0;
  (*name_value1)["path_bound.non_toll_occ_policy.speed_band"] =
      non_toll_occ_policy_speed_band_debug_;
  (*name_value1)["path_bound.non_toll_occ_policy.candidate_count"] =
      static_cast<double>(non_toll_occ_policy_candidate_count_);
  (*name_value1)["path_bound.non_toll_occ_policy.confirmed_count"] =
      static_cast<double>(non_toll_occ_policy_confirmed_count_);
  (*name_value1)["path_bound.non_toll_occ_policy.pending_count"] =
      static_cast<double>(non_toll_occ_policy_pending_count_);
  (*name_value1)["path_bound.non_toll_occ_policy.hold_count"] =
      static_cast<double>(non_toll_occ_policy_hold_count_);
  (*name_value1)["path_bound.non_toll_occ_policy.virtual_hold_edge_count"] =
      static_cast<double>(non_toll_occ_policy_virtual_hold_edge_count_);
  (*name_value1)["path_bound.non_toll_occ_policy.lateral_roi_reject_count"] =
      static_cast<double>(non_toll_occ_policy_lateral_roi_reject_count_);
  (*name_value1)["path_bound.non_toll_occ_policy.max_forward_kappa"] =
      non_toll_occ_policy_max_forward_kappa_debug_;
  (*name_value1)["path_bound.non_toll_occ_policy.lateral_roi"] =
      non_toll_occ_policy_lateral_roi_debug_;
  (*name_value1)["path_bound.non_toll_occ_policy.reset_reason"] =
      non_toll_occ_policy_reset_reason_debug_;
}

bool PathBoundDecider::IsNonTollGateOccSpatiallyValid(
    const Obstacle& obstacle) {
  if (!obstacle.is_occ()) {
    return false;
  }
  const auto& obstacle_sl = obstacle.sl_boundary();
  if (!std::isfinite(obstacle_sl.start_s()) ||
      !std::isfinite(obstacle_sl.end_s()) ||
      !std::isfinite(obstacle_sl.start_l()) ||
      !std::isfinite(obstacle_sl.end_l())) {
    return false;
  }
  if (obstacle_sl.end_s() <= obstacle_sl.start_s() + pnc::kMathEpsilon ||
      obstacle_sl.end_l() <= obstacle_sl.start_l() + pnc::kMathEpsilon) {
    return false;
  }
  if (obstacle_sl.end_s() < adc_frenet_s_ - pnc::kMathEpsilon) {
    return false;
  }
  if (s_range_end_ > adc_frenet_s_ + pnc::kMathEpsilon &&
      obstacle_sl.start_s() > s_range_end_ + pnc::kMathEpsilon) {
    return false;
  }
  const bool within_lateral_roi =
      IsNonTollGateOccWithinLateralRoi(obstacle);
  if (!within_lateral_roi) {
    ++non_toll_occ_policy_lateral_roi_reject_count_;
  }
  return within_lateral_roi;
}

double PathBoundDecider::MaxFilteredKappaInForwardRange(
    const double forward_distance) const {
  if (filted_kappas_.empty() || s_resolution_ <= pnc::kMathEpsilon ||
      forward_distance <= pnc::kMathEpsilon) {
    return 0.0;
  }
  const double start_offset = adc_frenet_s_ - s_range_start_;
  const size_t start_index = start_offset > 0.0
      ? static_cast<size_t>(std::floor(start_offset / s_resolution_))
      : 0U;
  if (start_index >= filted_kappas_.size()) {
    return filted_kappas_.back();
  }
  const size_t forward_count =
      static_cast<size_t>(std::ceil(forward_distance / s_resolution_));
  const size_t end_index = std::min(
      filted_kappas_.size() - 1U, start_index + forward_count);
  double max_kappa = 0.0;
  for (size_t i = start_index; i <= end_index; ++i) {
    max_kappa = std::max(max_kappa, std::fabs(GetFilteredKappa(i)));
  }
  return max_kappa;
}

double PathBoundDecider::GetNonTollGateOccLateralRoi() const {
  const double ego_speed = std::fabs(pnc::TruckStateProvider::speed());
  return ego_speed < kOccPathPlanningLowSpeedThreshold
      ? kNonTollOccLateralRoiUnder10Kmh
      : kNonTollOccLateralRoiUnder20Kmh;
}

bool PathBoundDecider::IsNonTollGateOccWithinLateralRoi(
    const Obstacle& obstacle) const {
  const auto& obstacle_sl = obstacle.sl_boundary();
  double lateral_distance = 0.0;
  if (obstacle_sl.start_l() > 0.0) {
    lateral_distance = obstacle_sl.start_l();
  } else if (obstacle_sl.end_l() < 0.0) {
    lateral_distance = -obstacle_sl.end_l();
  }
  return lateral_distance <=
      GetNonTollGateOccLateralRoi() + pnc::kMathEpsilon;
}

bool PathBoundDecider::MatchNonTollGateOccTemporalState(
    const Obstacle& obstacle, size_t* const matched_index) const {
  if (matched_index == nullptr) {
    return false;
  }
  const auto& obstacle_sl = obstacle.sl_boundary();
  const double curr_center_l =
      0.5 * (obstacle_sl.start_l() + obstacle_sl.end_l());
  double best_overlap_s = 0.0;
  size_t best_index = 0U;
  bool has_match = false;
  for (size_t i = 0; i < non_toll_occ_states_.size(); ++i) {
    if (i < non_toll_occ_state_matched_.size() &&
        non_toll_occ_state_matched_[i]) {
      continue;
    }
    const auto& history = non_toll_occ_states_[i];
    const double overlap_s =
        std::min(obstacle_sl.end_s(), history.end_s) -
        std::max(obstacle_sl.start_s(), history.start_s);
    if (overlap_s < kNonTollOccSpatialMatchMinSOverlap) {
      continue;
    }
    const double history_center_l =
        0.5 * (history.start_l + history.end_l);
    if (std::fabs(curr_center_l - history_center_l) >
        kNonTollOccSpatialMatchMaxLCenterDiff) {
      continue;
    }
    if (!has_match || overlap_s > best_overlap_s) {
      has_match = true;
      best_overlap_s = overlap_s;
      best_index = i;
    }
  }
  if (!has_match) {
    return false;
  }
  *matched_index = best_index;
  return true;
}

void PathBoundDecider::AppendNonTollGateVirtualOccHoldEdges(
    const double obstacle_lon_end_buffer,
    std::vector<ObstacleEdge>* const sorted_obstacles) {
  if (!kEnableNonTollOccVirtualHoldEdges || !non_toll_occ_policy_active_ ||
      sorted_obstacles == nullptr) {
    return;
  }
  const double obstacle_lat_buffer = GetOccObstacleLatBuffer();
  for (size_t i = 0; i < non_toll_occ_states_.size(); ++i) {
    if (i < non_toll_occ_state_matched_.size() &&
        non_toll_occ_state_matched_[i]) {
      continue;
    }
    const auto& history = non_toll_occ_states_[i];
    if (!history.confirmed || history.release_hold_frames <= 0) {
      continue;
    }
    if (history.end_s < adc_frenet_s_ - pnc::kMathEpsilon) {
      continue;
    }
    if (s_range_end_ > adc_frenet_s_ + pnc::kMathEpsilon &&
        history.start_s > s_range_end_ + pnc::kMathEpsilon) {
      continue;
    }
    const std::string virtual_obstacle_id =
        "NON_TOLL_OCC_HOLD_" + std::to_string(i);
    sorted_obstacles->emplace_back(
        1, history.start_s - FLAGS_obstacle_lon_start_buffer,
        history.start_l - obstacle_lat_buffer,
        history.end_l + obstacle_lat_buffer, virtual_obstacle_id);
    sorted_obstacles->emplace_back(
        0, history.end_s + obstacle_lon_end_buffer,
        history.start_l - obstacle_lat_buffer,
        history.end_l + obstacle_lat_buffer, virtual_obstacle_id);
    non_toll_occ_policy_virtual_hold_edge_count_ += 2U;
  }
}

void maxSlidingWindow(const std::vector<double>& origin_nums,
                      const int window_size,
                      std::vector<double>* const result) {
  std::deque<int> mono_deque;
  if (result == nullptr || origin_nums.empty()) {
    return;
  }
  if (origin_nums.size() < window_size) {
    maxSlidingWindow(origin_nums, static_cast<int>(origin_nums.size()), result);
    return;
  }
  for (int i = 0; i < origin_nums.size(); ++i) {
    if (!mono_deque.empty() && mono_deque.front() == i - window_size * 2) {
      mono_deque.pop_front();
    }
    while (!mono_deque.empty() &&
           origin_nums[mono_deque.back()] < origin_nums[i]) {
      mono_deque.pop_back();
    }
    mono_deque.push_back(i);
    if (i >= window_size - 1) {
      result->push_back(origin_nums[mono_deque.front()]);
    }
  }
}

void PrintBound(const std::string& bound_name, const PathBound& bound) {
  int count = 0;
  ADEBUG << "printing bound: " << bound_name 
         << "order, (s, l_min, l_max), ... ";
  for (const auto& p : bound) {
    ADEBUG << count++ << ", " 
           << std::get<0>(p) << ", " 
           << std::get<1>(p) << ", " 
           << std::get<2>(p);
  }
  ADEBUG << "print " << bound_name << " end.";
}

PathBoundDecider::PathBoundDecider(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  task_config_ = config_.path_bound_decider_config();
  bound_filter_ = pnc::MeanFilter(
      static_cast<std::uint_fast8_t>(task_config_.bound_filter_window()));
}

void PathBoundDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
  task_config_ = config_.path_bound_decider_config();
  bound_filter_ = pnc::MeanFilter(
      static_cast<std::uint_fast8_t>(task_config_.bound_filter_window()));
  emergency_pull_over_sweep_buffer_states_.reserve(
      kMaxEmergencyPullOverSweepTrackedObstacles);
}

void PathBoundDecider::Reset() {
  if (toll_gate_avm_center_suppression_active_) {
    ResetTollGateAvmCenterLEma();
    ResetTollGateAvmCenterRamp();
  }
  toll_gate_avm_center_suppression_active_ = false;
  toll_gate_avm_left_center_coverage_ = false;
  toll_gate_avm_right_center_coverage_ = false;
  bound_filter_ = pnc::MeanFilter(
      static_cast<std::uint_fast8_t>(task_config_.bound_filter_window()));
  bound_filter_.Clear();
  ResetTollGateOccBoundaryStabilization();
  toll_gate_occ_freespace_context_active_ = false;
  toll_gate_occ_freespace_context_lost_start_s_ =
      std::numeric_limits<double>::quiet_NaN();
  ResetNonTollGateOccTemporalPolicy(NonTollOccPolicyResetReason::kNone);
  sweep_static_hysteresis_states_.clear();
  sweep_static_hysteresis_next_states_.clear();
  enable_sweep_static_hysteresis_this_frame_ = false;
  has_active_sweep_static_hysteresis_state_ = false;
  emergency_pull_over_sweep_buffer_states_.clear();
  if (emergency_pull_over_sweep_buffer_states_.capacity() <
      kMaxEmergencyPullOverSweepTrackedObstacles) {
    emergency_pull_over_sweep_buffer_states_.reserve(
        kMaxEmergencyPullOverSweepTrackedObstacles);
  }
  emergency_pull_over_sweep_buffer_active_ = false;
}

void PathBoundDecider::PostProcessBound(
    std::vector<std::pair<double, double>>* const lane_bounds,
    std::vector<std::pair<double, double>>* const obstacle_bounds) {
  double lane_bounds_right = std::numeric_limits<double>::lowest();
  double lane_bounds_left = std::numeric_limits<double>::infinity();
  double obs_bounds_right = std::numeric_limits<double>::lowest();
  double obs_bounds_left = std::numeric_limits<double>::infinity();

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  double length = truck_config.tractor_config().length();
  double width = truck_config.tractor_config().width();
  constexpr double kStartPointBuffer = 0.1;
  double left_bound_min = adc_frenet_l_ + width / 2.0 + kStartPointBuffer;
  double right_bound_min = adc_frenet_l_ - width / 2.0 - kStartPointBuffer;
  
  const auto ego_speed_mps = std::clamp(
      pnc::TruckStateProvider::speed(), 5.0 / 3.6, 120.0 / 3.6);
  const double planning_cycle_time_s =
      1.0 / FLAGS_planning_loop_rate;
  int max_size = static_cast<int>(
      std::ceil((length + ego_speed_mps * planning_cycle_time_s) / 0.5) + 1);
  max_size = std::min(max_size, static_cast<int>(lane_bounds->size()));
  max_size = std::min(max_size, static_cast<int>(obstacle_bounds->size()));

  for (int i = 0; i < max_size; ++i) {
    lane_bounds_right = std::fmax(lane_bounds_right, lane_bounds->at(i).first);
    lane_bounds_left = std::fmin(lane_bounds_left, lane_bounds->at(i).second);
    obs_bounds_right = std::fmax(obs_bounds_right, obstacle_bounds->at(i).first);
    obs_bounds_left = std::fmin(obs_bounds_left, obstacle_bounds->at(i).second);
  }

  for (int i = 0; i < max_size; ++i) {
    lane_bounds->at(i).first = std::fmin(lane_bounds_right, right_bound_min);
    lane_bounds->at(i).second = std::fmax(lane_bounds_left, left_bound_min);
    obstacle_bounds->at(i).first = std::fmin(obs_bounds_right, right_bound_min);
    obstacle_bounds->at(i).second = std::fmax(obs_bounds_left, left_bound_min);
  }
}

bool PathBoundDecider::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  ResetRegularPathBoundBlockingDebug();
  // Sanity checks.
  if (frame == nullptr) {
    AERROR << "Frame ptr is nullptr.";
    return false;
  }
  if (reference_line_info == nullptr) {
    AERROR << "ReferenceLineInfo ptr is nullptr.";
    return false;
  }

  Task::Process(reference_line_info, frame);
  has_toll_gate_bilateral_constraint_ = false;

  if (!config_.path_bound_decider_config().enabled()) {
    AERROR << "Skip PathBoundDecider according config.";
    return true;
  }

  auto* path_boundary = reference_line_info->mutable_path_boundary();
  std::string blocking_obstacle_id;
  bool is_bound_clear = true;  // There is no obstacles

  limit_nudge_additional_buffer_by_borrow_side_dynamic_obstacle_ = false;
  CalNudegeBuffer();

  // Initialize some private variables
  InitPathBoundDecider(*frame, *reference_line_info);

  // filt kappas with max sliding window
  FiltTrajectoryKappas(reference_line_info->reference_line(), s_range_start_,
                       s_range_end_, s_resolution_, &filted_kappas_);
  if (filted_kappas_.empty()) {
    AWARN << "Filtered kappas are empty. Fall back to zero kappa.";
  }

  // Get the lateral shift info.
  std::pair<double, double> shift_distance =
      UpdateShiftDistance(reference_line_info->reference_line());
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Shift distance to Left " << std::get<0>(shift_distance) << " m, "
         << "Shift distance to Right " << std::get<1>(shift_distance) << " m.";
#endif

  // Calculate adc bound by adc bounding box and lateral speed.
  std::pair<double, double> adc_bound =
      ADCBoundWithBuffer(*frame, *reference_line_info);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "curr_left_bound_adc = " << std::get<0>(adc_bound)
         << ", curr_right_bound_adc = " << std::get<1>(adc_bound);
#endif

  PathBound lane_bound;
  PathBound obstacles_bound;
  PathBound fallback_bound;
  PathBound fallback_obstacle_bound;

  CalLaneChangeInfo();
  
  if (internal_->planning_status().emergency_pull_over_status().plan_pull_over_path()) {
    /*-----------------------------fallback bound-----------------------------*/
    // Initialize the path boundaries to be an indefinitely large area.
    if (!InitPathBound(&fallback_bound)) {
      AERROR << "Failed to initialize fallback bound.";
      return false;
    }

    bool res = GeneratePullOverFallBackBound(
        *reference_line_info, adc_bound, &fallback_bound);
    if (!res) {
      AERROR << "Can't generate PullOver Fallback lane bound.";
      return false;
    }

    if (adc_frenet_l_ < std::get<1>(fallback_bound[0]) + adc_width_ / 2.0 ||
        adc_frenet_l_ > std::get<2>(fallback_bound[0]) - adc_width_ / 2.0) {
      AERROR << "ADC is out of lane boundary: " << adc_frenet_l_ << " "
             << std::get<1>(fallback_bound[0]) + adc_width_ / 2.0 << " " 
             << std::get<2>(fallback_bound[0]) - adc_width_ / 2.0;
      return false;
    }

    /*-----------------------------regular bound----------------------------*/
    AINFO << "Calculating emergence pull over bound!!";
    if (!InitLaneBoundByFallbackBound(fallback_bound, &lane_bound)) {
      AERROR << "Failed to initialize lane bound.";
      return false;
    }

    if (!InitObstacleBoundByLaneBound(*reference_line_info, lane_bound,
                                      &obstacles_bound)) {
      AERROR << "Failed to initialize obstacle bound.";
      return false;
    }

    res = GenerateEmergencyPullOverBound(
        *reference_line_info, &lane_bound,
        &obstacles_bound, &blocking_obstacle_id, &is_bound_clear);
    if (!res) {
      AERROR << "Can't generate emergency pull over bound.";
      return false;
    }
    // PrintBound("pull over bound", lane_bound);
    // PrintBound("pull over bound", obstacles_bound);
    if (adc_frenet_l_ < std::get<1>(lane_bound[0]) + adc_width_ / 2.0 ||
        adc_frenet_l_ > std::get<2>(lane_bound[0]) - adc_width_ / 2.0) {
      AERROR << "Adc is out of emergency pull over boundary: " << adc_frenet_l_
             << " " << std::get<1>(lane_bound[0]) + adc_width_ / 2.0
             << " " << std::get<2>(lane_bound[0]) - adc_width_ / 2.0;
      return false;
    }

    res = UpdatePullOverPosition(*reference_line_info, &obstacles_bound,
                                 &lane_bound);
    if (!res) {
      AERROR << "Failed to update pullover position.";
      internal_->mutable_planning_status()
          ->clear_path_point_to_pass_through();
      internal_->mutable_planning_status()
          ->mutable_emergency_pull_over_status()
          ->clear_position();
      internal_->mutable_planning_status()->clear_parking_space();  
      internal_->mutable_planning_status()->mutable_parking_space()->set_id(-1); 
    }
    // Draw ego box, pull over position, reference line
    // DrawPullOverInfo(reference_line_info->reference_line());
  } else {
    if (internal_->planning_status()
            .emergency_pull_over_status()
            .has_position()) {
      AINFO << "plan_pull_over_path is finished. ";
      internal_->mutable_planning_status()
          ->clear_path_point_to_pass_through();
      internal_->mutable_planning_status()
          ->mutable_emergency_pull_over_status()
          ->clear_position();
      internal_->mutable_planning_status()->clear_parking_space();
      internal_->mutable_planning_status()->mutable_parking_space()->set_id(-1);
    }
    /*-----------------------------fallback bound-----------------------------*/
    // Initialize the path boundaries to be an indefinitely large area.
    if (!InitPathBound(&fallback_bound)) {
      AERROR << "Failed to initialize fallback bound.";
      return false;
    }
    
    bool res = GenerateRegularFallBackBound(
        *reference_line_info, shift_distance, adc_bound, &fallback_bound);
    if (!res) {
      AERROR << "Can't generate lane bound.";
      return false;
    }

    if (adc_frenet_l_ < std::get<1>(fallback_bound[0]) + adc_width_ / 2.0 ||
        adc_frenet_l_ > std::get<2>(fallback_bound[0]) - adc_width_ / 2.0) {
      AERROR << "Adc is out of lane boundary: " << adc_frenet_l_ << " "
             << std::get<1>(fallback_bound[0]) + adc_width_ / 2.0 << " " 
             << std::get<2>(fallback_bound[0]) - adc_width_ / 2.0;
      return false;
    }
    // PrintBound("fall back lane ", fallback_bound);
    if (!InitObstacleBoundByLaneBound(*reference_line_info, fallback_bound,
                                      &fallback_obstacle_bound)) {
      AERROR << "Failed to initialize obstacle bound.";
      return false;
    }
    // PrintBound("fall back obstacle ", fallback_obstacle_bound);
    /*-----------------------------regular bound----------------------------*/
    ADEBUG << "Calculating regular bound.";
    if (!InitLaneBoundByFallbackBound(fallback_bound, &lane_bound)) {
      AERROR << "Failed to initialize lane bound.";
      return false;
    }

    const bool init_obstacle_bound_success = InitObstacleBoundByLaneBound(
        *reference_line_info, lane_bound, &obstacles_bound);
    RecordRegularPathBoundBlockingDebug(
        BlockingDebugPhase::kRegularInitKappa,
        last_init_obstacle_blocking_result_);
    if (!init_obstacle_bound_success) {
      AERROR << "Failed to initialize obstacle bound.";
      return false;
    }

    res = GenerateRegularBound(*reference_line_info, &lane_bound,
                               &obstacles_bound, &blocking_obstacle_id,
                               &is_bound_clear);
    if (!res) {
      AERROR << "Can't generate regular bound.";
      return false;
    } 
    // SmoothPathBound(&fallback_bound); 
    // SmoothPathBound(&fallback_obstacle_bound);
    // SmoothPathBound(&lane_bound); 
    // SmoothPathBound(&obstacles_bound);   
  }

  // put the bound into the reference_line_info
  std::vector<std::pair<double, double>> fallback_bound_pair;
  std::vector<std::pair<double, double>> fallback_obstacle_bound_pair;
  PathBoundary fallback_boundary;
  for (size_t i = 0; i < fallback_bound.size(); ++i) {
    fallback_bound_pair.emplace_back(std::get<1>(fallback_bound[i]),
                                     std::get<2>(fallback_bound[i]));
  }
  for (size_t i = 0; i < fallback_obstacle_bound.size(); ++i) {
    fallback_obstacle_bound_pair.emplace_back(std::get<1>(fallback_obstacle_bound[i]),
                                     std::get<2>(fallback_obstacle_bound[i]));
  }
  fallback_boundary.set_start_s(std::get<0>(fallback_bound[0]));
  fallback_boundary.set_delta_s(
      config_.path_bound_decider_config().s_resolution());
  fallback_boundary.set_lane_boundary(fallback_bound_pair);
  fallback_boundary.set_obstacle_boundary(fallback_obstacle_bound_pair);
  fallback_boundary.set_path_boundary(fallback_obstacle_bound_pair);
  fallback_boundary.set_blocking_obstacle_id(blocking_obstacle_id);
  fallback_boundary.set_label("fallback");

  path_boundary->push_back(fallback_boundary);
  // no need plot fallback boundary
  // DrawDebugInfo(fallback_boundary, "fallback_boundary");

  std::vector<std::pair<double, double>> lane_bound_pair;
  std::vector<std::pair<double, double>> obstacles_bound_pair;
  std::vector<std::pair<double, double>> path_bound_pair;
  PathBoundary regular_boundary;
  for (size_t i = 0; i < lane_bound.size(); ++i) {
    lane_bound_pair.emplace_back(std::get<1>(lane_bound[i]),
                                 std::get<2>(lane_bound[i]));
  }
  for (size_t i = 0; i < obstacles_bound.size(); ++i) {
    obstacles_bound_pair.emplace_back(std::get<1>(obstacles_bound[i]),
                                      std::get<2>(obstacles_bound[i]));
  }
  PostProcessBound(&lane_bound_pair, &obstacles_bound_pair);
  if (!ApplyPlatoonTurnAroundVirtualBound(
          *reference_line_info, &lane_bound_pair, &obstacles_bound_pair)) {
    AERROR << "Failed to apply platoon turn-around virtual bound.";
    return false;
  }
  GeneratePathBoundary(lane_bound_pair, obstacles_bound_pair, &path_bound_pair);
  
  regular_boundary.set_start_s(std::get<0>(lane_bound[0]));
  regular_boundary.set_delta_s(
      config_.path_bound_decider_config().s_resolution());
  regular_boundary.set_lane_boundary(lane_bound_pair);
  regular_boundary.set_obstacle_boundary(obstacles_bound_pair);
  regular_boundary.set_blocking_obstacle_id(blocking_obstacle_id);
  regular_boundary.set_path_boundary(path_bound_pair);
  regular_boundary.set_label("regular");
  regular_boundary.set_is_path_boundary_clear(is_bound_clear); 
  regular_boundary.set_has_toll_gate_bilateral_constraint(
      has_toll_gate_bilateral_constraint_);

  SetTollGateAvmOccPassThroughPoint(*reference_line_info,
                                    &regular_boundary);

  //-------------path boundary------------------------
  reference_line_info->SetBlockingObstacle(blocking_obstacle_id);
  path_boundary->push_back(regular_boundary);

  //-------------show boundary in chart------------------------
  DrawDebugInfo(regular_boundary, "regular_boundary");
  return true;
}

void PathBoundDecider::AddLaneBoundBufferWhenLaneChangeFollowLeadVehicle(
    double* const left_buffer, double* const right_buffer) {
  if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON &&
      internal_->planning_status().scenario_status().stage_type() == 
          pnc::StageType::PLATOON_FOLLOW_STAGE &&
      internal_->planning_status().lane_change_status().status() == 
          LaneChangeStatus::LANE_CHANGE && 
      pnc::TruckStateProvider::speed() < 50 / 3.6) {
    *left_buffer = 1.0;
    *right_buffer = 1.0;
    return;
  }
  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON ||
      pnc::TruckStateProvider::speed() < 50 / 3.6) {
    *left_buffer = 0.0;
    *right_buffer = 0.0;
    return;
  }

  if (internal_->planning_status().lane_change_status().status() != 
          LaneChangeStatus::LANE_CHANGE) {
    *left_buffer = 0.0;
    *right_buffer = 0.0;
    return;
  }

  if (internal_->planning_status().lane_change_status().turn_signal() 
          == pnc::TurnSignal::TURN_LEFT) {
    *left_buffer = 0.0;
    *right_buffer = 3.0;
    return;
  } else if (internal_->planning_status().lane_change_status().turn_signal() 
                 == pnc::TurnSignal::TURN_RIGHT) {
    *left_buffer = 3.0;
    *right_buffer = 0.0;
    return;
  }

  *left_buffer = 0.0;
  *right_buffer = 0.0;
  return;
}

bool PathBoundDecider::UpdatePullOverPosition(
    const ReferenceLineInfo& reference_line_info, 
    PathBound* const path_bound, PathBound* const lane_bound) const {
  auto* pull_over_status = internal_->mutable_planning_status()
                               ->mutable_emergency_pull_over_status();
  auto* path_point_to_pass_through = internal_->mutable_planning_status()
                                         ->mutable_path_point_to_pass_through();
  
  internal_->mutable_planning_status()->clear_parking_space();

  auto* parking_space = internal_->mutable_planning_status()->mutable_parking_space();
  parking_space->set_id(-1);

  constexpr int kTrimBuff = 40;
  int curr_idx = -1;
  

  if (pull_over_status->has_position()) {
    double x_vhe = pull_over_status->position().x();
    double y_vhe = pull_over_status->position().y();
    double theta_vhe = pull_over_status->theta();
    auto localize_pose = pnc::TruckStateProvider::localize_pose();
    ADEBUG << "pull over point local (" << x_vhe << ", " << y_vhe << ", "
           << theta_vhe << ")";
    if (!FLAGS_use_utm_coordinate) {
      pnc::TransformLocalToVehicleCoord(localize_pose.x, localize_pose.y,
                                        localize_pose.heading, &x_vhe, &y_vhe,
                                        &theta_vhe);
    }
    
    ADEBUG << "ego pose is " << localize_pose.x << ", " << localize_pose.y
           << ", " << localize_pose.heading;
    ADEBUG << "pull over point veh(" << x_vhe << ", " << y_vhe << ", " << theta_vhe
           << ").";
    curr_idx =
        IsPointWithinPathBound(reference_line_info, x_vhe, y_vhe, *path_bound);
    path_point_to_pass_through->set_x(x_vhe);
    path_point_to_pass_through->set_y(y_vhe);
    path_point_to_pass_through->set_theta(theta_vhe);

    GenerateEmergencyPullOverPolygon();

    ADEBUG << "curr_idx is " << curr_idx;
  }
  if (curr_idx < 0) {
    ADEBUG << "Search pull over position ...";
    parking_space->set_id(-1);
    std::tuple<double, double, double, int> pull_over_configuration;
    if (!SearchPullOverPosition(reference_line_info, *path_bound,
                                &pull_over_configuration)) {
      ADEBUG << "Failed to find a proper pull-over position.";           
      return false;
    }

    path_point_to_pass_through->set_x(std::get<0>(pull_over_configuration));
    path_point_to_pass_through->set_y(std::get<1>(pull_over_configuration));
    path_point_to_pass_through->set_theta(std::get<2>(pull_over_configuration));

    GenerateEmergencyPullOverPolygon();

    double local_pull_over_x = std::get<0>(pull_over_configuration);
    double local_pull_over_y = std::get<1>(pull_over_configuration);
    double local_pull_over_theta = std::get<2>(pull_over_configuration);

    curr_idx = std::get<3>(pull_over_configuration);

    auto localize_pose = pnc::TruckStateProvider::localize_pose();
    if (!FLAGS_use_utm_coordinate) {
      pnc::TransformVehicleToLocalCoord(
          localize_pose.x, localize_pose.y, localize_pose.heading,
          &local_pull_over_x, &local_pull_over_y, &local_pull_over_theta);
    }
    ADEBUG << "local_pull_over_xy:(" << local_pull_over_x << ","
           << local_pull_over_y << ").";
    ADEBUG << "local_pull_over_theta:" << local_pull_over_theta;

    // If have found a pull-over position, update planning-context
    pull_over_status->mutable_position()->set_x(local_pull_over_x);
    pull_over_status->mutable_position()->set_y(local_pull_over_y);
    pull_over_status->set_theta(local_pull_over_theta);
    // pull_over_status->set_length_front(FLAGS_obstacle_lon_start_buffer);
    // pull_over_status->set_length_back(FLAGS_obstacle_lon_end_buffer);
    // pull_over_status->set_width_left(adc_width_/2.0);
    // pull_over_status->set_width_right(adc_width_/2.0);
    TrimPathBounds(std::get<3>(pull_over_configuration) + kTrimBuff, path_bound);
    TrimPathBounds(std::get<3>(pull_over_configuration) + kTrimBuff, lane_bound);
  }
  TrimPathBounds(curr_idx + kTrimBuff, path_bound);
  TrimPathBounds(curr_idx + kTrimBuff, lane_bound);
  return true;
}

bool PathBoundDecider::GenerateEmergencyPullOverPolygon() const {
  if (!internal_->planning_status()
           .emergency_pull_over_status()
           .has_position()) {
    internal_->mutable_planning_status()->mutable_parking_space()->set_id(-1);
    return false;
  }
  auto pull_over_status =
      internal_->planning_status().emergency_pull_over_status();
  auto path_point_to_pass_through =
      internal_->planning_status().path_point_to_pass_through();
  auto* parking_space =
      internal_->mutable_planning_status()->mutable_parking_space();

  parking_space->set_id(0);

  double pull_over_x = path_point_to_pass_through.x();
  double pull_over_y = path_point_to_pass_through.y();
  double pull_over_theta = path_point_to_pass_through.theta();

  double dx = (pull_over_status.length_front() - pull_over_status.length_back()) / 2.0;
  double dy = (pull_over_status.width_left() - pull_over_status.width_right()) / 2.0;
  double center_x = pull_over_x + dx * std::cos(pull_over_theta) - dy * std::sin(pull_over_theta);
  double center_y = pull_over_y + dx * std::sin(pull_over_theta) + dy * std::cos(pull_over_theta);
  double length = pull_over_status.length_front() + pull_over_status.length_back();
  double width = pull_over_status.width_left() + pull_over_status.width_right();

  auto box = pnc::Box2d(center_x, center_y, pull_over_theta, length, width);
  for (const auto& corner : box.corners()) {
    auto* point3d = parking_space->add_polygon();
    point3d->set_x(corner.x());
    point3d->set_y(corner.y());
    point3d->set_z(0.0);
  }
  return true;
}

void PathBoundDecider::FindEmergencyPullOverS(
    const ReferenceLineInfo& reference_line_info, double* pull_over_s) const{
  const double adc_end_s = reference_line_info.tractor_sl_boundary().end_s();

  const double min_turn_radius = pnc::TruckConfigProvider::GetConfig()
                                     .tractor_config()
                                     .min_turn_radius();
  const double adjust_factor =
      config_.path_bound_decider_config()
          .pull_over_approach_lon_distance_adjust_factor();
  const double pull_over_distance = min_turn_radius * 2 * adjust_factor;
  *pull_over_s = adc_end_s + pull_over_distance; 
}

bool PathBoundDecider::SearchPullOverPosition(
    const ReferenceLineInfo& reference_line_info,
    const PathBound& path_bound,
    std::tuple<double, double, double, int>* const pull_over_configuration) const {
  if (pull_over_configuration == nullptr || path_bound.empty()) {
    return false;
  }
  auto* pull_over_status =
      internal_->mutable_planning_status()->mutable_emergency_pull_over_status();
  double pull_over_s = 0.0;
  FindEmergencyPullOverS(reference_line_info, &pull_over_s);
  ADEBUG << "pull_over_s is " << pull_over_s;
  if (!std::isfinite(pull_over_s)) {
    return false;
  }
  int idx = 0;
  // 1. Locate the first point after emergency_pull_over s.
  while (idx < static_cast<int>(path_bound.size()) &&
         std::get<0>(path_bound[idx]) < pull_over_s) {
    ++idx;
  }
  ADEBUG << "idx of pull_over_s is " << idx;
  if (idx < 0 || idx >= static_cast<int>(path_bound.size())) {
    AERROR << "Failed to find path_bound index for pull over s";
    ADEBUG << "path bound size is " << path_bound.size();
    return false;
  }
  const double lon_search_coeff =
      config_.path_bound_decider_config().pull_over_lon_search_coeff();
  const double lat_search_coeff =
      config_.path_bound_decider_config().pull_over_lat_search_coeff();

  // Search for a feasible location for pull-over.
  const double pull_over_space_length =
      lon_search_coeff * adc_length_ +
      config_.path_bound_decider_config().pull_over_obstacle_buffer();
  const double pull_over_space_width = lat_search_coeff * adc_width_;
  if (!std::isfinite(pull_over_space_length) ||
      !std::isfinite(pull_over_space_width) || pull_over_space_length <= 0.0 ||
      pull_over_space_width <= 0.0) {
    return false;
  }
  ADEBUG << "pull_over_space_length is " << pull_over_space_length
         << ", pull_over_space_width is " << pull_over_space_width;
  // 2. Find a window that is close to road-edge.
  // (not in any intersection)
  bool has_a_feasible_window = false;
  while (idx < static_cast<int>(path_bound.size()) &&
          std::get<0>(path_bound.back()) - std::get<0>(path_bound[idx]) >
              pull_over_space_length) {
    int j = idx;
    bool is_feasible_window = true;

    // Check if the point of idx is within intersection.
    double pt_ref_line_s = std::get<0>(path_bound[idx]);
    double pt_ref_line_l = 0.0;
    pnc::SLPoint pt_sl;
    pt_sl.set_s(pt_ref_line_s);
    pt_sl.set_l(pt_ref_line_l);

    pnc::Vec2d pt_xy;
    reference_line_info.reference_line().SLToXY(pt_sl, &pt_xy);
    ADEBUG << "Pull-over position might be around (x, y):(" << pt_xy.x() << ", "
           << pt_xy.y() << "), (s, l):(" << pt_sl.s() << ", " << pt_sl.l() << ")";
    // TODO: get ramp entrance/exit infos and check if point[idx] is around ramp

    while (j < static_cast<int>(path_bound.size()) &&
           std::get<0>(path_bound[j]) - std::get<0>(path_bound[idx]) <
               pull_over_space_length) {
      double curr_s = std::get<0>(path_bound[j]);
      double curr_right_bound = std::fabs(std::get<1>(path_bound[j]));
      double curr_road_left_width = 0;
      double curr_road_right_width = 0;
      reference_line_info.reference_line().GetRoadWidth(
          curr_s, &curr_road_left_width, &curr_road_right_width);
      // ADEBUG << "s[" << curr_s << "] curr_road_left_width["
      //        << curr_road_left_width << "] curr_road_right_width["
      //        << curr_road_right_width << "]";
      if (curr_road_right_width - curr_right_bound >
          config_.path_bound_decider_config().pull_over_road_edge_buffer()) {
        AERROR << "Not close enough to road-edge. Not feasible for pull-over.";
        is_feasible_window = false;
        break;
      }
      const double right_bound = std::get<1>(path_bound[j]);
      const double left_bound = std::get<2>(path_bound[j]);
      // ADEBUG << "left_bound[" << left_bound << "] right_bound[" << right_bound
      //        << "]";
      if (left_bound - right_bound < pull_over_space_width) {
        AERROR << "Not wide enough to fit ADC. Not feasible for pull-over.";
        is_feasible_window = false;
        break;
      }

      j = j + 1;
    }
    if (j < 0) {
      AERROR << "j is less than zero.";
      return false;
    }
    ADEBUG << "is_feasible_window? " << is_feasible_window;
    if (is_feasible_window) {
      const auto& reference_line = reference_line_info.reference_line();
      // estimate pull over point to have the vehicle keep same safety distance
      // to front and back
      const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
      double back_edge_to_base = truck_config.tractor_config().back_overhang_length();
      if (reference_line_info.truck_state().trailer_state_valid() &&
          !FLAGS_path_plan_ignore_trailer) {
        back_edge_to_base =
            truck_config.trailer_config().length() -
            truck_config.trailer_config().front_overhang_length();
      }

      // const double back_clear_to_total_length_ratio =
      //     (0.5 * (lon_search_coeff - 1.0) * adc_length_ +
      //      back_edge_to_base +
      //      config_.path_bound_decider_config().pull_over_obstacle_buffer()) /
      //     adc_length_ / lon_search_coeff;
      const double back_clear_to_total_length_ratio =
          1 - (0.5 * (lon_search_coeff - 1.0) * adc_length_ +
               truck_config.tractor_config().front_overhang_length() +
               truck_config.tractor_config().wheel_base()) /
                  pull_over_space_length;
      int start_idx = idx;
      int end_idx = j;

      const double candidate_idx =
          back_clear_to_total_length_ratio * static_cast<double>(end_idx) +
          (1.0 - back_clear_to_total_length_ratio) *
              static_cast<double>(start_idx);
      if (!std::isfinite(candidate_idx) || candidate_idx < start_idx ||
          candidate_idx >= end_idx || candidate_idx >= path_bound.size()) {
        return false;
      }
      const auto pull_over_idx = static_cast<size_t>(candidate_idx);
      ADEBUG << "start_idx = " << start_idx << ", end_idx = " << end_idx
             << ", pull_over_idx = " << pull_over_idx
             << ", back_clear_to_total_length_ratio = "
             << back_clear_to_total_length_ratio;
      const auto& pull_over_point = path_bound[pull_over_idx];
      const double pull_over_s = std::get<0>(pull_over_point);
      const double pull_over_l =
          std::get<1>(pull_over_point) + pull_over_space_width / 2.0 +
          config_.path_bound_decider_config().pull_over_lateral_offset();
      pnc::SLPoint pull_over_sl_point;
      pull_over_sl_point.set_s(pull_over_s);
      pull_over_sl_point.set_l(pull_over_l);

      pnc::Vec2d pull_over_xy_point;
      if (!reference_line.SLToXY(pull_over_sl_point, &pull_over_xy_point) ||
          !std::isfinite(pull_over_xy_point.x()) ||
          !std::isfinite(pull_over_xy_point.y())) {
        return false;
      }
      has_a_feasible_window = true;
      const double pull_over_x = pull_over_xy_point.x();
      const double pull_over_y = pull_over_xy_point.y();

      // set the pull over theta to be the nearest lane theta rather than
      // reference line theta in case of reference line theta not aligned with
      // the lane
      const auto& reference_point =
          reference_line.GetReferencePoint(pull_over_s);
      double pull_over_theta = reference_point.theta();
      // hdmap::LaneInfoConstPtr lane;
      // double s = 0.0;
      // double l = 0.0;
      // auto point =
      //     common::util::PointFactory::ToPointENU(pull_over_x, pull_over_y);
      // if (HDMapUtil::BaseMap().GetNearestLaneWithHeading(
      //         point, 5.0, pull_over_theta, M_PI_2, &lane, &s, &l) == 0) {
      //   pull_over_theta = lane->Heading(s);
      // }
      ADEBUG << "pull_over_sl_point:(" << pull_over_sl_point.s() << ","
             << pull_over_sl_point.l() << ").";
      ADEBUG << "pull_over_xy_point:(" << pull_over_x << "," << pull_over_y
             << ").";
      ADEBUG << "pull_over_theta: " << pull_over_theta;
      ADEBUG << "pull_over_idx: " << pull_over_idx;

      *pull_over_configuration =
          std::make_tuple(pull_over_x, pull_over_y, pull_over_theta,
                          static_cast<int>(pull_over_idx));

      double length_front = pull_over_space_length * (1 - back_clear_to_total_length_ratio);
      double length_back = back_clear_to_total_length_ratio * pull_over_space_length;
      double width_left = lat_search_coeff * adc_width_ / 2.0;
      double width_right = lat_search_coeff * adc_width_ / 2.0;

      pull_over_status->set_length_front(length_front);
      pull_over_status->set_length_back(length_back);
      pull_over_status->set_width_left(width_left);
      pull_over_status->set_width_right(width_right);

      ADEBUG << " front length " << pull_over_status->length_front() 
             << " back length " << pull_over_status->length_back()
             << " left width " << pull_over_status->width_left() 
             << " right width " << pull_over_status->width_right();
      break;
    }

    idx = idx + 1;
  }
  ADEBUG << "has_a_feasible_window ? " << has_a_feasible_window;
  return has_a_feasible_window;
}

int PathBoundDecider::IsPointWithinPathBound(
    const ReferenceLineInfo& reference_line_info, const double x,
    const double y, const PathBound& path_bound) const {
  pnc::SLPoint point_sl;
  reference_line_info.reference_line().XYToSL({x, y}, &point_sl);
  if (point_sl.s() > std::get<0>(path_bound.back()) ||
      point_sl.s() < std::get<0>(path_bound.front()) - 20.0) {
    ADEBUG << "Longitudinally outside the boundary.";
    return -1;
  }
  int idx_after = 0;
  while (idx_after < static_cast<int>(path_bound.size()) &&
         std::get<0>(path_bound[idx_after]) < point_sl.s()) {
    ++idx_after;
  }
  ADEBUG << "The idx_after = " << idx_after;
  ADEBUG << "The boundary is: "
         << "[" << std::get<1>(path_bound[idx_after]) << ", "
         << std::get<2>(path_bound[idx_after]) << "].";
  ADEBUG << "The point is at: " << point_sl.l();
  int idx_before = std::max(idx_after - 1, 0);
  double point_left_l = point_sl.l() + adc_width_ / 2.0 +
                        config_.path_bound_decider_config().adc_bound_buffer();
  double point_right_l = point_sl.l() - adc_width_ / 2.0 -
                        config_.path_bound_decider_config().adc_bound_buffer();
  ADEBUG << "point_right_l " << point_right_l << ", point_left_l " << point_left_l;
  ADEBUG << "std::get<1>(path_bound[idx_before]) " << std::get<1>(path_bound[idx_before]);
  ADEBUG << "std::get<2>(path_bound[idx_before]) " << std::get<2>(path_bound[idx_before]);
  ADEBUG << "std::get<1>(path_bound[idx_after]) " << std::get<1>(path_bound[idx_after]);
  ADEBUG << "std::get<2>(path_bound[idx_after]) " << std::get<2>(path_bound[idx_after]);
  const double lat_buffer = 1.0;
  if (std::get<1>(path_bound[idx_before]) <= point_right_l + lat_buffer &&
      std::get<2>(path_bound[idx_before]) >= point_left_l - lat_buffer &&
      std::get<1>(path_bound[idx_after]) <= point_right_l + lat_buffer &&
      std::get<2>(path_bound[idx_after]) >= point_left_l - lat_buffer) {
    return idx_after;
  }
  ADEBUG << "Laterally outside the boundary.";
  return -1;
}

void PathBoundDecider::InitPathBoundDecider(
    const Frame& frame, const ReferenceLineInfo& reference_line_info) {
  pnc::TrajectoryPoint planning_start_point = frame.planning_start_point();
  const auto& reference_line = reference_line_info.reference_line();

  left_lane_bound_soft_ = true;
  right_lane_bound_soft_ = true;

  auto adc_sl_info = reference_line.ToFrenetFrame(planning_start_point);
  adc_frenet_s_ = adc_sl_info.first.at(0);
  adc_frenet_l_ = adc_sl_info.second.at(0);
  adc_frenet_sd_ = adc_sl_info.first.at(1);
  adc_frenet_ld_ = adc_sl_info.second.at(1) * adc_frenet_sd_;
  

  const double start_x = planning_start_point.path_point().x();
  const double start_y = planning_start_point.path_point().y();
  const pnc::PathPoint matched_reference_pt = 
      pnc::PathMatcher::MatchToPath(reference_line.reference_points(), 
                                    start_x, start_y);
  double l = std::hypot(start_x - matched_reference_pt.x(), 
                        start_y - matched_reference_pt.y());
  const double dx = start_x - matched_reference_pt.x();
  const double dy = start_y - matched_reference_pt.y();
  const double cross = dy * std::cos(matched_reference_pt.theta()) - 
                       dx * std::sin(matched_reference_pt.theta());
  l = (cross > 0.0 ? 1.0 : -1.0) * l;

  adc_frenet_s_ = matched_reference_pt.s();
  trailer_start_s_ = adc_frenet_s_;
  adc_frenet_l_ = l;

  ADEBUG << "adc_frenet_s_ = " << adc_frenet_s_
         << ", adc_frenet_l_ = " << adc_frenet_l_
         << ",  adc_frenet_sd_ = " << adc_frenet_sd_
         << ", adc_frenet_ld_ = " << adc_frenet_ld_;

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  adc_length_ = truck_config.tractor_config().length();
  adc_width_ = truck_config.tractor_config().width();

  if (reference_line_info.truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    trailer_start_s_ = std::fmax(
        0.0, trailer_start_s_ - truck_config.trailer_config().length() +
                 truck_config.trailer_config().front_overhang_length());

    adc_length_ = truck_config.tractor_config().wheel_base() +
                  truck_config.tractor_config().front_overhang_length() +
                  truck_config.trailer_config().length() - 
                  truck_config.trailer_config().front_overhang_length();

    adc_width_ = std::fmax(truck_config.trailer_config().width(),
                           truck_config.tractor_config().width());
  }
  ADEBUG << "adc_width_ = " << adc_width_ << ", adc_length_ = " << adc_length_;

  s_range_start_ = trailer_start_s_;
  double max_speed_limit = FLAGS_enable_map_speed_limit ? 
      reference_line.max_speed_limit() : 90.0 /3.6;

  double s_range_end_to_turn = std::numeric_limits<double>::max();
  // if (internal_->planning_status().lane_change_status().status() 
  //         == LaneChangeStatus::LANE_CHANGE) {
  //   std::vector<double> distances;
  //   reference_line_info.reference_line().DistanceToTurn(s_range_start_, &distances);
  //   if (!distances.empty()) {
  //     double dis = distances.front();
  //     if (dis > pnc::kMathEpsilon) {
  //       s_range_end_to_turn = s_range_start_ + dis + 20.0;
  //     }
  //   }
  // }

  s_range_end_ =
      std::fmin(s_range_end_to_turn,
          std::fmin(reference_line.length(),
                adc_frenet_s_ + std::fmax(task_config_.s_horizon(),
                                          max_speed_limit * FLAGS_trajectory_time_length)));
  
  s_resolution_ = task_config_.s_resolution();
  ADEBUG << "s range of path bound: (" << s_range_start_ << " ~ " << s_range_end_ << ")";
  // ADEBUG << "s resolution is" << s_resolution_;
  ADEBUG << "reference line length: " << reference_line.length();
  // ADEBUG << "std::fmax " << task_config_.s_horizon() << " " 
  //                        << reference_line.max_speed_limit() << " " 
  //                        << FLAGS_trajectory_time_length << " " <<
  //  std::fmax(task_config_.s_horizon(), reference_line.max_speed_limit() * FLAGS_trajectory_time_length);

  lead_vehicle_sl_.clear();
  if (internal_->planning_status().scenario_status().scenario_type() ==
        pnc::ScenarioType::PLATOON ||
      internal_->planning_status().scenario_status().scenario_type() ==
        pnc::ScenarioType::VEHICLE_FOLLOW) {
    BuildLeadVehiclePathEnvelope(reference_line);
  }

  lead_vehicle_s_ = std::numeric_limits<double>::max();
  if (internal_->planning_status().scenario_status().scenario_type() ==
        pnc::ScenarioType::PLATOON &&
      LeadVehicle::Instance()->is_valided()) {
    auto box = LeadVehicle::Instance()->tractor_box();
    SLBoundary sl_box;
    reference_line.GetSLBoundary(box, &sl_box);
    lead_vehicle_s_ = (sl_box.start_s() + sl_box.end_s()) / 2.0;
  } else if (internal_->planning_status().scenario_status().scenario_type() ==
               pnc::ScenarioType::VEHICLE_FOLLOW &&
             TargetVehicle::Instance()->has_target_vehicle()) {
    const Obstacle* lv = TargetVehicle::Instance()->target_vehicle_obstacle();
    const auto box = lv->bounding_box();
    SLBoundary sl_box;
    reference_line.GetSLBoundary(box, &sl_box);
    lead_vehicle_s_ = (sl_box.start_s() + sl_box.end_s()) / 2.0;
  }
}

void PathBoundDecider::BuildLeadVehiclePathEnvelope(
    const ReferenceLine& reference_line) {
  lead_vehicle_sl_.clear();
  const auto& reference_points = reference_line.reference_points();
  if (reference_points.empty()) {
    return;
  }

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  const double envelope_projection_start = pnc::Time::WallNowInSeconds();
#endif

  auto start_iter = std::lower_bound(
      reference_points.begin(), reference_points.end(), s_range_start_,
      [](const auto& point, const double s) {
        return point.s() < s;
      });
  if (start_iter == reference_points.end()) {
    start_iter = std::prev(reference_points.end());
  } else if (start_iter != reference_points.begin()) {
    --start_iter;
  }

  auto end_iter = std::upper_bound(
      reference_points.begin(), reference_points.end(), s_range_end_,
      [](const double s, const auto& point) {
        return s < point.s();
      });
  if (end_iter != reference_points.end()) {
    ++end_iter;
  }
  if (std::distance(reference_points.begin(), end_iter) <=
      std::distance(reference_points.begin(), start_iter)) {
    end_iter = std::next(start_iter);
  }

  const size_t projected_point_count =
      static_cast<size_t>(std::distance(start_iter, end_iter));
  lead_vehicle_sl_.reserve(projected_point_count);
  for (auto iter = start_iter; iter != end_iter; ++iter) {
    pnc::Box2d box = GenerateTractorBox(*iter);
    SLBoundary sl_box;
    if (reference_line.GetSLBoundary(box, &sl_box)) {
      const double s = (sl_box.start_s() + sl_box.end_s()) / 2.0;
      lead_vehicle_sl_.emplace_back(s, sl_box.start_l(), sl_box.end_l());
    } else {
      lead_vehicle_sl_.clear();
      break;
    }
  }

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  const double envelope_projection_cost_ms =
      (pnc::Time::WallNowInSeconds() - envelope_projection_start) * 1000.0;
  ADEBUG << "[PathBoundDecider] lead envelope projection: scenario="
         << static_cast<int>(
                internal_->planning_status().scenario_status().scenario_type())
         << ", reference_point_count=" << reference_points.size()
         << ", scoped_reference_point_count=" << projected_point_count
         << ", projected_envelope_count=" << lead_vehicle_sl_.size()
         << ", s_range=[" << s_range_start_ << ", " << s_range_end_ << "]"
         << ", cost=" << envelope_projection_cost_ms << "ms";
#endif
}

pnc::Box2d PathBoundDecider::GenerateTractorBox(
    const pnc::PathPoint& path_point) const {
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  double rear_axle_to_center = truck_config.tractor_config().rear_axle_to_center();
  double center_x = path_point.x() + std::cos(path_point.theta()) * rear_axle_to_center;
  double center_y = path_point.y() + std::sin(path_point.theta()) * rear_axle_to_center;

  return pnc::Box2d(center_x, center_y, path_point.theta(), 
                    truck_config.tractor_config().length(), 
                    truck_config.tractor_config().width());
}

void PathBoundDecider::FiltTrajectoryKappas(
    const ReferenceLine& reference_line, 
    const double s_range_start,
    const double s_range_end, 
    const double s_resolution,
    std::vector<double>* const filted_kappas) {
  // record kappas in s_range and filt by sliding window
  filted_kappas->clear();
  std::vector<double> sample_kappas;
  SampleKappas(reference_line, s_range_start, s_range_end, s_resolution, &sample_kappas);
  FiltKappas(sample_kappas, filted_kappas);
  // int ref_count = 0;
  // for (const auto& p : reference_line.reference_points()) {
  //   AERROR << "ref kappa No." << ref_count++ << " " << p.kappa();
  // }

  // AERROR << " sample_kappas size "  << sample_kappas.size();
  // AERROR << " filted_kappas size " << filted_kappas->size();

  // ADEBUG << "Sample kappas >>> ";
  // for (const auto& kappa : sample_kappas) {
  //   ADEBUG << kappa << " , ";
  // }

  // ADEBUG << "Filted kappas >>> ";
  // for (const auto& kappa : *filted_kappas) {
  //   ADEBUG << kappa << " ";
  // }

}

void PathBoundDecider::SampleKappas(
    const ReferenceLine& reference_line, 
    const double s_range_start,
    const double s_range_end, 
    const double s_resolution,
    std::vector<double>* const sample_kappas) const {
  sample_kappas->clear();    
  const auto myInterpolation = [](const double s1, const double s2,
                                  const double value1, const double value2,
                                  double s) -> double {
    double ds = s2 - s1;
    double dvalue = value2 - value1;
    if (ds < pnc::kMathEpsilon) {
      return value1;
    } else {
      return dvalue * (s - s1) / ds + value1;
    }
  };

  size_t i = 0;

  for (double curr_s = s_range_start; curr_s < s_range_end;
       curr_s += s_resolution) {
    while (reference_line.reference_points().at(i).s() <
             curr_s - pnc::kMathEpsilon &&
           i < reference_line.reference_points().size() - 1) {
      ++i;
    }
    if (i == 0) {
      sample_kappas->push_back(
          std::fabs(reference_line.reference_points().at(i).kappa()));
    } else {
      double kappa = myInterpolation(
          reference_line.reference_points().at(i - 1).s(),
          reference_line.reference_points().at(i).s(),
          reference_line.reference_points().at(i - 1).kappa(),
          reference_line.reference_points().at(i).kappa(), curr_s);
      sample_kappas->push_back(std::fabs(kappa));
    }
  }
}

void PathBoundDecider::FiltKappas(
    const std::vector<double>& origin_kappas,
    std::vector<double>* const filted_kappas) const {
  constexpr double kBackWindow = 5.0;   // m
  constexpr double kFrontWindow = 5.0;  // m
  if (origin_kappas.empty() || filted_kappas == nullptr) {
    return;
  }

  filted_kappas->clear();

  const int window_size = static_cast<int>((kBackWindow + kFrontWindow) / s_resolution_);
  maxSlidingWindow(origin_kappas, window_size, filted_kappas);

  for (std::size_t i = filted_kappas->size(); i < origin_kappas.size(); ++i) {
    filted_kappas->push_back(filted_kappas->back());
  }
}

double PathBoundDecider::GetFilteredKappa(const size_t index) const {
  if (filted_kappas_.empty()) {
    return 0.0;
  }
  if (index >= filted_kappas_.size()) {
    return filted_kappas_.back();
  }
  return filted_kappas_[index];
}

bool PathBoundDecider::InitPathBound(PathBound* const path_bound) {
  // Sanity checks.
  if (path_bound == nullptr) {
    AERROR << "Path Bound is nullptr.";
    return false;
  }

  path_bound->clear();
  for (double curr_s = s_range_start_; curr_s < s_range_end_;
       curr_s += s_resolution_) {
    path_bound->emplace_back(curr_s, std::numeric_limits<double>::lowest(),
                             std::numeric_limits<double>::max());
  }

  if (path_bound->empty()) {
    AERROR << "Path boundary is empty in InitPathBound.";
    return false;
  }

  ADEBUG << "Init path bound size is " << path_bound->size();
  return true;
}

bool PathBoundDecider::GeneratePullOverFallBackBound(
    const ReferenceLineInfo& reference_line_info,
    const std::pair<double, double>& adc_bound,
    PathBound* const fallback_bound) {
  ADEBUG << "-------Calculate lane bound processing------";
  auto res = GetBoundaryFromRoad(reference_line_info, fallback_bound);
  if (!res) {
    AERROR << "Failed to get boundary from road.";
    return false;
  }
  UpdatePullOverBoundaryByLaneAndADC(reference_line_info, adc_bound, fallback_bound);

  if (fallback_bound->empty()) {
    AERROR << "Failed to get a valid fallback boundary.";
    return false;
  }
  ADEBUG << "Completed generating fallback bound. Fallback bound size is "
         << fallback_bound->size();
  return true;
}

bool PathBoundDecider::GenerateRegularFallBackBound(
    const ReferenceLineInfo& reference_line_info,
    const std::pair<double, double>& shift_distance,
    const std::pair<double, double>& adc_bound,
    PathBound* const fallback_bound) {
  ADEBUG << "-------Calculate lane bound processing------";
  // Decide a rough boundary based on lane info and ADC's position
  if (!GetBoundaryFromLanesAndADC(reference_line_info, shift_distance,
                                  adc_bound, fallback_bound)) {
    AERROR << "Failed to decide a fallback boundary based on "
              "road information.";
    return false;
  }
  if (fallback_bound->empty()) {
    AERROR << "Failed to get a valid fallback boundary.";
    return false;
  }
  ADEBUG << "Completed generating fallback bound. Fallback bound size is "
         << fallback_bound->size();
  return true;
}

bool PathBoundDecider::InitLaneBoundByFallbackBound(
    const PathBound& fallback_bound, PathBound* const lane_bound) {
  if (fallback_bound.empty() || lane_bound == nullptr) {
    return false;
  }

  lane_bound->insert(lane_bound->begin(), fallback_bound.begin(),
                     fallback_bound.end());
  return true;                  
}

bool PathBoundDecider::InitObstacleBoundByLaneBound(
    const ReferenceLineInfo& reference_line_info, const PathBound& lane_bound,
    PathBound* const obstacles_bound) {
  last_init_obstacle_blocking_result_ = PathBoundBlockingResult();
  ADEBUG << "-------Init obstacle bound------";
  if (obstacles_bound == nullptr) {
    AERROR << "Obstacle Bound is nullptr.";
    return false;
  }
  if (lane_bound.empty()) {
    AERROR << "Lane bound is empty.";
    return false;
  }
  if (lane_bound.size() > filted_kappas_.size()) {
    AWARN << "Insufficient filtered kappas. lane_bound="
           << lane_bound.size() << ", kappas=" << filted_kappas_.size();
  }
  obstacles_bound->clear();

  constexpr double kBufferBetweenRoadAndLane = 0.05;  // meter
  bool is_left_lane_boundary = true;
  bool is_right_lane_boundary = true;
  double curr_road_left_width = 0.0;
  double curr_road_right_width = 0.0;
  double curr_lane_right_width = std::get<1>(lane_bound.at(0));
  double curr_lane_left_width = std::get<2>(lane_bound.at(0));

  double curr_s = std::get<0>(lane_bound.at(0));

  if (reference_line_info.reference_line().GetRoadWidth(
          curr_s, &curr_road_left_width, &curr_road_right_width) &&
      reference_line_info.reference_line().GetLaneWidth(
          curr_s, &curr_lane_left_width, &curr_lane_right_width)) {
    is_left_lane_boundary =
        std::fabs(curr_road_left_width - curr_lane_left_width) >
          kBufferBetweenRoadAndLane;
    is_right_lane_boundary =
        std::fabs(curr_road_right_width - curr_lane_right_width) >
          kBufferBetweenRoadAndLane;
  }

  ADEBUG << "is_left_lane_boundary ? " << is_left_lane_boundary
         << ", is_right_lane_boundary ? " << is_right_lane_boundary;
  ADEBUG << "left_lane_bound_soft_ ? " << left_lane_bound_soft_
         << ", right_lane_bound_soft_ ? " << right_lane_bound_soft_;

  constexpr double kLatBuffer = 1.0;

  double left_buffer =
      (is_left_lane_boundary && left_lane_bound_soft_) ? kLatBuffer : 0.01;
  double right_buffer =
      (is_right_lane_boundary && right_lane_bound_soft_) ? kLatBuffer : 0.01;

  if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON &&
      internal_->planning_status().scenario_status().stage_type() == 
          pnc::StageType::PLATOON_FOLLOW_STAGE &&
      internal_->planning_status().lane_change_status().status() == 
          LaneChangeStatus::LANE_CHANGE && 
      pnc::TruckStateProvider::speed() < 50 / 3.6) {
    left_buffer = 1.0;
    right_buffer = 1.0;
  }

  ADEBUG << "left_buffer:" << left_buffer << ", right_buffer:" << right_buffer;
  for (const auto& bound : lane_bound) {
    obstacles_bound->emplace_back(std::get<0>(bound),
                                  std::get<1>(bound) - right_buffer,
                                  std::get<2>(bound) + left_buffer);
  }
  // PrintBound("fall back obstacle1 ", *obstacles_bound);

  double adc_length_for_extend_bound =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base() + 
      pnc::TruckConfigProvider::GetConfig().tractor_config().front_overhang_length();
  if (reference_line_info.truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    adc_length_for_extend_bound = pnc::TruckConfigProvider::GetConfig().trailer_config().wheel_base() + 
        pnc::TruckConfigProvider::GetConfig().trailer_config().front_overhang_length();
  }
  
  int detected_path_blocked_idx = -1;
  int path_blocked_idx = -1;
  if (obstacles_bound->size() > filted_kappas_.size()) {
    AWARN << "Insufficient filtered kappas. obstacles_bound="
           << obstacles_bound->size() << ", kappas="
           << filted_kappas_.size();
  }
  for (size_t i = 0; i < obstacles_bound->size(); ++i) {
    double width_limited_by_kappa = GetWidthAccordingKappa(
        adc_length_for_extend_bound, adc_width_, GetFilteredKappa(i),
        task_config_.adc_bound_buffer() * 2); //task_config_.adc_bound_buffer() : 0.3
    // ADEBUG << "width_limited_by_kappa " << width_limited_by_kappa;
    if (!UpdatePathBoundWithKappa(i, std::get<2>(obstacles_bound->at(i)), 
                                  std::get<1>(obstacles_bound->at(i)),
                                  width_limited_by_kappa, obstacles_bound)) {
      AERROR << "UpdatePathBoundWithKappa failed. Blocked at " << i;
      if (detected_path_blocked_idx == -1) {
        detected_path_blocked_idx = static_cast<int>(i);
      }
      path_blocked_idx = static_cast<int>(i);
    }
  }
  // PrintBound("fall back obstacle2 ", *obstacles_bound);
  
  // TrimPathBounds(path_blocked_idx, path_bound);
  if (path_blocked_idx != -1) {
    last_init_obstacle_blocking_result_.valid = true;
    last_init_obstacle_blocking_result_.type = BlockType::kLaneBound;
    last_init_obstacle_blocking_result_.detected_s =
        std::get<0>(obstacles_bound->at(detected_path_blocked_idx));
    last_init_obstacle_blocking_result_.trim_s =
        std::get<0>(obstacles_bound->at(path_blocked_idx));
  }
  TrimPathBounds(path_blocked_idx, obstacles_bound);
  ADEBUG << "Trim path_bound size = " << obstacles_bound->size();
  if (obstacles_bound->empty()) {
    AERROR << "Empty obstalce boundary in InitObstacleBoundByLaneBound.";
    return false;
  }
  if (obstacles_bound->size() != lane_bound.size()) {
    AERROR << "Obstacles bound is not equal to lane bound size.";
    return false;
  }
  return true;
}

void PathBoundDecider::UpdatePullOverBoundaryByLaneAndADC(
    const ReferenceLineInfo& reference_line_info,
    const std::pair<double, double>& adc_bound, 
    PathBound* const path_bound) {
  const auto& reference_line = reference_line_info.reference_line();
  if (!(internal_->planning_status().emergency_pull_over_status()
          .plan_pull_over_path())) {
    return;
  }
  right_lane_bound_soft_ = false;

  for (size_t i = 0; i < path_bound->size(); ++i) {
    const double curr_s = std::get<0>((*path_bound)[i]);
    double curr_lane_left_width = 0.0;
    double curr_lane_right_width = 0.0;
    if (reference_line.GetLaneWidth(curr_s, &curr_lane_left_width,
                                    &curr_lane_right_width)) {
      std::get<2>((*path_bound)[i]) = std::fmax(std::get<0>(adc_bound), curr_lane_left_width);
    }
  }
}

bool PathBoundDecider::GenerateEmergencyPullOverBound(
    const ReferenceLineInfo& reference_line_info,
    PathBound* const lane_bound,
    PathBound* const obstacles_bound, std::string* const blocking_obstacle_id,
    bool* const is_bound_clear) {
  if (!InitObstacleBoundByLaneBound(
           reference_line_info, *lane_bound, obstacles_bound)) {
    AERROR << "Failed to initialize obstacle bound.";
    return false;
  }

  std::vector<ObstacleBoundSection> left_obstacle_sections;
  std::vector<ObstacleBoundSection> right_obstacle_sections;
  auto res = GenerateStaticObstaclesBound(
      reference_line_info, obstacles_bound,
      &left_obstacle_sections, &right_obstacle_sections);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "left_obstacle_sections size : " << left_obstacle_sections.size();
  ADEBUG << "right_obstacle_sections size : " << right_obstacle_sections.size();
#endif

  if (!res) {
    AERROR << " Failed to generate obstacles bound.";
    return res;
  }

  std::vector<ObstacleBoundSection> externded_left_obstacle_bound_sections;
  std::vector<ObstacleBoundSection> externded_right_obstacle_bound_sections;
  PathBound origin_obstacles_bound = *obstacles_bound;
  res = ExtendBound(left_obstacle_sections, right_obstacle_sections,
                    &externded_left_obstacle_bound_sections,
                    &externded_right_obstacle_bound_sections, lane_bound,
                    obstacles_bound);
  if (!res) {
    AERROR << "Externd bound failed.";
    return res;
  }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "externded_left_obstacle_bound_sections size: "
         << externded_left_obstacle_bound_sections.size();
  ADEBUG << "externded_right_obstacle_bound_sections size: "
         << externded_right_obstacle_bound_sections.size();
#endif

  CheckBlocking(reference_line_info,
                externded_left_obstacle_bound_sections,
                externded_right_obstacle_bound_sections, 
                origin_obstacles_bound, lane_bound,
                obstacles_bound, blocking_obstacle_id, is_bound_clear);
  if (lane_bound->empty() || obstacles_bound->empty()) {
    AERROR << "Empty emergency pull-over boundary after blocking check."
           << " lane_size=" << lane_bound->size()
           << ", obstacle_size=" << obstacles_bound->size();
    return false;
  }
  UpdateLaneBoundByObstacleBound(*obstacles_bound, lane_bound);
  return true;
}

bool PathBoundDecider::GenerateRegularBound(
    const ReferenceLineInfo& reference_line_info, PathBound* const lane_bound,
    PathBound* const obstacles_bound, std::string* const blocking_obstacle_id,
    bool* const is_bound_clear) {
  PrepareTollGateAvmRoadBoundaryConstraint(reference_line_info, *lane_bound);
  toll_gate_occ_recenter_boundary_.clear();
  std::vector<ObstacleBoundSection> left_obstacle_sections;
  std::vector<ObstacleBoundSection> right_obstacle_sections;
  auto res = GenerateStaticObstaclesBound(reference_line_info, obstacles_bound,
                                          &left_obstacle_sections,
                                          &right_obstacle_sections);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "left_obstacle_sections size : " << left_obstacle_sections.size();
  ADEBUG << "right_obstacle_sections size : " << right_obstacle_sections.size();
#endif

  if (!res) {
    AERROR << " Failed to generate obstacles bound.";
    return res;
  }
  PathBound origin_bostacles_bound = *obstacles_bound;
  std::vector<ObstacleBoundSection> externded_left_obstacle_bound_sections;
  std::vector<ObstacleBoundSection> externded_right_obstacle_bound_sections;
  res = ExtendBound(left_obstacle_sections, right_obstacle_sections,
                   &externded_left_obstacle_bound_sections,
                   &externded_right_obstacle_bound_sections, lane_bound,
                   obstacles_bound);
  if (!res) {
    AERROR << "Externd bound failed.";
    return res;
  }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "externded_left_obstacle_bound_sections size "
         << externded_left_obstacle_bound_sections.size();
  ADEBUG << "externded_right_obstacle_bound_sections size "
         << externded_right_obstacle_bound_sections.size();
#endif

  ApplyTollGateOccBoundaryStabilization(
      reference_line_info, *lane_bound,
      externded_left_obstacle_bound_sections,
      externded_right_obstacle_bound_sections, obstacles_bound);

  ApplyTollGateOccOppositeSideExpansion(
      reference_line_info, externded_left_obstacle_bound_sections,
      externded_right_obstacle_bound_sections, lane_bound, obstacles_bound);

  if (toll_gate_avm_constraint_valid_) {
    toll_gate_occ_recenter_boundary_.reserve(obstacles_bound->size());
    for (const auto& point : *obstacles_bound) {
      toll_gate_occ_recenter_boundary_.emplace_back(std::get<1>(point),
                                                    std::get<2>(point));
    }
  }
  ApplyPreparedTollGateAvmRoadBoundaryConstraint(lane_bound,
                                                  obstacles_bound);

  if (FLAGS_enable_observed_road_width_constraint_in_virtual_lane) {
    ApplyLeadIntervalRoadWidthConstraint(reference_line_info, lane_bound,
                                        obstacles_bound);
  }

  CheckBlocking(reference_line_info,
                externded_left_obstacle_bound_sections,
                externded_right_obstacle_bound_sections, 
                origin_bostacles_bound, lane_bound,
                obstacles_bound, blocking_obstacle_id, is_bound_clear);
  RecordRegularPathBoundBlockingDebug(
      BlockingDebugPhase::kRegularCheck,
      last_check_blocking_result_);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "blocking_obstacle_id " << *blocking_obstacle_id;
  ADEBUG << "is_bound_clear " << *is_bound_clear;
#endif
  UpdateLaneBoundByObstacleBound(*obstacles_bound, lane_bound);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "regular lane_bound size: " << lane_bound->size();
  ADEBUG << "regular obstacles_bound size: " << obstacles_bound->size();
#endif
  return true;
}

void PathBoundDecider::ApplyLeadIntervalRoadWidthConstraint(
    const ReferenceLineInfo& reference_line_info,
    PathBound* const lane_bound, PathBound* const obstacles_bound) const {
  constexpr double kSampleStep = 2.0;
  constexpr double kRoadWidthLookaheadTime = 3.0;
  constexpr double kMinRoadWidthLookaheadDistance = 20.0;
  constexpr double kMaxRoadWidthLookaheadDistance = 40.0;
  constexpr double kRoadWidthVsLaneWidthTolerance = 0.05;
  constexpr double kMaxCachedSourceSJump = 5.0;
  constexpr double kMaxHeadingDifference = M_PI / 12.0;
  constexpr double kMaxEdgeSOffset = 2.0;
  constexpr double kMaxEdgeChangePerSample = 1.0;
  constexpr double kSideSwitchHysteresis = 0.2;
  constexpr double kLeadIntervalRoadEdgeSafetyMargin = 0.5;
  constexpr double kBoundEpsilon = 1e-6;
  const auto scenario_type =
      internal_->planning_status().scenario_status().scenario_type();
  if (scenario_type == pnc::ScenarioType::PLATOON_TOLL_GATE) {
    return;
  }
  if (frame_ == nullptr || lane_bound == nullptr || obstacles_bound == nullptr ||
      lane_bound->empty() || lane_bound->size() != obstacles_bound->size()) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width skipped: invalid frame or path bounds.";
#endif
    return;
  }

  const auto& active_line = reference_line_info.reference_line();
  if (active_line.reference_points().size() < 2 ||
      !std::isfinite(adc_frenet_l_) || !std::isfinite(adc_width_) ||
      adc_width_ <= 0.0) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width skipped: invalid active reference "
           << active_line.id() << " or ego width.";
#endif
    return;
  }
  const double ego_speed = std::fabs(pnc::TruckStateProvider::speed());
  if (!std::isfinite(adc_frenet_s_) || !std::isfinite(ego_speed)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width skipped: invalid ego s or speed on "
           << active_line.id();
#endif
    return;
  }
  const double lookahead_distance = std::clamp(
      ego_speed * kRoadWidthLookaheadTime,
      kMinRoadWidthLookaheadDistance, kMaxRoadWidthLookaheadDistance);
  const double start_s = std::max(adc_frenet_s_, std::get<0>(lane_bound->front()));
  const double end_s = std::min(adc_frenet_s_ + lookahead_distance,
                                std::get<0>(lane_bound->back()));
  if (!std::isfinite(start_s) || !std::isfinite(end_s) ||
      end_s - start_s < kSampleStep) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width skipped: short/invalid range on "
           << active_line.id() << ", start_s=" << start_s
           << ", end_s=" << end_s;
#endif
    return;
  }

  // Preserve the bound already limited by nearby dynamic traffic.
  if (limit_nudge_additional_buffer_by_borrow_side_dynamic_obstacle_) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width skipped: active_ref="
           << active_line.id() << ", reason=borrow_side_dynamic_limitation";
#endif
    return;
  }

  // Leave the existing turn-around virtual bound in control of this phase.
  double phase_start_s = 0.0;
  double apex_s = 0.0;
  if (FindPlatoonLeftTurnAroundPhase(active_line, &phase_start_s, &apex_s)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width skipped: active_ref="
           << active_line.id() << ", reason=platoon_left_turn_around"
           << ", phase_start_s=" << phase_start_s << ", apex_s=" << apex_s;
#endif
    return;
  }

  // GetReferenceLineInfos returns a small list of shared pointers. Keep it
  // alive while the samples hold raw ReferenceLine pointers.
  const auto reference_line_infos = frame_->GetReferenceLineInfos();
  std::vector<const ReferenceLine*> real_lines;
  real_lines.reserve(reference_line_infos.size());
  for (const auto& info : reference_line_infos) {
    if (info != nullptr && info->reference_line().id() != "9999" &&
        info->reference_line().HasRoadWidthProfile() &&
        info->reference_line().reference_points().size() >= 2) {
      real_lines.push_back(&info->reference_line());
    }
  }
  if (real_lines.empty()) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width skipped: no non-9999 reference "
              "line with a road-width profile, active_ref="
           << active_line.id() << ", reference_infos="
           << reference_line_infos.size();
#endif
    return;
  }

  enum class Side { kNone, kLeft, kRight };
  struct RoadSample {
    double s;
    const ReferenceLine* lane = nullptr;
    Side side = Side::kNone;
    double limit_l = 0.0;
    double opposite_road_l = 0.0;
  };
  const ReferenceLine* cached_lane = nullptr;
  double cached_lane_s = 0.0;
  Side previous_side = Side::kNone;
  std::vector<RoadSample> samples;
  samples.reserve(static_cast<size_t>(std::ceil((end_s - start_s) /
                                                kSampleStep)) + 1);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  size_t unmatched_real_line_count = 0;
  size_t invalid_width_count = 0;
  size_t edge_transform_failure_count = 0;
  size_t edge_projection_failure_count = 0;
  size_t undecided_side_count = 0;
  size_t projected_edge_sample_count = 0;
  size_t projection_or_range_reject_count = 0;
  size_t heading_reject_count = 0;
  size_t cached_hint_hit_count = 0;
  size_t full_projection_count = 0;
  size_t no_effective_shrink_point_count = 0;
#endif

  auto sample_road = [&](const double sample_s) {
    RoadSample sample{sample_s};
    const auto active_point = active_line.GetReferencePoint(sample_s);
    if (!std::isfinite(active_point.x()) ||
        !std::isfinite(active_point.y()) ||
        !std::isfinite(active_point.theta())) {
      previous_side = Side::kNone;
      return sample;
    }
    const pnc::Vec2d xy(active_point.x(), active_point.y());
    auto project_on_lane = [&](const ReferenceLine& lane,
                               const bool use_hint,
                               pnc::SLPoint* const sl) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      if (!use_hint) {
        ++full_projection_count;
      }
#endif
      const bool projected = use_hint
          ? lane.XYToSLWithHint(xy, cached_lane_s + kSampleStep, sl)
          : lane.XYToSL(xy, sl);
      if (!projected || !std::isfinite(sl->s()) ||
          !std::isfinite(sl->l()) ||
          sl->s() < lane.reference_points().front().s() ||
          sl->s() > lane.reference_points().back().s() ||
          (use_hint &&
           std::fabs(sl->s() - cached_lane_s) > kMaxCachedSourceSJump)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ++projection_or_range_reject_count;
#endif
        return false;
      }
      const double heading_difference = std::fabs(pnc::NormalizeAngle(
          active_point.theta() - lane.GetReferencePoint(sl->s()).theta()));
      if (!std::isfinite(heading_difference) ||
          heading_difference > kMaxHeadingDifference) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ++heading_reject_count;
#endif
        return false;
      }
      return true;
    };

    const ReferenceLine* source_lane = nullptr;
    pnc::SLPoint source_sl;
    if (cached_lane != nullptr &&
        project_on_lane(*cached_lane, true, &source_sl)) {
      source_lane = cached_lane;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++cached_hint_hit_count;
#endif
    } else {
      double smallest_abs_l = std::numeric_limits<double>::infinity();
      for (const auto* lane : real_lines) {
        pnc::SLPoint candidate_sl;
        if (project_on_lane(*lane, false, &candidate_sl) &&
            std::fabs(candidate_sl.l()) < smallest_abs_l) {
          smallest_abs_l = std::fabs(candidate_sl.l());
          source_lane = lane;
          source_sl = candidate_sl;
        }
      }
    }
    if (source_lane == nullptr) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++unmatched_real_line_count;
#endif
      cached_lane = nullptr;
      previous_side = Side::kNone;
      return sample;
    }
    if (source_lane != cached_lane) {
      previous_side = Side::kNone;
    }
    cached_lane = source_lane;
    cached_lane_s = source_sl.s();

    double road_left = 0.0;
    double road_right = 0.0;
    double lane_left = 0.0;
    double lane_right = 0.0;
    if (!source_lane->GetRoadWidth(source_sl.s(), &road_left, &road_right) ||
        !source_lane->GetLaneWidth(source_sl.s(), &lane_left, &lane_right) ||
        !std::isfinite(road_left) || !std::isfinite(road_right) ||
        !std::isfinite(lane_left) || !std::isfinite(lane_right) ||
        road_left <= 0.0 || road_right <= 0.0 ||
        road_left + kRoadWidthVsLaneWidthTolerance < lane_left ||
        road_right + kRoadWidthVsLaneWidthTolerance < lane_right) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++invalid_width_count;
      ADEBUG << "Lead interval road width rejected: active_ref="
             << active_line.id() << ", active_s=" << sample_s
             << ", source_ref=" << source_lane->id()
             << ", source_s=" << source_sl.s()
             << ", road_width_left=" << road_left
             << ", road_width_right=" << road_right
             << ", lane_width_left=" << lane_left
             << ", lane_width_right=" << lane_right;
#endif
      previous_side = Side::kNone;
      return sample;
    }

    pnc::SLPoint road_edge;
    road_edge.set_s(source_sl.s());
    pnc::Vec2d left_xy;
    pnc::Vec2d right_xy;
    road_edge.set_l(road_left);
    if (!source_lane->SLToXY(road_edge, &left_xy)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++edge_transform_failure_count;
#endif
      previous_side = Side::kNone;
      return sample;
    }
    road_edge.set_l(-road_right);
    if (!source_lane->SLToXY(road_edge, &right_xy)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++edge_transform_failure_count;
#endif
      previous_side = Side::kNone;
      return sample;
    }
    auto project_edge = [&](const pnc::Vec2d& edge_xy,
                            pnc::SLPoint* const edge_sl) {
      if (!std::isfinite(edge_xy.x()) || !std::isfinite(edge_xy.y())) {
        return false;
      }
      const bool hint_valid = active_line.XYToSLWithHint(
          edge_xy, sample_s, edge_sl) &&
          std::isfinite(edge_sl->s()) && std::isfinite(edge_sl->l()) &&
          std::fabs(edge_sl->s() - sample_s) <= kMaxEdgeSOffset;
      if (!hint_valid &&
          (!active_line.XYToSL(edge_xy, edge_sl) ||
           !std::isfinite(edge_sl->s()) || !std::isfinite(edge_sl->l()) ||
           std::fabs(edge_sl->s() - sample_s) > kMaxEdgeSOffset)) {
        return false;
      }
      return true;
    };
    pnc::SLPoint left_edge_sl;
    pnc::SLPoint right_edge_sl;
    if (!project_edge(left_xy, &left_edge_sl) ||
        !project_edge(right_xy, &right_edge_sl) ||
        left_edge_sl.l() <= 0.0 || right_edge_sl.l() >= 0.0 ||
        left_edge_sl.l() <= right_edge_sl.l()) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++edge_projection_failure_count;
#endif
      previous_side = Side::kNone;
      return sample;
    }

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ++projected_edge_sample_count;
#endif
    if (road_left + kSideSwitchHysteresis < road_right) {
      sample.side = Side::kLeft;
      sample.limit_l = left_edge_sl.l();
      sample.opposite_road_l = right_edge_sl.l();
    } else if (road_right + kSideSwitchHysteresis < road_left) {
      sample.side = Side::kRight;
      sample.limit_l = right_edge_sl.l();
      sample.opposite_road_l = left_edge_sl.l();
    } else if (previous_side != Side::kNone) {
      sample.side = previous_side;
      sample.limit_l = previous_side == Side::kLeft
                           ? left_edge_sl.l() : right_edge_sl.l();
      sample.opposite_road_l = previous_side == Side::kLeft
                                   ? right_edge_sl.l() : left_edge_sl.l();
    }
    if (sample.side != Side::kNone) {
      sample.lane = source_lane;
    } else {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++undecided_side_count;
#endif
    }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Lead interval road width sample: active_ref="
           << active_line.id() << ", active_s=" << sample_s
           << ", source_ref=" << source_lane->id()
           << ", source_s=" << source_sl.s()
           << ", source_l=" << source_sl.l()
           << ", source_road_width_left=" << road_left
           << ", source_road_width_right=" << road_right
           << ", active_edge_left_l=" << left_edge_sl.l()
           << ", active_edge_right_l=" << right_edge_sl.l()
           << ", active_lateral_clearance_left=" << left_edge_sl.l()
           << ", active_lateral_clearance_right=" << -right_edge_sl.l()
           << ", selected_side="
           << (sample.side == Side::kLeft
                   ? "LEFT" : sample.side == Side::kRight ? "RIGHT" : "NONE");
#endif
    previous_side = sample.side;
    return sample;
  };

  for (double s = start_s; s < end_s; s += kSampleStep) {
    samples.push_back(sample_road(s));
  }
  if (samples.empty() || end_s - samples.back().s > kBoundEpsilon) {
    samples.push_back(sample_road(end_s));
  }

  size_t segment = 0;
  size_t constrained_count = 0;
  double max_shrink = 0.0;
  for (size_t i = 0; i < lane_bound->size(); ++i) {
    const double s = std::get<0>(lane_bound->at(i));
    if (s < start_s || s > end_s) {
      continue;
    }
    if (!std::isfinite(s) ||
        std::fabs(s - std::get<0>(obstacles_bound->at(i))) > kBoundEpsilon) {
      continue;
    }
    while (segment + 1 < samples.size() && samples[segment + 1].s < s) {
      ++segment;
    }
    if (segment + 1 >= samples.size()) {
      break;
    }
    const auto& lower = samples[segment];
    const auto& upper = samples[segment + 1];
    if (lower.lane == nullptr || lower.lane != upper.lane ||
        lower.side == Side::kNone || lower.side != upper.side ||
        upper.s <= lower.s ||
        std::fabs(upper.limit_l - lower.limit_l) >
            kMaxEdgeChangePerSample) {
      continue;
    }
    const double ratio = (s - lower.s) / (upper.s - lower.s);
    const double limit_l = lower.limit_l +
                           ratio * (upper.limit_l - lower.limit_l);
    const bool opposite_road_continuous =
        std::fabs(upper.opposite_road_l - lower.opposite_road_l) <=
        kMaxEdgeChangePerSample;
    const double opposite_road_l = lower.opposite_road_l +
        ratio * (upper.opposite_road_l - lower.opposite_road_l);
    if (!std::isfinite(limit_l) || !std::isfinite(opposite_road_l)) {
      continue;
    }
    auto& lane_point = lane_bound->at(i);
    auto& obstacle_point = obstacles_bound->at(i);
    const double lane_right = std::get<1>(lane_point);
    const double lane_left = std::get<2>(lane_point);
    const double obstacle_right = std::get<1>(obstacle_point);
    const double obstacle_left = std::get<2>(obstacle_point);
    if (!std::isfinite(lane_right) || !std::isfinite(lane_left) ||
        !std::isfinite(obstacle_right) || !std::isfinite(obstacle_left)) {
      continue;
    }
    if (lower.side == Side::kLeft) {
      const double safe_limit_l =
          limit_l - kLeadIntervalRoadEdgeSafetyMargin;
      double applied_limit_l = safe_limit_l;
      if (s <= adc_frenet_s_ + kSampleStep &&
          safe_limit_l < adc_frenet_l_ + adc_width_ / 2.0) {
        // Preserve the original road-edge constraint if only the new margin
        // conflicts with the current vehicle footprint.
        applied_limit_l = limit_l;
        if (applied_limit_l < adc_frenet_l_ + adc_width_ / 2.0) {
          continue;
        }
      }
      const double old_effective_left = std::min(lane_left, obstacle_left);
      const double raw_road_left = std::min(old_effective_left, limit_l);
      const double applied_road_left =
          std::min(old_effective_left, applied_limit_l);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      if (old_effective_left - applied_road_left <= kBoundEpsilon) {
        ++no_effective_shrink_point_count;
      }
#endif
      // Compensate only the additional narrowing caused by the safety margin.
      const double margin_loss = raw_road_left - applied_road_left;
      const double new_lane_left = std::min(lane_left, applied_limit_l);
      const double new_obstacle_left =
          std::min(obstacle_left, applied_limit_l);
      double new_lane_right = lane_right;
      if (margin_loss > kBoundEpsilon && opposite_road_continuous) {
        const double effective_right = std::max(lane_right, obstacle_right);
        // Keep the obstacle bound unchanged: it caps the effective expansion.
        const double candidate_lane_right = std::min(
            lane_right,
            std::max(opposite_road_l, effective_right - margin_loss));
        if (std::max(candidate_lane_right, obstacle_right) <
            effective_right - kBoundEpsilon) {
          new_lane_right = candidate_lane_right;
        }
      }
      if (new_lane_left == lane_left && new_obstacle_left == obstacle_left &&
          new_lane_right == lane_right) {
        continue;
      }
      max_shrink = std::max(max_shrink,
                            old_effective_left - applied_road_left);
      std::get<2>(lane_point) = new_lane_left;
      std::get<2>(obstacle_point) = new_obstacle_left;
      std::get<1>(lane_point) = new_lane_right;
    } else {
      const double safe_limit_l =
          limit_l + kLeadIntervalRoadEdgeSafetyMargin;
      double applied_limit_l = safe_limit_l;
      if (s <= adc_frenet_s_ + kSampleStep &&
          safe_limit_l > adc_frenet_l_ - adc_width_ / 2.0) {
        // Preserve the original road-edge constraint if only the new margin
        // conflicts with the current vehicle footprint.
        applied_limit_l = limit_l;
        if (applied_limit_l > adc_frenet_l_ - adc_width_ / 2.0) {
          continue;
        }
      }
      const double old_effective_right =
          std::max(lane_right, obstacle_right);
      const double raw_road_right =
          std::max(old_effective_right, limit_l);
      const double applied_road_right =
          std::max(old_effective_right, applied_limit_l);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      if (applied_road_right - old_effective_right <= kBoundEpsilon) {
        ++no_effective_shrink_point_count;
      }
#endif
      // Compensate only the additional narrowing caused by the safety margin.
      const double margin_loss = applied_road_right - raw_road_right;
      const double new_lane_right = std::max(lane_right, applied_limit_l);
      const double new_obstacle_right =
          std::max(obstacle_right, applied_limit_l);
      double new_lane_left = lane_left;
      if (margin_loss > kBoundEpsilon && opposite_road_continuous) {
        const double effective_left = std::min(lane_left, obstacle_left);
        // Keep the obstacle bound unchanged: it caps the effective expansion.
        const double candidate_lane_left = std::max(
            lane_left,
            std::min(opposite_road_l, effective_left + margin_loss));
        if (std::min(candidate_lane_left, obstacle_left) >
            effective_left + kBoundEpsilon) {
          new_lane_left = candidate_lane_left;
        }
      }
      if (new_lane_right == lane_right &&
          new_obstacle_right == obstacle_right &&
          new_lane_left == lane_left) {
        continue;
      }
      max_shrink = std::max(max_shrink,
                            applied_road_right - old_effective_right);
      std::get<1>(lane_point) = new_lane_right;
      std::get<1>(obstacle_point) = new_obstacle_right;
      std::get<2>(lane_point) = new_lane_left;
    }
    ++constrained_count;
  }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  size_t valid_samples = 0;
  for (const auto& sample : samples) {
    valid_samples += sample.lane != nullptr;
  }
  ADEBUG << "Lead interval road width constraint: ref_id="
         << active_line.id() << ", scenario="
         << static_cast<int>(scenario_type)
         << ", ego_speed=" << ego_speed
         << ", lookahead_distance=" << lookahead_distance
         << ", s=[" << start_s << ", " << end_s
         << "], samples=" << samples.size()
         << ", projected_edge_samples=" << projected_edge_sample_count
         << ", valid_samples=" << valid_samples
         << ", unmatched_real_line=" << unmatched_real_line_count
         << ", projection_or_range_reject="
         << projection_or_range_reject_count
         << ", heading_reject=" << heading_reject_count
         << ", cached_hint_hits=" << cached_hint_hit_count
         << ", full_projections=" << full_projection_count
         << ", no_effective_shrink_points="
         << no_effective_shrink_point_count
         << ", invalid_width=" << invalid_width_count
         << ", edge_transform_failed=" << edge_transform_failure_count
         << ", edge_projection_failed=" << edge_projection_failure_count
         << ", undecided_side=" << undecided_side_count
         << ", constrained_points=" << constrained_count
         << ", max_shrink=" << max_shrink;
#endif
}

void PathBoundDecider::PrepareTollGateAvmRoadBoundaryConstraint(
    const ReferenceLineInfo& reference_line_info,
    const PathBound& lane_bound) {
  toll_gate_avm_boundary_samples_.clear();
  toll_gate_avm_constraint_valid_ = false;
  toll_gate_avm_ego_s_ = 0.0;
  toll_gate_avm_left_center_coverage_ = false;
  toll_gate_avm_right_center_coverage_ = false;
  has_toll_gate_bilateral_constraint_ = false;
  auto* name_value1 = internal_->mutable_debug_info()->mutable_name_value1();
  (*name_value1)["path_bound.toll_gate.avm_constraint_count"] = 0.0;
  (*name_value1)["path_bound.toll_gate.avm_bilateral_count"] = 0.0;
  if (lane_bound.empty() || frame_ == nullptr ||
      internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE ||
      reference_line_info.reference_line().id() != "9999") {
    return;
  }

  const auto ego_reference_line_info = frame_->GetCurrentReferenceLineInfo();
  const auto& target_reference_line = reference_line_info.reference_line();
  const ReferenceLine* avm_reference_line = &target_reference_line;
  if (ego_reference_line_info != nullptr &&
      ego_reference_line_info->reference_line().id() != "9999") {
    avm_reference_line = &ego_reference_line_info->reference_line();
  } else {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate AVM constraint source: physical ego reference line "
              "is unavailable, use current reference_line_id=9999.";
#endif
  }

  const auto& ego_reference_line = *avm_reference_line;
  const double effective_end_relative_s =
      kTollGateAvmCoverageEndRelativeS + kTollGateAvmCoverageEndOffset;
  if (effective_end_relative_s <= kTollGateAvmCoverageStartRelativeS) {
    return;
  }

  pnc::SLPoint ego_sl;
  const pnc::Vec2d ego_xy(pnc::TruckStateProvider::tractor_x(),
                          pnc::TruckStateProvider::tractor_y());
  if (!target_reference_line.XYToSLWithHint(ego_xy, adc_frenet_s_, &ego_sl)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Toll-gate AVM constraint skipped: failed to project current "
              "tractor rear axle onto reference line 9999.";
#endif
    return;
  }
  toll_gate_avm_ego_s_ = ego_sl.s();
  TollGateAvmCenterObservations center_observations{};
  PrepareTollGateAvmCenterObservations(ego_reference_line, center_observations);
  has_toll_gate_bilateral_constraint_ =
      HasTollGateAvmNarrowCorridorForWeights(center_observations);

  bool has_last_left = false;
  bool has_last_right = false;
  double last_left_l = 0.0;
  double last_right_l = 0.0;
  size_t bilateral_count = 0U;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  size_t left_observed_count = 0U;
  size_t right_observed_count = 0U;
  size_t left_held_count = 0U;
  size_t right_held_count = 0U;
  size_t left_projection_failure_count = 0U;
  size_t right_projection_failure_count = 0U;
  double first_projection_failure_relative_s =
      std::numeric_limits<double>::quiet_NaN();
#endif
  toll_gate_avm_boundary_samples_.reserve(lane_bound.size());
  for (size_t i = 0; i < lane_bound.size(); ++i) {
    const double s = std::get<0>(lane_bound[i]);
    const double relative_s = s - toll_gate_avm_ego_s_;
    TollGateAvmBoundarySample sample;
    sample.s = s;
    if (relative_s >= kTollGateAvmCoverageStartRelativeS -
                          pnc::kMathEpsilon &&
        relative_s <= effective_end_relative_s + pnc::kMathEpsilon) {
      TollGateAvmRoadBoundaryObservation observation;
      if (ego_reference_line.GetTollGateAvmRoadBoundaryByRelativeS(
              relative_s, &observation)) {
        pnc::SLPoint left_sl;
        pnc::SLPoint right_sl;
        const bool left_projected = observation.left_valid &&
            observation.left_type == pnc::ROAD_BOUNDARY_TYPE_CURB &&
            target_reference_line.XYToSLWithHint(observation.left_xy, s,
                                                 &left_sl) &&
            std::isfinite(left_sl.s()) && std::isfinite(left_sl.l());
        const bool right_projected = observation.right_valid &&
            observation.right_type == pnc::ROAD_BOUNDARY_TYPE_CURB &&
            target_reference_line.XYToSLWithHint(observation.right_xy, s,
                                                 &right_sl) &&
            std::isfinite(right_sl.s()) && std::isfinite(right_sl.l());
        sample.left_valid = left_projected;
        sample.right_valid = right_projected;
        sample.left_observed = left_projected;
        sample.right_observed = right_projected;
        sample.left_l = left_projected ? left_sl.l() : 0.0;
        sample.right_l = right_projected ? right_sl.l() : 0.0;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        if (observation.left_valid && !left_projected) {
          ++left_projection_failure_count;
          if (!std::isfinite(first_projection_failure_relative_s)) {
            first_projection_failure_relative_s = relative_s;
          }
        }
#endif
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        if (observation.right_valid && !right_projected) {
          ++right_projection_failure_count;
          if (!std::isfinite(first_projection_failure_relative_s)) {
            first_projection_failure_relative_s = relative_s;
          }
        }
#endif
        if (sample.left_valid && sample.right_valid &&
            sample.left_l <= sample.right_l + pnc::kMathEpsilon) {
          sample.left_valid = false;
          sample.right_valid = false;
          sample.left_observed = false;
          sample.right_observed = false;
        }
      }
      if (sample.left_valid) {
        last_left_l = sample.left_l;
        has_last_left = true;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ++left_observed_count;
#endif
      }
      if (sample.right_valid) {
        last_right_l = sample.right_l;
        has_last_right = true;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ++right_observed_count;
#endif
      }
    }
    if (relative_s >= kTollGateAvmCoverageStartRelativeS -
                          pnc::kMathEpsilon &&
        !sample.left_valid && has_last_left) {
      sample.left_valid = true;
      sample.left_l = last_left_l;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++left_held_count;
#endif
    }
    if (relative_s >= kTollGateAvmCoverageStartRelativeS -
                          pnc::kMathEpsilon &&
        !sample.right_valid && has_last_right) {
      sample.right_valid = true;
      sample.right_l = last_right_l;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++right_held_count;
#endif
    }
    if (relative_s >= kTollGateAvmCoverageStartRelativeS -
                          pnc::kMathEpsilon &&
        relative_s <= effective_end_relative_s + pnc::kMathEpsilon &&
        sample.left_observed && sample.right_observed) {
      ++bilateral_count;
    }
    toll_gate_avm_boundary_samples_.emplace_back(sample);
  }
  toll_gate_avm_constraint_valid_ = has_last_left || has_last_right;
  (*name_value1)["path_bound.toll_gate.avm_bilateral_count"] =
      static_cast<double>(bilateral_count);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Toll-gate AVM constraint prepared: physical_ref="
         << ego_reference_line.id() << ", target_ref="
         << target_reference_line.id() << ", ego_s=" << toll_gate_avm_ego_s_
         << ", avm_source_ref=" << avm_reference_line->id()
         << ", effective_relative_s=["
         << kTollGateAvmCoverageStartRelativeS << ", "
         << effective_end_relative_s << "], left_observed="
         << left_observed_count << ", right_observed="
         << right_observed_count << ", bilateral_observed="
         << bilateral_count << ", left_held=" << left_held_count
         << ", right_held=" << right_held_count
         << ", left_projection_failures="
         << left_projection_failure_count
         << ", right_projection_failures="
         << right_projection_failure_count
         << ", first_projection_failure_relative_s="
         << first_projection_failure_relative_s;
#endif
}

bool PathBoundDecider::IsTollGateAvmFarBoundarySafetyBufferApplicable(
    const TollGateAvmBoundarySample& sample) const {
  const double relative_s = sample.s - toll_gate_avm_ego_s_;
  // Only current bilateral observations qualify; held tail points do not.
  return sample.left_valid && sample.right_valid &&
      sample.left_observed && sample.right_observed &&
      std::isfinite(sample.left_l) && std::isfinite(sample.right_l) &&
      sample.left_l > sample.right_l + pnc::kMathEpsilon &&
      std::isfinite(relative_s) &&
      relative_s >= kTollGateAvmFarSafetyBufferStartRelativeS &&
      relative_s <= kTollGateAvmCoverageEndRelativeS +
                        kTollGateAvmCoverageEndOffset &&
      internal_ != nullptr &&
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE;
}

double PathBoundDecider::CalculateTollGateAvmFarRightExtraBuffer(
    const TollGateAvmBoundarySample& sample,
    const double symmetric_corridor_width) const {
  if (!FLAGS_enable_toll_gate_avm_far_right_extra_buffer ||
      kTollGateAvmFarRightExtraBuffer <= 0.0 ||
      !std::isfinite(symmetric_corridor_width) ||
      !IsTollGateAvmFarBoundarySafetyBufferApplicable(sample)) {
    return 0.0;
  }
  const double configured_scale =
      FLAGS_toll_gate_avm_far_right_extra_buffer_scale;
  if (!std::isfinite(configured_scale)) {
    return 0.0;
  }
  const double scale = std::clamp(configured_scale, 0.0, 1.0);
  return scale * std::min(
      kTollGateAvmFarRightExtraBuffer,
      std::max(0.0, symmetric_corridor_width -
                        kTollGateAvmFarRightExtraMinCorridorWidth));
}

double PathBoundDecider::CalculateTollGateAvmFarBoundarySafetyBuffer(
    const TollGateAvmBoundarySample& sample,
    const double unbuffered_corridor_width) const {
  if (!IsTollGateAvmFarBoundarySafetyBufferApplicable(sample) ||
      !std::isfinite(unbuffered_corridor_width) ||
      kTollGateAvmFarSafetyBuffer <= 0.0) {
    return 0.0;
  }
  const double safety_buffer = std::min(
      kTollGateAvmFarSafetyBuffer,
      std::max(0.0, (unbuffered_corridor_width -
                     kTollGateAvmFarSafetyMinCorridorWidth) * 0.5));
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Toll-gate AVM far safety buffer candidate: s=" << sample.s
         << ", ego_s=" << toll_gate_avm_ego_s_
         << ", relative_s=" << sample.s - toll_gate_avm_ego_s_
         << ", raw_avm=[" << sample.right_l << ", " << sample.left_l
         << "], unbuffered_corridor_width=" << unbuffered_corridor_width
         << ", buffer_per_side=" << safety_buffer
         << ", buffered_avm=[" << sample.right_l + safety_buffer << ", "
         << sample.left_l - safety_buffer << "]";
#endif
  return safety_buffer;
}

void PathBoundDecider::ApplyPreparedTollGateAvmRoadBoundaryConstraint(
    PathBound* const lane_bound, PathBound* const obstacles_bound) {
  if (!toll_gate_avm_constraint_valid_ || lane_bound == nullptr ||
      obstacles_bound == nullptr ||
      lane_bound->size() != obstacles_bound->size() ||
      lane_bound->size() != toll_gate_avm_boundary_samples_.size()) {
    return;
  }

  size_t left_constrained_count = 0U;
  size_t right_constrained_count = 0U;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  size_t invalid_corridor_count = 0U;
  double max_left_contraction = 0.0;
  double max_right_contraction = 0.0;
  double min_width_before = std::numeric_limits<double>::max();
  double min_width_after = std::numeric_limits<double>::max();
  double first_invalid_s = std::numeric_limits<double>::quiet_NaN();
#endif
  for (size_t i = 0; i < lane_bound->size(); ++i) {
    auto& sample = toll_gate_avm_boundary_samples_[i];
    sample.left_constrained = false;
    sample.right_constrained = false;
    sample.left_center_eligible = false;
    sample.right_center_eligible = false;
    const double right_before = std::get<1>(obstacles_bound->at(i));
    const double left_before = std::get<2>(obstacles_bound->at(i));
    const double lane_right_before = std::get<1>(lane_bound->at(i));
    const double lane_left_before = std::get<2>(lane_bound->at(i));
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    min_width_before = std::min(min_width_before, left_before - right_before);
#endif
    double new_left = sample.left_valid
        ? std::min(left_before, sample.left_l) : left_before;
    double new_right = sample.right_valid
        ? std::max(right_before, sample.right_l) : right_before;
    double new_lane_left = sample.left_valid
        ? std::min(lane_left_before, sample.left_l) : lane_left_before;
    double new_lane_right = sample.right_valid
        ? std::max(lane_right_before, sample.right_l) : lane_right_before;
    if (!std::isfinite(new_left) || !std::isfinite(new_right) ||
        !std::isfinite(new_lane_left) || !std::isfinite(new_lane_right) ||
        new_left <= new_right + pnc::kMathEpsilon ||
        new_lane_left <= new_lane_right + pnc::kMathEpsilon) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ++invalid_corridor_count;
      if (!std::isfinite(first_invalid_s)) {
        first_invalid_s = std::get<0>(obstacles_bound->at(i));
      }
#endif
      continue;
    }
    // Keep center eligibility based on raw AVM, independent of safety margin.
    const bool raw_left_constrained =
        new_left < left_before - pnc::kMathEpsilon;
    const bool raw_right_constrained =
        new_right > right_before + pnc::kMathEpsilon;
    const double safety_buffer = CalculateTollGateAvmFarBoundarySafetyBuffer(
        sample, std::min(new_lane_left, new_left) -
                    std::max(new_lane_right, new_right));
    double accepted_symmetric_buffer = 0.0;
    if (safety_buffer > 0.0) {
      const double buffered_left = sample.left_l - safety_buffer;
      const double buffered_right = sample.right_l + safety_buffer;
      const double buffered_corridor_width =
          std::min(std::min(lane_left_before, left_before), buffered_left) -
          std::max(std::max(lane_right_before, right_before), buffered_right);
      // Cancel only the new margin if rounding violates the minimum width.
      if (buffered_corridor_width >= kTollGateAvmFarSafetyMinCorridorWidth) {
        new_left = std::min(left_before, buffered_left);
        new_right = std::max(right_before, buffered_right);
        new_lane_left = std::min(lane_left_before, buffered_left);
        new_lane_right = std::max(lane_right_before, buffered_right);
        accepted_symmetric_buffer = safety_buffer;
      }
    }
    const double symmetric_corridor_width =
        std::min(new_lane_left, new_left) -
        std::max(new_lane_right, new_right);
    // Independent of whether the symmetric stage had any width budget.
    const double extra_right = CalculateTollGateAvmFarRightExtraBuffer(
        sample, symmetric_corridor_width);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    const double symmetric_right = std::max(new_lane_right, new_right);
    bool right_extra_cancelled = extra_right > 0.0;
#endif
    if (extra_right > 0.0) {
      const double buffered_right = sample.right_l +
          accepted_symmetric_buffer + extra_right;
      const double candidate_right = std::max(new_right, buffered_right);
      const double candidate_lane_right =
          std::max(new_lane_right, buffered_right);
      const double candidate_width = std::min(new_lane_left, new_left) -
          std::max(candidate_lane_right, candidate_right);
      // Preserve the accepted symmetric result if the extra stage is invalid.
      if (std::isfinite(candidate_right) &&
          std::isfinite(candidate_lane_right) &&
          std::isfinite(candidate_width) &&
          candidate_width >= kTollGateAvmFarRightExtraMinCorridorWidth) {
        new_right = candidate_right;
        new_lane_right = candidate_lane_right;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        right_extra_cancelled = false;
#endif
      }
    }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    if (IsTollGateAvmFarBoundarySafetyBufferApplicable(sample)) {
      ADEBUG << "Toll-gate AVM far safety buffer applied: relative_s="
             << sample.s - toll_gate_avm_ego_s_
             << ", accepted_symmetric_buffer=" << accepted_symmetric_buffer
             << ", symmetric_corridor_width=" << symmetric_corridor_width
             << ", right_extra_candidate=" << extra_right
             << ", right_bound_increment="
             << std::max(new_lane_right, new_right) - symmetric_right
             << ", final_corridor_width="
             << std::min(new_lane_left, new_left) -
                    std::max(new_lane_right, new_right)
             << ", right_extra_cancelled=" << right_extra_cancelled;
    }
#endif
    if (sample.left_valid) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      max_left_contraction =
          std::max(max_left_contraction, left_before - new_left);
#endif
      if (new_left < left_before - pnc::kMathEpsilon) {
        ++left_constrained_count;
        sample.left_constrained = true;
      }
      std::get<2>(lane_bound->at(i)) = new_lane_left;
      std::get<2>(obstacles_bound->at(i)) = new_left;
    }
    if (sample.right_valid) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      max_right_contraction =
          std::max(max_right_contraction, new_right - right_before);
#endif
      if (new_right > right_before + pnc::kMathEpsilon) {
        ++right_constrained_count;
        sample.right_constrained = true;
      }
      std::get<1>(lane_bound->at(i)) = new_lane_right;
      std::get<1>(obstacles_bound->at(i)) = new_right;
    }
    sample.left_center_eligible = kTollGateAvmCenterCandidateTolerance > 0.0
        ? sample.left_valid && sample.left_l <=
              left_before + kTollGateAvmCenterCandidateTolerance
        : sample.left_valid && raw_left_constrained;
    sample.right_center_eligible = kTollGateAvmCenterCandidateTolerance > 0.0
        ? sample.right_valid && sample.right_l >=
              right_before - kTollGateAvmCenterCandidateTolerance
        : sample.right_valid && raw_right_constrained;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    const double width_after = std::get<2>(obstacles_bound->at(i)) -
                               std::get<1>(obstacles_bound->at(i));
    min_width_after = std::min(min_width_after, width_after);
#endif
  }
  const size_t constraint_count =
      left_constrained_count + right_constrained_count;
  (*internal_->mutable_debug_info()->mutable_name_value1())
      ["path_bound.toll_gate.avm_constraint_count"] =
      static_cast<double>(constraint_count);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Toll-gate AVM hard constraint applied: left_points="
         << left_constrained_count << ", right_points="
         << right_constrained_count << ", max_left_contraction="
         << max_left_contraction << ", max_right_contraction="
         << max_right_contraction << ", min_width_before="
         << min_width_before << ", min_width_after=" << min_width_after
         << ", invalid_corridor_count=" << invalid_corridor_count
         << ", first_invalid_s=" << first_invalid_s;
#endif
}

bool PathBoundDecider::GenerateStaticObstaclesBound(
    const ReferenceLineInfo& reference_line_info,
    PathBound* const obstacles_bound,
    std::vector<ObstacleBoundSection>* const left_obstacle_bound_sections,
    std::vector<ObstacleBoundSection>* const right_obstacle_bound_sections) {
  if (obstacles_bound->empty()) {
    AERROR << "obstacles_bound is empty.";
    return false;
  }
  // sort obstacles
  auto obstacles = reference_line_info.path_decision().obstacles();
  auto sorted_obstacles = SortObstaclesForSweepLine(obstacles);

  double center_line = adc_frenet_l_;
  size_t obs_idx = 0;

  std::multiset<double, std::greater<double>> right_bounds;// large -> small
  std::multiset<double> left_bounds;
  right_bounds.insert(std::numeric_limits<double>::lowest());
  left_bounds.insert(std::numeric_limits<double>::max());

  std::map<std::string, size_t> left_section_start_idxs;
  std::map<std::string, size_t> right_section_start_idxs;

  left_obstacle_bound_sections->clear();
  right_obstacle_bound_sections->clear();
  // Maps obstacle ID's to the decided ADC pass direction, if ADC should
  // pass from left, then true; otherwise, false.
  std::unordered_map<std::string, bool> obs_id_to_direction;

  // Step through every path point.
  for (size_t i = 1; i < obstacles_bound->size(); ++i) {
    double curr_s = std::get<0>((*obstacles_bound)[i]);
    // Check and see if there is any obstacle change:
    if (obs_idx < sorted_obstacles.size() &&
        std::get<1>(sorted_obstacles[obs_idx]) < curr_s) {
      while (obs_idx < sorted_obstacles.size() &&
        std::get<1>(sorted_obstacles[obs_idx]) < curr_s) {
        const auto& curr_obstacle = sorted_obstacles[obs_idx];
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        const double curr_obstacle_s = std::get<1>(curr_obstacle);
#endif
        const double curr_obstacle_l_min = std::get<2>(curr_obstacle);
        const double curr_obstacle_l_max = std::get<3>(curr_obstacle);
        const std::string curr_obstacle_id = std::get<4>(curr_obstacle);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ADEBUG << "id[" << curr_obstacle_id << "] s[" << curr_obstacle_s
               << "] curr_obstacle_l_min[" << curr_obstacle_l_min
               << "] curr_obstacle_l_max[" << curr_obstacle_l_max
               << "] center_line[" << center_line << "]";
#endif
        if (std::get<0>(curr_obstacle) == 1) {
          if (curr_obstacle_l_min + curr_obstacle_l_max <
              center_line * 2 + pnc::kMathEpsilon) {
            // Obstacle is to the right of center-line, should pass from left.
            obs_id_to_direction[curr_obstacle_id] = true;
            right_bounds.insert(curr_obstacle_l_max);
            right_section_start_idxs.insert({curr_obstacle_id, i});
          } else {
            // Obstacle is to the left of center-line, should pass from right.
            obs_id_to_direction[curr_obstacle_id] = false;
            left_bounds.insert(curr_obstacle_l_min);
            left_section_start_idxs.insert({curr_obstacle_id, i});
          }
          UpdateObstaclesBoundaryAndCenterLine(
              i, *left_bounds.begin(), *right_bounds.begin(), obstacles_bound,
              &center_line);
        } else {
          // An existing obstacle exits our scope.
          if (obs_id_to_direction[curr_obstacle_id]) {
            right_bounds.erase(right_bounds.find(curr_obstacle_l_max));
            for (auto iter = right_section_start_idxs.begin();
                 iter != right_section_start_idxs.end(); ++iter) {
              if (iter->first == curr_obstacle_id) {
                right_obstacle_bound_sections->emplace_back(iter->second, i,
                                                            curr_obstacle_id,
                                                            curr_obstacle_l_min,
                                                            curr_obstacle_l_max);
                right_section_start_idxs.erase(iter->first);
                break;
              }
            }
          } else {
            left_bounds.erase(left_bounds.find(curr_obstacle_l_min));
            for (auto iter = left_section_start_idxs.begin();
                 iter != left_section_start_idxs.end(); ++iter) {
              if (iter->first== curr_obstacle_id) {
                left_obstacle_bound_sections->emplace_back(iter->second, i,
                                                           curr_obstacle_id,
                                                           curr_obstacle_l_min,
                                                           curr_obstacle_l_max);
                left_section_start_idxs.erase(iter->first);
                break;
              }
            }
          }
          obs_id_to_direction.erase(curr_obstacle_id);
        }
        // Update the bounds and center_line.
        std::get<1>((*obstacles_bound)[i]) = std::fmax(
            std::get<1>((*obstacles_bound)[i]), *right_bounds.begin());
        std::get<2>((*obstacles_bound)[i]) =
            std::fmin(std::get<2>((*obstacles_bound)[i]), *left_bounds.begin());
        center_line = (std::get<1>((*obstacles_bound)[i]) +
                       std::get<2>((*obstacles_bound)[i])) / 2.0;
        ++obs_idx;
      }
    } else {
      // If no obstacle change, update the bounds and center_line.
      std::get<1>((*obstacles_bound)[i]) =
          std::fmax(std::get<1>((*obstacles_bound)[i]), *right_bounds.begin());
      std::get<2>((*obstacles_bound)[i]) =
          std::fmin(std::get<2>((*obstacles_bound)[i]), *left_bounds.begin());
      center_line = (std::get<1>((*obstacles_bound)[i]) +
                     std::get<2>((*obstacles_bound)[i])) / 2.0;
    }
  }

  for (auto iter = left_section_start_idxs.begin();
       iter != left_section_start_idxs.end(); ++iter) {
    left_obstacle_bound_sections->emplace_back(
        iter->second, obstacles_bound->size() - 1, iter->first,
        std::get<1>((*obstacles_bound).back()),
        std::get<1>((*obstacles_bound).back()) + 1.0);     
  }

  for (auto iter = right_section_start_idxs.begin();
       iter != right_section_start_idxs.end(); ++iter) {
    right_obstacle_bound_sections->emplace_back(
        iter->second, obstacles_bound->size() - 1, iter->first,
        std::get<2>((*obstacles_bound).back()) - 1.0,
        std::get<2>((*obstacles_bound).back()));     
  }

  std::sort(left_obstacle_bound_sections->begin(),
            left_obstacle_bound_sections->end(),
            [](const ObstacleBoundSection& s1, const ObstacleBoundSection& s2) {
              if (s1.start_idx != s2.start_idx) {
                return s1.start_idx < s2.start_idx;
              } else {
                return s1.end_idx < s2.end_idx;
              }
            });
  std::sort(right_obstacle_bound_sections->begin(),
            right_obstacle_bound_sections->end(),
            [](const ObstacleBoundSection& s1, const ObstacleBoundSection& s2) {
              if (s1.start_idx != s2.start_idx) {
                return s1.start_idx < s2.start_idx;
              } else {
                return s1.end_idx < s2.end_idx;
              }
            });
  if (obstacles_bound->empty()) {
    AERROR << "Failed to get a valid obstacles boundary.";
    return false;
  }

  return true;
}

void PathBoundDecider::ResetTollGateOccBoundaryStabilization() {
  toll_gate_occ_bound_state_.clear();
  toll_gate_occ_next_bound_state_.clear();
  toll_gate_occ_reference_line_id_.clear();
  toll_gate_occ_previous_start_s_ = 0.0;
  toll_gate_occ_previous_adc_s_ = 0.0;
  toll_gate_occ_state_valid_ = false;
  ResetTollGateInteriorOccConfirmation();
  ResetTollGateOccTargetLEma();
}

void PathBoundDecider::ResetTollGateOccTargetLEma() const {
  toll_gate_occ_target_l_ema_ = 0.0;
  toll_gate_occ_target_l_ema_valid_ = false;
}

double PathBoundDecider::FilterTollGateOccPassThroughTargetL(
    const double raw_target_l) const {
  if (!kEnableTollGateOccTargetLEma) {
    ResetTollGateOccTargetLEma();
    return raw_target_l;
  }

  if (!toll_gate_occ_target_l_ema_valid_) {
    toll_gate_occ_target_l_ema_ = raw_target_l;
    toll_gate_occ_target_l_ema_valid_ = true;
    return raw_target_l;
  }

  const double alpha = std::clamp(kTollGateOccTargetLEmaAlpha, 0.0, 1.0);
  toll_gate_occ_target_l_ema_ =
      alpha * raw_target_l + (1.0 - alpha) * toll_gate_occ_target_l_ema_;
  return toll_gate_occ_target_l_ema_;
}

bool PathBoundDecider::FindTollGateOccPassThroughPoint(
    const PathBoundary& regular_boundary,
    TollGatePassThroughTarget* const target) const {
  if (target == nullptr) {
    ResetTollGateOccTargetLEma();
    return false;
  }
  auto* name_value1 =
      internal_->mutable_debug_info()->mutable_name_value1();
  (*name_value1)["path_bound.toll_occ_pass_through.active"] = 0.0;
  (*name_value1)["path_bound.toll_occ_pass_through.candidate_count"] = 0.0;
  (*name_value1)["path_bound.toll_occ_pass_through.s"] = 0.0;
  (*name_value1)["path_bound.toll_occ_pass_through.l"] = 0.0;
  (*name_value1)["path_bound.toll_occ_pass_through.raw_mean_l"] = 0.0;
  (*name_value1)["path_bound.toll_occ_pass_through.ema_enabled"] =
      kEnableTollGateOccTargetLEma ? 1.0 : 0.0;

  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE ||
      !toll_gate_occ_state_valid_ || toll_gate_occ_bound_state_.empty() ||
      toll_gate_occ_source_masks_.size() !=
          toll_gate_occ_bound_state_.size()) {
    ResetTollGateOccTargetLEma();
    return false;
  }

  const auto& obstacle_boundary = regular_boundary.obstacle_boundary();
  const auto& path_boundary = regular_boundary.path_boundary();
  if (obstacle_boundary.empty() ||
      obstacle_boundary.size() != path_boundary.size() ||
      regular_boundary.delta_s() <= pnc::kMathEpsilon) {
    ResetTollGateOccTargetLEma();
    return false;
  }
  const bool use_pure_occ_recenter_boundary =
      toll_gate_avm_constraint_valid_ &&
      toll_gate_occ_recenter_boundary_.size() >= obstacle_boundary.size();

  size_t state_idx = 0U;
  size_t candidate_count = 0U;
  bool found = false;
  double nearest_candidate_s = 0.0;
  double center_l_sum = 0.0;
  double nearest_bilateral_occ_s = std::numeric_limits<double>::max();
  const double fixed_min_pass_through_s =
      adc_frenet_s_ + kTollGateOccPassThroughMinForwardDistance;
  for (size_t i = 0; i < obstacle_boundary.size(); ++i) {
    const double s = regular_boundary.start_s() +
        static_cast<double>(i) * regular_boundary.delta_s();
    if (s <= adc_frenet_s_ + pnc::kMathEpsilon ||
        (kDefaultTollGateOccPassThroughCenterLMode ==
             TollGateOccPassThroughCenterLMode::kSelectedCenterLPosition &&
         s <= fixed_min_pass_through_s + pnc::kMathEpsilon)) {
      continue;
    }
    while (state_idx < toll_gate_occ_bound_state_.size() &&
           toll_gate_occ_bound_state_[state_idx].s <
               s - pnc::kMathEpsilon) {
      ++state_idx;
    }
    if (state_idx >= toll_gate_occ_bound_state_.size() ||
        std::fabs(toll_gate_occ_bound_state_[state_idx].s - s) >
            pnc::kMathEpsilon) {
      continue;
    }

    const auto& state = toll_gate_occ_bound_state_[state_idx];
    const auto& source = toll_gate_occ_source_masks_[state_idx];
    if (!state.left_occ_latched || !state.right_occ_latched ||
        (source.left & kTollGateNonOccSource) != 0U ||
        (source.right & kTollGateNonOccSource) != 0U) {
      continue;
    }

    const double right_l = use_pure_occ_recenter_boundary
        ? toll_gate_occ_recenter_boundary_[i].first
        : obstacle_boundary[i].first;
    const double left_l = use_pure_occ_recenter_boundary
        ? toll_gate_occ_recenter_boundary_[i].second
        : obstacle_boundary[i].second;
    if (left_l <= right_l + pnc::kMathEpsilon) {
      continue;
    }
    const double center_l = 0.5 * (right_l + left_l);
    if (center_l < path_boundary[i].first - pnc::kMathEpsilon ||
        center_l > path_boundary[i].second + pnc::kMathEpsilon) {
      continue;
    }

    ++candidate_count;
    center_l_sum += center_l;
    nearest_bilateral_occ_s = std::min(nearest_bilateral_occ_s, s);
    if (!found) {
      found = true;
      nearest_candidate_s = s;
    }
  }

  (*name_value1)["path_bound.toll_occ_pass_through.candidate_count"] =
      static_cast<double>(candidate_count);
  if (!found) {
    ResetTollGateOccTargetLEma();
    return false;
  }

  const double raw_mean_l =
      center_l_sum / static_cast<double>(candidate_count);
  const double selected_l =
      FilterTollGateOccPassThroughTargetL(raw_mean_l);
  (*name_value1)["path_bound.toll_occ_pass_through.raw_mean_l"] = raw_mean_l;

  double target_s = nearest_candidate_s;
  double minimal_forward_distance = kTollGateOccPassThroughMinForwardDistance;
  bool target_s_clamped = false;
  if (kDefaultTollGateOccPassThroughCenterLMode ==
      TollGateOccPassThroughCenterLMode::
          kNearestBilateralOccWithDynamicForwardDistance) {
    minimal_forward_distance = std::max(
        std::fabs(pnc::TruckStateProvider::speed()) *
            kTollGateOccPassThroughForwardTime,
        kTollGateOccPassThroughMinForwardDistance);
    const double minimal_forward_s =
        adc_frenet_s_ + minimal_forward_distance;
    target_s = std::max(minimal_forward_s, nearest_bilateral_occ_s);
    const double boundary_end_s =
        regular_boundary.start_s() +
        static_cast<double>(path_boundary.size() - 1U) *
            regular_boundary.delta_s();
    if (target_s > boundary_end_s) {
      target_s = boundary_end_s;
      target_s_clamped = true;
    }
  }

  if (!std::isfinite(target_s) || !std::isfinite(selected_l)) {
    ResetTollGateOccTargetLEma();
    return false;
  }
  target->s = target_s;
  target->l = selected_l;
  (*name_value1)["path_bound.toll_occ_pass_through.active"] = 1.0;
  (*name_value1)["path_bound.toll_occ_pass_through.s"] = target_s;
  (*name_value1)["path_bound.toll_occ_pass_through.l"] = selected_l;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Toll-gate OCC pass-through point: candidates="
         << candidate_count << ", nearest_candidate_s="
         << nearest_candidate_s << ", nearest_bilateral_occ_s="
         << nearest_bilateral_occ_s << ", minimal_forward_distance="
         << minimal_forward_distance << ", target_s=" << target_s
         << ", target_s_clamped=" << target_s_clamped
         << ", raw_mean_l=" << raw_mean_l << ", l=" << selected_l
         << ", ema_enabled=" << kEnableTollGateOccTargetLEma;
#endif
  return true;
}

void PathBoundDecider::PrepareTollGateAvmCenterObservations(
    const ReferenceLine& avm_reference_line,
    TollGateAvmCenterObservations& observations) {
  constexpr double kSampleRelativeS[] = {0.5, 2.0, 4.0, 6.0};
  bool left_covered = true;
  bool right_covered = true;
  for (size_t i = 0; i < observations.size(); ++i) {
    auto& prepared = observations[i];
    auto& observation = prepared.boundary;
    const bool queried =
        avm_reference_line.GetTollGateAvmRoadBoundaryByRelativeS(
            kSampleRelativeS[i], &observation);
    prepared.left_curb_valid = queried && observation.left_valid &&
        observation.left_type == pnc::ROAD_BOUNDARY_TYPE_CURB &&
        std::isfinite(observation.left_xy.x()) &&
        std::isfinite(observation.left_xy.y());
    prepared.right_curb_valid = queried && observation.right_valid &&
        observation.right_type == pnc::ROAD_BOUNDARY_TYPE_CURB &&
        std::isfinite(observation.right_xy.x()) &&
        std::isfinite(observation.right_xy.y());
    left_covered = left_covered && prepared.left_curb_valid;
    right_covered = right_covered && prepared.right_curb_valid;
  }
  toll_gate_avm_left_center_coverage_ = left_covered;
  toll_gate_avm_right_center_coverage_ = right_covered;
}

double PathBoundDecider::CalculateTollGateAvmSingleSideCenterWeight(
    const TollGateAvmBoundarySample& sample, const double center_l,
    const double occ_center_l) const {
  // Caller validates both centers and OCC availability once before use.
  if (!sample.left_observed || !sample.right_observed ||
      sample.left_center_eligible == sample.right_center_eligible) {
    return 1.0;
  }
  const bool opposite_covered = sample.left_center_eligible
      ? toll_gate_avm_right_center_coverage_
      : toll_gate_avm_left_center_coverage_;
  const double width = sample.left_l - sample.right_l;
  if (opposite_covered && std::isfinite(width) &&
      width > kTollGateAvmSingleSideWideCorridorThreshold + pnc::kMathEpsilon &&
      std::fabs(center_l - occ_center_l) >
          kTollGateAvmSingleSideCenterObservationTolerance + pnc::kMathEpsilon) {
    return 0.0;
  }
  return 1.0;
}

void PathBoundDecider::UpdateTollGateAvmCenterSuppressionFilter(
    const TollGateAvmCenterSelection& selection) const {
  const bool suppressed = selection.suppressed_count > 0U;
  if (suppressed != toll_gate_avm_center_suppression_active_) {
    ResetTollGateAvmCenterLEma();
  }
  if (suppressed && selection.suppressed_count == selection.candidate_count) {
    ResetTollGateAvmCenterLEma();
    ResetTollGateAvmCenterRamp();
  }
  toll_gate_avm_center_suppression_active_ = suppressed;
}

bool PathBoundDecider::FindTollGateAvmPassThroughPoint(
    const ReferenceLineInfo& reference_line_info,
    const TollGatePassThroughTarget* occ_target,
    TollGateAvmCenterSelection* const selection) const {
  if (selection == nullptr) {
    return false;
  }
  *selection = TollGateAvmCenterSelection();
  if (internal_ == nullptr) {
    return false;
  }
  auto* name_value1 = internal_->mutable_debug_info()->mutable_name_value1();
  (*name_value1)["path_bound.toll_gate.avm_center_l"] = 0.0;
  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON_TOLL_GATE ||
      reference_line_info.reference_line().id() != "9999" ||
      !toll_gate_avm_constraint_valid_ ||
      toll_gate_avm_boundary_samples_.empty()) {
    return false;
  }

  const double min_forward_s = toll_gate_avm_ego_s_ + std::max(
      std::fabs(pnc::TruckStateProvider::speed()) *
          kTollGateAvmPassThroughForwardTime,
      kTollGateAvmPassThroughMinForwardDistance);
  const double effective_end_relative_s =
      kTollGateAvmCoverageEndRelativeS + kTollGateAvmCoverageEndOffset;
  const bool evaluate_single_side_weight = occ_target != nullptr &&
      std::isfinite(occ_target->s) && std::isfinite(occ_target->l) &&
      (toll_gate_avm_left_center_coverage_ ||
       toll_gate_avm_right_center_coverage_);
  const double occ_center_l = evaluate_single_side_weight ? occ_target->l : 0.0;
  bool found = false;
  double nearest_bilateral_s = std::numeric_limits<double>::max();
  double last_bilateral_s = -std::numeric_limits<double>::max();
  double center_l_sum = 0.0;
  double raw_center_l_sum = 0.0;
  size_t count = 0U;
  for (const auto& sample : toll_gate_avm_boundary_samples_) {
    const double relative_s = sample.s - toll_gate_avm_ego_s_;
    if (relative_s < kTollGateAvmPassThroughMinForwardDistance -
                          pnc::kMathEpsilon ||
        relative_s > effective_end_relative_s + pnc::kMathEpsilon ||
        !sample.left_observed || !sample.right_observed ||
        (!sample.left_center_eligible && !sample.right_center_eligible) ||
        sample.left_l <= sample.right_l + pnc::kMathEpsilon) {
      continue;
    }
    double center_l = 0.0;
    if (sample.left_center_eligible && sample.right_center_eligible) {
      center_l = 0.5 * (sample.left_l + sample.right_l);
    } else if (sample.left_center_eligible) {
      center_l = sample.left_l - kTollGateAvmCenterEquivalentHalfWidth;
    } else {
      center_l = sample.right_l + kTollGateAvmCenterEquivalentHalfWidth;
    }
    if (!std::isfinite(center_l)) {
      continue;
    }
    ++selection->candidate_count;
    raw_center_l_sum += center_l;
    if (evaluate_single_side_weight &&
        CalculateTollGateAvmSingleSideCenterWeight(
            sample, center_l, occ_center_l) <= 0.0) {
      ++selection->suppressed_count;
      continue;
    }
    found = true;
    nearest_bilateral_s = std::min(nearest_bilateral_s, sample.s);
    last_bilateral_s = std::max(last_bilateral_s, sample.s);
    center_l_sum += center_l;
    ++count;
  }
  if (selection->candidate_count > 0U) {
    (*name_value1)["path_bound.toll_gate.avm_center_l"] =
        raw_center_l_sum / static_cast<double>(selection->candidate_count);
  }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Toll-gate AVM center selection: candidates="
         << selection->candidate_count << ", suppressed="
         << selection->suppressed_count << ", retained=" << count
         << ", zero_weight=" << (selection->suppressed_count > 0U && count == 0U);
#endif
  if (!found || count == 0U) {
    return false;
  }

  const double target_l = center_l_sum / static_cast<double>(count);
  double target_s = std::max(min_forward_s, nearest_bilateral_s);
  target_s = std::min(target_s, last_bilateral_s);
  if (!std::isfinite(target_s) || !std::isfinite(target_l)) {
    return false;
  }
  selection->target.s = target_s;
  selection->target.l = target_l;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Toll-gate AVM pass-through point: candidates=" << count
         << ", ego_s=" << toll_gate_avm_ego_s_
         << ", min_forward_s=" << min_forward_s
         << ", nearest_bilateral_s=" << nearest_bilateral_s
         << ", last_bilateral_s=" << last_bilateral_s
         << ", target_s=" << target_s << ", target_l=" << target_l;
#endif
  return true;
}

void PathBoundDecider::ResetTollGateAvmCenterRamp() const {
  toll_gate_avm_center_ramp_valid_ = false;
  toll_gate_avm_center_ramp_previous_ego_s_ = 0.0;
  toll_gate_avm_center_ramp_distance_ = 0.0;
}

double PathBoundDecider::UpdateTollGateAvmCenterRampGain(
    const double ego_s) const {
  if (!std::isfinite(ego_s) ||
      kTollGateAvmCenterRampDistance <= pnc::kMathEpsilon) {
    ResetTollGateAvmCenterRamp();
    return 0.0;
  }
  if (!toll_gate_avm_center_ramp_valid_) {
    toll_gate_avm_center_ramp_valid_ = true;
    toll_gate_avm_center_ramp_previous_ego_s_ = ego_s;
    toll_gate_avm_center_ramp_distance_ = 0.0;
    return 0.0;
  }

  const double delta_s = ego_s - toll_gate_avm_center_ramp_previous_ego_s_;
  toll_gate_avm_center_ramp_previous_ego_s_ = ego_s;
  if (delta_s > 0.0 &&
      delta_s <= kTollGateAvmCenterRampMaxValidStep) {
    toll_gate_avm_center_ramp_distance_ = std::min(
        kTollGateAvmCenterRampDistance,
        toll_gate_avm_center_ramp_distance_ + delta_s);
  }
  return std::clamp(toll_gate_avm_center_ramp_distance_ /
                        kTollGateAvmCenterRampDistance,
                    0.0, 1.0);
}

void PathBoundDecider::ResetTollGateAvmCenterLEma() const {
  toll_gate_avm_center_l_ema_valid_ = false;
  toll_gate_avm_center_l_ema_ = 0.0;
}

double PathBoundDecider::FilterTollGateAvmCenterL(
    const double raw_center_l) const {
  if (!std::isfinite(raw_center_l)) {
    return raw_center_l;
  }
  if (!kEnableTollGateAvmCenterLEma) {
    ResetTollGateAvmCenterLEma();
    return raw_center_l;
  }
  if (!toll_gate_avm_center_l_ema_valid_) {
    toll_gate_avm_center_l_ema_ = raw_center_l;
    toll_gate_avm_center_l_ema_valid_ = true;
    return raw_center_l;
  }

  const double alpha = std::clamp(kTollGateAvmCenterLEmaAlpha, 0.0, 1.0);
  toll_gate_avm_center_l_ema_ = alpha * raw_center_l +
      (1.0 - alpha) * toll_gate_avm_center_l_ema_;
  return toll_gate_avm_center_l_ema_;
}

void PathBoundDecider::SetTollGateAvmOccPassThroughPoint(
    const ReferenceLineInfo& reference_line_info,
    PathBoundary* const regular_boundary) const {
  if (regular_boundary == nullptr) {
    return;
  }

  const bool is_toll_gate_reference_line =
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE &&
      reference_line_info.reference_line().id() == "9999";
  if (!is_toll_gate_reference_line) {
    ResetTollGateAvmCenterRamp();
    ResetTollGateAvmCenterLEma();
  }

  TollGatePassThroughTarget occ_target;
  TollGateAvmCenterSelection avm_selection;
  bool has_occ_pass_through = FindTollGateOccPassThroughPoint(
      *regular_boundary, &occ_target);
  bool has_avm_pass_through = FindTollGateAvmPassThroughPoint(
      reference_line_info, has_occ_pass_through ? &occ_target : nullptr,
      &avm_selection);
  UpdateTollGateAvmCenterSuppressionFilter(avm_selection);
  TollGatePassThroughTarget avm_target = avm_selection.target;
  auto* name_value1 = internal_->mutable_debug_info()->mutable_name_value1();
  (*name_value1)["path_bound.toll_gate.avm_occ_fused_l"] = 0.0;
  const double occ_center_l = has_occ_pass_through
      ? occ_target.l : std::numeric_limits<double>::quiet_NaN();
  const double avm_center_l = has_avm_pass_through
      ? avm_target.l : std::numeric_limits<double>::quiet_NaN();
  const double filtered_avm_center_l = has_avm_pass_through
      ? FilterTollGateAvmCenterL(avm_target.l)
      : std::numeric_limits<double>::quiet_NaN();
  if (has_avm_pass_through) {
    avm_target.l = filtered_avm_center_l;
  }
  double selected_l = std::numeric_limits<double>::quiet_NaN();
  bool target_l_clamped = false;
  TollGatePassThroughTarget selected_target;
  const double avm_ramp_gain = has_avm_pass_through
      ? UpdateTollGateAvmCenterRampGain(toll_gate_avm_ego_s_) : 0.0;

  if (has_occ_pass_through && has_avm_pass_through) {
    selected_target.s = occ_target.s;
    const double desired_fused_l = 0.5 * (occ_target.l + avm_target.l);
    selected_target.l = occ_target.l +
        avm_ramp_gain * (desired_fused_l - occ_target.l);
    selected_l = selected_target.l;
    (*name_value1)["path_bound.toll_gate.avm_occ_fused_l"] = selected_l;
  } else if (has_avm_pass_through) {
    selected_target = avm_target;
    selected_target.l = avm_ramp_gain * avm_target.l;
    selected_l = selected_target.l;
    (*name_value1)["path_bound.toll_gate.avm_occ_fused_l"] = selected_l;
  } else if (has_occ_pass_through) {
    selected_target = occ_target;
    selected_l = selected_target.l;
    if (avm_selection.suppressed_count > 0U) {
      (*name_value1)["path_bound.toll_gate.avm_occ_fused_l"] = selected_l;
    }
  }

  if (has_avm_pass_through) {
    if (regular_boundary->delta_s() <= pnc::kMathEpsilon ||
        regular_boundary->path_boundary().empty()) {
      has_occ_pass_through = false;
      has_avm_pass_through = false;
    } else {
      const double relative_index =
          (selected_target.s - regular_boundary->start_s()) /
          regular_boundary->delta_s();
      const size_t target_index = static_cast<size_t>(std::clamp(
          std::llround(relative_index), 0LL,
          static_cast<long long>(
              regular_boundary->path_boundary().size() - 1U)));
      const auto& final_bound =
          regular_boundary->path_boundary()[target_index];
      if (final_bound.second <= final_bound.first + pnc::kMathEpsilon) {
        has_occ_pass_through = false;
        has_avm_pass_through = false;
      } else {
        const double clamped_l =
            std::clamp(selected_target.l,
                       final_bound.first, final_bound.second);
        target_l_clamped =
            std::fabs(clamped_l - selected_target.l) > pnc::kMathEpsilon;
        selected_l = clamped_l;
        selected_target.l = clamped_l;
      }
    }
  }

  if (has_occ_pass_through || has_avm_pass_through) {
    pnc::SLPoint selected_sl;
    selected_sl.set_s(selected_target.s);
    selected_sl.set_l(selected_target.l);
    pnc::Vec2d selected_xy;
    if (std::isfinite(selected_target.s) &&
        std::isfinite(selected_target.l) &&
        reference_line_info.reference_line().SLToXY(selected_sl,
                                                     &selected_xy) &&
        std::isfinite(selected_xy.x()) && std::isfinite(selected_xy.y())) {
      pnc::PathPoint pass_through_point;
      pass_through_point.set_x(selected_xy.x());
      pass_through_point.set_y(selected_xy.y());
      pass_through_point.set_theta(
          reference_line_info.reference_line().GetReferencePoint(
              selected_target.s).theta());
      pass_through_point.set_s(selected_target.s);
      regular_boundary->set_toll_gate_occ_pass_through_point(
          pass_through_point);
    } else {
      has_occ_pass_through = false;
      has_avm_pass_through = false;
    }
  }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Toll-gate center guidance: has_occ=" << has_occ_pass_through
         << ", has_avm=" << has_avm_pass_through
         << ", occ_center_l=" << occ_center_l
         << ", raw_avm_center_l=" << avm_center_l
         << ", filtered_avm_center_l=" << filtered_avm_center_l
         << ", selected_l=" << selected_l
         << ", avm_ramp_gain=" << avm_ramp_gain
         << ", target_l_clamped=" << target_l_clamped;
#endif
}

void PathBoundDecider::ResetRegularPathBoundBlockingDebug() const {
  auto* debug_info = internal_->mutable_debug_info();
  auto* name_value1 = debug_info->mutable_name_value1();
  auto* name_value2 = debug_info->mutable_name_value2();
  (*name_value1)["path_bound.blocking.valid"] = 0.0;
  (*name_value1)["path_bound.blocking.phase"] =
      static_cast<double>(BlockingDebugPhase::kNone);
  (*name_value1)["path_bound.blocking.type"] =
      static_cast<double>(BlockType::kNo);
  (*name_value1)["path_bound.blocking.detected_s"] = 0.0;
  (*name_value1)["path_bound.blocking.trim_s"] = 0.0;
  (*name_value1)["path_bound.blocking.obstacle_is_occ"] = 0.0;
  (*name_value1)["path_bound.blocking.lead_pass_relax.active"] = 0.0;
  (*name_value1)["path_bound.blocking.lead_pass_relax.width_gap"] = 0.0;
  (*name_value2)["path_bound.blocking.obstacle_id"] =
      kDefaultBlockingObstacleId;
}

void PathBoundDecider::RecordRegularPathBoundBlockingDebug(
    const BlockingDebugPhase phase,
    const PathBoundBlockingResult& result) const {
  if (phase == BlockingDebugPhase::kNone || !result.valid) {
    return;
  }

  auto* debug_info = internal_->mutable_debug_info();
  auto* name_value1 = debug_info->mutable_name_value1();
  auto* name_value2 = debug_info->mutable_name_value2();
  (*name_value1)["path_bound.blocking.valid"] = 1.0;
  (*name_value1)["path_bound.blocking.phase"] =
      static_cast<double>(phase);
  (*name_value1)["path_bound.blocking.type"] =
      static_cast<double>(result.type);
  (*name_value1)["path_bound.blocking.detected_s"] =
      result.detected_s;
  (*name_value1)["path_bound.blocking.trim_s"] = result.trim_s;
  (*name_value1)["path_bound.blocking.obstacle_is_occ"] =
      result.obstacle_is_occ ? 1.0 : 0.0;
  (*name_value2)["path_bound.blocking.obstacle_id"] =
      result.obstacle_id.empty() ? kDefaultBlockingObstacleId
                                 : result.obstacle_id;
}

void PathBoundDecider::ApplyTollGateOccBoundaryStabilization(
    const ReferenceLineInfo& reference_line_info,
    const PathBound& lane_bound,
    const std::vector<ObstacleBoundSection>& left_obstacle_bound_sections,
    const std::vector<ObstacleBoundSection>& right_obstacle_bound_sections,
    PathBound* const obstacles_bound) {
  auto record_debug = [this](const bool active, const size_t limited_count,
                             const double max_left_hold,
                             const double max_right_hold) {
    auto* name_value1 =
        internal_->mutable_debug_info()->mutable_name_value1();
    (*name_value1)["path_bound.toll_occ_stabilization.active"] =
        active ? 1.0 : 0.0;
    (*name_value1)["path_bound.toll_occ_stabilization.limited_point_count"] =
        static_cast<double>(limited_count);
    (*name_value1)["path_bound.toll_occ_stabilization.max_left_hold"] =
        max_left_hold;
    (*name_value1)["path_bound.toll_occ_stabilization.max_right_hold"] =
        max_right_hold;
  };

  const bool is_toll_gate =
      internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON_TOLL_GATE;
  const double ego_speed = std::fabs(pnc::TruckStateProvider::speed());
  if (!is_toll_gate || ego_speed >= kTollGateOccMaxSpeed) {
    if (toll_gate_occ_state_valid_) {
      ADEBUG << "Reset toll-gate OCC bound stabilization: out of scope.";
    }
    ResetTollGateOccBoundaryStabilization();
    record_debug(false, 0, 0.0, 0.0);
    return;
  }
  if (obstacles_bound == nullptr || obstacles_bound->empty() ||
      lane_bound.size() != obstacles_bound->size()) {
    AWARN << "Reset toll-gate OCC bound stabilization: invalid path bound.";
    ResetTollGateOccBoundaryStabilization();
    record_debug(false, 0, 0.0, 0.0);
    return;
  }

  // Each bit records whether the current bound section contains an OCC or a
  // non-OCC obstacle. Mixed sources bypass temporal stabilization.
  toll_gate_occ_source_masks_.assign(obstacles_bound->size(),
                                     TollGateOccSourceMask());
  auto mark_sources = [&reference_line_info](
                          const std::vector<ObstacleBoundSection>& sections,
                          const bool is_left,
                          std::vector<TollGateOccSourceMask>* const sources) {
    std::function<void(const ObstacleBoundSection&, bool*, bool*)>
        collect_source;
    collect_source = [&reference_line_info, &collect_source](
                         const ObstacleBoundSection& section,
                         bool* const has_occ, bool* const has_non_occ) {
      if (!section.obstacle_id.empty()) {
        const auto* obstacle =
            reference_line_info.path_decision().Find(section.obstacle_id);
        if (obstacle != nullptr && obstacle->is_occ()) {
          *has_occ = true;
        } else {
          // A missing ID is conservatively treated as a non-OCC source so
          // stale history cannot be applied to an unresolvable obstacle.
          *has_non_occ = true;
        }
      }
      for (const auto& child : section.obs_bounds) {
        collect_source(child, has_occ, has_non_occ);
      }
    };

    for (const auto& section : sections) {
      bool has_occ = false;
      bool has_non_occ = false;
      collect_source(section, &has_occ, &has_non_occ);
      std::uint8_t source = 0U;
      if (has_occ) {
        source |= kTollGateOccSource;
      }
      if (has_non_occ) {
        source |= kTollGateNonOccSource;
      }
      if (source == 0U || section.start_idx >= sources->size()) {
        continue;
      }
      const size_t end_idx =
          std::min(section.end_idx, sources->size() - 1U);
      for (size_t i = section.start_idx; i <= end_idx; ++i) {
        if (is_left) {
          sources->at(i).left |= source;
        } else {
          sources->at(i).right |= source;
        }
      }
    }
  };
  mark_sources(left_obstacle_bound_sections, true,
               &toll_gate_occ_source_masks_);
  mark_sources(right_obstacle_bound_sections, false,
               &toll_gate_occ_source_masks_);

  auto save_current_state = [this, &reference_line_info](
                                const PathBound& bound) {
    toll_gate_occ_bound_state_.clear();
    toll_gate_occ_bound_state_.reserve(bound.size());
    for (size_t i = 0; i < bound.size(); ++i) {
      TollGateOccBoundStatePoint point;
      point.s = std::get<0>(bound[i]);
      point.right_l = std::get<1>(bound[i]);
      point.left_l = std::get<2>(bound[i]);
      point.right_occ_latched =
          toll_gate_occ_source_masks_[i].right == kTollGateOccSource;
      point.left_occ_latched =
          toll_gate_occ_source_masks_[i].left == kTollGateOccSource;
      point.right_disappearance_hold_frames = point.right_occ_latched
          ? kTollGateOccDisappearanceHoldFrames
          : 0;
      point.left_disappearance_hold_frames = point.left_occ_latched
          ? kTollGateOccDisappearanceHoldFrames
          : 0;
      point.right_observed_widen_hold_frames = point.right_occ_latched
          ? kTollGateOccObservedWidenHoldFrames
          : 0;
      point.left_observed_widen_hold_frames = point.left_occ_latched
          ? kTollGateOccObservedWidenHoldFrames
          : 0;
      toll_gate_occ_bound_state_.push_back(point);
    }
    toll_gate_occ_reference_line_id_ =
        reference_line_info.reference_line().id();
    toll_gate_occ_previous_start_s_ = std::get<0>(bound.front());
    toll_gate_occ_previous_adc_s_ = adc_frenet_s_;
    toll_gate_occ_state_valid_ = true;
  };

  const std::string& reference_line_id =
      reference_line_info.reference_line().id();
  const double current_start_s = std::get<0>(obstacles_bound->front());
  const double current_end_s = std::get<0>(obstacles_bound->back());
  const double planning_loop_rate =
      std::fmax(FLAGS_planning_loop_rate, pnc::kMathEpsilon);
  const double max_adc_s_jump =
      std::fmax(1.0, ego_speed / planning_loop_rate + 0.5);
  const bool history_discontinuous =
      toll_gate_occ_state_valid_ &&
      (reference_line_id != toll_gate_occ_reference_line_id_ ||
       toll_gate_occ_bound_state_.empty() ||
       current_end_s < toll_gate_occ_bound_state_.front().s ||
       current_start_s > toll_gate_occ_bound_state_.back().s ||
       std::fabs(current_start_s - toll_gate_occ_previous_start_s_) >
           kTollGateOccStartSJumpThreshold ||
       std::fabs(adc_frenet_s_ - toll_gate_occ_previous_adc_s_) >
           max_adc_s_jump);
  if (history_discontinuous) {
    ADEBUG << "Reset toll-gate OCC bound stabilization: discontinuous "
           << "reference-s history, ref_line=" << reference_line_id
           << ", start_s=" << current_start_s
           << ", adc_s=" << adc_frenet_s_;
    ResetTollGateOccBoundaryStabilization();
  }
  if (!toll_gate_occ_state_valid_) {
    save_current_state(*obstacles_bound);
    record_debug(true, 0, 0.0, 0.0);
    return;
  }

  size_t history_upper_idx = 0U;
  auto interpolate_history = [this, &history_upper_idx](
                                 const double s,
                                 TollGateOccBoundStatePoint* const point) {
    if (s < toll_gate_occ_bound_state_.front().s ||
        s > toll_gate_occ_bound_state_.back().s) {
      return false;
    }
    while (history_upper_idx < toll_gate_occ_bound_state_.size() &&
           toll_gate_occ_bound_state_[history_upper_idx].s < s) {
      ++history_upper_idx;
    }
    if (history_upper_idx == 0U ||
        history_upper_idx == toll_gate_occ_bound_state_.size() ||
        std::fabs(toll_gate_occ_bound_state_[history_upper_idx].s - s) <=
            pnc::kMathEpsilon) {
      if (history_upper_idx == toll_gate_occ_bound_state_.size()) {
        *point = toll_gate_occ_bound_state_.back();
      } else {
        *point = toll_gate_occ_bound_state_[history_upper_idx];
      }
      return true;
    }
    const auto& lower = toll_gate_occ_bound_state_[history_upper_idx - 1U];
    const auto& upper = toll_gate_occ_bound_state_[history_upper_idx];
    const double ratio = (s - lower.s) / (upper.s - lower.s);
    point->s = s;
    point->right_l =
        lower.right_l + ratio * (upper.right_l - lower.right_l);
    point->left_l =
        lower.left_l + ratio * (upper.left_l - lower.left_l);
    const auto& nearest = ratio < 0.5 ? lower : upper;
    point->right_occ_latched = nearest.right_occ_latched;
    point->left_occ_latched = nearest.left_occ_latched;
    point->right_disappearance_hold_frames =
        nearest.right_disappearance_hold_frames;
    point->left_disappearance_hold_frames =
        nearest.left_disappearance_hold_frames;
    point->right_observed_widen_hold_frames =
        nearest.right_observed_widen_hold_frames;
    point->left_observed_widen_hold_frames =
        nearest.left_observed_widen_hold_frames;
    return true;
  };

  double adc_length =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base() +
      pnc::TruckConfigProvider::GetConfig()
          .tractor_config()
          .front_overhang_length();
  if (reference_line_info.truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    adc_length =
        pnc::TruckConfigProvider::GetConfig().trailer_config().wheel_base() -
        pnc::TruckConfigProvider::GetConfig()
            .trailer_config()
            .front_overhang_length();
  }
  auto is_passable = [&lane_bound](const size_t index, const double right_l,
                                   const double left_l,
                                   const double required_width) {
    return std::get<2>(lane_bound[index]) - right_l >= required_width &&
           left_l - std::get<1>(lane_bound[index]) >= required_width &&
           left_l - right_l >= required_width;
  };

  toll_gate_occ_next_bound_state_.clear();
  toll_gate_occ_next_bound_state_.resize(obstacles_bound->size());
  size_t limited_point_count = 0U;
  size_t passability_bypass_count = 0U;
  size_t disappearance_hold_point_count = 0U;
  size_t observed_widen_hold_point_count = 0U;
  size_t observed_widen_decay_point_count = 0U;
  size_t disappearance_decay_point_count = 0U;
  double max_left_hold = 0.0;
  double max_right_hold = 0.0;
  for (size_t i = 0; i < obstacles_bound->size(); ++i) {
    const double s = std::get<0>(obstacles_bound->at(i));
    const double raw_right_l = std::get<1>(obstacles_bound->at(i));
    const double raw_left_l = std::get<2>(obstacles_bound->at(i));
    double stable_right_l = raw_right_l;
    double stable_left_l = raw_left_l;
    auto& next_state = toll_gate_occ_next_bound_state_[i];
    next_state.s = s;
    next_state.right_l = raw_right_l;
    next_state.left_l = raw_left_l;
    TollGateOccBoundStatePoint history;
    if (!interpolate_history(s, &history)) {
      next_state.right_occ_latched =
          toll_gate_occ_source_masks_[i].right == kTollGateOccSource;
      next_state.left_occ_latched =
          toll_gate_occ_source_masks_[i].left == kTollGateOccSource;
      next_state.right_disappearance_hold_frames =
          next_state.right_occ_latched
          ? kTollGateOccDisappearanceHoldFrames
          : 0;
      next_state.left_disappearance_hold_frames =
          next_state.left_occ_latched
          ? kTollGateOccDisappearanceHoldFrames
          : 0;
      next_state.right_observed_widen_hold_frames =
          next_state.right_occ_latched
          ? kTollGateOccObservedWidenHoldFrames
          : 0;
      next_state.left_observed_widen_hold_frames =
          next_state.left_occ_latched
          ? kTollGateOccObservedWidenHoldFrames
          : 0;
      continue;
    }

    const bool right_current_occ =
        toll_gate_occ_source_masks_[i].right == kTollGateOccSource;
    const bool left_current_occ =
        toll_gate_occ_source_masks_[i].left == kTollGateOccSource;
    const bool right_no_source =
        toll_gate_occ_source_masks_[i].right == 0U;
    const bool left_no_source = toll_gate_occ_source_masks_[i].left == 0U;

    if (right_current_occ) {
      next_state.right_occ_latched = true;
      next_state.right_disappearance_hold_frames =
          kTollGateOccDisappearanceHoldFrames;
      if (history.right_occ_latched &&
          raw_right_l < history.right_l - pnc::kMathEpsilon) {
        int hold_frames = history.right_observed_widen_hold_frames;
        if (history.right_disappearance_hold_frames <
            kTollGateOccDisappearanceHoldFrames) {
          hold_frames = kTollGateOccObservedWidenHoldFrames;
        }
        if (hold_frames > 0) {
          stable_right_l = history.right_l;
          next_state.right_observed_widen_hold_frames = hold_frames - 1;
          ++observed_widen_hold_point_count;
        } else {
          const double release_step = std::min(
              kTollGateOccMaxReleaseStep,
              kTollGateOccReleaseAlpha * (history.right_l - raw_right_l));
          stable_right_l =
              std::max(raw_right_l, history.right_l - release_step);
          ++observed_widen_decay_point_count;
        }
      } else {
        next_state.right_observed_widen_hold_frames =
            kTollGateOccObservedWidenHoldFrames;
      }
    } else if (right_no_source && history.right_occ_latched &&
               raw_right_l < history.right_l - pnc::kMathEpsilon) {
      next_state.right_occ_latched = true;
      if (history.right_disappearance_hold_frames > 0) {
        stable_right_l = history.right_l;
        next_state.right_disappearance_hold_frames =
            history.right_disappearance_hold_frames - 1;
        ++disappearance_hold_point_count;
      } else {
        const double release_step = std::min(
            kTollGateOccMaxReleaseStep,
            kTollGateOccReleaseAlpha * (history.right_l - raw_right_l));
        stable_right_l =
            std::max(raw_right_l, history.right_l - release_step);
        ++disappearance_decay_point_count;
      }
    }

    if (left_current_occ) {
      next_state.left_occ_latched = true;
      next_state.left_disappearance_hold_frames =
          kTollGateOccDisappearanceHoldFrames;
      if (history.left_occ_latched &&
          raw_left_l > history.left_l + pnc::kMathEpsilon) {
        int hold_frames = history.left_observed_widen_hold_frames;
        if (history.left_disappearance_hold_frames <
            kTollGateOccDisappearanceHoldFrames) {
          hold_frames = kTollGateOccObservedWidenHoldFrames;
        }
        if (hold_frames > 0) {
          stable_left_l = history.left_l;
          next_state.left_observed_widen_hold_frames = hold_frames - 1;
          ++observed_widen_hold_point_count;
        } else {
          const double release_step = std::min(
              kTollGateOccMaxReleaseStep,
              kTollGateOccReleaseAlpha * (raw_left_l - history.left_l));
          stable_left_l =
              std::min(raw_left_l, history.left_l + release_step);
          ++observed_widen_decay_point_count;
        }
      } else {
        next_state.left_observed_widen_hold_frames =
            kTollGateOccObservedWidenHoldFrames;
      }
    } else if (left_no_source && history.left_occ_latched &&
               raw_left_l > history.left_l + pnc::kMathEpsilon) {
      next_state.left_occ_latched = true;
      if (history.left_disappearance_hold_frames > 0) {
        stable_left_l = history.left_l;
        next_state.left_disappearance_hold_frames =
            history.left_disappearance_hold_frames - 1;
        ++disappearance_hold_point_count;
      } else {
        const double release_step = std::min(
            kTollGateOccMaxReleaseStep,
            kTollGateOccReleaseAlpha * (raw_left_l - history.left_l));
        stable_left_l =
            std::min(raw_left_l, history.left_l + release_step);
        ++disappearance_decay_point_count;
      }
    }

    // A held historical boundary may smooth release, but it must not turn a
    // currently passable raw corridor into a new blocking corridor.
    const bool has_historical_hold =
        stable_right_l > raw_right_l + pnc::kMathEpsilon ||
        stable_left_l < raw_left_l - pnc::kMathEpsilon;
    const double required_width = has_historical_hold
        ? GetWidthAccordingKappa(
              adc_length, adc_width_, GetFilteredKappa(i), 0.0)
        : 0.0;
    if (has_historical_hold &&
        is_passable(i, raw_right_l, raw_left_l, required_width) &&
        !is_passable(i, stable_right_l, stable_left_l,
                     required_width + kTollGateOccPassabilityMargin)) {
      if (stable_right_l > raw_right_l + pnc::kMathEpsilon) {
        stable_right_l = raw_right_l;
        next_state.right_occ_latched = false;
        next_state.right_disappearance_hold_frames = 0;
        next_state.right_observed_widen_hold_frames = 0;
      }
      if (stable_left_l < raw_left_l - pnc::kMathEpsilon) {
        stable_left_l = raw_left_l;
        next_state.left_occ_latched = false;
        next_state.left_disappearance_hold_frames = 0;
        next_state.left_observed_widen_hold_frames = 0;
      }
      ++passability_bypass_count;
    }

    double right_hold = stable_right_l - raw_right_l;
    double left_hold = raw_left_l - stable_left_l;
    if (right_hold <= kTollGateOccReleaseFinishEpsilon) {
      stable_right_l = raw_right_l;
      right_hold = 0.0;
      if (!right_current_occ) {
        next_state.right_occ_latched = false;
        next_state.right_disappearance_hold_frames = 0;
        next_state.right_observed_widen_hold_frames = 0;
      }
    }
    if (left_hold <= kTollGateOccReleaseFinishEpsilon) {
      stable_left_l = raw_left_l;
      left_hold = 0.0;
      if (!left_current_occ) {
        next_state.left_occ_latched = false;
        next_state.left_disappearance_hold_frames = 0;
        next_state.left_observed_widen_hold_frames = 0;
      }
    }
    if (right_hold > pnc::kMathEpsilon || left_hold > pnc::kMathEpsilon) {
      ++limited_point_count;
      max_right_hold = std::max(max_right_hold, right_hold);
      max_left_hold = std::max(max_left_hold, left_hold);
    }
    std::get<1>(obstacles_bound->at(i)) = stable_right_l;
    std::get<2>(obstacles_bound->at(i)) = stable_left_l;
    next_state.right_l = stable_right_l;
    next_state.left_l = stable_left_l;
  }

  toll_gate_occ_bound_state_.swap(toll_gate_occ_next_bound_state_);
  toll_gate_occ_next_bound_state_.clear();
  toll_gate_occ_reference_line_id_ = reference_line_id;
  toll_gate_occ_previous_start_s_ = current_start_s;
  toll_gate_occ_previous_adc_s_ = adc_frenet_s_;
  toll_gate_occ_state_valid_ = true;
  record_debug(true, limited_point_count, max_left_hold, max_right_hold);
  ADEBUG << "Toll-gate OCC bound stabilization: limited_points="
         << limited_point_count << ", max_left_hold=" << max_left_hold
         << ", max_right_hold=" << max_right_hold
         << ", disappearance_hold_points="
         << disappearance_hold_point_count
         << ", observed_widen_hold_points="
         << observed_widen_hold_point_count
         << ", observed_widen_decay_points="
         << observed_widen_decay_point_count
         << ", disappearance_decay_points="
         << disappearance_decay_point_count
         << ", passability_bypass=" << passability_bypass_count;
}

void PathBoundDecider::ApplyTollGateOccOppositeSideExpansion(
    const ReferenceLineInfo& reference_line_info,
    const std::vector<ObstacleBoundSection>& left_obstacle_bound_sections,
    const std::vector<ObstacleBoundSection>& right_obstacle_bound_sections,
    PathBound* const lane_bound, PathBound* const obstacles_bound) const {
  const bool is_toll_gate =
      internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON_TOLL_GATE;
  if (!is_toll_gate ||
      std::fabs(pnc::TruckStateProvider::speed()) >= kTollGateOccMaxSpeed) {
    return;
  }
  if (lane_bound == nullptr || obstacles_bound == nullptr ||
      lane_bound->empty() || lane_bound->size() != obstacles_bound->size() ||
      toll_gate_occ_bound_state_.size() != obstacles_bound->size()) {
    AWARN << "Skip toll-gate OCC opposite-side expansion: invalid bound or "
          << "unaligned stabilization state.";
    return;
  }
  for (size_t i = 0; i < obstacles_bound->size(); ++i) {
    if (std::fabs(toll_gate_occ_bound_state_[i].s -
                  std::get<0>(obstacles_bound->at(i))) >
        pnc::kMathEpsilon) {
      AWARN << "Skip toll-gate OCC opposite-side expansion: stabilization "
            << "state is not aligned at index=" << i;
      return;
    }
  }

  struct PointNonOccConstraint {
    bool has_left = false;
    bool has_right = false;
    double left_l = std::numeric_limits<double>::max();
    double right_l = std::numeric_limits<double>::lowest();
  };
  std::vector<PointNonOccConstraint> non_occ_constraints(
      obstacles_bound->size());

  const auto collect_constraints =
      [&reference_line_info, obstacles_bound](
          const std::vector<ObstacleBoundSection>& sections,
          const bool is_left,
          std::vector<PointNonOccConstraint>* const constraints) {
        std::function<void(const ObstacleBoundSection&)> collect_section;
        collect_section = [&](const ObstacleBoundSection& section) {
          if (!section.obstacle_id.empty() &&
              section.start_idx < obstacles_bound->size() &&
              section.start_idx <= section.end_idx) {
            const auto* obstacle = reference_line_info.path_decision().Find(
                section.obstacle_id);
            const bool is_occ = obstacle != nullptr && obstacle->is_occ();
            const size_t end_idx =
                std::min(section.end_idx, obstacles_bound->size() - 1U);
            for (size_t i = section.start_idx; i <= end_idx; ++i) {
              auto& constraint = constraints->at(i);
              if (!is_occ && is_left) {
                constraint.has_left = true;
                constraint.left_l =
                    std::min(constraint.left_l, section.start_l);
              } else if (!is_occ) {
                constraint.has_right = true;
                constraint.right_l =
                    std::max(constraint.right_l, section.end_l);
              }
            }
          }
          for (const auto& child : section.obs_bounds) {
            collect_section(child);
          }
        };
        for (const auto& section : sections) {
          collect_section(section);
        }
      };
  collect_constraints(left_obstacle_bound_sections, true,
                      &non_occ_constraints);
  collect_constraints(right_obstacle_bound_sections, false,
                      &non_occ_constraints);
  bool left_occ_started = false;
  bool right_occ_started = false;
  double cumulative_left_occ_l = std::numeric_limits<double>::max();
  double cumulative_right_occ_l = std::numeric_limits<double>::lowest();
  double max_left_occ_shrink = 0.0;
  double max_right_occ_shrink = 0.0;
  for (size_t i = 0; i < obstacles_bound->size(); ++i) {
    const auto& state = toll_gate_occ_bound_state_[i];
    if (state.left_occ_latched) {
      left_occ_started = true;
      cumulative_left_occ_l = std::min(
          cumulative_left_occ_l, std::get<2>(obstacles_bound->at(i)));
    }
    if (state.right_occ_latched) {
      right_occ_started = true;
      cumulative_right_occ_l = std::max(
          cumulative_right_occ_l, std::get<1>(obstacles_bound->at(i)));
    }
    if (left_occ_started) {
      max_left_occ_shrink = std::max(
          max_left_occ_shrink,
          std::get<2>(lane_bound->at(i)) - cumulative_left_occ_l);
    }
    if (right_occ_started) {
      max_right_occ_shrink = std::max(
          max_right_occ_shrink,
          cumulative_right_occ_l - std::get<1>(lane_bound->at(i)));
    }
  }

  const double requested_right_expansion = std::min(
      std::max(0.0, max_left_occ_shrink),
      kTollGateMaxLaneBoundExpansion);
  const double requested_left_expansion = std::min(
      std::max(0.0, max_right_occ_shrink),
      kTollGateMaxLaneBoundExpansion);
  if (requested_right_expansion <= pnc::kMathEpsilon &&
      requested_left_expansion <= pnc::kMathEpsilon) {
    return;
  }

  size_t expanded_point_count = 0U;
  size_t limited_by_obstacle_count = 0U;
  double max_right_effective_expansion = 0.0;
  double max_left_effective_expansion = 0.0;
  left_occ_started = false;
  right_occ_started = false;
  cumulative_left_occ_l = std::numeric_limits<double>::max();
  cumulative_right_occ_l = std::numeric_limits<double>::lowest();
  for (size_t i = 0; i < obstacles_bound->size(); ++i) {
    const auto& state = toll_gate_occ_bound_state_[i];
    if (state.left_occ_latched) {
      left_occ_started = true;
      cumulative_left_occ_l = std::min(
          cumulative_left_occ_l, std::get<2>(obstacles_bound->at(i)));
    }
    if (state.right_occ_latched) {
      right_occ_started = true;
      cumulative_right_occ_l = std::max(
          cumulative_right_occ_l, std::get<1>(obstacles_bound->at(i)));
    }
    const double original_lane_right_l = std::get<1>(lane_bound->at(i));
    const double original_lane_left_l = std::get<2>(lane_bound->at(i));
    const double original_obstacle_right_l =
        std::get<1>(obstacles_bound->at(i));
    const double original_obstacle_left_l =
        std::get<2>(obstacles_bound->at(i));

    const double expanded_lane_right_l =
        original_lane_right_l - requested_right_expansion;
    const double expanded_lane_left_l =
        original_lane_left_l + requested_left_expansion;
    double expanded_obstacle_right_l =
        original_obstacle_right_l - requested_right_expansion;
    double expanded_obstacle_left_l =
        original_obstacle_left_l + requested_left_expansion;

    const auto& non_occ_constraint = non_occ_constraints[i];
    if (non_occ_constraint.has_right) {
      expanded_obstacle_right_l =
          std::max(expanded_obstacle_right_l, non_occ_constraint.right_l);
    }
    if (right_occ_started) {
      expanded_obstacle_right_l =
          std::max(expanded_obstacle_right_l, cumulative_right_occ_l);
    }
    if (non_occ_constraint.has_left) {
      expanded_obstacle_left_l =
          std::min(expanded_obstacle_left_l, non_occ_constraint.left_l);
    }
    if (left_occ_started) {
      expanded_obstacle_left_l =
          std::min(expanded_obstacle_left_l, cumulative_left_occ_l);
    }

    const double effective_right_expansion = std::max(
        0.0, original_obstacle_right_l - expanded_obstacle_right_l);
    const double effective_left_expansion = std::max(
        0.0, expanded_obstacle_left_l - original_obstacle_left_l);
    if (effective_right_expansion + pnc::kMathEpsilon <
            requested_right_expansion ||
        effective_left_expansion + pnc::kMathEpsilon <
            requested_left_expansion) {
      ++limited_by_obstacle_count;
    }

    std::get<1>(lane_bound->at(i)) = expanded_lane_right_l;
    std::get<2>(lane_bound->at(i)) = expanded_lane_left_l;
    std::get<1>(obstacles_bound->at(i)) = expanded_obstacle_right_l;
    std::get<2>(obstacles_bound->at(i)) = expanded_obstacle_left_l;
    ++expanded_point_count;
    max_right_effective_expansion = std::max(
        max_right_effective_expansion, effective_right_expansion);
    max_left_effective_expansion = std::max(
        max_left_effective_expansion, effective_left_expansion);
  }

  if (expanded_point_count > 0U) {
    ADEBUG << "Toll-gate OCC opposite-side expansion: expanded_points="
           << expanded_point_count
           << ", limited_by_obstacle=" << limited_by_obstacle_count
           << ", max_right_requested=" << requested_right_expansion
           << ", max_right_effective=" << max_right_effective_expansion
           << ", max_left_requested=" << requested_left_expansion
           << ", max_left_effective=" << max_left_effective_expansion;
  }
}

bool PathBoundDecider::CheckBlocking(
    const ReferenceLineInfo& reference_line_info,
    const std::vector<ObstacleBoundSection>&
        externded_left_obstacle_bound_sections,
    const std::vector<ObstacleBoundSection>&
        externded_right_obstacle_bound_sections,
    const PathBound& origin_obstacles_bound,
    PathBound* const lane_bound, 
    PathBound* const obstacles_bound,
    std::string* const blocking_obstacle_id, 
    bool* const is_bound_clear) const {
  last_check_blocking_result_ = PathBoundBlockingResult();

  if (lane_bound == nullptr || obstacles_bound == nullptr) {
    AERROR << "Input bound is null.";
    return false;
  }
  if (lane_bound->size() != obstacles_bound->size()) {
    AERROR << "Lane bound size is not equal to obstacles bound size.";
    return false;
  }
  if (lane_bound->size() > filted_kappas_.size()) {
    AWARN << "Insufficient filtered kappas. lane_bound="
           << lane_bound->size() << ", kappas=" << filted_kappas_.size();
  }

  int path_blocked_idx = -1;
  BlockType block_type = BlockType::kNo;

  double adc_length_base =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
  double adc_length =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base() + 
      pnc::TruckConfigProvider::GetConfig().tractor_config().front_overhang_length();
  if (reference_line_info.truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    adc_length_base =
        pnc::TruckConfigProvider::GetConfig().trailer_config().wheel_base();
    adc_length = pnc::TruckConfigProvider::GetConfig().trailer_config().wheel_base() - 
        pnc::TruckConfigProvider::GetConfig().trailer_config().front_overhang_length();
  }

  ADEBUG << "adc_length_base: " << adc_length_base << ", adc_length: "
         << adc_length << ", adc_width: " << adc_width_;
  ADEBUG << "lane bound size: " << lane_bound->size() 
         << ", obstacle bound size: " << obstacles_bound->size();

  const bool ignore_kappa_expansion_for_block_check =
      internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON_TOLL_GATE;
  bool blocked_by_toll_gate_min_width = false;
  for (size_t i = 0; i < lane_bound->size(); ++i) {
    double lane_width_limited_by_kappa = adc_width_;
    double obtacle_width_limited_by_kappa = adc_width_;
    if (!ignore_kappa_expansion_for_block_check) {
      lane_width_limited_by_kappa = GetWidthAccordingKappa(
          adc_length_base, adc_width_, GetFilteredKappa(i), 0.0);
      obtacle_width_limited_by_kappa = GetWidthAccordingKappa(
          adc_length, adc_width_, GetFilteredKappa(i), 0.0);
    }

    if (std::get<2>(lane_bound->at(i)) - std::get<1>(lane_bound->at(i)) <
            lane_width_limited_by_kappa) {
      block_type = BlockType::kLaneBound;
      path_blocked_idx = static_cast<int>(i);
      break;
    }

    if (ignore_kappa_expansion_for_block_check &&
        std::get<2>(obstacles_bound->at(i)) -
                std::get<1>(obstacles_bound->at(i)) <=
            kTollGateMinObstacleBoundWidth + pnc::kMathEpsilon) {
      blocked_by_toll_gate_min_width = true;
      block_type = BlockType::kObstacleLateral;
      path_blocked_idx = static_cast<int>(i);
      break;
    }

    if (std::get<2>(lane_bound->at(i)) - std::get<1>(obstacles_bound->at(i)) <
            obtacle_width_limited_by_kappa &&
        std::get<2>(obstacles_bound->at(i)) - std::get<1>(lane_bound->at(i)) <
            obtacle_width_limited_by_kappa) {
      block_type = BlockType::kBothSideObstacleLane;
      path_blocked_idx = static_cast<int>(i);
      break;
    }

    if (std::get<2>(lane_bound->at(i)) - std::get<1>(obstacles_bound->at(i)) <
            obtacle_width_limited_by_kappa) {
      if (BlockCheckInPlatoon(std::get<0>(lane_bound->at(i)),
                              std::get<2>(lane_bound->at(i)),
                              std::get<1>(obstacles_bound->at(i)))) {
        block_type = BlockType::kRightObstacleLeftLane;
        path_blocked_idx = static_cast<int>(i);
        break;
      }
    }

    if (std::get<2>(obstacles_bound->at(i)) - std::get<1>(lane_bound->at(i)) <
            obtacle_width_limited_by_kappa) {
      if (BlockCheckInPlatoon(std::get<0>(lane_bound->at(i)),
                              std::get<2>(obstacles_bound->at(i)),
                              std::get<1>(lane_bound->at(i)))) {
        block_type = BlockType::kLeftObstacleRightLane;
        path_blocked_idx = static_cast<int>(i);
        break;
      }
    }

    if (std::get<2>(obstacles_bound->at(i)) -
            std::get<1>(obstacles_bound->at(i)) <
            obtacle_width_limited_by_kappa) {
      const double width =
          std::get<2>(obstacles_bound->at(i)) -
          std::get<1>(obstacles_bound->at(i));
      const double tolerance = obtacle_width_limited_by_kappa - width;
      const double block_s = std::get<0>(lane_bound->at(i));
      if (ShouldRelaxObstacleLateralBlockByLeadPassage(
              reference_line_info, block_s, width,
              obtacle_width_limited_by_kappa)) {
        continue;
      }
      if (internal_->planning_status().scenario_status().stage_type() 
              == pnc::StageType::PLATOON_FOLLOW_STAGE &&
          std::fabs(tolerance) < 0.3 &&
          std::fabs(width) > 3.0) {
        continue;
      }
      block_type = BlockType::kObstacleLateral;
      path_blocked_idx = static_cast<int>(i);
      break;
    }
  }

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "path_blocked_idx: " << path_blocked_idx;
#endif

  double d = adc_length_ * 2.0;
  double k = -d / adc_width_;
  if (reference_line_info.truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    d = adc_length_ * 3.0;
    k = -d / (adc_width_ * 1.1);
  }

  const auto lon_distance_limit = [&](const double lat_dis) -> double {
    double lat_dis_clamped = std::clamp(
        lat_dis, -config_.path_bound_decider_config().default_lane_width(),
        config_.path_bound_decider_config().default_lane_width());
    double lon = std::fmax(0.0, k * lat_dis_clamped + d);
    return lon;
  };

  const auto opposite_back_section = [](const auto& begin, const auto& end,
                                        const auto& value) {
    for (auto it = begin; it != end; ++it) {
      if (it->end_idx < value) {
        return it;
      }
    }
    return end;
  };

  auto opposite_back_section_iter =
      externded_right_obstacle_bound_sections.rend();
  for (auto left_iter = externded_left_obstacle_bound_sections.begin();
       left_iter != externded_left_obstacle_bound_sections.end(); ++left_iter) {
    if (path_blocked_idx > 0 && left_iter->end_idx > path_blocked_idx) {
      break;
    }
    opposite_back_section_iter =
        opposite_back_section(externded_right_obstacle_bound_sections.rbegin(),
                              opposite_back_section_iter, left_iter->start_idx);
    if (opposite_back_section_iter ==
          externded_right_obstacle_bound_sections.rend()) {
      // AINFO << "rend";
      continue;
    } else {
      double lat_dis =
          std::get<2>(obstacles_bound->at((left_iter->start_idx))) -
          std::get<1>(
              obstacles_bound->at((opposite_back_section_iter->start_idx)));
      double lon_dis =
          s_resolution_ * static_cast<int>(left_iter->start_idx -
                                           opposite_back_section_iter->end_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "left_iter start_idx : " << left_iter->start_idx;
      ADEBUG << "opposite_back_section_iter end_idx : "
             << opposite_back_section_iter->end_idx;
      ADEBUG << "lon_dis " << lon_dis << ", lat_dis " << lat_dis
             << ", lon_distance_limit(lat_dis) " << lon_distance_limit(lat_dis);
#endif
      if (lon_dis < lon_distance_limit(lat_dis)) {
        block_type = BlockType::kLeftObstacleLong;
        path_blocked_idx = static_cast<int>(left_iter->start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ADEBUG << "path_blocked_idx: " << path_blocked_idx;
#endif
        break;
      }
    }
  }

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Block type: " << static_cast<int>(block_type);
#endif

  opposite_back_section_iter = externded_left_obstacle_bound_sections.rend();
  for (auto right_iter = externded_right_obstacle_bound_sections.begin();
       right_iter != externded_right_obstacle_bound_sections.end();
       ++right_iter) {
    if (path_blocked_idx > 0 && right_iter->end_idx > path_blocked_idx) {
      break;
    }
    opposite_back_section_iter = opposite_back_section(
        externded_left_obstacle_bound_sections.rbegin(),
        opposite_back_section_iter, right_iter->start_idx);
    if (opposite_back_section_iter ==
        externded_left_obstacle_bound_sections.rend()) {
      // ADEBUG << "rend";
      continue;
    } else {
      double lat_dis =
          std::get<2>(
              obstacles_bound->at((opposite_back_section_iter->start_idx))) -
          std::get<1>(obstacles_bound->at((right_iter->start_idx)));

      double lon_dis =
          s_resolution_ * static_cast<int>(right_iter->start_idx -
                                           opposite_back_section_iter->end_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "right_iter start_idx : " << right_iter->start_idx;
      ADEBUG << "opposite_back_section_iter end_idx : "
             << opposite_back_section_iter->end_idx;
      ADEBUG << "lon_dis " << lon_dis << ", lat_dis " << lat_dis
             << ", lon_distance_limit(lat_dis) " << lon_distance_limit(lat_dis);
#endif
      if (lon_dis < lon_distance_limit(lat_dis)) {
        block_type = BlockType::kRightObstacleLong;
        path_blocked_idx = static_cast<int>(right_iter->start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
        ADEBUG << "path_blocked_idx: " << path_blocked_idx;
#endif
        break;
      }
    }
  }

  if (!externded_left_obstacle_bound_sections.empty()) {
    if (path_blocked_idx >
        externded_left_obstacle_bound_sections.front().start_idx) {
      *is_bound_clear = false;
    }
  }
  if (!externded_right_obstacle_bound_sections.empty()) {
    if (path_blocked_idx >
        externded_right_obstacle_bound_sections.front().start_idx) {
      *is_bound_clear = false;
    }
  }

  const int detected_path_blocked_idx = path_blocked_idx;
  
  std::string left_blocking_obstacle_id = "";
  std::string right_blocking_obstacle_id = "";
  int left_blocked_idx = std::numeric_limits<int>::max();
  int right_blocked_idx = std::numeric_limits<int>::max();

  if (block_type == BlockType::kNo || block_type == BlockType::kLaneBound) {
    *blocking_obstacle_id = "";
  } else if (block_type == BlockType::kBothSideObstacleLane) {
    BothSideObstacleLaneBlockInfo(
        path_blocked_idx,
        externded_left_obstacle_bound_sections,
        externded_right_obstacle_bound_sections,
        origin_obstacles_bound,
        *lane_bound,
        &left_blocked_idx,
        &left_blocking_obstacle_id,
        &right_blocked_idx,
        &right_blocking_obstacle_id);
  } else if (block_type == BlockType::kLeftObstacleRightLane) {
    LeftObstacleRightLaneBlockInfo(
        path_blocked_idx,
        externded_left_obstacle_bound_sections,
        origin_obstacles_bound,
        *lane_bound,
        &left_blocked_idx,
        &left_blocking_obstacle_id);
  } else if (block_type == BlockType::kRightObstacleLeftLane) {
    RightObstacleLeftLaneBlockInfo(
        path_blocked_idx,
        externded_right_obstacle_bound_sections,
        origin_obstacles_bound,
        *lane_bound,
        &right_blocked_idx,
        &right_blocking_obstacle_id);
  } else if (block_type == BlockType::kObstacleLateral) {
    ObstacleLateralBlockInfo(
        path_blocked_idx,
        externded_left_obstacle_bound_sections,
        externded_right_obstacle_bound_sections,
        origin_obstacles_bound,
        &left_blocked_idx,
        &left_blocking_obstacle_id,
        &right_blocked_idx,
        &right_blocking_obstacle_id);
  } else if (block_type == BlockType::kLeftObstacleLong) {
    LeftObstacleLongBlockInfo(
        path_blocked_idx,
        externded_left_obstacle_bound_sections,
        &left_blocked_idx,
        &left_blocking_obstacle_id);
  } else if (block_type == BlockType::kRightObstacleLong) {
    RightObstacleLongBlockInfo(
        path_blocked_idx,
        externded_right_obstacle_bound_sections,
        &right_blocked_idx,
        &right_blocking_obstacle_id);
  } else {
    // do nothing
  }

  if (left_blocked_idx < static_cast<int>(std::numeric_limits<int>::max() / 2)) {
    *blocking_obstacle_id = left_blocking_obstacle_id;
    path_blocked_idx = left_blocked_idx;
  } else if (right_blocked_idx < static_cast<int>(std::numeric_limits<int>::max() / 2)) {
    *blocking_obstacle_id = right_blocking_obstacle_id;
    path_blocked_idx = right_blocked_idx;
  }

  if (blocked_by_toll_gate_min_width) {
    const int available_point_count = static_cast<int>(
        std::min(lane_bound->size(), obstacles_bound->size()));
    const int minimum_point_count =
        std::min(kTollGateMinRetainedBoundPoints, available_point_count);
    path_blocked_idx = std::min(
        available_point_count, std::max(path_blocked_idx, minimum_point_count));
  }

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << " CheckBlocking , path_blocked_idx is " << path_blocked_idx;
  ADEBUG << " CheckBlocking , blocking_obstacle_id is " << *blocking_obstacle_id;
#endif
  // auto* ooooo = reference_line_info_->path_decision()->Find(*blocking_obstacle_id);
  // if (ooooo != nullptr) {
  //   if (ooooo->is_occ()) {
  //     ADEBUG << " occ id : " << ooooo->occ_obb().occ_obstacle_id;
  //   }
  // }
  if (path_blocked_idx != -1) {
    const auto index_to_s = [this, lane_bound](const int index) {
      if (index >= 0 && index < static_cast<int>(lane_bound->size())) {
        return std::get<0>(lane_bound->at(static_cast<size_t>(index)));
      }
      return std::get<0>(lane_bound->front()) + index * s_resolution_;
    };
    const auto* blocking_obstacle = blocking_obstacle_id->empty()
        ? nullptr
        : reference_line_info.path_decision().Find(*blocking_obstacle_id);
    last_check_blocking_result_.valid = true;
    last_check_blocking_result_.type = block_type;
    last_check_blocking_result_.detected_s =
        index_to_s(detected_path_blocked_idx);
    last_check_blocking_result_.trim_s = index_to_s(path_blocked_idx);
    last_check_blocking_result_.obstacle_is_occ =
        blocking_obstacle != nullptr && blocking_obstacle->is_occ();
    last_check_blocking_result_.obstacle_id = *blocking_obstacle_id;
  }
  TrimPathBounds(path_blocked_idx, lane_bound);
  TrimPathBounds(path_blocked_idx, obstacles_bound);
  return true;
}

bool PathBoundDecider::BlockCheckInPlatoon(
    const double s, const double free_left_l, const double free_right_l) const {
  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON &&
      internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::VEHICLE_FOLLOW) {
    return true;
  }

  if (s > lead_vehicle_s_) {
    return false;
  }
  if (free_left_l <= free_right_l + pnc::kMathEpsilon) {
    AERROR << "Invalid platoon free corridor at s=" << s << ": ["
           << free_right_l << ", " << free_left_l << "]";
    return true;
  }
  if (lead_vehicle_sl_.empty()) {
    AWARN << "Lead vehicle path envelope is empty at s=" << s
          << ", keep blocking conservatively.";
    return true;
  }

  auto func = [](const PathBoundPoint& ppt, const double ss) {
    return std::get<0>(ppt) < ss;
  };

  auto it_lower = std::lower_bound(
      lead_vehicle_sl_.begin(),
      lead_vehicle_sl_.end(), s, func);
  if (it_lower == lead_vehicle_sl_.end()) {
    AWARN << "Lead vehicle path envelope does not cover s=" << s
          << ", keep blocking conservatively.";
    return true;
  }
  const double lead_right_l = std::get<1>(*it_lower);
  const double lead_left_l = std::get<2>(*it_lower);
  const bool overlaps_lead_path =
      lead_right_l < free_left_l - pnc::kMathEpsilon &&
      lead_left_l > free_right_l + pnc::kMathEpsilon;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Platoon blocking check at s=" << s << ", free corridor=["
         << free_right_l << ", " << free_left_l << "], lead envelope=["
         << lead_right_l << ", " << lead_left_l << "], overlap="
         << overlaps_lead_path << ", is blocked=" << !overlaps_lead_path;
#endif
  const bool is_blocked = !overlaps_lead_path; // blocked if no overlap
  return is_blocked;
}

bool PathBoundDecider::IsLeadVehicleReferenceLine(
    const ReferenceLineInfo& reference_line_info) const {
  return reference_line_info.reference_line().id() == "9999" &&
         internal_->planning_status().scenario_status().scenario_type() !=
             pnc::ScenarioType::PLATOON_TOLL_GATE;
}

bool PathBoundDecider::GetLeadVehicleTailS(
    const ReferenceLine& reference_line, double* const lead_tail_s) const {
  if (lead_tail_s == nullptr || !LeadVehicle::Instance()->is_valided()) {
    return false;
  }
  SLBoundary lead_sl_boundary;
  if (!reference_line.GetSLBoundary(LeadVehicle::Instance()->tractor_box(),
                                    &lead_sl_boundary)) {
    return false;
  }
  *lead_tail_s = lead_sl_boundary.start_s();
  return std::isfinite(*lead_tail_s);
}

bool PathBoundDecider::ShouldRelaxObstacleLateralBlockByLeadPassage(
    const ReferenceLineInfo& reference_line_info, const double block_s,
    const double available_width, const double required_width) const {
  const double width_gap = required_width - available_width;
  if (!std::isfinite(block_s) || !std::isfinite(width_gap) ||
      width_gap < -pnc::kMathEpsilon ||
      width_gap > kLeadPassedCurveBlockWidthTolerance + pnc::kMathEpsilon ||
      !IsLeadVehicleReferenceLine(reference_line_info)) {
    return false;
  }

  double lead_tail_s = 0.0;
  if (!GetLeadVehicleTailS(reference_line_info.reference_line(),
                           &lead_tail_s)) {
    return false;
  }
  if (lead_tail_s + pnc::kMathEpsilon <
      block_s + kLeadTailPassedBlockMargin) {
    return false;
  }

  auto* name_value1 = internal_->mutable_debug_info()->mutable_name_value1();
  (*name_value1)["path_bound.blocking.lead_pass_relax.active"] = 1.0;
  (*name_value1)["path_bound.blocking.lead_pass_relax.width_gap"] = width_gap;
  return true;
}

void PathBoundDecider::BothSideObstacleLaneBlockInfo(
    const int path_blocked_idx,
    const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
    const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
    const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
    const std::vector<std::tuple<double, double, double>>& lane_bound,
    int* const left_blocked_idx,
    std::string* const left_blocking_obstacle_id,
    int* const right_blocked_idx,
    std::string* const right_blocking_obstacle_id) const {
  std::string temp_left_blocking_obstacle_id = "";
  std::string temp_right_blocking_obstacle_id = "";
  int temp_left_blocked_idx = std::numeric_limits<int>::max();
  int temp_right_blocked_idx = std::numeric_limits<int>::max();

  LeftObstacleRightLaneBlockInfo(
      path_blocked_idx,
      externded_left_obstacle_bound_sections,
      origin_obstacles_bound,
      lane_bound,
      &temp_left_blocked_idx,
      &temp_left_blocking_obstacle_id);

  RightObstacleLeftLaneBlockInfo(
      path_blocked_idx,
      externded_right_obstacle_bound_sections,
      origin_obstacles_bound,
      lane_bound,
      &temp_right_blocked_idx,
      &temp_right_blocking_obstacle_id);

  if (temp_left_blocked_idx < temp_right_blocked_idx) {
    *left_blocking_obstacle_id = temp_left_blocking_obstacle_id;
    *left_blocked_idx = temp_left_blocked_idx; 
    ADEBUG << "Left block obstacle id: " << *left_blocking_obstacle_id;
    return;
  } else if (temp_left_blocked_idx > temp_right_blocked_idx) {
    *right_blocking_obstacle_id = temp_right_blocking_obstacle_id;
    *right_blocked_idx = temp_right_blocked_idx; 
    ADEBUG << "right block obstacle id: " << *right_blocking_obstacle_id;
    return;
  }
}

void PathBoundDecider::LeftObstacleRightLaneBlockInfo(
    const int path_blocked_idx,
    const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
    const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
    const std::vector<std::tuple<double, double, double>>& lane_bound,
    int* const left_blocked_idx,
    std::string* const blocking_obstacle_id) const {
  (void)origin_obstacles_bound;
  double adc_length =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base() + 
      pnc::TruckConfigProvider::GetConfig().tractor_config().front_overhang_length();
  if (reference_line_info_->truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    adc_length = pnc::TruckConfigProvider::GetConfig().trailer_config().wheel_base() - 
        pnc::TruckConfigProvider::GetConfig().trailer_config().front_overhang_length();
  }
  
  *left_blocked_idx = path_blocked_idx + 1;
  
  for (const auto& section : externded_left_obstacle_bound_sections) {
    if (section.start_idx <= path_blocked_idx && section.end_idx >= path_blocked_idx) {
      double obtacle_width_limited_by_kappa = GetWidthAccordingKappa(
              adc_length, adc_width_,
              GetFilteredKappa(static_cast<size_t>(path_blocked_idx)), 0.0);
      if (section.start_l - std::get<1>(lane_bound.at(path_blocked_idx)) <
            obtacle_width_limited_by_kappa &&
            static_cast<int>(section.start_idx) < *left_blocked_idx) {
        *blocking_obstacle_id = section.obstacle_id;
        *left_blocked_idx = static_cast<int>(section.start_idx); 
      }
      // AERROR << "section.obs_bounds size: " << section.obs_bounds.size();
      // for(const auto& obs_bound : section.obs_bounds) {
      //   // size_t index = obs_bound.start_idx;
      //   double obtacle_width_limited_by_kappa = GetWidthAccordingKappa(
      //         adc_length, adc_width_, filted_kappas_.at(path_blocked_idx), 0.0);
      //   if (std::get<2>(origin_obstacles_bound.at(path_blocked_idx)) - std::get<1>(lane_bound.at(path_blocked_idx)) <
      //       obtacle_width_limited_by_kappa) {
      //     *blocking_obstacle_id = obs_bound.obstacle_id;
      //     *left_blocked_idx = static_cast<int>(obs_bound.start_idx); 
      //     return;
      //   }
      // }
    }
  }
}

void PathBoundDecider::RightObstacleLeftLaneBlockInfo(
    const int path_blocked_idx,
    const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
    const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
    const std::vector<std::tuple<double, double, double>>& lane_bound,
    int* const right_blocked_idx,
    std::string* const right_blocking_obstacle_id) const {
  double adc_length =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base() + 
      pnc::TruckConfigProvider::GetConfig().tractor_config().front_overhang_length();
  if (reference_line_info_->truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    adc_length = pnc::TruckConfigProvider::GetConfig().trailer_config().wheel_base() - 
        pnc::TruckConfigProvider::GetConfig().trailer_config().front_overhang_length();
  }
  
  for (const auto& section : externded_right_obstacle_bound_sections) {
    if (section.start_idx <= path_blocked_idx && section.end_idx >= path_blocked_idx) {
      for(const auto& obs_bound : section.obs_bounds) {
        size_t index = obs_bound.start_idx;
        double obtacle_width_limited_by_kappa = GetWidthAccordingKappa(
              adc_length, adc_width_, GetFilteredKappa(index), 0.0);
        if (std::get<2>(lane_bound.at(index)) - std::get<1>(origin_obstacles_bound.at(index)) <
            obtacle_width_limited_by_kappa) {
          *right_blocking_obstacle_id = obs_bound.obstacle_id;
          *right_blocked_idx = static_cast<int>(obs_bound.start_idx); 
          return;
        }
      }
    }
  }
}

void PathBoundDecider::ObstacleLateralBlockInfo(
    const int path_blocked_idx,
    const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
    const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
    const std::vector<std::tuple<double, double, double>>& origin_obstacles_bound,
    int* const left_blocked_idx,
    std::string* const left_blocking_obstacle_id,
    int* const right_blocked_idx,
    std::string* const right_blocking_obstacle_id) const {

  if (path_blocked_idx < 0 ||
      static_cast<size_t>(path_blocked_idx) >= origin_obstacles_bound.size()) {
    AERROR << "Invalid lateral blocked index: " << path_blocked_idx
           << ", obstacle bound size: " << origin_obstacles_bound.size();
    return;
  }

  std::vector<const ObstacleBoundSection*> covering_left_sections;
  std::vector<const ObstacleBoundSection*> covering_right_sections;
  covering_left_sections.reserve(externded_left_obstacle_bound_sections.size());
  covering_right_sections.reserve(externded_right_obstacle_bound_sections.size());
  for (const auto& section : externded_left_obstacle_bound_sections) {
    if (section.start_idx <= static_cast<size_t>(path_blocked_idx) &&
        section.end_idx >= static_cast<size_t>(path_blocked_idx)) {
      covering_left_sections.emplace_back(&section);
    }
  }
  for (const auto& section : externded_right_obstacle_bound_sections) {
    if (section.start_idx <= static_cast<size_t>(path_blocked_idx) &&
        section.end_idx >= static_cast<size_t>(path_blocked_idx)) {
      covering_right_sections.emplace_back(&section);
    }
  }

  if (covering_left_sections.empty() && covering_right_sections.empty()) {
    AERROR << "No obstacle bound section covers lateral blocked index: "
           << path_blocked_idx << ", left section count: "
           << externded_left_obstacle_bound_sections.size()
           << ", right section count: "
           << externded_right_obstacle_bound_sections.size();
    return;
  }

  double adc_length =
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base() + 
      pnc::TruckConfigProvider::GetConfig().tractor_config().front_overhang_length();
  if (reference_line_info_->truck_state().trailer_state_valid() &&
      !FLAGS_path_plan_ignore_trailer) {
    adc_length = pnc::TruckConfigProvider::GetConfig().trailer_config().wheel_base() - 
        pnc::TruckConfigProvider::GetConfig().trailer_config().front_overhang_length();
  }

  if (covering_left_sections.empty()) {
    for (const auto* right_section : covering_right_sections) {
      for (const auto& right_sub_section : right_section->obs_bounds) {
        size_t index = right_sub_section.start_idx;
        if (index >= origin_obstacles_bound.size()) {
          AERROR << "Invalid right obstacle bound index: " << index
                 << ", obstacle bound size: "
                 << origin_obstacles_bound.size();
          continue;
        }
        double obtacle_width_limited_by_kappa = GetWidthAccordingKappa(
            adc_length, adc_width_, GetFilteredKappa(index), 0.0);
        if (std::get<2>(origin_obstacles_bound.at(index)) -
                std::get<1>(origin_obstacles_bound.at(index)) <
            obtacle_width_limited_by_kappa) {
          *right_blocking_obstacle_id = right_sub_section.obstacle_id;
          *right_blocked_idx = static_cast<int>(right_sub_section.start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
          ADEBUG << "Right block obstacle id: " << *right_blocking_obstacle_id;
#endif
        }
      }
    }
    return;
  }

  if (covering_right_sections.empty()) {
    for (const auto* left_section : covering_left_sections) {
      for (const auto& left_sub_section : left_section->obs_bounds) {
        size_t index = left_sub_section.start_idx;
        if (index >= origin_obstacles_bound.size()) {
          AERROR << "Invalid left obstacle bound index: " << index
                 << ", obstacle bound size: "
                 << origin_obstacles_bound.size();
          continue;
        }
        double obtacle_width_limited_by_kappa = GetWidthAccordingKappa(
            adc_length, adc_width_, GetFilteredKappa(index), 0.0);
        if (std::get<2>(origin_obstacles_bound.at(index)) -
                std::get<1>(origin_obstacles_bound.at(index)) <
            obtacle_width_limited_by_kappa) {
          *left_blocking_obstacle_id = left_sub_section.obstacle_id;
          *left_blocked_idx = static_cast<int>(left_sub_section.start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
          ADEBUG << "left block obstacle id: " << *left_blocking_obstacle_id;
#endif
        }
      }
    }
    return;
  }

  double left_bound = std::get<2>(origin_obstacles_bound.at(path_blocked_idx));
  // double right_bound = std::get<1>(origin_obstacles_bound.at(path_blocked_idx));

  for (const auto* left_section : covering_left_sections) {
    for (const auto* right_section : covering_right_sections) {
      for (const auto& left_sub_section : left_section->obs_bounds) {
        if (left_bound < left_sub_section.start_l) {
          AERROR << "Ignore obstacle: " << left_sub_section.obstacle_id;
          continue;
        }

        for (const auto& right_sub_section : right_section->obs_bounds) {
          if (is_overlap(left_sub_section, right_sub_section)) {
            auto over_sec = overlap_section(left_sub_section, right_sub_section);
            size_t index = over_sec.start_idx;
            if (index >= origin_obstacles_bound.size()) {
              AERROR << "Invalid overlapped obstacle bound index: " << index
                     << ", obstacle bound size: "
                     << origin_obstacles_bound.size();
              continue;
            }
            double obtacle_width_limited_by_kappa = GetWidthAccordingKappa(
                adc_length, adc_width_, GetFilteredKappa(index), 0.0);
            if (std::get<2>(origin_obstacles_bound.at(index)) -
                    std::get<1>(origin_obstacles_bound.at(index)) <
                obtacle_width_limited_by_kappa) {
              const bool right_obstacle_enters_later =
                  right_sub_section.start_idx > left_sub_section.start_idx;
              if (right_obstacle_enters_later) {
                *right_blocking_obstacle_id = right_sub_section.obstacle_id;
                *right_blocked_idx =
                    static_cast<int>(right_sub_section.start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
                ADEBUG << "Right block obstacle id: "
                       << *right_blocking_obstacle_id;
#endif
              } else {
                *left_blocking_obstacle_id = left_sub_section.obstacle_id;
                *left_blocked_idx =
                    static_cast<int>(left_sub_section.start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
                ADEBUG << "left block obstacle id: "
                       << *left_blocking_obstacle_id;
#endif
              }
              return;
            }
          }
        }
      }
    }
  }
}

void PathBoundDecider::LeftObstacleLongBlockInfo(
    const int path_blocked_idx,
    const std::vector<ObstacleBoundSection>& externded_left_obstacle_bound_sections,
    int* const left_blocked_idx,
    std::string* const left_blocking_obstacle_id) const {
  for (const auto& section : externded_left_obstacle_bound_sections) {
    if (section.start_idx <= path_blocked_idx && section.end_idx >= path_blocked_idx) {
      *left_blocking_obstacle_id = section.obstacle_id;
      *left_blocked_idx = static_cast<int>(section.start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "Left block obstacle id: " << *left_blocking_obstacle_id;
#endif
      return;
    }
  }
}

void PathBoundDecider::RightObstacleLongBlockInfo(
    const int path_blocked_idx,
    const std::vector<ObstacleBoundSection>& externded_right_obstacle_bound_sections,
    int* const right_blocked_idx,
    std::string* const right_blocking_obstacle_id) const {
  for (const auto& section : externded_right_obstacle_bound_sections) {
    if (section.start_idx <= path_blocked_idx && section.end_idx >= path_blocked_idx) {
      *right_blocking_obstacle_id = section.obstacle_id;
      *right_blocked_idx = static_cast<int>(section.start_idx);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "right block obstacle id: " << *right_blocking_obstacle_id;
#endif
      return;
    }
  }
}

bool PathBoundDecider::UpdateLaneBoundByObstacleBound(
    const PathBound& obstacles_bound, PathBound* const lane_bound) {
  if (lane_bound == nullptr) {
    AERROR << "lane_bound is null.";
    return false;
  }
  if (lane_bound->size() != obstacles_bound.size()) {
    AERROR << "lane_bound size is not equal to obstacles_bound size.";
    return false;
  }

  for (size_t i = 0; i < obstacles_bound.size(); ++i) {
    std::get<1>(lane_bound->at(i)) = std::fmax(
        std::get<1>(lane_bound->at(i)), std::get<1>(obstacles_bound.at(i)));
    std::get<2>(lane_bound->at(i)) = std::fmin(
        std::get<2>(lane_bound->at(i)), std::get<2>(obstacles_bound.at(i)));
  }
  return true;
}

bool PathBoundDecider::ExtendBound(
    const std::vector<ObstacleBoundSection>& left_obstacle_bound_sections,
    const std::vector<ObstacleBoundSection>& right_obstacle_bound_sections,
    std::vector<ObstacleBoundSection>* const
        externded_left_obstacle_bound_sections,
    std::vector<ObstacleBoundSection>* const
        externded_right_obstacle_bound_sections,
    PathBound* const lane_bound, PathBound* const obstacles_bound) const {
  // 1. Input check.
  if (lane_bound == nullptr || obstacles_bound == nullptr) {
    AERROR << "Input bound is invalid.";
    return false;
  }
  if (externded_left_obstacle_bound_sections == nullptr ||
      externded_right_obstacle_bound_sections == nullptr) {
    AERROR << "Input is invalid.";
    return false;
  }

  if (left_obstacle_bound_sections.empty() &&
      right_obstacle_bound_sections.empty()) {
    ADEBUG << "There is no obstacle sections.";
    return true;
  }

  for (const auto& left_obstacle_bound_section : left_obstacle_bound_sections) {
    externded_left_obstacle_bound_sections->emplace_back(left_obstacle_bound_section);
    externded_left_obstacle_bound_sections->back().obs_bounds.push_back(left_obstacle_bound_section);
  }

  for (const auto& right_obstacle_bound_section : right_obstacle_bound_sections) {
    externded_right_obstacle_bound_sections->emplace_back(right_obstacle_bound_section);
    externded_right_obstacle_bound_sections->back().obs_bounds.push_back(right_obstacle_bound_section);
  }

  // std::vector<ObstacleBoundSection> single_left_obstalce_sections;
  // std::vector<ObstacleBoundSection> single_right_obstalce_sections;

  // for (const auto& left_obstacle_bound_section : left_obstacle_bound_sections) {
  //   std::vector<ObstacleBoundSection>
  //       overlap_sections;  // right sections that overlap with left_section
  //   double right_l =
  //       std::numeric_limits<double>::lowest();  // overlap_sections' l max
  //   for (const auto& right_obstacle_bound_section :
  //        right_obstacle_bound_sections) {
  //     const auto& overlap = overlap_section(left_obstacle_bound_section,
  //                                           right_obstacle_bound_section);
  //     if (overlap.start_idx <= overlap.end_idx) {
  //       overlap_sections.push_back(right_obstacle_bound_section);
  //       if (right_l < std::get<1>(obstacles_bound->at(overlap.start_idx))) {
  //         right_l = std::get<1>(obstacles_bound->at(overlap.start_idx));
  //       }
  //     }
  //     if (right_obstacle_bound_section.start_idx >
  //         left_obstacle_bound_section.end_idx) {
  //       break;
  //     }
  //   }

  //   if (overlap_sections.empty()) {
  //     single_left_obstalce_sections.emplace_back(left_obstacle_bound_section);
  //     externded_left_obstacle_bound_sections->emplace_back(
  //         left_obstacle_bound_section);
  //   } else {
  //     ADEBUG << "Overlap sections size is " << overlap_sections.size();
  //     /* obstacles are on both sides, and extend obstacle bounds in longtitude
  //     —————————.        .   .—————————————————————————————————————
  //     obstacle_bound
  //     ---------|________|>>>|--------------------------------------- lane_bound

  //                    _______
  //     ---------|<<<<|-------|---------------------------------------
  //     —————————.    .       .————————————————————————————————————————
  //           extend obstacle bound
  //         |<---------------->|

  //     for (auto p : overlap_sections) {
  //       ADEBUG << " Overlap section(" << p.start_idx << " " << p.end_idx << ") ";
  //     }
  //     ADEBUG << left_obstacle_bound_section.start_idx << " " <<
  //     left_obstacle_bound_section.end_idx;
  //     */

  //     const size_t start_extend_idx =
  //         std::min(left_obstacle_bound_section.start_idx,
  //                  overlap_sections.front().start_idx);
  //     const size_t end_extend_idx = std::max(
  //         left_obstacle_bound_section.end_idx, overlap_sections.back().end_idx);
  //     // extend right obstacle bound at overlaps sections
  //     for (size_t i = start_extend_idx; i < end_extend_idx; ++i) {
  //       std::get<1>(obstacles_bound->at(i)) =
  //           std::fmax(std::get<1>(obstacles_bound->at(i)), right_l);
  //     }
  //     // extend left section in longitudinal
  //     for (size_t i = left_obstacle_bound_section.start_idx;
  //          i >= start_extend_idx; --i) {
  //       std::get<2>(obstacles_bound->at(i)) = std::fmin(
  //           std::get<2>(obstacles_bound->at(i)),
  //           std::get<2>(
  //               obstacles_bound->at(left_obstacle_bound_section.start_idx)));
  //     }
  //     for (size_t i = left_obstacle_bound_section.end_idx; i <= end_extend_idx;
  //          ++i) {
  //       std::get<2>(obstacles_bound->at(i)) = std::fmin(
  //           std::get<2>(obstacles_bound->at(i)),
  //           std::get<2>(
  //               obstacles_bound->at(left_obstacle_bound_section.start_idx)));
  //     }

  //     if (!externded_left_obstacle_bound_sections->empty() &&
  //         is_overlap(
  //             externded_left_obstacle_bound_sections->back(),
  //             ObstacleBoundSection(start_extend_idx, end_extend_idx, ""))) {
  //       ADEBUG << "left ovelap";
  //       externded_left_obstacle_bound_sections->back().end_idx =
  //           std::max(externded_left_obstacle_bound_sections->back().end_idx,
  //                    end_extend_idx);
  //     } else {
  //       ADEBUG << "left no ovelap";
  //       externded_left_obstacle_bound_sections->emplace_back(
  //           start_extend_idx, end_extend_idx,
  //           left_obstacle_bound_section.obstacle_id);
  //     }

  //     if (!externded_right_obstacle_bound_sections->empty() &&
  //         is_overlap(
  //             externded_right_obstacle_bound_sections->back(),
  //             ObstacleBoundSection(start_extend_idx, end_extend_idx, ""))) {
  //       ADEBUG << "right ovelap";
  //       externded_right_obstacle_bound_sections->back().end_idx =
  //           std::max(externded_right_obstacle_bound_sections->back().end_idx,
  //                    end_extend_idx);
  //     } else {
  //       ADEBUG << "right no ovelap";
  //       externded_right_obstacle_bound_sections->emplace_back(
  //           start_extend_idx, end_extend_idx,
  //           overlap_sections.front().obstacle_id);
  //     }
  //   }
  // }

  // for (const auto& right_obstacle_bound_section :
  //      right_obstacle_bound_sections) {
  //   std::vector<ObstacleBoundSection> overlap_sections;
  //   for (const auto& left_obstacle_bound_section :
  //        left_obstacle_bound_sections) {
  //     // const auto& overlap = overlap_section(right_obstacle_bound_section,
  //     // left_obstacle_bound_section);
  //     if (is_overlap(left_obstacle_bound_section,
  //                    right_obstacle_bound_section)) {
  //       overlap_sections.push_back(left_obstacle_bound_section);
  //     }
  //     if (left_obstacle_bound_section.start_idx >
  //         right_obstacle_bound_section.end_idx) {
  //       break;
  //     }
  //   }
  //   if (overlap_sections.empty()) {
  //     single_right_obstalce_sections.emplace_back(right_obstacle_bound_section);
  //     externded_right_obstacle_bound_sections->emplace_back(
  //         right_obstacle_bound_section);
  //   }
  // }

  // std::sort(externded_right_obstacle_bound_sections->begin(),
  //           externded_right_obstacle_bound_sections->end(),
  //           [](const ObstacleBoundSection& s1, const ObstacleBoundSection& s2) {
  //             return s1.start_idx < s2.start_idx;
  //           });

  // /* obstacles are on left side, and extend right lane bound
  // —————————.     .————————————————————————————————————————— obstacle_bound
  // ---------|_____|------------------------------------------ lane_bound
  //              |
  // ----.        V         .---------------------------------
  // ————.——————————————————.—————————————————————————————————
  //       extend lane bound
  //     |<---------------->|
  // */

  // // ExtendLaneBound(single_left_obstalce_sections, true, *obstacles_bound,
  // //                 lane_bound);
  // // ExtendLaneBound(single_right_obstalce_sections, false, *obstacles_bound,
  // //                 lane_bound);

  // for (auto& externded_left_obstacle_bound_section : *externded_left_obstacle_bound_sections) {
  //   std::vector<ObstacleBoundSection> overlap_sections;
  //   std::string obstacle_id = "";
  //   for (const auto& left_obstacle_bound_section : left_obstacle_bound_sections) {
  //     const auto& overlap = overlap_section(externded_left_obstacle_bound_section,
  //                                           left_obstacle_bound_section);
  //     double left_l = std::numeric_limits<double>::max(); 
  //     if (overlap.start_idx <= overlap.end_idx) {
  //       overlap_sections.push_back(left_obstacle_bound_section);
  //       if (left_l > std::get<2>(obstacles_bound->at(left_obstacle_bound_section.start_idx))) {
  //         left_l = std::get<2>(obstacles_bound->at(left_obstacle_bound_section.start_idx));
  //         obstacle_id = left_obstacle_bound_section.obstacle_id;
  //       }
  //     }

  //     if (left_obstacle_bound_section.start_idx >
  //         externded_left_obstacle_bound_section.end_idx) {
  //       break;
  //     }
  //     ADEBUG << "overlap_sections size: " << overlap_sections.size();
  //     externded_left_obstacle_bound_section.obs_bounds = overlap_sections;
  //     externded_left_obstacle_bound_section.obstacle_id = obstacle_id;
  //   }
  // }

  // ADEBUG << "externded_right_obstacle_bound_sections size: " << externded_right_obstacle_bound_sections->size();
  // int i = 0;
  // for (auto& externded_right_obstacle_bound_section : *externded_right_obstacle_bound_sections) {
  //   ADEBUG << i;
  //   ++i;
  //   std::vector<ObstacleBoundSection> overlap_sections;
  //   std::string obstacle_id = "";
  //   for (const auto& right_obstacle_bound_section : right_obstacle_bound_sections) {
  //     const auto& overlap = overlap_section(externded_right_obstacle_bound_section,
  //                                           right_obstacle_bound_section);
  //     double right_l = std::numeric_limits<double>::lowest(); 
  //     ADEBUG << "overlap.start_idx: " << overlap.start_idx << ", overlap.end_idx: " << overlap.end_idx;
  //     if (overlap.start_idx <= overlap.end_idx) {
  //       overlap_sections.push_back(right_obstacle_bound_section);
  //       if (right_l < std::get<1>(obstacles_bound->at(right_obstacle_bound_section.start_idx))) {
  //         right_l = std::get<1>(obstacles_bound->at(right_obstacle_bound_section.start_idx));
  //         obstacle_id = right_obstacle_bound_section.obstacle_id;
  //       }
  //     }

  //     if (right_obstacle_bound_section.start_idx >
  //         externded_right_obstacle_bound_section.end_idx) {
  //       break;
  //     }
  //   }
  //   ADEBUG << "overlap_sections size: " << overlap_sections.size();
  //   externded_right_obstacle_bound_section.obs_bounds = overlap_sections;
  //   externded_right_obstacle_bound_section.obstacle_id = obstacle_id;
  // }

  return true;
}

void PathBoundDecider::ExtendLaneBound(
    const std::vector<ObstacleBoundSection>& sections, const bool is_left,
    const PathBound& obstacles_bound, PathBound* const lane_bound) const {
  constexpr double kLonExtendDistance = 10.0;  // m
  auto origin_lane_bound = *lane_bound;
  for (const auto& section : sections) {
    size_t start_extend_idx = std::max(
        static_cast<int>(section.start_idx) -
            static_cast<int>(std::ceil(kLonExtendDistance / s_resolution_)),
        0);
    size_t end_extend_idx = std::min(
        static_cast<int>(section.end_idx) +
            static_cast<int>(std::ceil(kLonExtendDistance / s_resolution_)),
        static_cast<int>(origin_lane_bound.size() - 1));
    if (is_left) {  // externd right lane bound
      double ext_l = std::fmax(
          0.0, std::get<2>(origin_lane_bound.at(section.start_idx)) -
                   std::get<2>(obstacles_bound.at(section.start_idx)));
      for (size_t i = start_extend_idx; i < end_extend_idx; ++i) {
        std::get<1>(lane_bound->at(i)) =
            std::fmin(std::get<1>(origin_lane_bound.at(i)) - ext_l,
                      std::get<1>(lane_bound->at(i)));
        std::get<1>(lane_bound->at(i)) = std::fmax(
            std::get<1>(lane_bound->at(i)), std::get<1>(obstacles_bound.at(i)));
      }
    } else {  // externd left lane bound
      double ext_l = std::fmax(
          0.0, std::get<1>(obstacles_bound.at(section.start_idx)) -
                   std::get<1>(origin_lane_bound.at(section.start_idx)));
      for (size_t i = start_extend_idx; i < end_extend_idx; ++i) {
        std::get<2>(lane_bound->at(i)) =
            std::fmax(std::get<2>(origin_lane_bound.at(i)) + ext_l,
                      std::get<2>(lane_bound->at(i)));
        std::get<2>(lane_bound->at(i)) = std::fmin(
            std::get<2>(lane_bound->at(i)), std::get<2>(obstacles_bound.at(i)));
      }
    }
  }
};

std::pair<double, double> PathBoundDecider::UpdateShiftDistance(
    const ReferenceLine& reference_line) {
  double shift_distance_to_left = 0.0;
  double shift_distance_to_right = 0.0;
  const auto& lateral_shift_status =
      internal_->planning_status().lateral_shift_status();

  if (lateral_shift_status.type() == LateralShiftStatus::LEFT) {
    shift_distance_to_left = lateral_shift_status.distance_m();
    right_lane_bound_soft_ = false;
    ADEBUG << "Right path_bound type is hard. Because of Shfit Left.";
  } else if (lateral_shift_status.type() == LateralShiftStatus::RIGHT) {
    shift_distance_to_right = lateral_shift_status.distance_m();
    left_lane_bound_soft_ = false;
    ADEBUG << "Left path_bound type is hard. Because of Shfit Right.";
  }

  // cancle shift if kappa is larger than set value
  //TODO(mpt): do this in LateralShiftDecider
  if (lateral_shift_status.type() != LateralShiftStatus::NONE) {
    constexpr double kKappaThresholdToCancleShift = 0.005;
    constexpr int kKappaCheckTime = 3;
    const double kappa_check_distance =
        kKappaCheckTime * reference_line.max_speed_limit();
    for (int i = 0;
         i * s_resolution_ < kappa_check_distance && i < filted_kappas_.size();
         ++i) {
      const double kappa = GetFilteredKappa(static_cast<size_t>(i));
      if (kappa > kKappaThresholdToCancleShift) {
        ADEBUG << "Kappas(" << kappa
               << ") is larger than threshold(" << kKappaThresholdToCancleShift
               << "), and cancle lateral shift.";
        shift_distance_to_left = 0.0;
        shift_distance_to_right = 0.0;
        break;
      }
    }
  }
  return std::make_pair(shift_distance_to_left, shift_distance_to_right);
}

bool PathBoundDecider::GetBoundaryFromLanesAndADC(
    const ReferenceLineInfo& reference_line_info, 
    const std::pair<double, double>& shift_distance,
    const std::pair<double, double>& adc_bound,
    PathBound* const path_bound) {
  // Sanity checks.
  if (path_bound == nullptr || path_bound->empty()) {
    AERROR << "Path Bound is nullptr.";
    return false;
  }

  int path_blocked_idx = -1;
  double curr_lane_left_width = 0.0;
  double curr_lane_right_width = 0.0;

  double adc_length_for_extend_bound =
      (reference_line_info.truck_state().trailer_state_valid() &&
       !FLAGS_path_plan_ignore_trailer)
          ? pnc::TruckConfigProvider::GetConfig().trailer_config().length()
          : pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();

  double past_lane_left_width = task_config_.default_lane_width() / 2.0;
  double past_lane_right_width = task_config_.default_lane_width() / 2.0;

  const auto& reference_line = reference_line_info.reference_line();

  std::vector<std::pair<double, double>> convergent_abc_bound;
  if (!ConvergentADCBound(adc_bound, *path_bound, &convergent_abc_bound)) {
    AERROR << "Convergent ADC Bound Error.";
    return false;
  }

  std::vector<std::pair<double, double>> convergent_abc_start_bound;
  if (!PlanningStartPointState(*frame_, reference_line_info, 
                               *path_bound, &convergent_abc_start_bound)) {
    AERROR << "Convergent ADC Start Bound Error.";
    return false;
  }
  
  double borrow_start_s = std::numeric_limits<double>::max();
  double borrow_end_s = std::numeric_limits<double>::lowest();
  std::vector<std::pair<double, double>> expand_lane_width;
  if (!ExpandLaneBoundWithLaneBorrow(
          *path_bound, &expand_lane_width, &borrow_start_s, &borrow_end_s)) {
    AERROR << "Expand lane bound with lane borrow error.";
    return false;
  }

  double platoon_left_buffer = 0.0;
  double platoon_right_buffer = 0.0;
  AddLaneBoundBufferWhenLaneChangeFollowLeadVehicle(
       &platoon_left_buffer, &platoon_right_buffer);

  PathBound origin_lane_bound = *path_bound;
  for (size_t i = 0; i < path_bound->size(); ++i) {
    double curr_s = std::get<0>((*path_bound)[i]);
    // 1. Get the current lane width at current point.
    if (!reference_line.GetLaneWidth(curr_s, &curr_lane_left_width,
                                     &curr_lane_right_width)) {
      AERROR << "Failed to get lane width at s = " << curr_s;
      curr_lane_left_width = past_lane_left_width;
      curr_lane_right_width = past_lane_right_width;
    }

    // double distance_to_turn;
    // reference_line.DistanceToTurn(curr_s, &distance_to_turn);
    // if (std::fabs(distance_to_turn) < 30.0) {
    //   if (!reference_line.GetRoadWidth(curr_s, &curr_lane_left_width,
    //                                    &curr_lane_right_width)) {
    //     AERROR << "Failed to get road width at s = " << curr_s;
    //     curr_lane_left_width = past_lane_left_width;
    //     curr_lane_right_width = past_lane_right_width;
    //   }
    // }

    past_lane_left_width = curr_lane_left_width;
    past_lane_right_width = curr_lane_right_width;

    // 2. Calculate the proper boundary based on shift distance, ADC's position,
    //    and ADC's velocity.
    double curr_left_bound_lane = curr_lane_left_width - std::get<1>(shift_distance);
    double curr_right_bound_lane =
        -curr_lane_right_width + std::get<0>(shift_distance);
    double origin_left_bound =
        std::fmax(std::fmax(curr_left_bound_lane,
                            std::get<0>(convergent_abc_bound[i])),
                  convergent_abc_start_bound[i].first) + platoon_left_buffer;
    double origin_right_bound =
        std::fmin(std::fmin(curr_right_bound_lane,
                            std::get<1>(convergent_abc_bound[i])),
                  convergent_abc_start_bound[i].second) - platoon_right_buffer;
    std::get<1>(origin_lane_bound[i]) = origin_right_bound;
    std::get<2>(origin_lane_bound[i]) = origin_left_bound;

    // extend path bounds to include ADC .
    double curr_left_bound =
        std::fmax(std::fmax(curr_left_bound_lane + expand_lane_width[i].first, 
                            std::get<0>(convergent_abc_bound[i])),
                  convergent_abc_start_bound[i].first) + platoon_left_buffer;
    double curr_right_bound =
        std::fmin(std::fmin(curr_right_bound_lane - expand_lane_width[i].second, 
                            std::get<1>(convergent_abc_bound[i])),
                  convergent_abc_start_bound[i].second) - platoon_right_buffer;

    // 3. Update the boundary by adc bound.
    double width_limited_by_kappa = GetWidthAccordingKappa(
        adc_length_for_extend_bound, adc_width_, GetFilteredKappa(i),
        task_config_.adc_bound_buffer() * 2);
    // ADEBUG << "width_limited_by_kappa " << width_limited_by_kappa;

    if (!UpdatePathBoundWithKappa(i, curr_left_bound, curr_right_bound,
                                  width_limited_by_kappa, path_bound)) {
      AERROR << "UpdatePathBoundWithKappa failed. Blocked at " << i;
      path_blocked_idx = static_cast<int>(i);
    }
    if (path_blocked_idx != -1) {
      ADEBUG << "path blocked index is : " << path_blocked_idx;
      break;
    }
  }
  ADEBUG << "path_bound size = " << path_bound->size();
  if (path_blocked_idx == -1 &&
      ApplyBorrowSideDynamicObstacleLimitation(
          reference_line_info, borrow_start_s, borrow_end_s,
          origin_lane_bound, path_bound)) {
    limit_nudge_additional_buffer_by_borrow_side_dynamic_obstacle_ = true;
  }
  TrimPathBounds(path_blocked_idx, path_bound);
  ADEBUG << "Trim path_bound size = " << path_bound->size();
  ADEBUG << "final bound is " << std::get<0>((*path_bound).front()) << " : "
         << std::get<1>((*path_bound).front()) << " ~ "
         << std::get<2>((*path_bound).front());
  return true;
}

bool PathBoundDecider::GetBoundaryFromRoad(
    const ReferenceLineInfo& reference_line_info,
    PathBound* const path_bound) {
  // Sanity checks.
  if (path_bound == nullptr || path_bound->empty()) {
    AERROR << "Path Bound is nullptr.";
    return false;
  }
  
  int path_blocked_idx = -1;
  double curr_road_left_width = 0.0;
  double curr_road_right_width = 0.0;
  double curr_lane_left_width = 0.0;
  double curr_lane_right_width = 0.0;

  double past_road_left_width =
      config_.path_bound_decider_config().default_lane_width() / 2.0;
  double past_road_right_width =
      config_.path_bound_decider_config().default_lane_width() / 2.0;

  const auto& reference_line = reference_line_info.reference_line();

  for (size_t i = 0; i < path_bound->size(); ++i) {
    double curr_s = std::get<0>((*path_bound)[i]);
    // 1. Get the current road width at current point.
    if (!reference_line.GetRoadWidth(
        curr_s, &curr_road_left_width, &curr_road_right_width)) {
      AERROR << "Failed to get road width at s = " << curr_s;
      curr_road_left_width = past_road_left_width;
      curr_road_right_width = past_road_right_width;
    }
    if (!reference_line.GetLaneWidth(
            curr_s, &curr_lane_left_width, &curr_lane_right_width)) {
      AWARN << "Failed to get lane width at s = " << curr_s
            << ". Use default lane width for EPO road width sanity check.";
      curr_lane_left_width =
          config_.path_bound_decider_config().default_lane_width() / 2.0;
      curr_lane_right_width =
          config_.path_bound_decider_config().default_lane_width() / 2.0;
    }
    if (!std::isfinite(curr_lane_left_width) ||
        curr_lane_left_width <= pnc::kMathEpsilon ||
        !std::isfinite(curr_lane_right_width) ||
        curr_lane_right_width <= pnc::kMathEpsilon) {
      AWARN << "Invalid lane width at s = " << curr_s
            << ", lane_width = [" << curr_lane_right_width << ", "
            << curr_lane_left_width
            << "]. Use default lane width for EPO road width sanity check.";
      curr_lane_left_width =
          config_.path_bound_decider_config().default_lane_width() / 2.0;
      curr_lane_right_width =
          config_.path_bound_decider_config().default_lane_width() / 2.0;
    }

    const EpoRoadWidthSanityResult sanity_result = SanitizeEpoRoadWidth(
        reference_line, curr_road_left_width, curr_road_right_width,
        curr_lane_left_width, curr_lane_right_width);
    if (sanity_result.left_abnormal || sanity_result.right_abnormal) {
      AWARN << "Abnormal EPO road width at s = " << curr_s
            << ", lane_id = " << reference_line.id()
            << ", lane_order = " << reference_line.lane_order()
            << ", road_width = [" << curr_road_right_width << ", "
            << curr_road_left_width << "]"
            << ", lane_width = [" << curr_lane_right_width << ", "
            << curr_lane_left_width << "]"
            << ", lanes_to_edge = [" << sanity_result.right_lanes_to_edge
            << ", " << sanity_result.left_lanes_to_edge << "]"
            << ", threshold = [" << sanity_result.right_threshold << ", "
            << sanity_result.left_threshold << "]"
            << ", safe_width = [" << sanity_result.right_width << ", "
            << sanity_result.left_width << "]";
    }

    curr_road_left_width = sanity_result.left_width;
    curr_road_right_width = sanity_result.right_width;
    past_road_left_width = curr_road_left_width;
    past_road_right_width = curr_road_right_width;

    if (curr_road_left_width + curr_road_right_width < adc_width_) {
      AERROR << "UpdatePathBoundWithKappa failed. Blocked at " << i;
      path_blocked_idx = static_cast<int>(i);
    }
    if (path_blocked_idx != -1) {
      ADEBUG << "path blocked index is : " << path_blocked_idx;
      break;
    }
    std::get<1>((*path_bound).at(i)) = -curr_road_right_width;
    std::get<2>((*path_bound).at(i)) = curr_road_left_width; 
  }

  ADEBUG << "path_bound size = " << path_bound->size();
  TrimPathBounds(path_blocked_idx, path_bound);
  ADEBUG << "Trim path_bound size = " << path_bound->size();
  ADEBUG << "final bound is " << std::get<0>((*path_bound).front()) << " : "
         << std::get<1>((*path_bound).front()) << " ~ "
         << std::get<2>((*path_bound).front());
  return true;
}

std::pair<double, double> 
PathBoundDecider::ADCBoundWithBuffer(
    const Frame& frame,
    const ReferenceLineInfo& reference_line_info) {
  double adc_bound_left = 0.0;
  double adc_bound_right = 0.0;
  double adc_bound_front = 0.0;
  double adc_bound_back = 0.0;

  // adc_bound_left = reference_line_info.tractor_sl_boundary().end_l();
  // adc_bound_right = reference_line_info.tractor_sl_boundary().start_l();
  // if (reference_line_info.trailer_sl_boundary_vailed()) {
  //   adc_bound_left = std::fmax(
  //       adc_bound_left, reference_line_info.trailer_sl_boundary().end_l());
  //   adc_bound_right = std::fmin(
  //       adc_bound_right, reference_line_info.trailer_sl_boundary().start_l());
  // }
  SLBoundary tractor_bound;
  pnc::Box2d tractor_box = pnc::TruckHelper::TractorBox(
      frame.planning_start_point().path_point());
  if (!reference_line_info.reference_line().GetSLBoundary(tractor_box, &tractor_bound)) {
    AERROR << "Failed to get tractor bound.";
    double width = pnc::TruckConfigProvider::GetConfig()
                                     .tractor_config()
                                     .width() / 2.0;
    adc_bound_left = width;
    adc_bound_right = -width;
    adc_bound_front = pnc::TruckConfigProvider::GetConfig()
                                     .tractor_config().wheel_base() +
                      pnc::TruckConfigProvider::GetConfig()
                                     .tractor_config().front_overhang_length();
    adc_bound_back = -pnc::TruckConfigProvider::GetConfig()
                                     .tractor_config().back_overhang_length();
  } else {
    adc_bound_left = tractor_bound.end_l();
    adc_bound_right = tractor_bound.start_l();
    adc_bound_front = tractor_bound.end_s();
    adc_bound_back = tractor_bound.start_s();
  }
  
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "adc box bound, left l:  " << adc_bound_left
         << ", right l: " << adc_bound_right;
#endif

  if (reference_line_info.trailer_sl_boundary_vailed() &&
      !FLAGS_path_plan_ignore_trailer) {
    SLBoundary trailer_bound;
    pnc::Box2d trailer_box = pnc::TruckHelper::TrailerBox(
        frame.planning_start_point().path_point());

    if (!reference_line_info.reference_line().GetSLBoundary(trailer_box, &trailer_bound)) {
      AERROR << "Failed to get trailerc bound.";
    } else {
      adc_bound_left = std::fmax(adc_bound_left, trailer_bound.end_l());
      adc_bound_right = std::fmin(adc_bound_right, trailer_bound.start_l());
      adc_bound_back = trailer_bound.start_s();
    } 
  }

  double adc_speed_buffer = (adc_frenet_ld_ > 0 ? 1.0 : -1.0) * adc_frenet_ld_ *
                              adc_frenet_ld_ /
                                task_config_.max_lateral_acceleration() / 2.0;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "adc_speed_buffer: " << adc_speed_buffer;
#endif

  adc_bound_left =
      std::fmax(adc_bound_left, adc_bound_left + adc_speed_buffer) +
        task_config_.adc_bound_buffer();
  adc_bound_right =
      std::fmin(adc_bound_right, adc_bound_right + adc_speed_buffer) -
        task_config_.adc_bound_buffer();
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "adc bound with buff, left buff: " << adc_bound_left
         << ", right buff: " << adc_bound_right;
#endif
  adc_s_occ_ = std::make_pair(adc_bound_front, adc_bound_back);
  adc_l_occ_ = std::make_pair(adc_bound_left, adc_bound_right);
  return std::make_pair(adc_bound_left, adc_bound_right);
}

bool PathBoundDecider::UpdatePathBoundWithKappa(
    const size_t idx, const double left_bound, const double right_bound,
    const double width_limited_by_kappa, PathBound* const lane_bound) const {
  // Update the right bound (l_min):
  double new_l_min = std::fmax(std::get<1>((*lane_bound)[idx]), right_bound);
  // Update the left bound (l_max):
  double new_l_max = std::fmin(std::get<2>((*lane_bound)[idx]), left_bound);
  // ADEBUG << "new_l_min " << new_l_min << " new_l_max " << new_l_max;
  if (new_l_max - new_l_min < width_limited_by_kappa) {
    if (left_lane_bound_soft_ && right_lane_bound_soft_) {
      // ADEBUG << " externd bound to both sides." << width_limited_by_kappa << " " << new_l_max << " " << new_l_min;
      double d_l = new_l_max - new_l_min;
      new_l_max += (width_limited_by_kappa - d_l) * 0.5;
      new_l_min -= (width_limited_by_kappa - d_l) * 0.5;
      // ADEBUG << "dl " << d_l << " " << new_l_max << " " << new_l_min;

    } else if (left_lane_bound_soft_) {
      // ADEBUG << " externd bound to left sides." << width_limited_by_kappa;
      new_l_max += (width_limited_by_kappa - (new_l_max - new_l_min));
    } else if (right_lane_bound_soft_) {
      // ADEBUG << " externd bound to right sides." << width_limited_by_kappa;
      new_l_min -= (width_limited_by_kappa - (new_l_max - new_l_min));
    } else {
      ADEBUG << "Block index is " << idx;
      return false;
    }
  }

  // double curr_s = std::get<0>((*lane_bound)[idx]);
  // RestrictedWithRoadWidth(curr_s, &new_l_max, &new_l_min);
  // constexpr double kTolerance = 0.1;
  // if (new_l_max - new_l_min < width_limited_by_kappa - kTolerance) {
  //   ADEBUG << "Block index is " << idx;
  //   return false;
  // }

  // Otherwise, update lane bound and center_line; then return true.
  std::get<1>((*lane_bound)[idx]) = new_l_min;
  std::get<2>((*lane_bound)[idx]) = new_l_max;
  // ADEBUG << "idx " << idx << " new_l_min " << new_l_min << " new_l_max "
  //        << new_l_max << "  width_limited_by_kapa " << width_limited_by_kappa;
  return true;
}

double PathBoundDecider::GetBufferBetweenADCCenterAndEdge() {
  double adc_half_width = adc_width_ / 2.0;

  return (adc_half_width +
          config_.path_bound_decider_config().adc_edge_buffer());
}

void PathBoundDecider::TrimPathBounds(
    const int path_blocked_idx,
    PathBound* const path_boundaries) const {
  if (path_blocked_idx != -1) {
    if (path_blocked_idx == 0) {
      ADEBUG << "Completely blocked. Cannot move at all";
    }
    int range = static_cast<int>(path_boundaries->size()) - path_blocked_idx;
    for (int i = 0; i < range; ++i) {
      path_boundaries->pop_back();
    }
  }
}

std::vector<ObstacleEdge> PathBoundDecider::SortObstaclesForSweepLine(
    const IndexedList<std::string, Obstacle>& indexed_obstacles) {
  std::pair<double, double> additional_buffer = {0.0, 0.0};
  std::string nudge_obstacle_id = NudgeObstacleID();
  std::vector<ObstacleEdge> sorted_obstacles;
  SweepObstacleDebugRecorder sweep_obstacle_debug(
      indexed_obstacles.Items().size());
  PrepareSweepStaticHysteresisFrame();
  PrepareEmergencyPullOverSweepBufferTracking();
  PrepareTollGateInteriorOccConfirmation(indexed_obstacles.Items().size());
  PrepareNonTollGateOccTemporalPolicy(indexed_obstacles.Items().size());
  const auto& tractor_config = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const auto& trailer_config = pnc::TruckConfigProvider::GetConfig().trailer_config();
  double tailer_buffer = trailer_config.wheel_base() + trailer_config.back_overhang_length()
      - tractor_config.back_overhang_length();
  double obstacle_lon_end_buffer =
      (pnc::TruckStateProvider::is_trailer_jointed() &&
       FLAGS_path_plan_ignore_trailer)
           ? tailer_buffer : FLAGS_obstacle_lon_end_buffer;
  size_t toll_gate_skip_non_occ_sweep_count = 0U;
  const bool has_current_frame_scoped_occ =
      HasCurrentFrameScopedTollGateOcc(indexed_obstacles);
  UpdateTollGateOccFreespaceContext(has_current_frame_scoped_occ);
  const double emergency_pull_over_sweep_end_s_extra_buffer =
      GetEmergencyPullOverSweepEndSExtraBuffer();
  // Go through every obstacle and preprocess it.
  double lane_change_tagert_add_buffer = 0.0;
  for (const auto* obstacle : indexed_obstacles.Items()) {
    // Only focus on those within-scope obstacles.
    if (!IsWithinPathDeciderScopeObstacle(*obstacle)) {
      continue;
    }
    // Only focus on obstacles that are ahead of ADC.
    if (obstacle->sl_boundary().end_s() < adc_frenet_s_) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "obstacle(" << obstacle->id() << ") is behind ADC.";
#endif
      continue;
    }

    if (ShouldSkipNonOccObstacleSweepInTollGate(*obstacle)) {
      ++toll_gate_skip_non_occ_sweep_count;
      continue;
    }

    // Decompose each obstacle's rectangle into two edges: one at
    // start_s; the other at end_s.
    const auto obstacle_sl = obstacle->sl_boundary();
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "obstacle info :";
    ADEBUG << "id = " << obstacle->id() << ", s(" << obstacle_sl.start_s()
           << "," << obstacle_sl.end_s() << ")"
           << ", l(" << obstacle_sl.start_l() << "," << obstacle_sl.end_l()
           << ")"
           << "(x, y, heading) " << obstacle->perception_obstacle().position().x()
           << ", " << obstacle->perception_obstacle().position().y() 
           << ", " << obstacle->perception_obstacle().heading()<< ")"
           << ", speed: " << obstacle->speed()
           << ", v_x: " << obstacle->perception_obstacle().velocity().x()
           << ", v_y: " << obstacle->perception_obstacle().velocity().y();
#endif

    if (nudge_obstacle_id == obstacle->id()) {
      additional_buffer = NudgeObstacleAddtionalBuffer();
    } else {
      additional_buffer = {0.0, 0.0};
    }

    double obstacle_lat_buffer = FLAGS_obstacle_lat_buffer;
    obstacle_lat_buffer = CalculateStaticObstacleLatBufferByDynamicLUT(
        *obstacle, obstacle_lat_buffer);
    if (obstacle->perception_obstacle().sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE) {
      obstacle_lat_buffer = FLAGS_obstacle_lat_buffer / 2.0;
    }

    if (!ShouldUseOccInPathPlanning(*obstacle)) {
      continue;
    }

    obstacle_lat_buffer =
        GetOccObstacleLatBuffer(*obstacle, obstacle_lat_buffer);

    if (!obstacle->is_occ() &&
        obstacle->perception_obstacle().sub_type() !=
            pnc::PerceptionObstacle::ST_TRAFFIC_CONE &&
        obstacle->id() != lane_change_target_obstacle_id_) {
      obstacle_lat_buffer =
          NarrowCorridorStaticObstacleBuffer(*obstacle, obstacle_lat_buffer);
    }

    if (obstacle->id() == lane_change_target_obstacle_id_) {
      lane_change_tagert_add_buffer = 5.0;
      if (internal_->planning_status().scenario_status().scenario_type()
              == pnc::ScenarioType::PLATOON &&
          ((obstacle_sl.start_l() > 0.0 &&  obstacle_sl.start_l() < 2.4) ||
           (obstacle_sl.end_l() < 0.0 && obstacle_sl.end_l() > -2.4))
          ) {
        lane_change_tagert_add_buffer = 10.0;
        obstacle_lat_buffer += 0.5;
      }
    } else {
      lane_change_tagert_add_buffer = 0.0;
    }

    obstacle_lat_buffer = ApplyEmergencyPullOverSweepSafetyBuffer(
        *obstacle, obstacle_lat_buffer);
    sweep_obstacle_debug.Record(*obstacle, obstacle_lat_buffer);
    const double obstacle_speed_for_sweep_hysteresis =
        std::max(obstacle->speed(), GetObstaclePerceptionSpeed(*obstacle));
    RecordSweptObstacleForStaticHysteresis(
        *obstacle, obstacle_speed_for_sweep_hysteresis);

    sorted_obstacles.emplace_back(
        1, obstacle_sl.start_s() - FLAGS_obstacle_lon_start_buffer - lane_change_tagert_add_buffer,
        obstacle_sl.start_l() - obstacle_lat_buffer - additional_buffer.first,
        obstacle_sl.end_l() + obstacle_lat_buffer + additional_buffer.second, obstacle->id());
    sorted_obstacles.emplace_back(
        0, obstacle_sl.end_s() + obstacle_lon_end_buffer +
               emergency_pull_over_sweep_end_s_extra_buffer,
        obstacle_sl.start_l() - obstacle_lat_buffer - additional_buffer.first,
        obstacle_sl.end_l() + obstacle_lat_buffer + additional_buffer.second, obstacle->id());

  }

  AppendNonTollGateVirtualOccHoldEdges(obstacle_lon_end_buffer,
                                       &sorted_obstacles);
  FinishSweepStaticHysteresisFrame();
  FinalizeTollGateInteriorOccConfirmation();
  FinalizeNonTollGateOccTemporalPolicy();
  sweep_obstacle_debug.Flush(internal_->mutable_debug_info());
  (*internal_->mutable_debug_info()->mutable_name_value1())
      ["path_bound.toll_gate.skip_non_occ_sweep_count"] =
          static_cast<double>(toll_gate_skip_non_occ_sweep_count);
  (*internal_->mutable_debug_info()->mutable_name_value1())
      ["path_bound.toll_gate.occ_skip_count"] =
          static_cast<double>(toll_gate_occ_skip_count_);

  // Sort.
  std::sort(sorted_obstacles.begin(), sorted_obstacles.end(),
            [](const ObstacleEdge& lhs, const ObstacleEdge& rhs) {
              if (std::get<1>(lhs) != std::get<1>(rhs)) {
                return std::get<1>(lhs) < std::get<1>(rhs);
              } else {
                return std::get<0>(lhs) > std::get<0>(rhs);
              }
            });
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  for (size_t i = 0; i < sorted_obstacles.size(); ++i) {
    ADEBUG << "sorted_obstacles is ";
    ADEBUG << "No." << i << " index is " << std::get<4>(sorted_obstacles[i])
           << " is_start? " << std::get<0>(sorted_obstacles[i]) << " s is "
           << std::get<1>(sorted_obstacles[i]) << " l is "
           << std::get<2>(sorted_obstacles[i]);
  }
#endif
  return sorted_obstacles;
}

void PathBoundDecider::UpdateObstaclesBoundaryAndCenterLine(
    size_t idx, double left_bound, double right_bound,
    PathBound* const path_boundaries, double* const center_line) {
  double new_l_min =
      std::fmax(std::get<1>((*path_boundaries)[idx]), right_bound);
  double new_l_max =
      std::fmin(std::get<2>((*path_boundaries)[idx]), left_bound);

  std::get<1>((*path_boundaries)[idx]) = new_l_min;
  std::get<2>((*path_boundaries)[idx]) = new_l_max;

  *center_line = (std::get<1>((*path_boundaries)[idx]) +
                  std::get<2>((*path_boundaries)[idx])) /
                 2.0;
}

bool PathBoundDecider::HasTollGateAvmNarrowCorridorForWeights(
    const TollGateAvmCenterObservations& observations) const {
  constexpr double kMaxAvmWidth = 3.8;
  constexpr double kMaxNearBoundaryLineResidual = 0.10;
  std::array<pnc::Vec2d, 3> left_points;
  std::array<pnc::Vec2d, 3> right_points;
  for (size_t i = 0; i < observations.size(); ++i) {
    const auto& prepared = observations[i];
    const auto& observation = prepared.boundary;
    if (!prepared.left_curb_valid || !prepared.right_curb_valid) {
      return false;
    }
    const double width = observation.left_xy.DistanceTo(observation.right_xy);
    if (!std::isfinite(width) || width <= pnc::kMathEpsilon) {
      return false;
    }
    if (i < left_points.size()) {
      if (width >= kMaxAvmWidth - pnc::kMathEpsilon) {
        return false;
      }
      left_points[i] = observation.left_xy;
      right_points[i] = observation.right_xy;
    } else if (width < kMaxAvmWidth - pnc::kMathEpsilon) {
      return true;
    }
  }
  // A wider 6 m observation must not veto an already straight near corridor.
  // Keep both sides independent; a straight center alone can hide bad edges.
  const pnc::LineSegment2d left_line(left_points[0], left_points[2]);
  const pnc::LineSegment2d right_line(right_points[0], right_points[2]);
  if (!std::isfinite(left_line.length()) ||
      !std::isfinite(right_line.length()) ||
      left_line.length() <= pnc::kMathEpsilon ||
      right_line.length() <= pnc::kMathEpsilon) {
    return false;
  }
  const double left_residual_sqr = left_line.DistanceSquareTo(left_points[1]);
  const double right_residual_sqr =
      right_line.DistanceSquareTo(right_points[1]);
  const double max_residual =
      kMaxNearBoundaryLineResidual + pnc::kMathEpsilon;
  return std::isfinite(left_residual_sqr) &&
      std::isfinite(right_residual_sqr) && left_residual_sqr >= 0.0 &&
      right_residual_sqr >= 0.0 &&
      left_residual_sqr <= max_residual * max_residual &&
      right_residual_sqr <= max_residual * max_residual;
}

bool PathBoundDecider::GeneratePathBoundary(
    const std::vector<std::pair<double, double>>& lane_bound_pair,
    const std::vector<std::pair<double, double>>& obstacles_bound_pair,
    std::vector<std::pair<double, double>>* const path_bound_pair) {
  if (lane_bound_pair.size() != obstacles_bound_pair.size()) {
    return false;
  }
  size_t bound_size = lane_bound_pair.size();
  for (size_t i = 0; i < bound_size; ++i) {
    double l_min =
        std::fmax(lane_bound_pair[i].first, obstacles_bound_pair[i].first);
    double l_max =
        std::fmin(lane_bound_pair[i].second, obstacles_bound_pair[i].second);
    path_bound_pair->emplace_back(l_min, l_max);
  }
  return true;
}

bool PathBoundDecider::FindPlatoonLeftTurnAroundPhase(
    const ReferenceLine& reference_line, double* const phase_start_s,
    double* const apex_s) const {
  constexpr double kMaxTurnAroundSpeed = 30.0 / 3.6;
  constexpr double kTurnAroundKappaThreshold = 0.05;
  constexpr double kNearZeroKappaThreshold = 0.01;
  constexpr double kEffectivePointQuantile = 0.75;
  if (phase_start_s == nullptr || apex_s == nullptr) {
    AERROR << "Invalid platoon turn-around phase output.";
    return false;
  }

  if (internal_->planning_status().scenario_status().scenario_type() !=
          pnc::ScenarioType::PLATOON ||
      reference_line.id() != "9999" ||
      pnc::TruckStateProvider::speed() > kMaxTurnAroundSpeed) {
    return false;
  }

  bool has_near_zero_point = false;
  double last_near_zero_s = s_range_start_;
  double near_zero_s = 0.0;
  bool in_left_turn_curve = false;
  double trigger_s = 0.0;
  double effective_s = 0.0;
  double max_left_kappa = 0.0;
  for (const auto& point : reference_line.reference_points()) {
    if (point.s() < s_range_start_ || point.s() > s_range_end_) {
      continue;
    }

    const double kappa = point.kappa();
    if (!in_left_turn_curve) {
      if (std::fabs(kappa) <= kNearZeroKappaThreshold) {
        has_near_zero_point = true;
        last_near_zero_s = point.s();
      }
      if (kappa > 0.0 &&
          std::fabs(kappa) > kTurnAroundKappaThreshold) {
        in_left_turn_curve = true;
        trigger_s = point.s();
        near_zero_s = has_near_zero_point ? last_near_zero_s : trigger_s;
        effective_s = near_zero_s + kEffectivePointQuantile *
            (trigger_s - near_zero_s);
        if (s_resolution_ > pnc::kMathEpsilon) {
          const double effective_idx = std::ceil(
              (effective_s - s_range_start_) / s_resolution_);
          *phase_start_s = s_range_start_ + std::fmax(0.0, effective_idx) *
              s_resolution_;
        } else {
          *phase_start_s = effective_s;
        }
        *apex_s = point.s();
        max_left_kappa = kappa;
      }
      continue;
    }

    if (kappa > max_left_kappa) {
      max_left_kappa = kappa;
      *apex_s = point.s();
    }
    if (kappa <= kNearZeroKappaThreshold) {
      break;
    }
  }

  if (!in_left_turn_curve) {
    return false;
  }
  ADEBUG << "Platoon left turn-around phase: preparation start="
         << *phase_start_s << ", s0=" << near_zero_s
         << ", s1=" << trigger_s << ", q=" << kEffectivePointQuantile
         << ", effective=" << effective_s << ", apex=" << *apex_s
         << ", peak kappa=" << max_left_kappa;
  return true;
}

bool PathBoundDecider::HasStaticObstacleInRange(
    const ReferenceLineInfo& reference_line_info, const double s_begin,
    const double s_end) {
  for (const auto* obstacle : reference_line_info.path_decision().obstacles().Items()) {
    if (!IsWithinPathDeciderScopeObstacle(*obstacle)) {
      continue;
    }
    const auto& obstacle_sl = obstacle->sl_boundary();
    if (obstacle_sl.end_s() >= s_begin && obstacle_sl.start_s() <= s_end) {
      ADEBUG << "Static obstacle " << obstacle->id()
             << " intersects platoon turn-around THW range [" << s_begin
             << ", " << s_end << "].";
      return true;
    }
  }
  return false;
}

bool PathBoundDecider::ApplyPlatoonTurnAroundVirtualBound(
    const ReferenceLineInfo& reference_line_info,
    std::vector<std::pair<double, double>>* const lane_bounds,
    std::vector<std::pair<double, double>>* const obstacle_bounds) {
  constexpr double kThwBegin = 1.0;
  constexpr double kThwEnd = 3.0;
  constexpr double kMinFrontLookahead = 5.0;
  constexpr double kMinThwRangeLength = 5.0;
  constexpr double kMinimalVirtualBoundLength = 15.0;
  constexpr double kVirtualBoundBuffer = 0.75;

  if (lane_bounds == nullptr || obstacle_bounds == nullptr ||
      lane_bounds->empty() || lane_bounds->size() != obstacle_bounds->size() ||
      s_resolution_ <= pnc::kMathEpsilon) {
    AERROR << "Invalid platoon turn-around virtual bound inputs.";
    return false;
  }

  double phase_start_s = 0.0;
  double apex_s = 0.0;
  if (!FindPlatoonLeftTurnAroundPhase(reference_line_info.reference_line(),
                                      &phase_start_s, &apex_s)) {
    return true;
  }

  auto* const lead_vehicle = LeadVehicle::Instance();
  if (!lead_vehicle->is_valided() ||
      lead_vehicle->width() <= pnc::kMathEpsilon) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Skip platoon turn-around virtual bound: invalid lead vehicle.";
#endif
    return true;
  }

  const double ego_speed = std::fmax(0.0, pnc::TruckStateProvider::speed());
  double combined_ego_front_s =
      reference_line_info.tractor_sl_boundary().end_s();
  if (reference_line_info.trailer_sl_boundary_vailed()) {
    combined_ego_front_s = std::fmax(
        combined_ego_front_s, reference_line_info.trailer_sl_boundary().end_s());
  }
  const double s_begin = std::fmax(
      combined_ego_front_s + kMinFrontLookahead,
      adc_frenet_s_ + ego_speed * kThwBegin);
  const double s_end = s_begin + std::fmax(
      ego_speed * (kThwEnd - kThwBegin), kMinThwRangeLength);
  const double boundary_start_s = s_range_start_;
  const double boundary_end_s =
      boundary_start_s + (lane_bounds->size() - 1) * s_resolution_;
  const double apply_start_s = std::fmax(
      std::fmax(s_begin, boundary_start_s), phase_start_s);
  const double base_apply_end_s = std::fmin(
      std::fmin(s_end, boundary_end_s), apex_s);
  if (apply_start_s > base_apply_end_s) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Skip platoon turn-around virtual bound: no overlap between THW ["
           << s_begin << ", " << s_end << "] and phase ["
           << phase_start_s << ", " << apex_s << "].";
#endif
    return true;
  }
  if (boundary_end_s - apply_start_s <
      kMinimalVirtualBoundLength - pnc::kMathEpsilon) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Skip platoon turn-around virtual bound: insufficient path-bound "
           << "horizon from s=" << apply_start_s << " to " << boundary_end_s
           << " for minimal length " << kMinimalVirtualBoundLength << ".";
#endif
    return true;
  }
  const double apply_end_s = std::fmax(
      base_apply_end_s, apply_start_s + kMinimalVirtualBoundLength);
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Platoon turn-around virtual bound range: base=["
         << apply_start_s << ", " << base_apply_end_s << "], final=["
         << apply_start_s << ", " << apply_end_s << "].";
#endif

  size_t first_after_front_idx = lane_bounds->size();
  for (size_t i = 0; i < lane_bounds->size(); ++i) {
    const double s = boundary_start_s + i * s_resolution_;
    if (s > combined_ego_front_s + pnc::kMathEpsilon) {
      first_after_front_idx = i;
      break;
    }
  }
  if (first_after_front_idx == lane_bounds->size() ||
      first_after_front_idx + 1 >= lane_bounds->size()) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Skip platoon turn-around virtual bound: cannot find the second "
           << "path-bound point after ego front.";
#endif
    return true;
  }
  const double ramp_start_s = boundary_start_s +
      (first_after_front_idx + 1) * s_resolution_;
  const bool has_lower_ramp =
      ramp_start_s < apply_start_s - pnc::kMathEpsilon;
  const double virtual_start_s = has_lower_ramp ? ramp_start_s : apply_start_s;
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Platoon turn-around virtual bound ramp: ego front="
         << combined_ego_front_s << ", first point="
         << boundary_start_s + first_after_front_idx * s_resolution_
         << ", second point=" << ramp_start_s << ", lower ramp=["
         << virtual_start_s << ", " << apply_start_s << "].";
#endif

  if (HasStaticObstacleInRange(
          reference_line_info, virtual_start_s, boundary_end_s)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Skip platoon turn-around virtual bound: static obstacle in ["
           << virtual_start_s << ", " << boundary_end_s << "].";
#endif
    return true;
  }

  const double virtual_lower = -(adc_width_ / 2.0 + kVirtualBoundBuffer);
  const double max_inset = std::fmin(lead_vehicle->width(), adc_width_);
  std::vector<std::pair<double, double>> virtual_bounds(
      lane_bounds->size());
  for (size_t i = 0; i < lane_bounds->size(); ++i) {
    const double s = boundary_start_s + i * s_resolution_;
    if (s < virtual_start_s - pnc::kMathEpsilon ||
        s > boundary_end_s + pnc::kMathEpsilon) {
      continue;
    }

    const double original_lower = std::fmax(
        lane_bounds->at(i).first, obstacle_bounds->at(i).first);
    const double full_new_lower = std::fmax(original_lower, virtual_lower);
    double new_lower = full_new_lower;
    if (has_lower_ramp && s < apply_start_s) {
      const double ramp_ratio = std::fmin(
          1.0, std::fmax(0.0, (s - ramp_start_s) /
                                    (apply_start_s - ramp_start_s)));
      new_lower = original_lower +
          ramp_ratio * (full_new_lower - original_lower);
    } else if (s > apply_end_s + pnc::kMathEpsilon &&
               boundary_end_s > apply_end_s + pnc::kMathEpsilon) {
      const double release_ratio = std::fmin(
          1.0, std::fmax(0.0, (boundary_end_s - s) /
                                    (boundary_end_s - apply_end_s)));
      new_lower = original_lower +
          release_ratio * (full_new_lower - original_lower);
    }
    const double requested_inset = new_lower - original_lower;
    if (requested_inset > max_inset + pnc::kMathEpsilon) {
      AWARN << "Skip platoon turn-around virtual bound: requested inset "
             << requested_inset << " m, exceeding max " << max_inset
             << " m at s=" << s;
      return true;
    }
    const double upper = std::fmin(
        lane_bounds->at(i).second, obstacle_bounds->at(i).second);
    const double kappa = GetFilteredKappa(i);
    const double required_width = GetWidthAccordingKappa(
        adc_length_, adc_width_, kappa, task_config_.adc_bound_buffer() * 2.0);
    const double target_upper = std::fmax(
        upper, full_new_lower + required_width);
    if (target_upper > upper + pnc::kMathEpsilon) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "Extend platoon turn-around virtual upper bound at s=" << s
             << ", from " << upper << " to " << target_upper
             << ", required width=" << required_width;
#endif
    }
    virtual_bounds[i] = std::make_pair(new_lower, target_upper);
  }

  for (size_t i = 0; i < lane_bounds->size(); ++i) {
    const double s = boundary_start_s + i * s_resolution_;
    if (s < virtual_start_s - pnc::kMathEpsilon ||
        s > boundary_end_s + pnc::kMathEpsilon) {
      continue;
    }
    lane_bounds->at(i).first = std::fmax(
        lane_bounds->at(i).first, virtual_bounds[i].first);
    obstacle_bounds->at(i).first = std::fmax(
        obstacle_bounds->at(i).first, virtual_bounds[i].first);
    lane_bounds->at(i).second = std::fmax(
        lane_bounds->at(i).second, virtual_bounds[i].second);
    obstacle_bounds->at(i).second = std::fmax(
        obstacle_bounds->at(i).second, virtual_bounds[i].second);
  }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
  ADEBUG << "Apply platoon turn-around virtual bounds, lower="
         << virtual_lower << ", full lower on [" << apply_start_s << ", "
         << apply_end_s << "], lower release on (" << apply_end_s << ", "
         << boundary_end_s << "], upper expansion on [" << virtual_start_s
         << ", " << boundary_end_s << "].";
#endif
  return true;
}

/* post process*/
double PathBoundDecider::GetWidthAccordingKappa(
    const double length, const double width,
    const double kappa, const double margin) const {
  double width_limit = width + margin;
  if (std::fabs(kappa) < 1e-6) {
    return width_limit;
  }
  const double radius = std::fabs(1.0 / kappa);
  width_limit = std::sqrt((length * length) +
                          (radius + width / 2.0) * (radius + width / 2.0)) -
                radius + width / 2.0 + margin;

  return width_limit;
}

bool PathBoundDecider::ConvergentADCBound(
    const std::pair<double, double>& adc_bound,
    const PathBound& path_bound,
    std::vector<std::pair<double, double>>* const convergent_abc_bound) {
  constexpr double kMathEpsilon = 1e-5;

  if (convergent_abc_bound == nullptr) {
    AERROR << "Input ptr of convergent_abc_bound if nullptr.";
    return false;
  }

  // double l_buffer = 0.3;
  double s_buffer = 0.0;
  // if (IsADCInRightTurn() &&
  //     internal_->planning_status().lane_change_status().status() != 
  //         LaneChangeStatus::LANE_CHANGE) {
  //   l_buffer = 1.0;
  //   s_buffer = 10.0;
  // }

  double adc_width = pnc::TruckConfigProvider::GetConfig()
                                     .tractor_config()
                                     .width() / 2.0;
  double adc_width_buffer = task_config_.adc_bound_buffer();

  int bound_size = static_cast<int>(path_bound.size());
  double bound_start_s = std::get<0>(path_bound.front());
  convergent_abc_bound->resize(bound_size);
  std::string lane_id = reference_line_info_->path_id();
  bool has_overlap_lane = RoadTopologyHelper::Instance()->HasOverlap(lane_id);

  if (internal_->planning_status().lane_change_status().status() != 
          LaneChangeStatus::LANE_CHANGE) {
    // if (internal_->planning_status().lane_borrow_status().
    //       is_in_lane_borrow_scenario() &&
    //     internal_->planning_status().lane_borrow_status().
    //       side_pass_direction() != LaneBorrowStatus::NONE) {
    //   for (size_t i = 0; i < bound_size; ++i) {
    //     convergent_abc_bound->at(i).first = adc_bound.first;;
    //     convergent_abc_bound->at(i).second = adc_bound.second;
    //   }
    // } else {
      for (size_t i = 0; i < bound_size; ++i) {
        double ds = std::get<0>(path_bound[i]) - bound_start_s;
        if (ds < task_config_.adc_bound_convergence_start_s() + s_buffer + kMathEpsilon) {
          double left_adc_width = adc_bound.first;
          double right_adc_width = adc_bound.second;
          convergent_abc_bound->at(i).first = left_adc_width;
          convergent_abc_bound->at(i).second = right_adc_width;
        } else {
          double ratio = std::exp(-task_config_.adc_bound_convergence_rate() * 
                                  (ds - task_config_.adc_bound_convergence_start_s()));
          double left_adc_width = (adc_bound.first - adc_width - adc_width_buffer) * ratio 
              + adc_width + adc_width_buffer;
          double right_adc_width = (adc_bound.second + adc_width + adc_width_buffer) * ratio 
              - adc_width - adc_width_buffer;
          convergent_abc_bound->at(i).first = left_adc_width;
          convergent_abc_bound->at(i).second = right_adc_width;
        }
      }
    // }      
  } else {
    std::string ego_lane_id = frame_->ego_lane_id();
    bool is_merge = false;
    if (ego_lane_id != lane_id &&
        has_overlap_lane) {
      OverlapInfo::Type overlap_type = 
          RoadTopologyHelper::Instance()->OverlapType(ego_lane_id, lane_id);
      is_merge = overlap_type == OverlapInfo::Type::KMerge;
    }

    if (!has_overlap_lane || !is_merge) {
      for (size_t i = 0; i < bound_size; ++i) {
        convergent_abc_bound->at(i) = adc_bound;
      }
    } else {
      for (size_t i = 0; i < bound_size; ++i) {
        double ds = std::get<0>(path_bound[i]) - bound_start_s;
        if (ds < task_config_.adc_bound_convergence_start_s() + kMathEpsilon) {
          convergent_abc_bound->at(i) = adc_bound;
        } else {
          double ratio = std::exp(-task_config_.adc_bound_convergence_rate() * 
                                  (ds - task_config_.adc_bound_convergence_start_s()));
          double left_adc_width = (adc_bound.first - adc_width - adc_width_buffer) * ratio 
              + adc_width + adc_width_buffer;
          double right_adc_width = (adc_bound.second + adc_width + adc_width_buffer) * ratio 
              - adc_width - adc_width_buffer;
          convergent_abc_bound->at(i).first = left_adc_width;
          convergent_abc_bound->at(i).second = right_adc_width;
        }
      }
    }
  }
  return true;
}

bool PathBoundDecider::ApplyBorrowSideDynamicObstacleLimitation(
    const ReferenceLineInfo& reference_line_info,
    const double borrow_start_s, const double borrow_end_s,
    const PathBound& origin_lane_bound, PathBound* const path_bound) const {
  if (path_bound == nullptr) {
    AERROR << "Input nullptr.";
    return false;
  }
  if (path_bound->empty() || origin_lane_bound.empty()) {
    AERROR << "Input lane bound is empty.";
    return false;
  }
  if (path_bound->size() != origin_lane_bound.size()) {
    AERROR << "Input lane bound size mismatch.";
    return false;
  }
  if (!std::isfinite(borrow_start_s) || !std::isfinite(borrow_end_s) ||
      borrow_end_s <= std::get<0>(path_bound->front()) + pnc::kMathEpsilon) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Borrow side dynamic limitation skipped by invalid borrow range: "
           << borrow_start_s << " ~ " << borrow_end_s;
#endif
    return false;
  }

  const auto& lane_borrow_status =
      internal_->planning_status().lane_borrow_status();
  if (!lane_borrow_status.is_in_lane_borrow_scenario() ||
      lane_borrow_status.side_pass_direction() == LaneBorrowStatus::NONE) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Borrow side dynamic limitation skipped by no lane borrow.";
#endif
    return false;
  }
  const auto borrow_direction = lane_borrow_status.side_pass_direction();
  const double ego_speed = std::fabs(adc_frenet_sd_);
  if (ego_speed >= kBorrowSideProtectionMaxSpeed) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Borrow side dynamic limitation skipped by ego speed: "
           << ego_speed;
#endif
    return false;
  }

  double ego_back_s = reference_line_info.tractor_sl_boundary().start_s();
  double ego_front_s = reference_line_info.tractor_sl_boundary().end_s();
  if (reference_line_info.trailer_sl_boundary_vailed() &&
      !FLAGS_path_plan_ignore_trailer) {
    ego_back_s = std::fmin(
        ego_back_s, reference_line_info.trailer_sl_boundary().start_s());
    ego_front_s = std::fmax(
        ego_front_s, reference_line_info.trailer_sl_boundary().end_s());
  }

  const double path_start_s = std::get<0>(path_bound->front());
  const double path_end_s = std::get<0>(path_bound->back());
  const double protection_end_s = std::fmin(borrow_end_s, path_end_s);
  bool has_limitation = false;
  bool has_bound_limitation = false;
  std::vector<std::string> dynamic_obstacle_ids;

  for (const auto* obstacle :
       reference_line_info.path_decision().obstacles().Items()) {
    if (obstacle == nullptr || obstacle->is_virtual() ||
        obstacle->IsIgnore()) {
      continue;
    }
    const double obstacle_speed = BorrowSideObstacleSpeed(*obstacle);
    if (obstacle_speed <= FLAGS_static_obstacle_speed_threshold ||
        !IsVehicleLikeBorrowSideObstacle(*obstacle)) {
      continue;
    }
    const auto& obstacle_sl = obstacle->sl_boundary();
    if (obstacle_sl.end_s() < ego_back_s - kBorrowSideRearBuffer ||
        obstacle_sl.start_s() > protection_end_s) {
      continue;
    }
    const BorrowSideObstacleZone zone = ClassifyBorrowSideObstacleZone(
        *obstacle, ego_back_s, ego_front_s);
    const char* borrow_side_trigger_reason = "none";
    double borrow_side_intrusion_ratio = 0.0;
    if (!IsBorrowSideObstacle(
            borrow_direction, *obstacle, zone, origin_lane_bound,
            &borrow_side_trigger_reason, &borrow_side_intrusion_ratio)) {
      continue;
    }

    if (!IsBorrowSideObstacleClosing(
            *obstacle, zone, ego_speed, borrow_start_s, ego_front_s,
            obstacle_speed)) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "Borrow side dynamic obstacle " << obstacle->id()
             << " is not closing. zone="
             << BorrowSideObstacleZoneName(zone)
             << ", ego_speed=" << ego_speed
             << ", obstacle_speed=" << obstacle_speed;
#endif
      continue;
    }

    const double protection_start_s = BorrowSideProtectionStartS(
        *obstacle, zone, borrow_start_s, path_start_s);
    if (protection_start_s >= protection_end_s - pnc::kMathEpsilon) {
      continue;
    }

    has_limitation = true;
    if (std::find(dynamic_obstacle_ids.begin(), dynamic_obstacle_ids.end(),
                  obstacle->id()) == dynamic_obstacle_ids.end()) {
      dynamic_obstacle_ids.emplace_back(obstacle->id());
    }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Apply borrow side dynamic limitation. obstacle_id="
           << obstacle->id()
           << ", direction="
           << (borrow_direction == LaneBorrowStatus::RIGHT_BORROW
                   ? "RIGHT_BORROW"
                   : "LEFT_BORROW")
           << ", zone=" << BorrowSideObstacleZoneName(zone)
           << ", ego_speed=" << ego_speed
           << ", obstacle_speed=" << obstacle_speed
           << ", protect_s=[" << protection_start_s << ", "
           << protection_end_s << "]"
           << ", obstacle_s=[" << obstacle_sl.start_s() << ", "
           << obstacle_sl.end_s() << "]"
           << ", obstacle_l=[" << obstacle_sl.start_l() << ", "
           << obstacle_sl.end_l()
           << "], trigger_reason=" << borrow_side_trigger_reason
           << ", intrusion_ratio=" << borrow_side_intrusion_ratio
           << ", limit_nudge_additional_buffer=true";
#endif

    for (size_t i = 0; i < path_bound->size(); ++i) {
      const double current_s = std::get<0>((*path_bound)[i]);
      if (current_s < protection_start_s - pnc::kMathEpsilon ||
          current_s > protection_end_s + pnc::kMathEpsilon) {
        continue;
      }
      if (borrow_direction == LaneBorrowStatus::RIGHT_BORROW) {
        const double old_right_l = std::get<1>((*path_bound)[i]);
        const double new_right_l = std::fmax(
            std::get<1>((*path_bound)[i]), std::get<1>(origin_lane_bound[i]));
        if (new_right_l >
            std::get<2>((*path_bound)[i]) - pnc::kMathEpsilon) {
          AERROR << "Borrow side dynamic limitation skips invalid right bound "
                 << "at s=" << current_s << ", candidate_bound=["
                 << new_right_l << ", " << std::get<2>((*path_bound)[i])
                 << "]";
          continue;
        }
        std::get<1>((*path_bound)[i]) = new_right_l;
        if (new_right_l > old_right_l + pnc::kMathEpsilon) {
          has_bound_limitation = true;
        }
      } else if (borrow_direction == LaneBorrowStatus::LEFT_BORROW) {
        const double old_left_l = std::get<2>((*path_bound)[i]);
        const double new_left_l = std::fmin(
            std::get<2>((*path_bound)[i]), std::get<2>(origin_lane_bound[i]));
        if (std::get<1>((*path_bound)[i]) >
            new_left_l - pnc::kMathEpsilon) {
          AERROR << "Borrow side dynamic limitation skips invalid left bound "
                 << "at s=" << current_s << ", candidate_bound=["
                 << std::get<1>((*path_bound)[i]) << ", " << new_left_l
                 << "]";
          continue;
        }
        std::get<2>((*path_bound)[i]) = new_left_l;
        if (new_left_l < old_left_l - pnc::kMathEpsilon) {
          has_bound_limitation = true;
        }
      }
    }
  }

  if (!has_limitation) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "No borrow side dynamic limitation applied.";
#endif
  } else if (!has_bound_limitation) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Borrow side dynamic limitation detected risk but path bound "
           << "was already limited by lane bound.";
#endif
  }
  RecordBorrowSideDynamicLimitationDebug(dynamic_obstacle_ids);
  return has_limitation;
}

bool PathBoundDecider::ExpandLaneBoundWithLaneBorrow(
    const PathBound& path_bound,
    std::vector<std::pair<double, double>>* expand_lane_width,
    double* const borrow_start_s, double* const borrow_end_s) {
  if (expand_lane_width == nullptr || borrow_start_s == nullptr ||
      borrow_end_s == nullptr) {
    AERROR << "Input nullptr.";
    return false;
  }

  if (path_bound.empty()) {
    AERROR << "Input lane bound is empty.";
    return false;
  }

  *borrow_start_s = std::numeric_limits<double>::max();
  *borrow_end_s = std::numeric_limits<double>::lowest();

  int bound_size = static_cast<int>(path_bound.size());
  expand_lane_width->resize(bound_size);

  if (!internal_->planning_status().lane_borrow_status().
          is_in_lane_borrow_scenario() ||
      internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::NONE) {
    for (int i = 0; i < bound_size; ++i) {
      expand_lane_width->at(i).first = 0.0;
      expand_lane_width->at(i).second = 0.0;
    }
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "No LaneBorrow, Expand lane width is 0.";
#endif
    RecordLaneBorrowPathBoundDebug(false, 0.0, 0.0, 0.0, 0.0, "");
  } else {
    std::string nudge_obstacle_id = NudgeObstacleID();
    double nudge_start_s = std::numeric_limits<double>::max();
    double nudge_end_s = std::numeric_limits<double>::lowest();
    double obstacle_start_l = std::numeric_limits<double>::max();
    double obstacle_end_l = std::numeric_limits<double>::lowest();
    double obstacle_s = std::numeric_limits<double>::lowest();

    for (const auto* obstacle : reference_line_info_->path_decision()->obstacles().Items()) {

      if (obstacle->id() == nudge_obstacle_id) {
        nudge_start_s = obstacle->sl_boundary().start_s() - 
            task_config_.nudge_front_distance() - FLAGS_obstacle_lon_start_buffer;
        nudge_end_s = obstacle->sl_boundary().end_s() + 
            task_config_.nudge_back_distance() + FLAGS_obstacle_lon_end_buffer;
        *borrow_start_s = nudge_start_s;
        *borrow_end_s = nudge_end_s;

        obstacle_start_l = obstacle->sl_boundary().start_l();
        obstacle_end_l = obstacle->sl_boundary().end_l();

        obstacle_s = (obstacle->sl_boundary().start_s() + obstacle->sl_boundary().end_s()) / 2.0;
        break;
      }
    }

    if (!std::isfinite(nudge_start_s) || !std::isfinite(nudge_end_s)) {
      for (int i = 0; i < bound_size; ++i) {
        expand_lane_width->at(i).first = 0.0;
        expand_lane_width->at(i).second = 0.0;
      }
      RecordLaneBorrowPathBoundDebug(false, 0.0, 0.0, 0.0, 0.0,
                                     nudge_obstacle_id);
      return true;
    }

    constexpr double kRedundancyBuffer = 0.1;

    double bound_width_need = 
        pnc::TruckConfigProvider::GetConfig()
            .tractor_config().width() + 
        nudge_obstacle_l_buffer_additional_ + 
        FLAGS_obstacle_lat_buffer + kRedundancyBuffer;

    double expand_lane_width_left = 0.0;
    double expand_lane_width_right = 0.0;

    double lane_left_width = task_config_.default_lane_width() / 2.0;
    double lane_right_width = task_config_.default_lane_width() / 2.0;

    if (!reference_line_info_->reference_line().GetLaneWidth(
            obstacle_s, &lane_left_width, &lane_right_width)) {
      AWARN << "Failed to get ego lane width at s (" 
            << obstacle_s << "). Use default lane width.";
      lane_left_width = task_config_.default_lane_width() / 2.0;
      lane_right_width = task_config_.default_lane_width() / 2.0;
    }

#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "bound_width_need: " << bound_width_need;
    ADEBUG << "lane_left_width: " << lane_left_width;
    ADEBUG << "lane_right_width: " << lane_right_width;
#endif

    if (internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::LEFT_BORROW) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "LEFT_BORROW";
#endif
      double left_lane_bound_need = bound_width_need + obstacle_end_l;
      expand_lane_width_left = 
          std::fmin(std::fmax(left_lane_bound_need - lane_left_width, 0.0), 
                    std::fmax(task_config_.max_nudge_lane_bound() - lane_left_width, 0.0));
    } else if (internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::RIGHT_BORROW) {
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
      ADEBUG << "RIGHT_BORROW";
#endif
      double right_lane_bound_need = -bound_width_need + obstacle_start_l;
      expand_lane_width_right = 
          std::fmin(std::fmax(-right_lane_bound_need - lane_right_width, 0.0), 
                    std::fmax(task_config_.max_nudge_lane_bound() - lane_right_width, 0.0));
    }
    
#if ENABLE_PATH_BOUND_DECIDER_VERBOSE_DEBUG
    ADEBUG << "Expand lane width position: " << nudge_start_s << " ~ "
           << nudge_end_s;
    ADEBUG << "LaneBorrow, Expand Left lane width is: "
           << expand_lane_width_left;
    ADEBUG << "LaneBorrow, Expand Right lane width is: "
           << expand_lane_width_right;
#endif
    RecordLaneBorrowPathBoundDebug(
        std::isfinite(nudge_start_s) && std::isfinite(nudge_end_s),
        nudge_start_s, nudge_end_s, expand_lane_width_left,
        expand_lane_width_right, nudge_obstacle_id);

    if (internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::LEFT_BORROW) {
      for (int i = 0; i < bound_size; ++i) {
        double current_s = std::get<0>(path_bound[i]);
        if (current_s > nudge_start_s && current_s < nudge_end_s) {
          expand_lane_width->at(i).second = expand_lane_width_right;
        } else {
          expand_lane_width->at(i).second = 0.0;
        }
        expand_lane_width->at(i).first = expand_lane_width_left;
      }
    } else if (internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::RIGHT_BORROW) {
      for (int i = 0; i < bound_size; ++i) {
        double current_s = std::get<0>(path_bound[i]);
        if (current_s > nudge_start_s && current_s < nudge_end_s) {
          expand_lane_width->at(i).first = expand_lane_width_left;
        } else {
          expand_lane_width->at(i).first = 0.0;
        }
        expand_lane_width->at(i).second = expand_lane_width_right;
      }
    }

    // for (int i = 0; i < bound_size; ++i) {
    //   double current_s = std::get<0>(path_bound[i]);
    //   if (current_s > nudge_start_s && current_s < nudge_end_s) {
    //     expand_lane_width->at(i).first = expand_lane_width_left;
    //     expand_lane_width->at(i).second = expand_lane_width_right;
    //   } else {
    //     expand_lane_width->at(i).first = 0.0;
    //     expand_lane_width->at(i).second = 0.0;
    //   }
    // }
  }
  return true;
}

void PathBoundDecider::RecordLaneBorrowPathBoundDebug(
    const bool valid, const double borrow_start_s,
    const double borrow_end_s, const double expand_left_width,
    const double expand_right_width,
    const std::string& nudge_obstacle_id) const {
  auto* debug_info = internal_->mutable_debug_info();
  auto* name_value1 = debug_info->mutable_name_value1();
  auto* name_value2 = debug_info->mutable_name_value2();

  (*name_value1)["lane_borrow.path_bound.valid"] = valid ? 1.0 : 0.0;
  (*name_value1)["lane_borrow.path_bound.borrow_start_s"] =
      valid ? borrow_start_s : 0.0;
  (*name_value1)["lane_borrow.path_bound.borrow_end_s"] =
      valid ? borrow_end_s : 0.0;
  (*name_value1)["lane_borrow.path_bound.expand_left_width"] =
      valid ? expand_left_width : 0.0;
  (*name_value1)["lane_borrow.path_bound.expand_right_width"] =
      valid ? expand_right_width : 0.0;
  (*name_value1)["lane_borrow.path_bound.nudge_additional_buffer"] =
      valid ? nudge_obstacle_l_buffer_additional_ : 0.0;
  (*name_value1)["lane_borrow.path_bound.final_nudge_additional_buffer"] =
      valid ? nudge_obstacle_l_buffer_additional_ : 0.0;
  (*name_value1)["lane_borrow.path_bound.dynamic_limitation"] = 0.0;
  (*name_value1)["lane_borrow.path_bound.dynamic_obstacle_count"] = 0.0;
  (*name_value2)["lane_borrow.path_bound.nudge_obstacle_id"] =
      valid ? nudge_obstacle_id : "";
  (*name_value2)["lane_borrow.path_bound.dynamic_obstacle_ids"] = "";
}

void PathBoundDecider::RecordBorrowSideDynamicLimitationDebug(
    const std::vector<std::string>& dynamic_obstacle_ids) const {
  auto* debug_info = internal_->mutable_debug_info();
  auto* name_value1 = debug_info->mutable_name_value1();
  auto* name_value2 = debug_info->mutable_name_value2();

  (*name_value1)["lane_borrow.path_bound.dynamic_limitation"] =
      dynamic_obstacle_ids.empty() ? 0.0 : 1.0;
  (*name_value1)["lane_borrow.path_bound.dynamic_obstacle_count"] =
      static_cast<double>(dynamic_obstacle_ids.size());
  (*name_value1)["lane_borrow.path_bound.final_nudge_additional_buffer"] =
      dynamic_obstacle_ids.empty() ? nudge_obstacle_l_buffer_additional_ : 0.0;

  std::string ids;
  for (const auto& id : dynamic_obstacle_ids) {
    if (!ids.empty()) {
      ids += ",";
    }
    ids += id;
  }
  (*name_value2)["lane_borrow.path_bound.dynamic_obstacle_ids"] = ids;
}

std::string PathBoundDecider::NudgeObstacleID() {
  return internal_->planning_status().lane_borrow_status().front_static_obstacle_id();
}

void PathBoundDecider::CalNudegeBuffer() {
  nudge_obstacle_l_buffer_additional_ = task_config_.nudge_obstacle_l_buffer_additional();
  if (internal_->planning_status().has_lane_borrow_status() && 
      internal_->planning_status().has_lateral_shift_status() && 
      internal_->planning_status().lane_borrow_status().is_in_lane_borrow_scenario() &&
      internal_->planning_status().lane_borrow_status().front_static_obstacle_id() ==
          internal_->planning_status().lateral_shift_status().obstacle_id()) {
    nudge_obstacle_l_buffer_additional_ = 
        task_config_.nudge_obstacle_l_buffer_additional() / 2.0;
  } 

  if (pnc::TruckStateProvider::speed() > 50 / 3.6) {
    nudge_obstacle_l_buffer_additional_ = 
        task_config_.nudge_obstacle_l_buffer_additional() / 2.0; 
  }

  std::string nudge_obstacle_id = NudgeObstacleID();
  auto* nudge_obstacle_ptr = reference_line_info_->path_decision()->Find(nudge_obstacle_id);
  if (nudge_obstacle_ptr == nullptr) {
    return;
  }
  if (nudge_obstacle_ptr->perception_obstacle().sub_type() == pnc::PerceptionObstacle::ST_TRAFFIC_CONE) {
    nudge_obstacle_l_buffer_additional_ = 
        task_config_.nudge_obstacle_l_buffer_additional() / 2.0; 
  }
}

std::pair<double, double> 
PathBoundDecider::NudgeObstacleAddtionalBuffer() {
  if (!internal_->planning_status().lane_borrow_status().
          is_in_lane_borrow_scenario() ||
      internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::NONE) {
    return {0.0, 0.0};
  }

  if (limit_nudge_additional_buffer_by_borrow_side_dynamic_obstacle_) {
    ADEBUG << "Nudge obstacle additional buffer limited by borrow side "
           << "dynamic obstacle.";
    return {0.0, 0.0};
  }

  if (internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::LEFT_BORROW) {
    return {0.0, nudge_obstacle_l_buffer_additional_};
  }

  if (internal_->planning_status().lane_borrow_status().
          side_pass_direction() == LaneBorrowStatus::RIGHT_BORROW) {
    return {nudge_obstacle_l_buffer_additional_, 0.0};
  }

  return {0.0, 0.0};
}

bool PathBoundDecider::PlanningStartPointState(
    const Frame& frame, const ReferenceLineInfo& reference_line_info,
    const PathBound& path_bound,
    std::vector<std::pair<double, double>>* const convergent_abc_bound) {

  if (convergent_abc_bound == nullptr) {
    AERROR << "Input ptr is nullptr.";
    return false;
  }
  
  pnc::TrajectoryPoint planning_start_point = frame.planning_start_point();
  const auto& reference_line = reference_line_info.reference_line();

  const double start_x = planning_start_point.path_point().x();
  const double start_y = planning_start_point.path_point().y();
  const pnc::PathPoint matched_reference_pt = 
      pnc::PathMatcher::MatchToPath(reference_line.reference_points(), 
                                    start_x, start_y);
  double l = std::hypot(start_x - matched_reference_pt.x(), 
                        start_y - matched_reference_pt.y());
  const double dx = start_x - matched_reference_pt.x();
  const double dy = start_y - matched_reference_pt.y();
  const double cross = dy * std::cos(matched_reference_pt.theta()) - 
                       dx * std::sin(matched_reference_pt.theta());
  l = (cross > 0.0 ? 1.0 : -1.0) * l;

  double tractor_theta_error = 
      pnc::NormalizeAngle(planning_start_point.path_point().theta() - 
                          matched_reference_pt.theta());

  double wheel_base = pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();

  double l_buffer = 0.3;
  double s_buffer = 0.0;
  // if (IsADCInRightTurn()) {
  //   l_buffer = 1.3;
  //   s_buffer = 10.0;
  // }

  double l_front_axle = l + wheel_base * std::sin(tractor_theta_error);
  double l_min = l_front_axle - GetBufferBetweenADCCenterAndEdge() - l_buffer;
  double l_max = l_front_axle + GetBufferBetweenADCCenterAndEdge() + l_buffer;

  if (pnc::TruckStateProvider::is_trailer_jointed() &&
      !FLAGS_path_plan_ignore_trailer) {
    double trailer_theta_error = 
        pnc::NormalizeAngle(planning_start_point.path_point().theta_sub() - 
                            planning_start_point.path_point().theta());

    const int kappa_index = std::max(
        0, static_cast<int>(std::floor(
               (matched_reference_pt.s() - s_range_start_) / s_resolution_)));
    const double kappa =
        GetFilteredKappa(static_cast<size_t>(kappa_index));
    double l_trailer = CalculateTrailerOffset(l, tractor_theta_error, trailer_theta_error, kappa);
    AERROR << "l_trailer: " << l_trailer;
    l_min = std::fmin(l_min, l_trailer - GetBufferBetweenADCCenterAndEdge() - l_buffer);
    l_max = std::fmax(l_max, l_trailer + GetBufferBetweenADCCenterAndEdge() + l_buffer);
  }

  int bound_size = static_cast<int>(path_bound.size());
  double bound_start_s = std::get<0>(path_bound.front());
  convergent_abc_bound->resize(bound_size);

  for (size_t i = 0; i < bound_size; ++i) {
    double ds = std::get<0>(path_bound[i]) - bound_start_s;
    if (ds < task_config_.adc_bound_convergence_start_s() + s_buffer + pnc::kMathEpsilon) {
      convergent_abc_bound->at(i).first = l_max;
      convergent_abc_bound->at(i).second = l_min;
    } else {
      double ratio = std::exp(-task_config_.adc_bound_convergence_rate() * 
                                (ds - task_config_.adc_bound_convergence_start_s() - s_buffer));
      double left_adc_width = l_max * ratio;
      double right_adc_width = l_min * ratio;
      convergent_abc_bound->at(i).first = left_adc_width;
      convergent_abc_bound->at(i).second = right_adc_width;
    }
  }
  return true;
}

double PathBoundDecider::CalculateTrailerOffset(
    const double l, const double tractor_theta_e, 
    const double trailer_theta_e,
    const double kappa) {
  auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  double length = truck_config.trailer_config().wheel_base() +
      truck_config.trailer_config().back_edge_to_center();
  double d = -length;

  double partial_l, partial_theta, partial_beta, partial_kappa, partial_constant;
  if (std::fabs(kappa) < pnc::kMathEpsilon + 5e-2) {
    partial_l = 1.0;
    partial_theta = -length;
    partial_beta = -length;
    partial_kappa = 0.0;
    partial_constant = 0.0;
  } else if (kappa > 0) {
    partial_l = 1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial_theta = d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial_beta = partial_theta;
    partial_kappa = 0.0;
    partial_constant = -std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  } else {
    partial_l = -1.0 / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial_theta = -d / kappa / std::sqrt(d * d + 1.0 / (kappa * kappa));
    partial_beta = partial_theta;
    partial_kappa = 0.0;
    partial_constant = std::sqrt(d * d + 1.0 / (kappa * kappa)) + 1.0 / kappa;
  }

  return partial_l * l + partial_theta * tractor_theta_e + 
         partial_beta * trailer_theta_e + partial_kappa * kappa + partial_constant; 
}

void PathBoundDecider::DrawPullOverInfo(
    const ReferenceLine& reference_line) {
  constexpr double x_min = -50.0;
  constexpr double x_max = 50.0;
  constexpr double y_min = -25.0;
  constexpr double y_max = 25.0;

  double x_min_utm = std::numeric_limits<double>::max();
  double x_max_utm = -std::numeric_limits<double>::max();
  double y_min_utm = std::numeric_limits<double>::max();
  double y_max_utm = -std::numeric_limits<double>::max();

  pnc::Debug* debug_info = internal_->mutable_debug_info();
  pnc::Chart* chart_bound = debug_info->add_charts();
  chart_bound->set_title("emergency pull over");
  chart_bound->mutable_options()->mutable_x()->set_min(x_min);
  chart_bound->mutable_options()->mutable_x()->set_max(x_max);
  chart_bound->mutable_options()->mutable_x()->set_label_string("x");

  chart_bound->mutable_options()->mutable_y()->set_min(y_min);
  chart_bound->mutable_options()->mutable_y()->set_max(y_max);
  chart_bound->mutable_options()->mutable_y()->set_label_string("y");  

  pnc::PathPoint pt;
  const auto& pull_over_point = internal_->planning_status()
          .path_point_to_pass_through();
  pt.set_x(pull_over_point.x());
  pt.set_y(pull_over_point.y());
  pt.set_theta(pull_over_point.theta());
  pnc::Box2d pull_over_box = pnc::TruckHelper::TractorBox(pt);
  auto pull_over_polygon = chart_bound->add_polygon();
  pull_over_polygon->set_label("pull_over_polygon");
  (*pull_over_polygon->mutable_properties())["color"] = "r";
  auto pull_over_box_corners = pull_over_box.corners();
  for (const auto & corner : pull_over_box_corners) {
    auto p = pull_over_polygon->add_point();
    p->set_x(corner.x());
    p->set_y(corner.y());

    if (!FLAGS_use_utm_coordinate) {
      x_min_utm = std::fmin(x_min_utm, corner.x());
      x_max_utm = std::fmax(x_max_utm, corner.x());
      y_min_utm = std::fmin(y_min_utm, corner.y());
      y_max_utm = std::fmax(y_max_utm, corner.y());
    }
  }

  if (FLAGS_use_utm_coordinate) {
    pt.set_x(pnc::TruckStateProvider::tractor_x());
    pt.set_y(pnc::TruckStateProvider::tractor_y());
    pt.set_theta(pnc::TruckStateProvider::tractor_heading());
  } else {
    pt.set_x(0.0);
    pt.set_y(0.0);
    pt.set_theta(0.0);
  }
  pnc::Box2d ego_box = pnc::TruckHelper::TractorBox(pt);

  auto ego_polygon = chart_bound->add_polygon();
  ego_polygon->set_label("ego_polygon");
  (*ego_polygon->mutable_properties())["color"] = "g";
  auto ego_box_corners = ego_box.corners();
  for (const auto & corner : ego_box_corners) {
    auto p = ego_polygon->add_point();
    p->set_x(corner.x());
    p->set_y(corner.y());

    if (!FLAGS_use_utm_coordinate) {
      x_min_utm = std::fmin(x_min_utm, corner.x());
      x_max_utm = std::fmax(x_max_utm, corner.x());
      y_min_utm = std::fmin(y_min_utm, corner.y());
      y_max_utm = std::fmax(y_max_utm, corner.y());
    }
  }

  auto chart_line = chart_bound->add_line();
  chart_line->set_label("ref_line");
  (*chart_line->mutable_properties())["color"] = "y";

  for (const auto& ref_p : reference_line.reference_points()) {
    pnc::Point2D* p = chart_line->add_point();
    p->set_x(ref_p.x());
    p->set_y(ref_p.y());

    if (!FLAGS_use_utm_coordinate) {
      x_min_utm = std::fmin(x_min_utm, ref_p.x());
      x_max_utm = std::fmax(x_max_utm, ref_p.x());
      y_min_utm = std::fmin(y_min_utm, ref_p.y());
      y_max_utm = std::fmax(y_max_utm, ref_p.y());
    }
  }

  if (!FLAGS_use_utm_coordinate) {
    chart_bound->mutable_options()->mutable_x()->set_min(x_min_utm);
    chart_bound->mutable_options()->mutable_x()->set_max(x_max_utm);

    chart_bound->mutable_options()->mutable_y()->set_min(y_min_utm);
    chart_bound->mutable_options()->mutable_y()->set_max(y_max_utm);
  }
}


void PathBoundDecider::DrawDebugInfo(
    const PathBoundary& path_bound,
    const std::string& title) {

  if (path_bound.lane_boundary().empty()) {
    return;
  }

  double x_min = adc_s_occ_.second - 5.0;
  double x_max = path_bound.start_s() + path_bound.Length() + 5.0;
  constexpr double y_min = -15.0;
  constexpr double y_max = 15.0;
  pnc::Debug* debug_info = internal_->mutable_debug_info();
  pnc::Chart* chart_bound = debug_info->add_charts();
  chart_bound->set_title(title);
  chart_bound->mutable_options()->mutable_x()->set_min(x_min);
  chart_bound->mutable_options()->mutable_x()->set_max(x_max);
  chart_bound->mutable_options()->mutable_x()->set_label_string("s");

  chart_bound->mutable_options()->mutable_y()->set_min(y_min);
  chart_bound->mutable_options()->mutable_y()->set_max(y_max);
  chart_bound->mutable_options()->mutable_y()->set_label_string("l");

  auto ego_polygon = chart_bound->add_polygon();
  auto left_back = ego_polygon->add_point();
  auto right_back = ego_polygon->add_point();
  auto right_front = ego_polygon->add_point();
  auto left_front = ego_polygon->add_point();

  left_back->set_x(adc_s_occ_.second);
  left_back->set_y(adc_l_occ_.first);

  left_front->set_x(adc_s_occ_.first);
  left_front->set_y(adc_l_occ_.first);

  right_back->set_x(adc_s_occ_.second);
  right_back->set_y(adc_l_occ_.second);

  right_front->set_x(adc_s_occ_.first);
  right_front->set_y(adc_l_occ_.second);

  const double s_start = path_bound.start_s();
  const double ds = path_bound.delta_s();
  double s = s_start;

  auto lane_left_bound_line = chart_bound->add_line();
  auto lane_right_bound_line = chart_bound->add_line();
  lane_left_bound_line->set_label("LaneBound_L");
  (*lane_left_bound_line->mutable_properties())["color"] = "g";
  (*lane_left_bound_line->mutable_properties())["linestyle"] = "dashed";

  lane_right_bound_line->set_label("LaneBound_R");
  (*lane_right_bound_line->mutable_properties())["color"] = "g";

  for (const auto& bound : path_bound.lane_boundary()) {
    pnc::Point2D* p_l = lane_left_bound_line->add_point();
    pnc::Point2D* p_r = lane_right_bound_line->add_point();

    p_l->set_x(s);
    p_l->set_y(bound.second);
    p_r->set_x(s);
    p_r->set_y(bound.first);

    s += ds;
  }

  //TODO(mpt): there is error, cancle
  // for (int i = -3; i <= 3; i += 3) {
  //   auto center_line = chart_bound->add_line();
  //   (*center_line->mutable_properties())["color"] = "r";
  //   pnc::Point2D* start_p = center_line->add_point();
  //   pnc::Point2D* end_p = center_line->add_point();
  //   start_p->set_x(x_min);
  //   start_p->set_y(i);
  //   end_p->set_x(x_max);
  //   end_p->set_y(i);
  // }

  s = s_start;

  auto obstacle_left_bound_line = chart_bound->add_line();
  auto obstacle_right_bound_line = chart_bound->add_line();
  obstacle_left_bound_line->set_label("ObjBound_L");
  (*obstacle_left_bound_line->mutable_properties())["color"] = "r";
  (*obstacle_left_bound_line->mutable_properties())["linestyle"] = "dashed";
  obstacle_right_bound_line->set_label("ObjBound_R");
  (*obstacle_right_bound_line->mutable_properties())["color"] = "r";

  for (const auto& bound : path_bound.obstacle_boundary()) {
    pnc::Point2D* p_l = obstacle_left_bound_line->add_point();
    pnc::Point2D* p_r = obstacle_right_bound_line->add_point();

    p_l->set_x(s);
    p_l->set_y(bound.second);
    p_r->set_x(s);
    p_r->set_y(bound.first);

    s += ds;
  }
}

void PathBoundDecider::RestrictedWithRoadWidth(
    const double s, double* const left, double* const right) const {
  
  double left_road_width, right_road_width;
  if (!reference_line_info_->reference_line().GetRoadWidth(
          s, &left_road_width, &right_road_width)) {
    AERROR << "Can not get road width.";
    return;
  }

  double buffer = task_config_.regular_road_edge_buffer();
  if (left_road_width - buffer >= *left && 
      -right_road_width + buffer <= *right) {
    // ADEBUG << "bound is in road range.";
  } else if (left_road_width - buffer < *left && 
             -right_road_width + buffer > *right) {
    *left = left_road_width - buffer;
    *right = -right_road_width + buffer;
    // ADEBUG << "both side bound is out road range.";
  } else if (left_road_width - buffer < *left) {
    double dl = *left - (left_road_width - buffer);
    *left = left_road_width - buffer;
    *right = std::fmax(-right_road_width + buffer,
                       *right - dl);
    // ADEBUG << "left side bound is out road range.";
  } else {
    double dl = -(right_road_width - buffer) - *right;
    *right = -right_road_width + buffer;
    *left = std::fmin(left_road_width - buffer,
                      *left + dl);
    // ADEBUG << "right side bound is out road range.";
  }
}

void PathBoundDecider::SmoothPathBound(
    PathBound* const path_bound) {
  bound_filter_.Clear();
  for (auto& bound : *path_bound) {
    std::get<1>(bound) = bound_filter_.Update(std::get<1>(bound));
  }

  bound_filter_.Clear();
  for (auto& bound : *path_bound) {
    std::get<2>(bound) = bound_filter_.Update(std::get<2>(bound));
  }
}

bool PathBoundDecider::IsADCInRightTurn() {
  double distance = 0.0;
  reference_line_info_->reference_line().DistanceToTurn(adc_frenet_s_, &distance);
  ADEBUG << "distance: " << distance;
  if (distance > -pnc::TruckConfigProvider::GetConfig().tractor_config().
            back_overhang_length() -pnc::kMathEpsilon &&
      distance < pnc::TruckConfigProvider::GetConfig()
            .tractor_config().length() - 
            pnc::TruckConfigProvider::GetConfig().tractor_config().
            back_overhang_length() + pnc::kMathEpsilon) {
    ADEBUG << "IsADCInRightTurn";
    return true;
  }
  ADEBUG << "NOT IsADCInRightTurn";
  return false;  
}

void PathBoundDecider::CalLaneChangeInfo() {
  if (internal_->planning_status().lane_change_status().status() 
          == LaneChangeStatus::LANE_CHANGE) {
    is_last_status_lane_change_ = true;
    CalLaneChangeTargetObs();
  } else {
    if (is_last_status_lane_change_) {
      lance_change_cancle_time_ = pnc::Time::NowInSeconds();
      is_last_status_lane_change_ = false;
    } else {
      double lane_change_cancle_time = pnc::Time::NowInSeconds() - lance_change_cancle_time_;
      if (lane_change_cancle_time > lane_change_status_cancle_delay_time_thr_) {
        lane_change_target_obstacle_id_ = "";
      }
    }
  }
}

void PathBoundDecider::CalLaneChangeTargetObs() {
  auto ego_ref_line_info_ptr = frame_->GetCurrentReferenceLineInfo();
  const auto& obstacles = ego_ref_line_info_ptr->path_decision()->obstacles();

  const auto& tractor_config = pnc::TruckConfigProvider::GetConfig().tractor_config();

  std::multimap<double, std::string> candidate_obstacles;
  candidate_obstacles.insert(std::pair<double, std::string>(
      std::numeric_limits<double>::max(), ""));

  for (const auto* obstacle : obstacles.Items()) {
    if (obstacle->is_virtual()) {
      continue;
    }
    if (obstacle->IsIgnore()) {
      continue;
    }
    // Obstacle should not be moving obstacle.
    if (obstacle->speed() > FLAGS_static_obstacle_speed_threshold) {
      continue;
    }
    
    const auto& obstacle_sl = obstacle->sl_boundary();
    if (obstacle->perception_obstacle().position().x() - 
           obstacle->perception_obstacle().length() / 2.0 < 
              tractor_config.front_axle_to_center() + 
              tractor_config.front_overhang_length()) {
      continue;
    }

    if (obstacle_sl.start_l() * obstacle_sl.end_l() < -1e-5) {
      candidate_obstacles.insert(std::pair<double, std::string>(
        obstacle_sl.start_s(), obstacle->id()));
    }
  }

  lane_change_target_obstacle_id_ = std::get<1>(*candidate_obstacles.begin());
  ADEBUG << "lane_change_target_obstacle_id_: " << lane_change_target_obstacle_id_;
}

}  // namespace planning
}  // namespace deepway
