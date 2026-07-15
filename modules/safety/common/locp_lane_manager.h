/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_LOCP_LANE_MANAGER_H_
#define SAFETY_COMMON_LOCP_LANE_MANAGER_H_

#include <memory>
#include <vector>

#include "common/math/vec2d.h"
#include "pnc_point.pb.h"
#include "em_lane.pb.h"
#include "safety_config.pb.h"
#include "common/nn_lanes.h"
#include "common/local_view.h"
#include "common/logger.h"

namespace deepway {
namespace safety {

// Controls which lane source(s) are active
enum class LaneInputMode {
  kEmOnly    = 0,  // default — EM only, ignore NN
  kNnOnly    = 1,  // NN only, ignore EM
  kEmPrimary = 2,  // EM first; fall back to NN if EM invalid/missing
  kNnPrimary = 3,  // NN first; fall back to EM if NN invalid/missing
};

// Lane boundary type classification
enum class LaneBoundaryType {
  UNKNOWN = 0,
  SOLID = 1,
  DASHED = 2,
  DOUBLE_SOLID = 3,
  CURB = 4,
  GUARD_RAIL = 5,
  VIRTUAL = 6,
};

// Lane data source
enum class LaneSource {
  NONE = 0,
  EM_FUSION = 1,
  EM_HDMAP = 2,
  EM_PERCEPTION = 3,
  NN_DETECTION = 4,
};

// Internal representation of a lane marking
struct LaneMarkingInfo {
  int id = -1;
  LaneBoundaryType type = LaneBoundaryType::UNKNOWN;
  LaneSource source = LaneSource::NONE;
  std::vector<pnc::Vec2d> points;  // vehicle frame, within ROI
  bool valid = false;
  bool from_curve = false;  // true if extracted from c0..c3 polynomial; false if from pts
};

// Planner lateral bounds derived from ego-lane geometry.
struct LaneTrajectoryBounds {
  bool valid = false;
  bool disable_limit = false;  // true when all HD-map centerlines are far from ego

  double max_left_allowed_m = 0.0;
  double max_right_allowed_m = 0.0;

  double center_offset_m = 0.0;  // ego-to-centerline lateral offset at x=0
  double lane_width_m = 0.0;
  bool lane_leaving = false;
};

// Output context: ego lane info and feasible evasion corridor
struct LocpLaneContext {
  bool valid = false;

  // Ego lane identification
  int ego_lane_id = -1;
  std::vector<pnc::Vec2d> ego_centerline;  // vehicle frame

  // Lateral deviation from lane centerline
  double lateral_offset_m = 0.0;   // + = ego is left of centerline
  double yaw_deviation_rad = 0.0;  // + = ego heading left of centerline tangent

  // Lane boundaries
  LaneMarkingInfo left_boundary;
  LaneMarkingInfo right_boundary;

  // Feasible evasion corridor (half-widths from ego center, clamped to ROI)
  double max_left_evasion_m = 0.0;
  double max_right_evasion_m = 0.0;

  // Source and confidence
  LaneSource primary_source = LaneSource::NONE;
  double confidence = 0.0;  // [0, 1]
};

// Manager for lane input from EM (HD-map-fused) and NN (perception) sources.
// Prioritizes c0..c3 polynomial curves; falls back to pts_vehicle_coord only if curve is degenerate.
class LocpLaneManager {
 public:
  bool Init(const SafetyConfig& config, double vehicle_width);

  // Set active lane source mode (default kEmOnly)
  void SetLaneInputMode(LaneInputMode mode);
  LaneInputMode GetLaneInputMode() const;

  // Main update: extracts and processes lane data from local_view
  bool Update(const LocalView& local_view);

  // Get current lane context output
  const LocpLaneContext& lane_context() const;

  // Get planner bounds derived from selected ego lane
  const LaneTrajectoryBounds& trajectory_bounds() const;

  // Reset all internal state (used when lane info should be suppressed)
  void Reset();

  // Platoon-following mode: only use hard boundaries (curb/guardrail/solid)
  // as trajectory bounds, skipping lane-centerline identification.
  void UpdateRoadBoundaryOnly(const LocalView& local_view);

 private:
  // Extraction pipeline steps
  void ExtractEmLaneMarkings(const pnc::EmLanes& em_lanes);
  void ExtractNnLaneMarkings(const NnLanes& nn_lanes);
  bool IdentifyEgoLane(const LocalView& local_view);
  bool IdentifyEgoLaneFromEmLaneInfo(const pnc::EmLanes& em_lanes);
  void AssignAndFuseBoundaries();
  void ComputeLateralOffsetAndYaw();
  void ComputeFeasibleCorridor();
  void ComputeConfidence();

  // Utility: prioritizes polynomial curve (if valid); falls back to pts downsampling
  std::vector<pnc::Vec2d> ExtractMarkingPoints(
      const pnc::CubicCurve& curve,
      const google::protobuf::RepeatedPtrField<pnc::Point3D>& pts,
      bool* used_curve) const;

  // Sample cubic curve c0 + c1*x + c2*x^2 + c3*x^3 into points
  std::vector<pnc::Vec2d> SampleCubicCurve(float c0, float c1, float c2,
                                            float c3, float s_start,
                                            float s_end, float step) const;

  // Filter points to ROI (longitudinal ±kRoi*, lateral ±kRoiLatHalf)
  std::vector<pnc::Vec2d> FilterToRoi(const std::vector<pnc::Vec2d>& pts) const;

  // Get lateral y value of a marking at given longitudinal x (via LineSegments)
  bool GetMarkingLateralAtX(const LaneMarkingInfo& marking, double x,
                             double* lateral_y) const;

  // Map EM LaneMarkingType enum to internal LaneBoundaryType
  LaneBoundaryType MapEmMarkingType(int em_type) const;

  // Map NN laneline_type integer to internal LaneBoundaryType
  LaneBoundaryType MapNnMarkingType(int nn_type) const;

  // Evaluate lane center offset at ego reference (x=0)
  bool GetLaneCenterOffsetAtEgo(const pnc::LaneInfo& lane_info,
                                double* center_offset_m) const;

  // Build centerline points from LaneInfo center curve/points
  std::vector<pnc::Vec2d> BuildCenterlineFromLaneInfo(
      const pnc::LaneInfo& lane_info) const;

  // Compute planner bounds from selected lane geometry
  void ComputeTrajectoryBoundsFromEgoLane(double center_offset_m,
                                          double lane_width_m,
                                          bool all_centerlines_far);

  // Configuration and runtime state
  SafetyConfig config_;
  double vehicle_width_ = 2.55;
  LaneInputMode mode_ = LaneInputMode::kEmOnly;
  LocpLaneContext lane_context_;
  LaneTrajectoryBounds trajectory_bounds_;

  // Extracted markings per update
  std::vector<LaneMarkingInfo> all_em_markings_;
  std::vector<LaneMarkingInfo> all_nn_markings_;

  // Ego lane tracking (from EM LaneInfo)
  int em_ego_lane_id_ = -1;

  // ROI boundary constants (vehicle frame)
  static constexpr double kRoiLonFwd = 25.0;    // m ahead
  static constexpr double kRoiLonBwd = -5.0;    // m behind
  static constexpr double kRoiLatHalf = 10.0;   // m left/right
  static constexpr double kCurveSampleStep = 0.5;  // m
  static constexpr double kDefaultLaneWidth = 3.5;  // m
  static constexpr double kAllC0FarThreshold = 3.5;  // m
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LOCP_LANE_MANAGER_H_
